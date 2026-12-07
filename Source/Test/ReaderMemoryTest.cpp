#include <catch2/catch.hpp>

#include "H5Support/H5ScopedSentinel.h"

#include "EbsdLib/IO/BrukerNano/EspritConstants.h"
#include "EbsdLib/IO/BrukerNano/H5EspritReader.h"
#include "EbsdLib/IO/HKL/CtfConstants.h"
#include "EbsdLib/IO/HKL/CtfReader.h"
#include "EbsdLib/IO/HKL/H5CtfVolumeReader.h"
#include "EbsdLib/IO/HKL/H5OINAReader.h"
#include "EbsdLib/IO/TSL/AngConstants.h"
#include "EbsdLib/IO/TSL/AngReader.h"
#include "EbsdLib/IO/TSL/H5OIMReader.h"
#include "EbsdLib/Test/EbsdLibTestFileLocations.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

// These tests drive the readers through the paths that once leaked: reading a second scan with the same reader,
// and reading again after the caller took ownership of an array. The assertions check the ownership state that
// decides whether the reader frees a buffer. On macOS, configuring with EbsdLib_ENABLE_LEAKS_CHECK=ON adds the
// 'EbsdLib::ReaderMemoryLeakCheck' test, which runs this file under the 'leaks' tool and fails when any buffer is left
// unreachable at exit.

using namespace ebsdlib;

namespace
{
const std::filesystem::path k_OutputDir = std::filesystem::path(ebsdlib::unit_test::k_TestTempDir) / "ReaderMemoryTest";

/**
 * @brief Copies a scan file and adds a valid uint8 pattern dataset of shape (numPoints, 3, 2).
 */
void CopyWithPatterns(const std::string& inputFile, const std::filesystem::path& outputPath, const std::string& datasetPath, hsize_t numPoints)
{
  std::filesystem::create_directories(outputPath.parent_path());
  std::filesystem::copy_file(inputFile, outputPath, std::filesystem::copy_options::overwrite_existing);
  const hid_t fileId = H5Fopen(outputPath.string().c_str(), H5F_ACC_RDWR, H5P_DEFAULT);
  REQUIRE(fileId >= 0);
  const H5Support::H5ScopedFileSentinel sentinel(fileId, true);
  const std::vector<hsize_t> dims = {numPoints, 3, 2};
  const std::vector<uint8_t> values(static_cast<size_t>(numPoints) * 6, 7);
  REQUIRE(H5Support::H5Lite::writePointerDataset(fileId, datasetPath, 3, dims.data(), values.data()) >= 0);
}
} // namespace

TEST_CASE("ebsdlib::ReaderMemoryTest::H5CtfVolumeReaderFreesEveryArray", "[EbsdLib][ReaderMemoryTest]")
{
  const auto reader = std::dynamic_pointer_cast<H5CtfVolumeReader>(H5CtfVolumeReader::New());
  REQUIRE(reader != nullptr);
  reader->readAllArrays(true);
  reader->initPointers(16);
  REQUIRE(reader->getZPointer() != nullptr);

  reader->deletePointers();
  REQUIRE(reader->getPhasePointer() == nullptr);
  REQUIRE(reader->getZPointer() == nullptr);
  REQUIRE(reader->getBSPointer() == nullptr);
}

TEST_CASE("ebsdlib::ReaderMemoryTest::H5OIMReaderOwnsPatternsReadAfterARelease", "[EbsdLib][ReaderMemoryTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_Patterns.h5";
  CopyWithPatterns(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath, "Scan_1/EBSD/Data/" + ebsdlib::Ang::PatternData, hsize_t{186} * 151);
  {
    const H5OIMReader::Pointer reader = H5OIMReader::New();
    reader->setFileName(filePath.string());
    reader->setHDF5Path("Scan_1");
    reader->setReadPatternData(true);
    REQUIRE(reader->readFile() >= 0);

    // The caller takes the patterns of the first read.
    reader->setPatternDataPointerOwnership(false);
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
    const std::unique_ptr<uint8_t[]> ownedPatterns(reader->getPatternData());
    REQUIRE(ownedPatterns != nullptr);

    // The reader allocated the patterns of the second read, so it must own and free them.
    REQUIRE(reader->readFile() >= 0);
    REQUIRE(reader->getPatternData() != nullptr);
    REQUIRE(reader->getPatternData() != ownedPatterns.get());
    REQUIRE(reader->getPatternDataPointerOwnership());
  }
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::ReaderMemoryTest::H5OIMReaderKeepsPatternsTheCallerOwns", "[EbsdLib][ReaderMemoryTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_OwnedPatterns.h5";
  CopyWithPatterns(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath, "Scan_1/EBSD/Data/" + ebsdlib::Ang::PatternData, hsize_t{186} * 151);
  // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
  std::unique_ptr<uint8_t[]> ownedPatterns;
  {
    const H5OIMReader::Pointer reader = H5OIMReader::New();
    reader->setFileName(filePath.string());
    reader->setHDF5Path("Scan_1");
    reader->setReadPatternData(true);
    REQUIRE(reader->readFile() >= 0);
    reader->setPatternDataPointerOwnership(false);
    ownedPatterns.reset(reader->getPatternData());
    // Destroying the reader must not free the buffer that the caller now owns.
  }
  REQUIRE(ownedPatterns != nullptr);
  REQUIRE(ownedPatterns[6] == 7);
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::ReaderMemoryTest::H5EspritReaderOwnsPatternsReadAfterARelease", "[EbsdLib][ReaderMemoryTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Esprit_Patterns.h5";
  CopyWithPatterns(ebsdlib::unit_test::H5EspritReaderTest::InputFile, filePath, "Section_435/EBSD/Data/" + ebsdlib::H5Esprit::RawPatterns, hsize_t{600} * 600);
  {
    const H5EspritReader::Pointer reader = H5EspritReader::New();
    reader->setFileName(filePath.string());
    reader->setHDF5Path("Section_435");
    reader->setReadPatternData(true);
    reader->readAllArrays(false);
    reader->setArraysToRead({ebsdlib::H5Esprit::MAD});
    REQUIRE(reader->readFile() >= 0);

    // The caller takes the patterns of the first read. releaseOwnership() forgets the pointer, so get it first.
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
    const std::unique_ptr<uint8_t[]> ownedPatterns(reader->getPatternData());
    REQUIRE(ownedPatterns != nullptr);
    reader->releaseOwnership(ebsdlib::H5Esprit::RawPatterns);
    REQUIRE_FALSE(reader->getPatternDataPointerOwnership());

    REQUIRE(reader->readFile() >= 0);
    REQUIRE(reader->getPatternData() != nullptr);
    REQUIRE(reader->getPatternDataPointerOwnership());
  }
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::ReaderMemoryTest::H5OIMReaderOwnsArraysReadAfterARelease", "[EbsdLib][ReaderMemoryTest]")
{
  const H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File);
  reader->setHDF5Path("Scan_1");
  REQUIRE(reader->readFile() >= 0);

  // The caller takes the first scan's array and frees it itself.
  // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
  const std::unique_ptr<float[]> ownedPhi1(reader->getPhi1Pointer(true));
  REQUIRE(ownedPhi1 != nullptr);
  REQUIRE_FALSE(reader->getPhi1Ownership());

  // The reader allocated the next array, so it must own and free it.
  REQUIRE(reader->readFile() >= 0);
  REQUIRE(reader->getPhi1Pointer() != nullptr);
  REQUIRE(reader->getPhi1Ownership());
}

TEST_CASE("ebsdlib::ReaderMemoryTest::AngReaderOwnsArraysReadAfterARelease", "[EbsdLib][ReaderMemoryTest]")
{
  AngReader reader;
  reader.setFileName(ebsdlib::unit_test::AngImportTest::TestFile1);
  REQUIRE(reader.readFile() >= 0);

  // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
  const std::unique_ptr<float[]> ownedPhi1(reader.getPhi1Pointer(true));
  REQUIRE(ownedPhi1 != nullptr);

  REQUIRE(reader.readFile() >= 0);
  REQUIRE(reader.getPhi1Pointer() != nullptr);
  REQUIRE(reader.getPhi1Ownership());
}

TEST_CASE("ebsdlib::ReaderMemoryTest::H5EspritReaderOwnsArraysReadAfterARelease", "[EbsdLib][ReaderMemoryTest]")
{
  const H5EspritReader::Pointer reader = H5EspritReader::New();
  reader->setFileName(ebsdlib::unit_test::H5EspritReaderTest::InputFile);
  reader->setHDF5Path("Section_435");
  reader->readAllArrays(false);
  reader->setArraysToRead({ebsdlib::H5Esprit::MAD});
  REQUIRE(reader->readFile() >= 0);

  // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays) The reader allocates the buffer with new[].
  const std::unique_ptr<float[]> ownedMad(reader->getMADPointer(true));
  REQUIRE(ownedMad != nullptr);

  REQUIRE(reader->readFile() >= 0);
  REQUIRE(reader->getMADPointer() != nullptr);
  REQUIRE(reader->getMADOwnership());
}

TEST_CASE("ebsdlib::ReaderMemoryTest::AngReaderFreesArraysOfThePreviousRead", "[EbsdLib][ReaderMemoryTest]")
{
  AngReader reader;
  reader.setFileName(ebsdlib::unit_test::AngImportTest::TestFile1);
  REQUIRE(reader.readFile() >= 0);
  REQUIRE(reader.getPhi1Pointer() != nullptr);

  // The second read must free every array of the first read before it allocates new ones.
  REQUIRE(reader.readFile() >= 0);
  REQUIRE(reader.getPhi1Pointer() != nullptr);
  REQUIRE(reader.getPhi1Ownership());
}

TEST_CASE("ebsdlib::ReaderMemoryTest::OtherReadersCanReadTwice", "[EbsdLib][ReaderMemoryTest]")
{
  SECTION("CtfReader")
  {
    CtfReader reader;
    reader.setFileName(ebsdlib::unit_test::CtfReaderTest::USInputFile1);
    REQUIRE(reader.readFile() >= 0);
    REQUIRE(reader.readFile() >= 0);
    REQUIRE(reader.getPointerByName(ebsdlib::Ctf::Euler1) != nullptr);
  }
  SECTION("H5OINAReader")
  {
    const H5OINAReader::Pointer reader = H5OINAReader::New();
    reader->setFileName(ebsdlib::unit_test::H5OINAReaderTest::OrderedFile);
    reader->setHDF5Path("1");
    reader->setReadPatternData(false);
    REQUIRE(reader->readFile() >= 0);
    REQUIRE(reader->readFile() >= 0);
  }
}
