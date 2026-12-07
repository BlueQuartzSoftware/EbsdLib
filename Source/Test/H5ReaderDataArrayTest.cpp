#include <catch2/catch.hpp>

#include "H5Support/H5Lite.h"
#include "H5Support/H5ScopedSentinel.h"
#include "H5Support/H5Utilities.h"

#include "EbsdLib/IO/BrukerNano/EspritConstants.h"
#include "EbsdLib/IO/BrukerNano/H5EspritReader.h"
#include "EbsdLib/IO/HKL/CtfConstants.h"
#include "EbsdLib/IO/HKL/H5CtfImporter.h"
#include "EbsdLib/IO/HKL/H5CtfReader.h"
#include "EbsdLib/IO/TSL/AngConstants.h"
#include "EbsdLib/IO/TSL/H5AngImporter.h"
#include "EbsdLib/IO/TSL/H5AngReader.h"
#include "EbsdLib/IO/TSL/H5OIMReader.h"
#include "EbsdLib/Test/EbsdLibTestFileLocations.h"

#include <filesystem>
#include <string>
#include <vector>

using namespace ebsdlib;

namespace
{
const std::filesystem::path k_OutputDir = std::filesystem::path(ebsdlib::unit_test::k_TestTempDir) / "H5ReaderDataArrayTest";

// EdaxAngOnly.h5 holds one 186 x 151 scan named 'Scan_1'.
const std::string k_OimScan = "Scan_1";
const std::string k_OimDataGroup = k_OimScan + "/EBSD/Data/";
constexpr size_t k_OimNumPoints = size_t{186} * size_t{151};

// H5EspritReaderTest.h5 holds one 600 x 600 scan named 'Section_435'.
const std::string k_EspritScan = "Section_435";
const std::string k_EspritDataGroup = k_EspritScan + "/EBSD/Data/";

// ImportSlice() writes slice '1' of an .h5ebsd file.
const std::string k_H5EbsdSlice = "1";
const std::string k_H5EbsdDataGroup = k_H5EbsdSlice + "/Data/";

/**
 * @brief Copies a test file to a disposable path.
 */
void CopyFixture(const std::string& inputFile, const std::filesystem::path& outputPath)
{
  std::filesystem::create_directories(outputPath.parent_path());
  std::filesystem::copy_file(inputFile, outputPath, std::filesystem::copy_options::overwrite_existing);
}

/**
 * @brief Imports one scan file into slice 1 of a new .h5ebsd file.
 */
void ImportSlice(EbsdImporter& importer, const std::filesystem::path& outputPath, const std::string& inputFile)
{
  std::filesystem::create_directories(outputPath.parent_path());
  std::filesystem::remove(outputPath);
  const hid_t fileId = H5Support::H5Utilities::createFile(outputPath.string());
  REQUIRE(fileId >= 0);
  const H5Support::H5ScopedFileSentinel sentinel(fileId, true);
  REQUIRE(importer.importFile(fileId, 1, inputFile) >= 0);
}

/**
 * @brief Deletes datasets from a file. Each dataset must exist, so a renamed dataset cannot make a test pass by accident.
 */
void DeleteDatasets(const std::filesystem::path& filePath, const std::string& groupPath, const std::vector<std::string>& names)
{
  const hid_t fileId = H5Fopen(filePath.string().c_str(), H5F_ACC_RDWR, H5P_DEFAULT);
  REQUIRE(fileId >= 0);
  const H5Support::H5ScopedFileSentinel sentinel(fileId, true);
  for(const auto& name : names)
  {
    const std::string datasetPath = groupPath + name;
    INFO(datasetPath);
    REQUIRE(H5Lexists(fileId, datasetPath.c_str(), H5P_DEFAULT) > 0);
    REQUIRE(H5Ldelete(fileId, datasetPath.c_str(), H5P_DEFAULT) >= 0);
  }
}

/**
 * @brief Replaces a dataset with a float dataset of numValues values.
 */
void ReplaceDataset(const std::filesystem::path& filePath, const std::string& datasetPath, size_t numValues)
{
  DeleteDatasets(filePath, "", {datasetPath});
  const hid_t fileId = H5Fopen(filePath.string().c_str(), H5F_ACC_RDWR, H5P_DEFAULT);
  REQUIRE(fileId >= 0);
  const H5Support::H5ScopedFileSentinel sentinel(fileId, true);
  const std::vector<float> values(numValues, 1.0f);
  const std::vector<hsize_t> dims = {static_cast<hsize_t>(numValues)};
  REQUIRE(H5Support::H5Lite::writePointerDataset(fileId, datasetPath, 1, dims.data(), values.data()) >= 0);
}

void CheckMessageContains(const std::string& message, const std::string& expected)
{
  INFO("Message: " << message);
  INFO("Expected: " << expected);
  REQUIRE(message.find(expected) != std::string::npos);
}

std::string MissingDatasetText(const std::string& className, const std::string& datasetName, const std::string& scanName, const std::filesystem::path& filePath)
{
  return className + " Error: The '" + datasetName + "' dataset of scan '" + scanName + "' in file '" + filePath.string() + "' is missing, but the reader requires it.";
}
} // namespace

// -----------------------------------------------------------------------------
// H5OIMReader
// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderOptionalArraysMayBeMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_NoFitNoSEMSignal.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {ebsdlib::Ang::Fit, ebsdlib::Ang::SEMSignal});

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_OimScan);
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getPhi1Pointer() != nullptr);
  REQUIRE(reader->getPhaseDataPointer() != nullptr);
  REQUIRE(reader->getFitPointer() == nullptr);
  REQUIRE(reader->getSEMSignalPointer() == nullptr);
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderRequiredArrayMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::string missingName =
      GENERATE(ebsdlib::Ang::Phi1, ebsdlib::Ang::Phi, ebsdlib::Ang::Phi2, ebsdlib::Ang::IQ, ebsdlib::Ang::CI, ebsdlib::Ang::Phase, ebsdlib::Ang::XPosition, ebsdlib::Ang::YPosition);
  const std::filesystem::path filePath = k_OutputDir / "OIM_MissingRequired.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {missingName});

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_OimScan);
  const int err = reader->readFile();
  // H5OIMReader::readFile() reports every readData() failure as -900022 and keeps the readData() message.
  REQUIRE(err == -900022);
  REQUIRE(reader->getErrorCode() == -900022);
  CheckMessageContains(reader->getErrorMessage(), MissingDatasetText("H5OIMReader", missingName, k_OimScan, filePath));
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderMissingArrayThatWasNotRequestedIsIgnored", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_NoPhi1.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {ebsdlib::Ang::Phi1});

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_OimScan);
  reader->readAllArrays(false);
  reader->setArraysToRead({ebsdlib::Ang::IQ});
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getImageQualityPointer() != nullptr);
  REQUIRE(reader->getPhi1Pointer() == nullptr);
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderRequestedArrayMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_NoPhi2.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {ebsdlib::Ang::Phi2});

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_OimScan);
  reader->readAllArrays(false);
  reader->setArraysToRead({ebsdlib::Ang::Phi2});
  const int err = reader->readFile();
  REQUIRE(err == -900022);
  CheckMessageContains(reader->getErrorMessage(), MissingDatasetText("H5OIMReader", ebsdlib::Ang::Phi2, k_OimScan, filePath));
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderArrayOfWrongSize", "[EbsdLib][H5ReaderDataArrayTest]")
{
  // A larger dataset would overflow the scan-sized buffer; a smaller one would leave part of it unread.
  const size_t numValues = GENERATE(size_t{10}, k_OimNumPoints + 10);
  const std::filesystem::path filePath = k_OutputDir / "OIM_WrongSizePhi1.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  ReplaceDataset(filePath, k_OimDataGroup + ebsdlib::Ang::Phi1, numValues);

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_OimScan);
  const int err = reader->readFile();
  REQUIRE(err == -900022);
  CheckMessageContains(reader->getErrorMessage(), "H5OIMReader Error: The '" + ebsdlib::Ang::Phi1 + "' dataset of scan '" + k_OimScan + "' in file '" + filePath.string() + "' holds " +
                                                      std::to_string(numValues) + " values but the scan has " + std::to_string(k_OimNumPoints) + " points.");
  REQUIRE(reader->getPhi1Pointer() == nullptr);
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderReleasesArraysOfThePreviousScan", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_NoFit.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {ebsdlib::Ang::Fit});

  H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setFileName(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File);
  reader->setHDF5Path(k_OimScan);
  REQUIRE(reader->readFile() >= 0);
  REQUIRE(reader->getFitPointer() != nullptr);

  // The second file has no 'Fit' array, so the 'Fit' values of the first file must not remain.
  reader->setFileName(filePath.string());
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getFitPointer() == nullptr);
  REQUIRE(reader->getPhi1Pointer() != nullptr);
  reader = H5OIMReader::NullPointer();
  std::filesystem::remove(filePath);
}

// -----------------------------------------------------------------------------
// H5AngReader (.h5ebsd files made from .ang files)
// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5AngReaderOptionalArraysMayBeMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Ang_NoFitNoSEMSignal.h5ebsd";
  ImportSlice(*H5AngImporter::New(), filePath, ebsdlib::unit_test::AngImportTest::TestFile1);
  DeleteDatasets(filePath, k_H5EbsdDataGroup, {ebsdlib::Ang::Fit, ebsdlib::Ang::SEMSignal});

  H5AngReader::Pointer reader = H5AngReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_H5EbsdSlice);
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getPhi1Pointer() != nullptr);
  REQUIRE(reader->getFitPointer() == nullptr);
  REQUIRE(reader->getSEMSignalPointer() == nullptr);
  reader = H5AngReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5AngReaderRequiredArrayMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Ang_NoPhi1.h5ebsd";
  ImportSlice(*H5AngImporter::New(), filePath, ebsdlib::unit_test::AngImportTest::TestFile1);
  DeleteDatasets(filePath, k_H5EbsdDataGroup, {ebsdlib::Ang::Phi1});

  H5AngReader::Pointer reader = H5AngReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_H5EbsdSlice);
  const int err = reader->readFile();
  REQUIRE(err == -90044);
  CheckMessageContains(reader->getErrorMessage(), MissingDatasetText("H5AngReader", ebsdlib::Ang::Phi1, k_H5EbsdSlice, filePath));
  reader = H5AngReader::NullPointer();
  std::filesystem::remove(filePath);
}

// -----------------------------------------------------------------------------
// H5CtfReader (.h5ebsd files made from .ctf files)
// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5CtfReaderOptionalArraysMayBeMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  // A 2D .ctf file has no 'Z' or grain columns, so the .h5ebsd file made from it has no such arrays.
  const std::filesystem::path filePath = k_OutputDir / "Ctf_2D.h5ebsd";
  ImportSlice(*H5CtfImporter::New(), filePath, ebsdlib::unit_test::CtfReaderTest::USInputFile1);

  H5CtfReader::Pointer reader = H5CtfReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_H5EbsdSlice);
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getEuler1Pointer() != nullptr);
  REQUIRE(reader->getZPointer() == nullptr);
  REQUIRE(reader->getGrainIndexPointer() == nullptr);
  reader = H5CtfReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5CtfReaderRequiredArrayMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Ctf_NoEuler1.h5ebsd";
  ImportSlice(*H5CtfImporter::New(), filePath, ebsdlib::unit_test::CtfReaderTest::USInputFile1);
  DeleteDatasets(filePath, k_H5EbsdDataGroup, {ebsdlib::Ctf::Euler1});

  H5CtfReader::Pointer reader = H5CtfReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_H5EbsdSlice);
  const int err = reader->readFile();
  REQUIRE(err == -90064);
  REQUIRE(reader->getErrorCode() == -90064);
  CheckMessageContains(reader->getErrorMessage(), MissingDatasetText("H5CtfReader", ebsdlib::Ctf::Euler1, k_H5EbsdSlice, filePath));
  reader = H5CtfReader::NullPointer();
  std::filesystem::remove(filePath);
}

// -----------------------------------------------------------------------------
// H5EspritReader
// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5EspritReaderRequiredArrayMissing", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Esprit_NoMAD.h5";
  CopyFixture(ebsdlib::unit_test::H5EspritReaderTest::InputFile, filePath);
  DeleteDatasets(filePath, k_EspritDataGroup, {ebsdlib::H5Esprit::MAD});

  H5EspritReader::Pointer reader = H5EspritReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_EspritScan);
  const int err = reader->readFile();
  REQUIRE(err == -90021);
  REQUIRE(reader->getErrorCode() == -90021);
  CheckMessageContains(reader->getErrorMessage(), MissingDatasetText("H5EspritReader", ebsdlib::H5Esprit::MAD, k_EspritScan, filePath));
  reader = H5EspritReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5EspritReaderMissingArrayThatWasNotRequestedIsIgnored", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "Esprit_NoPhi1.h5";
  CopyFixture(ebsdlib::unit_test::H5EspritReaderTest::InputFile, filePath);
  DeleteDatasets(filePath, k_EspritDataGroup, {ebsdlib::H5Esprit::phi1});

  H5EspritReader::Pointer reader = H5EspritReader::New();
  reader->setFileName(filePath.string());
  reader->setHDF5Path(k_EspritScan);
  reader->readAllArrays(false);
  reader->setArraysToRead({ebsdlib::H5Esprit::MAD});
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getMADPointer() != nullptr);
  REQUIRE(reader->getphi1Pointer() == nullptr);
  // The beam coordinates place every tuple on the raster grid, so they are read even when not requested.
  REQUIRE(reader->getXBEAMPointer() != nullptr);
  REQUIRE(reader->getYBEAMPointer() != nullptr);
  reader = H5EspritReader::NullPointer();
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::H5ReaderDataArrayTest::H5OIMReaderSucceedsAfterAFailedRead", "[EbsdLib][H5ReaderDataArrayTest]")
{
  const std::filesystem::path filePath = k_OutputDir / "OIM_NoPhi1_ThenGood.h5";
  CopyFixture(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File, filePath);
  DeleteDatasets(filePath, k_OimDataGroup, {ebsdlib::Ang::Phi1});

  const H5OIMReader::Pointer reader = H5OIMReader::New();
  reader->setHDF5Path(k_OimScan);
  reader->setFileName(filePath.string());
  REQUIRE(reader->readFile() < 0);

  // The same reader then reads a good file. The error of the first read must not be returned again.
  reader->setFileName(ebsdlib::unit_test::AngImportTest::EdaxOIMH5File);
  const int err = reader->readFile();
  INFO(reader->getErrorMessage());
  REQUIRE(err >= 0);
  REQUIRE(reader->getErrorCode() == 0);
  REQUIRE(reader->getPhi1Pointer() != nullptr);
  std::filesystem::remove(filePath);
}
