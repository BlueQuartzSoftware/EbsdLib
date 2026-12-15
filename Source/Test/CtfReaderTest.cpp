/* ============================================================================
 * Copyright (c) 2009-2025 BlueQuartz Software, LLC
 *
 * Redistribution and use in source and binary forms, with or without
 * modification,
 * are permitted provided that the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of BlueQuartz Software, the US Air Force, nor the names of
 * its
 * contributors may be used to endorse or promote products derived from this
 * software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
 * USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * The code contained herein was partially funded by the following contracts:
 *    United States Air Force Prime Contract FA8650-07-D-5800
 *    United States Air Force Prime Contract FA8650-10-D-5210
 *    United States Prime Contract Navy N00173-07-C-2068
 *
 * ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */
#include <catch2/catch.hpp>

#include "EbsdLib/IO/HKL/CtfPhase.h"
#include "EbsdLib/IO/HKL/CtfReader.h"
#include "EbsdLib/Utilities/EbsdStringUtils.hpp"

#include "UnitTestSupport.hpp"

#include "EbsdLib/Test/EbsdLibTestFileLocations.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace ebsdlib;

namespace
{
/**
 * @brief Reads the header lines of a .ctf file, through the column-name line, without their line endings.
 */
std::vector<std::string> ReadCtfHeaderLines(const std::string& filePath)
{
  std::ifstream input(filePath, std::ios_base::binary);
  REQUIRE(input.is_open());
  std::vector<std::string> lines;
  std::string line;
  while(std::getline(input, line))
  {
    if(!line.empty() && line.back() == '\r')
    {
      line.pop_back();
    }
    lines.push_back(line);
    if(line.rfind("Phase\tX\tY\t", 0) == 0)
    {
      return lines;
    }
  }
  FAIL("The file '" << filePath << "' has no column-name line.");
  return lines;
}

/**
 * @brief Reads a .ctf file, writes it with CtfReader::writeFile() and checks that the written file has the same
 * header lines and reads back with the same grid.
 */
void RequireWrittenFileReadsBack(const std::string& inputPath, const std::string& outputPath)
{
  CtfReader reader;
  reader.setFileName(inputPath);
  REQUIRE(reader.readFile() == 0);
  REQUIRE(reader.writeFile(outputPath) == 0);

  REQUIRE(ReadCtfHeaderLines(outputPath) == ReadCtfHeaderLines(inputPath));

  CtfReader readBack;
  readBack.setFileName(outputPath);
  int err = -1;
  REQUIRE_NOTHROW(err = readBack.readFile());
  REQUIRE(err == 0);
  REQUIRE(readBack.getNumberOfElements() == reader.getNumberOfElements());
  REQUIRE(readBack.getXCells() == reader.getXCells());
  REQUIRE(readBack.getYCells() == reader.getYCells());
  REQUIRE(readBack.getNumPhases() == reader.getNumPhases());
}
} // namespace

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestCtfReader", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::EuropeanInputFile1);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, >=, 0)

  float xstep = reader.getXStep();
  DREAM3D_REQUIRE(xstep == 0.5f)
  float ystep = reader.getYStep();
  DREAM3D_REQUIRE(ystep == 0.5f)
  DREAM3D_REQUIRE(reader.getNumPhases() == 1)
  CtfPhase::Pointer phase = reader.getPhaseVector().at(0);
  std::vector<float> latticeConstants = phase->getLatticeConstants();
  DREAM3D_REQUIRE(latticeConstants[0] >= 3.230f && latticeConstants[0] <= 3.232f)
  DREAM3D_REQUIRE(latticeConstants[1] >= 3.230f && latticeConstants[1] <= 3.232f)
  DREAM3D_REQUIRE(latticeConstants[2] >= 5.147f && latticeConstants[2] <= 5.149f)
  DREAM3D_REQUIRE(latticeConstants[3] >= 90.00f && latticeConstants[3] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[3] >= 90.00f && latticeConstants[3] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[5] >= 120.00f && latticeConstants[5] <= 120.00f)
  DREAM3D_REQUIRE(latticeConstants.size() == 6)

  float* euler1 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler1));
  DREAM3D_REQUIRE(euler1 != nullptr)
  DREAM3D_REQUIRE(euler1[1] == 103.85f)

  float* euler2 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler2));
  DREAM3D_REQUIRE(euler2 != nullptr)
  DREAM3D_REQUIRE(euler2[1] == 40.207f)

  float* euler3 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler3));
  DREAM3D_REQUIRE(euler3 != nullptr)
  DREAM3D_REQUIRE(euler3[1] == 29.394f)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestMultiplePhases_European", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::EuropeanInputFile2);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, >=, 0)

  float xstep = reader.getXStep();
  DREAM3D_REQUIRE(xstep == 0.5f)
  float ystep = reader.getYStep();
  DREAM3D_REQUIRE(ystep == 0.5f)
  DREAM3D_REQUIRE(reader.getNumPhases() == 5)
  CtfPhase::Pointer phase = reader.getPhaseVector().at(0);
  std::vector<float> latticeConstants = phase->getLatticeConstants();
  DREAM3D_REQUIRE(latticeConstants[0] >= 3.61f && latticeConstants[0] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[1] >= 3.61f && latticeConstants[1] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[2] >= 3.61f && latticeConstants[2] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[3] >= 90.00f && latticeConstants[3] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[4] >= 90.00f && latticeConstants[4] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[5] >= 90.00f && latticeConstants[5] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants.size() == 6)

  float* euler1 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler1));
  DREAM3D_REQUIRE(euler1 != nullptr)
  DREAM3D_REQUIRE(euler1[1] == 5.673f)

  float* euler2 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler2));
  DREAM3D_REQUIRE(euler2 != nullptr)
  DREAM3D_REQUIRE(euler2[1] == 0.2549f)

  float* euler3 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler3));
  DREAM3D_REQUIRE(euler3 != nullptr)
  DREAM3D_REQUIRE(euler3[1] == 0.2423f)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestMultiplePhases_US", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::USInputFile2);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, >=, 0)

  float xstep = reader.getXStep();
  DREAM3D_REQUIRE(xstep == 0.5f)
  float ystep = reader.getYStep();
  DREAM3D_REQUIRE(ystep == 0.5f)
  DREAM3D_REQUIRE(reader.getNumPhases() == 5)
  CtfPhase::Pointer phase = reader.getPhaseVector().at(0);
  std::vector<float> latticeConstants = phase->getLatticeConstants();
  DREAM3D_REQUIRE(latticeConstants[0] >= 3.61f && latticeConstants[0] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[1] >= 3.61f && latticeConstants[1] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[2] >= 3.61f && latticeConstants[2] <= 3.61f)
  DREAM3D_REQUIRE(latticeConstants[3] >= 90.00f && latticeConstants[3] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[4] >= 90.00f && latticeConstants[4] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants[5] >= 90.00f && latticeConstants[5] <= 90.00f)
  DREAM3D_REQUIRE(latticeConstants.size() == 6)

  float* euler1 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler1));
  DREAM3D_REQUIRE(euler1 != nullptr)
  DREAM3D_REQUIRE(euler1[1] == 103.85f)

  float* euler2 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler2));
  DREAM3D_REQUIRE(euler2 != nullptr)
  DREAM3D_REQUIRE(euler2[1] == 40.207f)

  float* euler3 = reinterpret_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler3));
  DREAM3D_REQUIRE(euler3 != nullptr)
  DREAM3D_REQUIRE(euler3[1] == 29.394f)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestCellCountToLarge", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::Corrupted_XCells);
  int err = reader.readFile();
  std::cout << reader.getErrorMessage();
  DREAM3D_REQUIRED(err, ==, -110)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestShortFile", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::ShortFile);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, ==, -105)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestZeroXYCells", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::ZeroXYCells);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, ==, -103)
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::CtfReaderTest::TestWriteCtfFile", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::USInputFile1);
  int err = reader.readFile();
  DREAM3D_REQUIRED(err, ==, 0)

  // std::string header = reader.getOriginalHeader();

  float* phi2Ptr = reinterpret_cast<float*>(reader.getPointerByName("Euler3"));
  if(nullptr != phi2Ptr)
  {
    int total = reader.getXCells() * reader.getYCells() * reader.getZCells();
    for(int i = 0; i < total; i++)
    {
      phi2Ptr[i] = phi2Ptr[i] + 30.0F;
    }
  }

  std::stringstream filePath;
  filePath << ebsdlib::unit_test::k_TestTempDir << "/CTF_WriteFile_test.ctf";
  err = reader.writeFile(filePath.str());
  DREAM3D_REQUIRE(err == 0);
  if(REMOVE_TEST_FILES == 1)
  {
    bool removed = fs::remove(filePath.str());
    DREAM3D_REQUIRE(removed == true);
  }
}

namespace
{
template <typename T>
void RequireArraysEqual(CtfReader& expected, CtfReader& actual, const std::string& name, size_t count)
{
  const auto* e = static_cast<const T*>(expected.getPointerByName(name));
  const auto* a = static_cast<const T*>(actual.getPointerByName(name));
  DREAM3D_REQUIRE(e != nullptr)
  DREAM3D_REQUIRE(a != nullptr)
  size_t mismatches = 0;
  for(size_t i = 0; i < count; i++)
  {
    if(e[i] != a[i])
    {
      mismatches++;
    }
  }
  DREAM3D_REQUIRED(mismatches, ==, 0)
}
} // namespace

TEST_CASE("ebsdlib::CtfReaderTest::OutOfOrderRowsArePlacedByPosition", "[EbsdLib][CtfReaderTest]")
{
  CtfReader ordered;
  ordered.setFileName(ebsdlib::unit_test::CtfReaderTest::USInputFile2);
  DREAM3D_REQUIRED(ordered.readFile(), ==, 0)

  CtfReader shuffled;
  shuffled.setFileName(ebsdlib::unit_test::CtfReaderTest::OutOfOrderFile);
  DREAM3D_REQUIRED(shuffled.readFile(), ==, 0)

  const size_t count = static_cast<size_t>(ordered.getXCells()) * static_cast<size_t>(ordered.getYCells());
  DREAM3D_REQUIRED(count, ==, 200)
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::X, count);
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::Y, count);
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::Euler1, count);
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::Euler2, count);
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::Euler3, count);
  RequireArraysEqual<float>(ordered, shuffled, ebsdlib::Ctf::MAD, count);
  RequireArraysEqual<int32_t>(ordered, shuffled, ebsdlib::Ctf::Phase, count);
  RequireArraysEqual<int32_t>(ordered, shuffled, ebsdlib::Ctf::Bands, count);
  RequireArraysEqual<int32_t>(ordered, shuffled, ebsdlib::Ctf::BC, count);
}

TEST_CASE("ebsdlib::CtfReaderTest::DuplicatePointIsRejected", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::DuplicatePointFile);
  const int err = reader.readFile();
  DREAM3D_REQUIRED(err, ==, -101103)
  DREAM3D_REQUIRE(reader.getErrorMessage().find("both map to grid cell") != std::string::npos)
}

TEST_CASE("ebsdlib::CtfReaderTest::ThreeDimensionalFileIsNotReordered", "[EbsdLib][CtfReaderTest]")
{
  // Repeated X/Y positions across five slices must not be validated as a 2D grid.
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::EuropeanInputFile2);
  DREAM3D_REQUIRED(reader.readFile(), ==, 0)
  DREAM3D_REQUIRED(reader.getZCells(), ==, 5)
  DREAM3D_REQUIRED(reader.getNumberOfElements(), ==, 125)
}

TEST_CASE("ebsdlib::CtfReaderTest::WrittenFileReadsBack", "[EbsdLib][CtfReaderTest]")
{
  const std::filesystem::path outputDir = std::filesystem::path(ebsdlib::unit_test::k_TestTempDir) / "CtfWrittenFileReadsBack";
  std::filesystem::create_directories(outputDir);

  SECTION("CRLF input")
  {
    // The fixture file ends its lines with CR LF.
    RequireWrittenFileReadsBack(ebsdlib::unit_test::CtfReaderTest::USInputFile1, (outputDir / "CRLF.ctf").string());
  }
  SECTION("LF input")
  {
    // Convert the fixture to LF line endings, so the last character of each phase line is a real character.
    const std::string lfInput = (outputDir / "LF_Input.ctf").string();
    {
      std::ifstream input(ebsdlib::unit_test::CtfReaderTest::USInputFile1, std::ios_base::binary);
      REQUIRE(input.is_open());
      std::ofstream output(lfInput, std::ios_base::binary);
      std::string line;
      while(std::getline(input, line))
      {
        if(!line.empty() && line.back() == '\r')
        {
          line.pop_back();
        }
        output << line << '\n';
      }
    }
    RequireWrittenFileReadsBack(lfInput, (outputDir / "LF.ctf").string());
  }
  std::filesystem::remove_all(outputDir);
}

TEST_CASE("ebsdlib::CtfReaderTest::WriteFilePreservesFloatPrecision", "[EbsdLib][CtfReaderTest]")
{
  CtfReader reader;
  reader.setFileName(ebsdlib::unit_test::CtfReaderTest::USInputFile1);
  REQUIRE(reader.readFile() == 0);
  REQUIRE(reader.getNumberOfElements() > 2);

  auto* euler1Ptr = static_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler1));
  auto* euler2Ptr = static_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::Euler2));
  auto* xPtr = static_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::X));
  auto* madPtr = static_cast<float*>(reader.getPointerByName(ebsdlib::Ctf::MAD));
  REQUIRE(euler1Ptr != nullptr);
  REQUIRE(euler2Ptr != nullptr);
  REQUIRE(xPtr != nullptr);
  REQUIRE(madPtr != nullptr);

  // Values that four decimal places cannot hold: a small value, a value with more than four decimals, a large value
  // and the extremes of float.
  const std::vector<float> values = {1.0e-5f, 12.3456789f, 123456.789f, -0.333333343f, std::numeric_limits<float>::min(), std::numeric_limits<float>::max()};
  REQUIRE(reader.getNumberOfElements() >= values.size());
  for(size_t i = 0; i < values.size(); i++)
  {
    euler1Ptr[i] = values[i];
    euler2Ptr[i] = values[i];
    madPtr[i] = values[i];
  }
  xPtr[0] = 1.0e-5f;

  const std::string filePath = std::string(ebsdlib::unit_test::k_TestTempDir) + "/CTF_WriteFile_float_precision_test.ctf";
  REQUIRE(reader.writeFile(filePath) == 0);

  CtfReader readBack;
  readBack.setFileName(filePath);
  REQUIRE(readBack.readFile() == 0);
  REQUIRE(readBack.getNumberOfElements() == reader.getNumberOfElements());

  for(const std::string& name : {ebsdlib::Ctf::Euler1, ebsdlib::Ctf::Euler2, ebsdlib::Ctf::Euler3, ebsdlib::Ctf::X, ebsdlib::Ctf::Y, ebsdlib::Ctf::MAD})
  {
    const auto* expectedPtr = static_cast<const float*>(reader.getPointerByName(name));
    const auto* actualPtr = static_cast<const float*>(readBack.getPointerByName(name));
    REQUIRE(expectedPtr != nullptr);
    REQUIRE(actualPtr != nullptr);
    for(size_t i = 0; i < reader.getNumberOfElements(); i++)
    {
      CAPTURE(name, i);
      REQUIRE(actualPtr[i] == expectedPtr[i]);
    }
  }
  // Values that four decimals hold are written with exactly four decimals, the format HKL writes for Euler angles
  // and MAD. The last row was not changed above.
  std::string lastRow;
  {
    std::ifstream written(filePath, std::ios_base::binary);
    REQUIRE(written.is_open());
    std::string line;
    while(std::getline(written, line))
    {
      if(!line.empty())
      {
        lastRow = line;
      }
    }
  }
  const std::vector<std::string> tokens = EbsdStringUtils::split(lastRow, '\t');
  REQUIRE(tokens.size() == 11);
  for(const size_t column : {1, 2, 5, 6, 7, 8}) // X, Y, Euler1, Euler2, Euler3, MAD
  {
    CAPTURE(lastRow, column);
    const size_t point = tokens[column].find('.');
    REQUIRE(point != std::string::npos);
    REQUIRE(tokens[column].size() - point - 1 == 4);
  }
  std::filesystem::remove(filePath);
}

TEST_CASE("ebsdlib::CtfReaderTest::PhaseLineWithEmptyFields", "[EbsdLib][CtfReaderTest]")
{
  // A phase line has 8 tab-separated fields: lattice constants, lattice angles, name, Laue group, space group,
  // Internal1, Internal2 and comment. Internal1 and Internal2 can be empty (GitHub issue #16). The space group can also
  // be empty and then reads as 0.
  SECTION("Empty Internal1 and Internal2")
  {
    const CtfPhase::Pointer phase = CtfPhase::New();
    phase->parsePhase("2.866;2.866;2.866\t90.000;90.000;90.000\tbcc\t11\t229\t\t\tPhase comment");
    REQUIRE(phase->getPhaseName() == "bcc");
    REQUIRE(phase->getLaueGroup() == ebsdlib::Ctf::LaueGroupTable::LG_Cubic_High);
    REQUIRE(phase->getSpaceGroup() == 229);
    REQUIRE(phase->getInternal1().empty());
    REQUIRE(phase->getInternal2().empty());
    REQUIRE(phase->getComment() == "Phase comment");
  }
  SECTION("Empty Internal1, Internal2 and comment")
  {
    const CtfPhase::Pointer phase = CtfPhase::New();
    phase->parsePhase("2.866;2.866;2.866\t90.000;90.000;90.000\tbcc\t11\t229\t\t\t");
    REQUIRE(phase->getSpaceGroup() == 229);
    REQUIRE(phase->getComment().empty());
  }
  SECTION("Empty space group, Internal1 and Internal2")
  {
    const CtfPhase::Pointer phase = CtfPhase::New();
    phase->parsePhase("3.625;3.625;3.625\t90;90;90\tCopper\t11\t\t\t\tcomment");
    REQUIRE(phase->getPhaseName() == "Copper");
    REQUIRE(phase->getLaueGroup() == ebsdlib::Ctf::LaueGroupTable::LG_Cubic_High);
    REQUIRE(phase->getSpaceGroup() == 0);
    REQUIRE(phase->getInternal1().empty());
    REQUIRE(phase->getInternal2().empty());
    REQUIRE(phase->getComment() == "comment");
  }
  SECTION("All fields present")
  {
    const CtfPhase::Pointer phase = CtfPhase::New();
    phase->parsePhase("3.231;3.231;5.148\t90;90;120\tZirc-alloy4\t9\t194\t0_5.0.6.0\t-67395467\t[Zr4.cry]");
    REQUIRE(phase->getPhaseName() == "Zirc-alloy4");
    REQUIRE(phase->getSpaceGroup() == 194);
    REQUIRE(phase->getInternal1() == "0_5.0.6.0");
    REQUIRE(phase->getInternal2() == "-67395467");
    REQUIRE(phase->getComment() == "[Zr4.cry]");
  }
  SECTION("Older five-field line")
  {
    const CtfPhase::Pointer phase = CtfPhase::New();
    phase->parsePhase("2.866;2.866;2.866\t90.000;90.000;90.000\tbcc\t11\tPhase comment");
    REQUIRE(phase->getSpaceGroup() == 0);
    REQUIRE(phase->getComment() == "Phase comment");
  }
  SECTION("Read from a file")
  {
    // Replace the phase line of the fixture with the line from issue #16.
    const std::filesystem::path filePath = std::filesystem::path(ebsdlib::unit_test::k_TestTempDir) / "CTF_PhaseLineWithEmptyFields.ctf";
    {
      std::ifstream input(ebsdlib::unit_test::CtfReaderTest::USInputFile1, std::ios_base::binary);
      REQUIRE(input.is_open());
      std::ofstream output(filePath, std::ios_base::binary);
      std::string line;
      bool previousWasPhases = false;
      while(std::getline(input, line))
      {
        if(previousWasPhases)
        {
          line = "2.866;2.866;2.866\t90.000;90.000;90.000\tbcc\t11\t229\t\t\tPhase comment\r";
        }
        previousWasPhases = line.rfind("Phases\t", 0) == 0;
        output << line << '\n';
      }
    }
    CtfReader reader;
    reader.setFileName(filePath.string());
    REQUIRE(reader.readFile() == 0);
    const auto phases = reader.getPhaseVector();
    REQUIRE(phases.size() == 1);
    REQUIRE(phases[0]->getSpaceGroup() == 229);
    REQUIRE(phases[0]->getComment() == "Phase comment");
    std::filesystem::remove(filePath);
  }
}
