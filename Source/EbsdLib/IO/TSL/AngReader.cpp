/* ============================================================================
 * Copyright (c) 2009-2025 BlueQuartz Software, LLC
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of BlueQuartz Software, the US Air Force, nor the names of its
 * contributors may be used to endorse or promote products derived from this software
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

#include "AngReader.h"
#include "AngConstants.h"

#include "EbsdLib/Core/EbsdMacros.h"
#include "EbsdLib/IO/EbsdReader.h"
#include "EbsdLib/IO/ScanGridOrder.h"
#include "EbsdLib/Math/EbsdLibMath.h"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <utility>

using namespace ebsdlib;

// -----------------------------------------------------------------------------
AngReader::AngReader()
{
  // Init all the arrays to nullptr
  m_Phi1 = nullptr;
  m_Phi = nullptr;
  m_Phi2 = nullptr;
  m_Iq = nullptr;
  m_Ci = nullptr;
  m_PhaseData = nullptr;
  m_X = nullptr;
  m_Y = nullptr;
  m_SEMSignal = nullptr;
  m_Fit = nullptr;

  setNumFeatures(10);

  m_ReadHexGrid = false;

  // Initialize the map of header key to header value
  m_HeaderMap[ebsdlib::Ang::TEMPIXPerUM] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::TEMPIXPerUM);
  m_HeaderMap[ebsdlib::Ang::XStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::XStar);
  m_HeaderMap[ebsdlib::Ang::YStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::YStar);
  m_HeaderMap[ebsdlib::Ang::ZStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZStar);
  m_HeaderMap[ebsdlib::Ang::WorkingDistance] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::WorkingDistance);
  m_HeaderMap[ebsdlib::Ang::Grid] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::Grid);
  m_HeaderMap[ebsdlib::Ang::XStep] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::XStep);
  m_HeaderMap[ebsdlib::Ang::YStep] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::YStep);
  m_HeaderMap[ebsdlib::Ang::ZStep] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZStep); // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  m_HeaderMap[ebsdlib::Ang::ZPos] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZPos);   // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  m_HeaderMap[ebsdlib::Ang::ZMax] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZMax);   // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  m_HeaderMap[ebsdlib::Ang::NColsOdd] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::NColsOdd);
  m_HeaderMap[ebsdlib::Ang::NColsEven] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::NColsEven);
  m_HeaderMap[ebsdlib::Ang::NRows] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::NRows);
  m_HeaderMap[ebsdlib::Ang::OPERATOR] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::OPERATOR);
  m_HeaderMap[ebsdlib::Ang::SAMPLEID] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::SAMPLEID);
  m_HeaderMap[ebsdlib::Ang::SCANID] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::SCANID);
  m_HeaderMap[ebsdlib::Ang::ColumnCount] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::ColumnCount);
  m_HeaderMap[ebsdlib::Ang::ColumnHeaders] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::ColumnHeaders);
  m_HeaderMap[ebsdlib::Ang::ColumnUnits] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::ColumnUnits);

  // Give these values some defaults
  setNumOddCols(-1);
  setNumEvenCols(-1);
  setNumRows(-1);
  setXStep(0.0f);
  setYStep(0.0f);
}

// -----------------------------------------------------------------------------
//  Clean up any Memory that was allocated for this class
// -----------------------------------------------------------------------------
AngReader::~AngReader()
{
  if(m_Phi1Cleanup)
  {
    deallocateArrayData<float>(m_Phi1);
    m_Phi1 = nullptr;
  }
  if(m_PhiCleanup)
  {
    deallocateArrayData<float>(m_Phi);
    m_Phi = nullptr;
  }
  if(m_Phi2Cleanup)
  {
    deallocateArrayData<float>(m_Phi2);
    m_Phi2 = nullptr;
  }
  if(m_IqCleanup)
  {
    deallocateArrayData<float>(m_Iq);
    m_Iq = nullptr;
  }
  if(m_CiCleanup)
  {
    deallocateArrayData<float>(m_Ci);
    m_Ci = nullptr;
  }
  if(m_PhaseDataCleanup)
  {
    deallocateArrayData<int32_t>(m_PhaseData);
    m_PhaseData = nullptr;
  }
  if(m_XCleanup)
  {
    deallocateArrayData<float>(m_X);
    m_X = nullptr;
  }
  if(m_YCleanup)
  {
    deallocateArrayData<float>(m_Y);
    m_Y = nullptr;
  }
  if(m_SEMSignalCleanup)
  {
    deallocateArrayData<float>(m_SEMSignal);
    m_SEMSignal = nullptr;
  }
  if(m_FitCleanup)
  {
    deallocateArrayData<float>(m_Fit);
    m_Fit = nullptr;
  }
}

// -----------------------------------------------------------------------------
void* AngReader::getPointerByName(const std::string& featureName)
{
  if(featureName == ebsdlib::Ang::Phi1)
  {
    return static_cast<void*>(m_Phi1);
  }
  if(featureName == ebsdlib::Ang::Phi)
  {
    return static_cast<void*>(m_Phi);
  }
  if(featureName == ebsdlib::Ang::Phi2)
  {
    return static_cast<void*>(m_Phi2);
  }
  if(featureName == ebsdlib::Ang::ImageQuality)
  {
    return static_cast<void*>(m_Iq);
  }
  if(featureName == ebsdlib::Ang::ConfidenceIndex)
  {
    return static_cast<void*>(m_Ci);
  }
  if(featureName == ebsdlib::Ang::PhaseData)
  {
    return static_cast<void*>(m_PhaseData);
  }
  if(featureName == ebsdlib::Ang::XPosition)
  {
    return static_cast<void*>(m_X);
  }
  if(featureName == ebsdlib::Ang::YPosition)
  {
    return static_cast<void*>(m_Y);
  }
  if(featureName == ebsdlib::Ang::SEMSignal)
  {
    return static_cast<void*>(m_SEMSignal);
  }
  if(featureName == ebsdlib::Ang::Fit)
  {
    return static_cast<void*>(m_Fit);
  }
  return nullptr;
}

// -----------------------------------------------------------------------------
ebsdlib::NumericTypes::Type AngReader::getPointerType(const std::string& featureName)
{
  if(featureName == ebsdlib::Ang::Phi1)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::Phi)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::Phi2)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::ImageQuality)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::ConfidenceIndex)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::PhaseData)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  if(featureName == ebsdlib::Ang::XPosition)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::YPosition)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::SEMSignal)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::Ang::Fit)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  return ebsdlib::NumericTypes::Type::UnknownNumType;
}

// -----------------------------------------------------------------------------
int AngReader::readHeaderOnly()
{
  int err = 1;
  setErrorCode(0);
  setErrorMessage("");
  std::string buf;
  std::ifstream in(getFileName(), std::ios_base::in);
  setHeaderIsComplete(false);
  if(!in.is_open())
  {
    std::string msg = std::string("Ang file could not be opened: ") + getFileName();
    setErrorCode(-100);
    setErrorMessage(msg);
    return -100;
  }
  std::string origHeader;
  setOriginalHeader(origHeader);
  std::stringstream ostr(origHeader);
  m_PhaseVector.clear();

  while(!in.eof() && !getHeaderIsComplete())
  {
    std::getline(in, buf);

    parseHeaderLine(buf);
    if(!getHeaderIsComplete())
    {
      ostr << buf << "\n";
    }
  }
  // Update Phase Vector
  std::vector<AngPhase::Pointer> phaseVector;
  for(const auto& phase : m_PhaseVector)
  {
    if(phase != nullptr)
    {
      phaseVector.push_back(phase);
    }
  }
  m_PhaseVector = phaseVector;
  // Update the Original Header variable
  setOriginalHeader(origHeader);
  if(getErrorCode() < 0)
  {
    return getErrorCode();
  }
  return err;
}

// -----------------------------------------------------------------------------
int AngReader::readFile()
{
  setErrorCode(0);
  setErrorMessage("");
  std::string buf;
  setHeaderIsComplete(false);

  std::ifstream in(getFileName(), std::ios_base::in);
  if(!in.is_open())
  {
    std::string msg = "Ang file could not be opened:" + getFileName();
    setErrorCode(-100);
    setErrorMessage(msg);
    return -100;
  }

  std::string origHeader;
  setOriginalHeader(origHeader);
  m_PhaseVector.clear();

  while(!in.eof() && !getHeaderIsComplete())
  {
    std::getline(in, buf);
    if(buf.at(0) != '#')
    {
      setHeaderIsComplete(true);
    }
    else
    {
      origHeader.append(buf).append("\n");
      parseHeaderLine(buf);
    }
  }
  // Update Phase Vector
  std::vector<AngPhase::Pointer> phaseVector;
  for(const auto& phase : m_PhaseVector)
  {
    if(phase != nullptr)
    {
      phaseVector.push_back(phase);
    }
  }
  m_PhaseVector = phaseVector;

  // Update the Original Header variable
  setOriginalHeader(origHeader);

  if(getErrorCode() < 0)
  {
    return getErrorCode();
  }

  if(getXStep() == 0.0 || getYStep() == 0.0f)
  {
    std::string msg = std::string("Either the X Step or Y Step was Zero (0.0) and this is not allowed");
    setErrorCode(-110);
    setErrorMessage(msg);
    return -110;
  }
  if(m_PhaseVector.empty())
  {
    setErrorCode(-150);
    setErrorMessage("No phase was parsed in the header portion of the file. This possibly means that part of the header is missing.");
    return -150;
  }
  if(getGrid().find(ebsdlib::Ang::SquareGrid) == 0)
  {
    const int oddCols = getNumOddCols();
    const int evenCols = getNumEvenCols();
    if(oddCols > 0 && evenCols > 0 && oddCols != evenCols)
    {
      setErrorCode(-120);
      setErrorMessage("Ang file '" + getFileName() + "' has NCOLS_ODD=" + std::to_string(oddCols) + " and NCOLS_EVEN=" + std::to_string(evenCols) +
                      ". A square grid needs equal NCOLS_ODD and NCOLS_EVEN. Correct the column counts in the header.");
      return -120;
    }
    const int cols = oddCols > 0 ? oddCols : evenCols;
    if(cols <= 0)
    {
      setErrorCode(-130);
      setErrorMessage("Ang file '" + getFileName() + "' has NCOLS_ODD=" + std::to_string(oddCols) + " and NCOLS_EVEN=" + std::to_string(evenCols) +
                      ". A square grid needs a positive column count. Set NCOLS_ODD or NCOLS_EVEN to the number of columns.");
      return -130;
    }
    setNumOddCols(cols);
    setNumEvenCols(cols);
  }
  // We need to pass in the buffer because it has the first line of data
  readData(in, buf);
  if(getErrorCode() < 0)
  {
    return getErrorCode();
  }
  std::vector<int64_t> indexMap;
  std::string grid = getGrid();
  if(grid.find(ebsdlib::Ang::SquareGrid) == 0)
  {
    std::pair<int, std::string> result = fixOrderOfData(indexMap);

    if(result.first < 0)
    {
      setErrorCode(result.first);
      setErrorMessage(result.second);
      return result.first;
    }

    const int applyErr = applyRasterOrder(indexMap);
    if(applyErr < 0)
    {
      return applyErr;
    }
  }
  return getErrorCode();
}

// -----------------------------------------------------------------------------
void AngReader::readData(std::ifstream& in, std::string& buf)
{
  std::string streamBuf;
  std::stringstream ss(streamBuf);

  size_t totalDataPoints = 0;

  std::string grid = getGrid();

  int nOddCols = getNumOddCols();
  int nEvenCols = getNumEvenCols();
  int numRows = getNumRows();

  if(numRows < 1)
  {
    setErrorCode(-200);
    setErrorMessage("NumRows Sanity Check not correct. Check the entry for NROWS in the .ang file");
    return;
  }
  if(grid.find(ebsdlib::Ang::SquareGrid) == 0)
  {
    if(nOddCols > 0)
    {
      totalDataPoints = numRows * nOddCols; /* xCells = nOddCols;*/
    }
    else if(nEvenCols > 0)
    {
      totalDataPoints = numRows * nEvenCols; /* xCells = nEvexCells; */
    }
    else
    {
      totalDataPoints = 0;
    }
  }
  else if(grid.find(ebsdlib::Ang::HexGrid) == 0 && !m_ReadHexGrid)
  {
    setErrorCode(-400);
    setErrorMessage("Ang Files with Hex Grids Are NOT currently supported - Try converting them to Square Grid with the Hex2Sqr Converter filter.");
    return;
  }
  else if(grid.find(ebsdlib::Ang::HexGrid) == 0 && m_ReadHexGrid)
  {
    bool evenRow = false;
    totalDataPoints = 0;
    for(int r = 0; r < numRows; r++)
    {
      if(evenRow)
      {
        totalDataPoints = totalDataPoints + nEvenCols;
        evenRow = false;
      }
      else
      {
        totalDataPoints = totalDataPoints + nOddCols;
        evenRow = true;
      }
    }
  }
  else // Grid was not set
  {
    setErrorMessage("Ang file is missing the 'GRID' header entry.");
    setErrorCode(-300);
    return;
  }

  // Initialize all the pointers and allocate memory
  setNumberOfElements(totalDataPoints);
  size_t numBytes = totalDataPoints * sizeof(float);
  // The setters free the arrays of a previous read and make the reader the owner of the new arrays.
  setPhi1Pointer(allocateArray<float>(totalDataPoints));
  setPhiPointer(allocateArray<float>(totalDataPoints));
  setPhi2Pointer(allocateArray<float>(totalDataPoints));
  setImageQualityPointer(allocateArray<float>(totalDataPoints));
  setConfidenceIndexPointer(allocateArray<float>(totalDataPoints));
  setPhaseDataPointer(allocateArray<int>(totalDataPoints));
  setXPositionPointer(allocateArray<float>(totalDataPoints));
  setYPositionPointer(allocateArray<float>(totalDataPoints));
  setSEMSignalPointer(allocateArray<float>(totalDataPoints));
  setFitPointer(allocateArray<float>(totalDataPoints));

  ::memset(m_Phi1, 0, numBytes);
  ::memset(m_Phi, 0, numBytes);
  ::memset(m_Phi2, 0, numBytes);
  ::memset(m_Iq, 0, numBytes);
  ::memset(m_Ci, 0, numBytes);
  ::memset(m_PhaseData, 0, numBytes);
  ::memset(m_X, 0, numBytes);
  ::memset(m_Y, 0, numBytes);
  ::memset(m_SEMSignal, 0, numBytes);
  ::memset(m_Fit, 0, numBytes);

  if(nullptr == m_Phi1 || nullptr == m_Phi || nullptr == m_Phi2 || nullptr == m_Iq || nullptr == m_SEMSignal || nullptr == m_Ci || nullptr == m_PhaseData || m_X == nullptr || m_Y == nullptr)
  {
    ss.str("");
    ss << "Internal pointers were nullptr at " << __FILE__ << "(" << __LINE__ << ")\n";
    setErrorMessage(ss.str());
    setErrorCode(-2500);
    return;
  }

  size_t counter = 1; // Because we are on the first line now.

  bool onEvenRow = false;
  int col = 0;

  int yChange = 0;
  float oldY = m_Y[0];
  int nxOdd = 0;
  int nxEven = 0;
  // int nRows = 0;

  for(size_t i = 0; i < totalDataPoints; ++i)
  {
    if(i > 0)
    {
      //  ::memset(buf, 0, bufSize); // Clear the buffer
      std::getline(in, buf);
      ++counter;
    }
    parseDataLine(buf, i);
    if(getErrorCode() < 0)
    {
      ss.str("");

      ss << "Error parsing the data line (Numeric conversion). Error code is " << getErrorCode() << " and occurred at data column " << m_ErrorColumn << " (Zero Based)\n"
         << buf << "\n*** Header information ***\nRows=" << numRows << " EvenCols=" << nEvenCols << " OddCols=" << nOddCols << "  Calculated Data Points: " << totalDataPoints
         << "\n***Parsing Position ***\nCurrent Row: " << yChange << "  Current Column Index: " << col << "  Current Data Point Count: " << counter << "\n";
      setErrorMessage(ss.str());
      break;
    }

    if(fabs(m_Y[i] - oldY) > 1e-6)
    {
      ++yChange;
      oldY = m_Y[i];
      onEvenRow = !onEvenRow;
      col = 0;
    }
    else
    {
      col++;
    }
    if(yChange == 0)
    {
      ++nxOdd;
    }
    if(yChange == 1)
    {
      ++nxEven;
    }
    if(in.eof())
    {
      break;
    }
  }

#if 0
  nRows = yChange + 1;

  std::cout << "Header: nRows: " << numRows << " Odd Cols: " << nOddCols << "  Even Cols: " << nEvenCols << std::endl;
  std::cout << "File:   nRows: " << nRows << " Odd Cols: " << nxOdd << "  Even Cols: " << nxEven << std::endl;
#endif

  if(getNumFeatures() < 10)
  {
    freeFitPointer();
  }
  if(getNumFeatures() < 9)
  {
    freeSEMSignalPointer();
  }
  if(getErrorCode() < 0)
  {
    return;
  }

  if(counter != totalDataPoints && in.eof())
  {
    ss.str("");

    ss << "End of ANG file reached before all data was parsed.\n"
       << getFileName() << "\n*** Header information ***\nRows=" << numRows << " EvenCols=" << nEvenCols << " OddCols=" << nOddCols << "  Calculated Data Points: " << totalDataPoints
       << "\n***Parsing Position ***\nCurrent Row: " << yChange << "  Current Column Index: " << col << "  Current Data Point Count: " << counter << "\n";
    setErrorMessage(ss.str());
    setErrorCode(-600);
  }
}

// -----------------------------------------------------------------------------
//  Read the Header part of the ANG file
// -----------------------------------------------------------------------------
void AngReader::parseHeaderLine(std::string& buf)
{
  // Check to see if we are reading a header or data line.
  if(buf[0] != '#')
  {
    setHeaderIsComplete(true);
    return;
  }

  // For Version = 7 Files there is a notes section. Just read all of that into the m_Notes String and return
  if(m_InsideNotes)
  {
    m_Notes += buf + '\n'; // The readLine removed the newline character but probably left the carriage return character
    return;
  }
  // For Version = 7 Files there is a notes section. Just read all of that into the m_Notes String and return
  if(m_InsideColumnNotes)
  {
    m_ColumnNotes += buf + '\n'; // The readLine removed the newline character but probably left the carriage return character
    return;
  }

  buf = buf.substr(1);                    // remove the '#' charater
  buf = EbsdStringUtils::simplified(buf); // remove leading/trailing white space and multiple white space characters internal to the array

  // now split the array based on spaces
  std::vector<std::string> tokens = EbsdStringUtils::split(buf, ' ');
  std::string word;
  if(!tokens.empty())
  {
    word = tokens.at(0);
  }
  if(word.find_last_of(':') != std::string::npos)
  {
    word = EbsdStringUtils::chop(word, 1);
  }

  if(buf == ebsdlib::Ang::NotesStart)
  {
    m_InsideNotes = true;
    m_Notes = "# " + ebsdlib::Ang::NotesStart + "\r\n";
  }
  else if(buf == ebsdlib::Ang::NotesEnd)
  {
    m_InsideNotes = false;
  }

  if(buf == ebsdlib::Ang::ColumnNotesStart)
  {
    m_InsideColumnNotes = true;
    m_ColumnNotes = "# " + ebsdlib::Ang::ColumnNotesStart + "\r\n";
  }
  else if(buf == ebsdlib::Ang::ColumnNotesEnd)
  {
    m_InsideColumnNotes = false;
  }

  // If the word is "Phase" then we need to construct a "Phase" class and
  // store all the meta data for the phase into that class. When we are done
  // parsing data for the phase then stick the Phase instance into the header
  // map or stick it into a vector<Phase::Pointer> and stick the vector into
  // the map under the "Phase" key
  if(word == ebsdlib::Ang::Phase && !m_InsideNotes)
  {
    m_CurrentPhase = AngPhase::New();
    try
    {
      m_CurrentPhase->setPhaseIndex(std::stoi(tokens.at(1)));
    } catch(std::invalid_argument& e)
    {
      std::cout << e.what() << std::endl;

    } catch(std::out_of_range& e)
    {
      std::cout << e.what() << std::endl;
    }
    // Parsing the phase is complete, now add it to the vector of Phases
    if(m_PhaseVector.size() < m_CurrentPhase->getPhaseIndex() + 1)
    {
      m_PhaseVector.resize(m_CurrentPhase->getPhaseIndex() + 1);
    }
    m_PhaseVector.at(m_CurrentPhase->getPhaseIndex()) = m_CurrentPhase;
  }
  else if(word == ebsdlib::Ang::MaterialName && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      m_CurrentPhase->parseMaterialName(tokens);
    }
  }
  else if(word == ebsdlib::Ang::Formula && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      m_CurrentPhase->parseFormula(tokens);
    }
  }
  else if(word == ebsdlib::Ang::Symmetry && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      try
      {
        m_CurrentPhase->setSymmetry(std::stoi(tokens.at(1)));
      } catch(std::invalid_argument& e)
      {
        std::cout << e.what() << std::endl;

      } catch(std::out_of_range& e)
      {
        std::cout << e.what() << std::endl;
      }
    }
  }
  else if(word == ebsdlib::Ang::LatticeConstants && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      m_CurrentPhase->parseLatticeConstants(tokens);
      if(m_CurrentPhase->getLatticeConstants().size() != 6 && getErrorCode() >= 0)
      {
        setErrorCode(-117);
        setErrorMessage("Ang file '" + getFileName() + "' has a LatticeConstants line for phase " + std::to_string(m_CurrentPhase->getPhaseIndex()) + " that does not hold 6 numbers: '" + buf +
                        "'. Correct the line in the header.");
      }
    }
  }
  else if(word == ebsdlib::Ang::NumberFamilies && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      try
      {
        m_CurrentPhase->setNumberFamilies(std::stoi(tokens.at(1)));
      } catch(std::invalid_argument& e)
      {
        std::cout << e.what() << std::endl;

      } catch(std::out_of_range& e)
      {
        std::cout << e.what() << std::endl;
      }
    }
  }
  else if(word == ebsdlib::Ang::HKLFamilies && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      const size_t numFamilies = m_CurrentPhase->getHKLFamilies().size();
      m_CurrentPhase->parseHKLFamilies(tokens);
      if(m_CurrentPhase->getHKLFamilies().size() == numFamilies && getErrorCode() >= 0)
      {
        setErrorCode(-118);
        setErrorMessage("Ang file '" + getFileName() + "' has an hklFamilies line for phase " + std::to_string(m_CurrentPhase->getPhaseIndex()) +
                        " that does not hold h, k, l, s1 and the diffraction intensity: '" + buf + "'. Correct the line in the header.");
      }
    }
  }
  else if(word.find(ebsdlib::Ang::Categories) == 0 && m_CurrentPhase.get() != nullptr)
  {
    if(tokens.size() > 1)
    {
      m_CurrentPhase->parseCategories(tokens);
    }
  }
  else
  {
    EbsdHeaderEntry::Pointer p = m_HeaderMap[word];
    if(nullptr == p.get())
    {
#if 0
      std::cout << "---------------------------" << std::endl;
      std::cout << "Could not find header entry for key'" << word << "'" << std::endl;
      std::string upper(word);
      std::transform(upper.begin(), upper.end(), upper.begin(), ::toupper);

      std::cout << "#define ANG_" << upper << "     \"" << word << "\"" << std::endl;
      std::cout << "const std::string " << word << "(ANG_" << upper << ");" << std::endl;
      std::cout << "EBSDHEADER_INSTANCE_PROPERTY(AngHeaderEntry<int>, int, " << word << "ebsdlib::Ang::" << word << ")" << std::endl;
      std::cout << "m_HeaderMap[ebsdlib::Ang::" << word << "] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::" << word << ");" << std::endl;
#endif
#if 0
      std::cout << "<tr>\n    <td>" << word << "</td>\n    <td>" << "H5T_STRING" << "</td>\n";
      std::cout << "    <td colspan=\"2\"> Contains value for the header entry " << word << "</td>\n</tr>" << std::endl;
#endif
      return;
    }
    if(tokens.size() > 1)
    {
      const std::string rawValue = tokens[1];
      p->parseValue(tokens[1]);
      if(p->hasParseError() && getErrorCode() >= 0)
      {
        setErrorCode(-115);
        setErrorMessage("Ang file '" + getFileName() + "' has a header value that is not a valid number: " + p->getKey() + " = '" + rawValue + "'. Correct the value in the header.");
      }
#if 0
      std::cout << "<tr>\n    <td>" << p->getKey() << "</td>\n    <td>" << p->getHDFType() << "</td>\n";
      std::cout << "    <td colspan=\"2\"> Contains value for the header entry " << p->getKey() << "</td>\n</tr>" << std::endl;
#endif
    }
  }
}

// -----------------------------------------------------------------------------
//  Read the data part of the ANG file
// -----------------------------------------------------------------------------
void AngReader::parseDataLine(std::string& line, size_t i)
{
  /* When reading the data there should be at least 8 cols of data. There may even
   * be 10 columns of data. The column names should be the following:
   * phi1
   * phi
   * phi2
   * x pos
   * y pos
   * image quality
   * confidence index
   * phase
   * SEM Signal
   * Fit of Solution
   *
   * Some TSL ang files do NOT have all 10 columns. Assume these are lacking the last
   * 2 columns and all the other columns are the same as above.
   */
  m_ErrorColumn = 0;
  float p1 = 0.0f;
  float p = 0.0f;
  float p2 = 0.0f;
  float x = -1.0f;
  float y = -1.0f;
  float iqual = -1.0f;
  float conf = -1.0f;
  float semSignal = -1.0f;
  float fit = -1.0f;
  int ph = 0;
  size_t offset = 0;
  line = EbsdStringUtils::simplified(line);
  std::vector<std::string> tokens = EbsdStringUtils::split(line, ' ');
  bool ok = true;
  offset = i;
  if(!tokens.empty())
  {
    p1 = std::stof(tokens[0]);
    if(!ok)
    {
      setErrorCode(-2501);
      m_ErrorColumn = 0;
    }
    m_Phi1[offset] = p1;
  }
  if(tokens.size() >= 2)
  {
    p = std::stof(tokens[1]);
    if(!ok)
    {
      setErrorCode(-2502);
      m_ErrorColumn = 1;
    }
    m_Phi[offset] = p;
  }
  if(tokens.size() >= 3)
  {
    p2 = std::stof(tokens[2]);
    if(!ok)
    {
      setErrorCode(-2503);
      m_ErrorColumn = 2;
    }
    m_Phi2[offset] = p2;
  }
  if(tokens.size() >= 4)
  {
    x = std::stof(tokens[3]);
    if(!ok)
    {
      setErrorCode(-2504);
      m_ErrorColumn = 3;
    }
    m_X[offset] = x;
  }
  if(tokens.size() >= 5)
  {
    y = std::stof(tokens[4]);
    if(!ok)
    {
      setErrorCode(-2505);
      m_ErrorColumn = 4;
    }
    m_Y[offset] = y;
  }
  if(tokens.size() >= 6)
  {
    iqual = std::stof(tokens[5]);
    if(!ok)
    {
      setErrorCode(-2506);
      m_ErrorColumn = 5;
    }
    m_Iq[offset] = iqual;
  }
  if(tokens.size() >= 7)
  {
    conf = std::stof(tokens[6]);
    if(!ok)
    {
      setErrorCode(-2507);
      m_ErrorColumn = 6;
    }
    m_Ci[offset] = conf;
  }
  if(tokens.size() >= 8)
  {
    try
    {
      ph = std::stoi(tokens[7]);
    } catch([[maybe_unused]] const std::invalid_argument& e1)
    {
      setErrorCode(-2508);
      m_ErrorColumn = 7;
      // Some have floats instead of integers so lets try that.
      try
      {
        float f = std::stof(tokens[7]);
        setErrorCode(0);
        ph = static_cast<int32_t>(f);
      } catch([[maybe_unused]] const std::invalid_argument& e2)
      {
        setErrorCode(-2588);
        m_ErrorColumn = 7;
      }
    }
    m_PhaseData[offset] = ph;
  }

  if(tokens.size() >= 9)
  {
    semSignal = std::stof(tokens[8]);
    if(!ok)
    {
      setErrorCode(-2509);
      m_ErrorColumn = 8;
    }
    m_SEMSignal[offset] = semSignal;
  }
  if(tokens.size() >= 10)
  {
    fit = std::stof(tokens[9]);
    if(!ok)
    {
      setErrorCode(-2510);
      m_ErrorColumn = 9;
    }
    m_Fit[offset] = fit;
  }
}

// -----------------------------------------------------------------------------
std::pair<int, std::string> AngReader::fixOrderOfData(std::vector<int64_t>& indexMap)
{
  const auto numCols = static_cast<size_t>(getNumOddCols());
  const auto numRows = static_cast<size_t>(getNumRows());
  const ScanGridOrder order = BuildScanGridOrderFromPositions(getXPositionPointer(), getYPositionPointer(), numCols * numRows, numCols, numRows, getXStep(), getYStep());
  if(!order.isValid())
  {
    return {order.errorCode,
            "AngReader Error: The X/Y Position columns do not describe a complete " + std::to_string(numCols) + " x " + std::to_string(numRows) + " raster grid: " + order.errorMessage};
  }
  indexMap = order.indexMap;
  return {0, ""};
}

// -----------------------------------------------------------------------------
int AngReader::applyRasterOrder(const std::vector<int64_t>& indexMap)
{
  const size_t numTuples = static_cast<size_t>(getNumOddCols()) * static_cast<size_t>(getNumRows());
  bool isIdentity = true;
  for(size_t i = 0; i < indexMap.size() && isIdentity; i++)
  {
    isIdentity = (indexMap[i] == static_cast<int64_t>(i));
  }
  if(isIdentity)
  {
    return 0;
  }
  const std::vector<std::string> arrayNames = {
      ebsdlib::Ang::Phi1,      ebsdlib::Ang::Phi,       ebsdlib::Ang::Phi2, ebsdlib::Ang::XPosition, ebsdlib::Ang::YPosition, ebsdlib::Ang::ImageQuality, ebsdlib::Ang::ConfidenceIndex,
      ebsdlib::Ang::PhaseData, ebsdlib::Ang::SEMSignal, ebsdlib::Ang::Fit};
  for(const auto& arrayName : arrayNames)
  {
    void* data = getPointerByName(arrayName);
    if(data == nullptr)
    {
      continue;
    }
    switch(getPointerType(arrayName))
    {
    case ebsdlib::NumericTypes::Type::Float:
      ReorderScanTuples<float>(static_cast<float*>(data), numTuples, 1, indexMap);
      break;
    case ebsdlib::NumericTypes::Type::Int32:
      ReorderScanTuples<int32_t>(static_cast<int32_t*>(data), numTuples, 1, indexMap);
      break;
    default:
      setErrorCode(-101120);
      setErrorMessage("AngReader Error: Array '" + arrayName + "' has an unexpected element type and cannot be placed on the raster grid.");
      return getErrorCode();
    }
  }
  return 0;
}

// -----------------------------------------------------------------------------
int AngReader::getXDimension()
{
  return getNumEvenCols();
}

// -----------------------------------------------------------------------------
void AngReader::setXDimension(int xdim)
{
  setNumEvenCols(xdim);
  setNumOddCols(xdim);
}

// -----------------------------------------------------------------------------
int AngReader::getYDimension()
{
  return getNumRows();
}

// -----------------------------------------------------------------------------
void AngReader::setYDimension(int ydim)
{
  setNumRows(ydim);
}
