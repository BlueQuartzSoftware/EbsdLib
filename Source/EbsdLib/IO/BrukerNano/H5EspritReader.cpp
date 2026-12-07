/* ============================================================================
 * Copyright (c) 2019 BlueQuartz Software, LLC
 * All rights reserved.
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
 * Neither the names of any of the BlueQuartz Software contributors
 * may be used to endorse or promote products derived from this software without
 * specific prior written permission.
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
 *
 * ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */
#include "H5EspritReader.h"

#include <algorithm>
#include <cstdint>
#include <iostream>

#include "H5Support/H5Lite.h"
#include "H5Support/H5ScopedSentinel.h"
#include "H5Support/H5Utilities.h"

#include "EbsdLib/Core/EbsdLibConstants.h"
#include "EbsdLib/Core/EbsdMacros.h"
#include "EbsdLib/IO/BrukerNano/EspritConstants.h"
#include "EbsdLib/IO/BrukerNano/EspritPhase.h"
#include "EbsdLib/IO/ScanGridOrder.h"

using namespace ebsdlib;

// -----------------------------------------------------------------------------
H5EspritReader::H5EspritReader()
: m_ReadPatternData(false)
, m_HDF5Path()
{
  m_HeaderMap.clear();
  // Initialize the map of header key to header value
  m_HeaderMap[ebsdlib::H5Esprit::CameraTilt] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::CameraTilt);
  m_HeaderMap[ebsdlib::H5Esprit::KV] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::KV);
  m_HeaderMap[ebsdlib::H5Esprit::MADMax] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::MADMax);
  m_HeaderMap[ebsdlib::H5Esprit::Magnification] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::Magnification);
  m_HeaderMap[ebsdlib::H5Esprit::MapStepFactor] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::MapStepFactor);
  m_HeaderMap[ebsdlib::H5Esprit::MaxRadonBandCount] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::MaxRadonBandCount);
  m_HeaderMap[ebsdlib::H5Esprit::MinIndexedBands] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::MinIndexedBands);
  m_HeaderMap[ebsdlib::H5Esprit::NCOLS] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::NCOLS);
  m_HeaderMap[ebsdlib::H5Esprit::NPoints] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::NPoints);
  m_HeaderMap[ebsdlib::H5Esprit::NROWS] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::NROWS);
  m_HeaderMap[ebsdlib::H5Esprit::PatternHeight] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::PatternHeight);
  m_HeaderMap[ebsdlib::H5Esprit::PatternWidth] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::PatternWidth);
  m_HeaderMap[ebsdlib::H5Esprit::PixelByteCount] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::PixelByteCount);
  m_HeaderMap[ebsdlib::H5Esprit::SEPixelSizeX] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::SEPixelSizeX);
  m_HeaderMap[ebsdlib::H5Esprit::SEPixelSizeY] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::SEPixelSizeY);
  m_HeaderMap[ebsdlib::H5Esprit::SampleTilt] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::SampleTilt);
  m_HeaderMap[ebsdlib::H5Esprit::TopClip] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::TopClip);
  m_HeaderMap[ebsdlib::H5Esprit::UnClippedPatternHeight] = AngHeaderEntry<int32_t>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::UnClippedPatternHeight);
  m_HeaderMap[ebsdlib::H5Esprit::WD] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::WD);
  m_HeaderMap[ebsdlib::H5Esprit::XSTEP] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::XSTEP);
  m_HeaderMap[ebsdlib::H5Esprit::YSTEP] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::YSTEP);
  m_HeaderMap[ebsdlib::H5Esprit::ZOffset] = AngHeaderEntry<double>::NewEbsdHeaderEntry(ebsdlib::H5Esprit::ZOffset);

  m_HeaderMap[ebsdlib::H5Esprit::GridType] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::H5Esprit::GridType);
  m_HeaderMap[ebsdlib::H5Esprit::OriginalFile] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::H5Esprit::OriginalFile);

  m_PatternDims[0] = -1;
  m_PatternDims[1] = -1;
}

// -----------------------------------------------------------------------------
H5EspritReader::~H5EspritReader()
{
  //  if(m_DDCleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::DD_t>(m_DD);
  //    m_DD = nullptr;
  //  }
  if(m_MADCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::MAD_t>(m_MAD);
    m_MAD = nullptr;
  }
  //  if(m_MADPhaseCleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::MADPhase_t>(m_MADPhase);
  //    m_MADPhase = nullptr;
  //  }
  if(m_NIndexedBandsCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::NIndexedBands_t>(m_NIndexedBands);
    m_NIndexedBands = nullptr;
  }
  //  if(m_PCXCleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::PCX_t>(m_PCX);
  //    m_PCX = nullptr;
  //  }
  //  if(m_PCYCleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::PCY_t>(m_PCY);
  //    m_PCY = nullptr;
  //  }
  if(m_PHICleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::PHI_t>(m_PHI);
    m_PHI = nullptr;
  }
  if(m_PhaseCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::Phase_t>(m_Phase);
    m_Phase = nullptr;
  }
  if(m_RadonBandCountCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::RadonBandCount_t>(m_RadonBandCount);
    m_RadonBandCount = nullptr;
  }
  if(m_RadonQualityCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::RadonQuality_t>(m_RadonQuality);
    m_RadonQuality = nullptr;
  }
  if(m_XBEAMCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::XBEAM_t>(m_XBEAM);
    m_XBEAM = nullptr;
  }
  if(m_YBEAMCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::YBEAM_t>(m_YBEAM);
    m_YBEAM = nullptr;
  }
  //  if(m_XSAMPLECleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::XSAMPLE_t>(m_XSAMPLE);
  //    m_XSAMPLE = nullptr;
  //  }
  //  if(m_YSAMPLECleanup)
  //  {
  //    deallocateArrayData<ebsdlib::H5Esprit::YSAMPLE_t>(m_YSAMPLE);
  //    m_YSAMPLE = nullptr;
  //  }
  if(m_phi1Cleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::phi1_t>(m_phi1);
    m_phi1 = nullptr;
  }
  if(m_phi2Cleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::phi2_t>(m_phi2);
    m_phi2 = nullptr;
  }

  if(m_PatternDataCleanup)
  {
    deallocateArrayData<ebsdlib::H5Esprit::RawPatterns_t>(m_PatternData);
    m_PatternData = nullptr;
  }
}

// -----------------------------------------------------------------------------
std::vector<EspritPhase::Pointer> H5EspritReader::getPhaseVector() const
{
  return m_Phases;
}

// -----------------------------------------------------------------------------
int H5EspritReader::sanityCheckForOpening()
{
  int err = 0;
  setErrorCode(0);
  setErrorMessage(std::string(""));

  if(m_HDF5Path.empty())
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: HDF5 Path is empty.";
    setErrorCode(-1);
    setErrorMessage(ss.str());
    return err;
  }

  if(getFileName().empty())
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Input filepath is empty";
    setErrorCode(-387);
    setErrorMessage(ss.str());
    return err;
  }
  return err;
}

// -----------------------------------------------------------------------------
int H5EspritReader::readFile()
{
  int err = sanityCheckForOpening();
  if(getErrorCode() < 0)
  {
    return getErrorCode();
  }

  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-2);
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  H5ScopedFileSentinel sentinel(fileId, false);
  hid_t gid = H5Gopen(fileId, m_HDF5Path.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open path '" << m_HDF5Path << "'";
    setErrorCode(-90020);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(gid);

  hid_t ebsdGid = H5Gopen(gid, ebsdlib::H5Esprit::EBSD.c_str(), H5P_DEFAULT);
  if(ebsdGid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open 'EBSD' Group";
    setErrorCode(-90007);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(ebsdGid);

  // Read all the header information
  err = readHeader(ebsdGid);
  if(err < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: could not read header. " << getErrorMessage();
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  // Read data
  err = readData(ebsdGid);
  if(err < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: could not read data. " << getErrorMessage();
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  return getErrorCode();
}

// -----------------------------------------------------------------------------
int H5EspritReader::readHeaderOnly()
{
  int err = sanityCheckForOpening();
  if(getErrorCode() < 0)
  {
    return getErrorCode();
  }
  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-2);
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  H5ScopedFileSentinel sentinel(fileId, false);
  hid_t gid = H5Gopen(fileId, m_HDF5Path.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open path '" << m_HDF5Path << "'";
    err = H5Utilities::closeFile(fileId);
    setErrorCode(-90020);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(gid);

  hid_t ebsdGid = H5Gopen(gid, ebsdlib::H5Esprit::EBSD.c_str(), H5P_DEFAULT);
  if(ebsdGid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open 'EBSD' Group";
    setErrorCode(-90007);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(ebsdGid);

  // Read all the header information
  err = readHeader(ebsdGid);
  if(err < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: could not read header. " << getErrorMessage();
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  return err;
}

// -----------------------------------------------------------------------------
int H5EspritReader::readScanNames(std::list<std::string>& names)
{
  if(getFileName().empty())
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Input filepath is empty";
    setErrorCode(-387);
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-20);
    setErrorMessage(ss.str());
    names.clear();
    return getErrorCode();
  }
  H5ScopedFileSentinel sentinel(fileId, false);

  int32_t err = H5Utilities::getGroupObjects(fileId, H5Utilities::CustomHDFDataTypes::Group, names);
  setErrorCode(err);
  return err;
}

// -----------------------------------------------------------------------------
int H5EspritReader::readHeader(hid_t parId)
{
  using AngHeaderDoubleType = AngHeaderEntry<double>;
  using AngHeaderIntType = AngHeaderEntry<int32_t>;

  m_PatternDims[0] = -1;
  m_PatternDims[1] = -2;

  int err = -1;

  hid_t gid = H5Gopen(parId, ebsdlib::H5Esprit::Header.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    setErrorCode(-90008);
    setErrorMessage("H5EspritReader Error: Could not open 'Header' Group");
    return -1;
  }
  H5ScopedGroupSentinel sentinel(gid, false);

  // ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::CameraTilt, gid, m_HeaderMap);
  ReadH5EbsdHeaderStringData<H5EspritReader, std::string, AngStringHeaderEntry>(this, ebsdlib::H5Esprit::GridType, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::KV, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::MADMax, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::Magnification, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::MapStepFactor, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::MaxRadonBandCount, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::MinIndexedBands, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::NCOLS, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::NPoints, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::NROWS, gid, m_HeaderMap);
  ReadH5EbsdHeaderStringData<H5EspritReader, std::string, AngStringHeaderEntry>(this, ebsdlib::H5Esprit::OriginalFile, gid, m_HeaderMap);
  // ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::PixelByteCount, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::SEPixelSizeX, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::SEPixelSizeY, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::SampleTilt, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::TopClip, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::UnClippedPatternHeight, gid, m_HeaderMap);
  //  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::WD, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::XSTEP, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::YSTEP, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5EspritReader, double, AngHeaderDoubleType>(this, ebsdlib::H5Esprit::ZOffset, gid, m_HeaderMap);

  HDF_ERROR_HANDLER_OFF
  // Read the Pattern Width - This may not exist
  bool patWidthExists = H5Lite::datasetExists(gid, ebsdlib::H5Esprit::PatternWidth);
  if(patWidthExists)
  {
    ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::PatternWidth, gid, m_HeaderMap);
    m_PatternDims[1] = getPatternWidth();
  }
  else if(getReadPatternData() && !patWidthExists)
  {
    setErrorCode(-90016);
    setErrorMessage("H5EspritReader Error: Header/PatternWidth data set does not exist and ReadPatternData = true.");
    H5Gclose(gid);
    return getErrorCode();
  }

  // Read the Pattern Height - This may not exist
  bool patHeightExists = H5Lite::datasetExists(gid, ebsdlib::H5Esprit::PatternHeight);
  if(patHeightExists)
  {
    ReadH5EbsdHeaderData<H5EspritReader, int32_t, AngHeaderIntType>(this, ebsdlib::H5Esprit::PatternHeight, gid, m_HeaderMap);
    m_PatternDims[0] = getPatternHeight();
  }
  else if(getReadPatternData() && !patHeightExists)
  {
    setErrorCode(-90017);
    setErrorMessage("H5EspritReader Error: Header/PatternHeight data set does not exist and ReadPatternData = true.");
    H5Gclose(gid);
    return getErrorCode();
  }

  bool patternDataExists = H5Lite::datasetExists(parId, ebsdlib::H5Esprit::Data + "/" + ebsdlib::H5Esprit::RawPatterns);
  if(getReadPatternData() && !patternDataExists)
  {
    setErrorCode(-90018);
    setErrorMessage("H5EspritReader Error: Data/RawPatterns data set does not exist and ReadPatternData = true.");
    H5Gclose(gid);
    return getErrorCode();
  }
  HDF_ERROR_HANDLER_ON

  hid_t phasesGid = H5Gopen(gid, ebsdlib::H5Esprit::Phases.c_str(), H5P_DEFAULT);
  if(phasesGid < 0)
  {
    setErrorCode(-90007);
    setErrorMessage("H5EspritReader Error: Could not open Header/Phase HDF Group.");
    H5Gclose(gid);
    return getErrorCode();
  }
  sentinel.addGroupId(phasesGid);

  std::list<std::string> names;
  err = H5Utilities::getGroupObjects(phasesGid, H5Utilities::CustomHDFDataTypes::Group, names);
  if(err < 0 || names.empty())
  {
    setErrorCode(-90009);
    setErrorMessage("H5EspritReader Error: There were no Phase groups present in the HDF5 file");
    H5Gclose(phasesGid);
    H5Gclose(gid);
    return getErrorCode();
  }
  // m_Phases.clear();
  std::vector<EspritPhase::Pointer> phaseVector;

  for(const auto& phaseGroupName : names)
  {
    hid_t pid = H5Gopen(phasesGid, phaseGroupName.c_str(), H5P_DEFAULT);

    EspritPhase::Pointer currentPhase = EspritPhase::New();
    currentPhase->setPhaseIndex(std::stoi(phaseGroupName));
    READ_PHASE_STRING_DATA("H5EspritReader", pid, ebsdlib::H5Esprit::Formula, Formula, currentPhase)

    READ_PHASE_HEADER_DATA("H5EspritReader", pid, int32_t, ebsdlib::H5Esprit::IT, IT, currentPhase)

    READ_PHASE_LATTICE_CONSTANTS("H5EspritReader", pid, ebsdlib::H5Esprit::LatticeConstants, phaseGroupName, currentPhase)

    READ_PHASE_STRING_DATA("H5EspritReader", pid, ebsdlib::H5Esprit::Name, Name, currentPhase)

    READ_PHASE_HEADER_DATA("H5EspritReader", pid, int32_t, ebsdlib::H5Esprit::Setting, Setting, currentPhase)

    READ_PHASE_STRING_DATA("H5EspritReader", pid, ebsdlib::H5Esprit::SpaceGroup, SpaceGroup, currentPhase)

    phaseVector.push_back(currentPhase);
    err = H5Gclose(pid);
  }

  m_Phases = phaseVector;

  std::string completeHeader;
  setOriginalHeader(completeHeader);

  return getErrorCode();
}

// -----------------------------------------------------------------------------
int H5EspritReader::readData(hid_t parId)
{
  int err = -1;

  // Release the pattern buffer of the previous read before new data is read. A buffer that the caller owns is kept.
  // Otherwise each read of another scan leaks the previous buffer, and a read without patterns returns the old patterns.
  if(m_PatternDataCleanup)
  {
    deallocateArrayData<uint8_t>(m_PatternData);
  }
  m_PatternData = nullptr;

  // Initialize new pointers
  size_t totalDataRows = 0;

  std::string grid = getGrid();

  size_t nColumns = getNumColumns();
  size_t nRows = getNumRows();

  if(nRows < 1)
  {
    err = -200;
    setErrorMessage("H5EspritReader Error: The number of Rows was < 1.");
    setErrorCode(err);
    return err;
  }
  if(grid.find(ebsdlib::H5Esprit::Isometric) != std::string::npos)
  {
    // if (nCols > 0) { numElements = nRows * nCols; }
    if(nColumns > 0)
    {
      totalDataRows = nRows * nColumns; /* nCols = nOddCols;*/
    }
    else
    {
      totalDataRows = 0;
    }
  }
  else // Grid was not set
  {
    setErrorCode(-90300);
    setErrorMessage("The Grid Type was not set in the file.");
    return -300;
  }

  if(totalDataRows == 0)
  {
    setErrorCode(-90301);
    setErrorMessage("There is no data to read. NumRows or NumColumns is Zero (0)");
    return -301;
  }

  hid_t gid = H5Gopen(parId, ebsdlib::H5Esprit::Data.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    setErrorMessage("H5EspritReader Error: Could not open 'Data' Group");
    setErrorCode(-90012);
    return -90012;
  }
  // Closes the 'Data' group on every return path.
  const H5ScopedGroupSentinel groupSentinel(gid, false);

  setNumberOfElements(totalDataRows);

  if(m_ArrayNames.empty() && !m_ReadAllArrays)
  {
    err = -90013;
    setErrorMessage("H5EspritReader Error: ReadAllArrays was FALSE and no other arrays were requested to be read.");
    setErrorCode(err);
    return err;
  }

  if(H5Lexists(gid, ebsdlib::H5Esprit::XBEAM.c_str(), H5P_DEFAULT) <= 0 || H5Lexists(gid, ebsdlib::H5Esprit::YBEAM.c_str(), H5P_DEFAULT) <= 0)
  {
    setErrorCode(-90320);
    setErrorMessage("H5EspritReader Error: The 'X BEAM' and 'Y BEAM' datasets are required to place each measurement on the " + std::to_string(nColumns) + " x " + std::to_string(nRows) +
                    " raster grid but could not be found.");
    return getErrorCode();
  }

  // Release the arrays of any scan read before, so an array that this scan does not read stays nullptr.
  freeMADPointer();
  freeNIndexedBandsPointer();
  freePHIPointer();
  freePhasePointer();
  freeRadonBandCountPointer();
  freeRadonQualityPointer();
  freeXBEAMPointer();
  freeYBEAMPointer();
  freephi1Pointer();
  freephi2Pointer();

  // Reads one array when the caller asked for it (or for all arrays). An array nobody asked for is skipped
  // whether or not the file holds it. The beam coordinates are always read, because they place every
  // tuple on the raster grid.
  const auto readArray = [&](const std::string& name, DatasetPresence presence, auto setPointer) -> bool {
    const bool alwaysRead = name == ebsdlib::H5Esprit::XBEAM || name == ebsdlib::H5Esprit::YBEAM;
    if(!alwaysRead && !m_ReadAllArrays && m_ArrayNames.find(name) == m_ArrayNames.end())
    {
      return true;
    }
    return readH5DataArray(gid, m_HDF5Path, name, presence, totalDataRows, setPointer) >= 0;
  };

  namespace esprit = ebsdlib::H5Esprit;
  bool allArraysRead = readArray(esprit::MAD, DatasetPresence::Required, [this](esprit::MAD_t* ptr) { setMADPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::NIndexedBands, DatasetPresence::Required, [this](esprit::NIndexedBands_t* ptr) { setNIndexedBandsPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::PHI, DatasetPresence::Required, [this](esprit::PHI_t* ptr) { setPHIPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::Phase, DatasetPresence::Required, [this](esprit::Phase_t* ptr) { setPhasePointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::RadonBandCount, DatasetPresence::Required, [this](esprit::RadonBandCount_t* ptr) { setRadonBandCountPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::RadonQuality, DatasetPresence::Required, [this](esprit::RadonQuality_t* ptr) { setRadonQualityPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::XBEAM, DatasetPresence::Required, [this](esprit::XBEAM_t* ptr) { setXBEAMPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::YBEAM, DatasetPresence::Required, [this](esprit::YBEAM_t* ptr) { setYBEAMPointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::phi1, DatasetPresence::Required, [this](esprit::phi1_t* ptr) { setphi1Pointer(ptr); });
  allArraysRead = allArraysRead && readArray(esprit::phi2, DatasetPresence::Required, [this](esprit::phi2_t* ptr) { setphi2Pointer(ptr); });
  if(!allArraysRead)
  {
    return getErrorCode();
  }

  if(m_ReadPatternData)
  {
    H5T_class_t type_class;
    std::vector<hsize_t> dims;
    size_t type_size = 0;
    err = H5Lite::getDatasetInfo(gid, ebsdlib::H5Esprit::RawPatterns, dims, type_class, type_size);
    if(err >= 0) // Only read the pattern data if the pattern data is available.
    {
      // The pattern dataset must hold one 2D pattern of integer pixels for each scan point.
      int patternErr = 0;
      std::stringstream patternMsg;
      patternMsg << getNameOfClass() << " Error: The '" << ebsdlib::H5Esprit::RawPatterns << "' dataset of scan '" << m_HDF5Path << "' in file '" << getFileName() << "'";
      if(dims.size() != 3)
      {
        patternErr = -90330;
        patternMsg << " has " << dims.size() << " dimensions but 3 (points x pattern height x pattern width) are required.";
      }
      else if(dims[0] != totalDataRows)
      {
        patternErr = -90331;
        patternMsg << " holds " << dims[0] << " patterns but the scan has " << totalDataRows << " points (" << nColumns << " x " << nRows << ").";
      }
      else if(type_class != H5T_INTEGER)
      {
        patternErr = -90332;
        patternMsg << " does not hold integer pixel values.";
      }
      if(patternErr < 0)
      {
        setErrorCode(patternErr);
        setErrorMessage(patternMsg.str());
        return getErrorCode();
      }

      // Set the pattern dimensions
      m_PatternDims[0] = static_cast<int>(dims[1]);
      m_PatternDims[1] = static_cast<int>(dims[2]);

      m_PatternData = this->allocateArray<uint8_t>(std::accumulate(dims.cbegin(), dims.cend(), static_cast<size_t>(1), std::multiplies<size_t>()));
      // The reader allocated this buffer, so it frees it, even after a caller took the buffer of an earlier read.
      m_PatternDataCleanup = true;
      err = H5Lite::readPointerDataset(gid, ebsdlib::H5Esprit::RawPatterns, m_PatternData);
      if(err < 0)
      {
        this->deallocateArrayData<uint8_t>(m_PatternData);
        patternMsg << " could not be read.";
        setErrorCode(-90333);
        setErrorMessage(patternMsg.str());
        return getErrorCode();
      }
    }
  }
  return applyRasterOrder();
}

// -----------------------------------------------------------------------------
int H5EspritReader::applyRasterOrder()
{
  const size_t numTuples = getNumberOfElements();
  const auto numCols = static_cast<size_t>(getNumColumns());
  const auto numRows = static_cast<size_t>(getNumRows());

  const auto* xBeam = static_cast<const int32_t*>(getPointerByName(ebsdlib::H5Esprit::XBEAM));
  const auto* yBeam = static_cast<const int32_t*>(getPointerByName(ebsdlib::H5Esprit::YBEAM));
  if(xBeam == nullptr || yBeam == nullptr)
  {
    setErrorCode(-90320);
    setErrorMessage("H5EspritReader Error: The 'X BEAM' and 'Y BEAM' datasets are required to place each measurement on the " + std::to_string(numCols) + " x " + std::to_string(numRows) +
                    " raster grid but could not be read.");
    return getErrorCode();
  }

  const ScanGridOrder order = BuildScanGridOrderFromIndices(xBeam, yBeam, numTuples, numCols, numRows);
  if(!order.isValid())
  {
    setErrorCode(order.errorCode);
    setErrorMessage("H5EspritReader Error: The 'X BEAM'/'Y BEAM' datasets of scan '" + m_HDF5Path + "' do not describe a complete " + std::to_string(numCols) + " x " + std::to_string(numRows) +
                    " raster grid: " + order.errorMessage);
    return getErrorCode();
  }
  if(order.isIdentity)
  {
    return 0;
  }

  ReorderScanTuples<ebsdlib::H5Esprit::MAD_t>(static_cast<ebsdlib::H5Esprit::MAD_t*>(getPointerByName(ebsdlib::H5Esprit::MAD)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::NIndexedBands_t>(static_cast<ebsdlib::H5Esprit::NIndexedBands_t*>(getPointerByName(ebsdlib::H5Esprit::NIndexedBands)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::PHI_t>(static_cast<ebsdlib::H5Esprit::PHI_t*>(getPointerByName(ebsdlib::H5Esprit::PHI)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::Phase_t>(static_cast<ebsdlib::H5Esprit::Phase_t*>(getPointerByName(ebsdlib::H5Esprit::Phase)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::RadonBandCount_t>(static_cast<ebsdlib::H5Esprit::RadonBandCount_t*>(getPointerByName(ebsdlib::H5Esprit::RadonBandCount)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::RadonQuality_t>(static_cast<ebsdlib::H5Esprit::RadonQuality_t*>(getPointerByName(ebsdlib::H5Esprit::RadonQuality)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::phi1_t>(static_cast<ebsdlib::H5Esprit::phi1_t*>(getPointerByName(ebsdlib::H5Esprit::phi1)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::phi2_t>(static_cast<ebsdlib::H5Esprit::phi2_t*>(getPointerByName(ebsdlib::H5Esprit::phi2)), numTuples, 1, order.indexMap);
  // The beam coordinates move last so that the map above was built from the file order.
  ReorderScanTuples<ebsdlib::H5Esprit::XBEAM_t>(static_cast<ebsdlib::H5Esprit::XBEAM_t*>(getPointerByName(ebsdlib::H5Esprit::XBEAM)), numTuples, 1, order.indexMap);
  ReorderScanTuples<ebsdlib::H5Esprit::YBEAM_t>(static_cast<ebsdlib::H5Esprit::YBEAM_t*>(getPointerByName(ebsdlib::H5Esprit::YBEAM)), numTuples, 1, order.indexMap);

  if(m_PatternData != nullptr)
  {
    const auto patternComponents = static_cast<size_t>(m_PatternDims[0]) * static_cast<size_t>(m_PatternDims[1]);
    ReorderScanTuples<uint8_t>(m_PatternData, numTuples, patternComponents, order.indexMap);
  }
  return 0;
}

// -----------------------------------------------------------------------------
void H5EspritReader::setArraysToRead(const std::set<std::string>& names)
{
  m_ArrayNames = names;
  m_ReadAllArrays = m_ArrayNames.empty();
}

// -----------------------------------------------------------------------------
void H5EspritReader::readAllArrays(bool b)
{
  m_ReadAllArrays = b;
}

// -----------------------------------------------------------------------------
int H5EspritReader::getXDimension()
{
  return getNumColumns();
}

// -----------------------------------------------------------------------------
void H5EspritReader::setXDimension(int xdim)
{
  setNumColumns(xdim);
}

// -----------------------------------------------------------------------------
int H5EspritReader::getYDimension()
{
  return getNumRows();
}

// -----------------------------------------------------------------------------
void H5EspritReader::setYDimension(int ydim)
{
  setNumRows(ydim);
}

// -----------------------------------------------------------------------------
void H5EspritReader::releaseOwnership(const std::string& name)
{
  //  if(name == ebsdlib::H5Esprit::DD)
  //  {
  //    m_DD = nullptr;
  //    m_DDCleanup = false;
  //  }
  if(name == ebsdlib::H5Esprit::MAD)
  {
    m_MAD = nullptr;
    m_MADCleanup = false;
  }
  //  if(name == ebsdlib::H5Esprit::MADPhase)
  //  {
  //    m_MADPhase = nullptr;
  //    m_MADPhaseCleanup = false;
  //  }
  if(name == ebsdlib::H5Esprit::NIndexedBands)
  {
    m_NIndexedBands = nullptr;
    m_NIndexedBandsCleanup = false;
  }
  //  if(name == ebsdlib::H5Esprit::PCX)
  //  {
  //    m_PCX = nullptr;
  //    m_PCXCleanup = false;
  //  }
  //  if(name == ebsdlib::H5Esprit::PCY)
  //  {
  //    m_PCY = nullptr;
  //    m_PCYCleanup = false;
  //  }
  if(name == ebsdlib::H5Esprit::PHI)
  {
    m_PHI = nullptr;
    m_PHICleanup = false;
  }
  if(name == ebsdlib::H5Esprit::Phase)
  {
    m_Phase = nullptr;
    m_PhaseCleanup = false;
  }
  if(name == ebsdlib::H5Esprit::RadonBandCount)
  {
    m_RadonBandCount = nullptr;
    m_RadonBandCountCleanup = false;
  }
  if(name == ebsdlib::H5Esprit::RadonQuality)
  {
    m_RadonQuality = nullptr;
    m_RadonQualityCleanup = false;
  }
  if(name == ebsdlib::H5Esprit::RawPatterns)
  {
    m_PatternData = nullptr;
    m_PatternDataCleanup = false;
  }
  if(name == ebsdlib::H5Esprit::XBEAM)
  {
    m_XBEAM = nullptr;
    m_XBEAMCleanup = false;
  }
  if(name == ebsdlib::H5Esprit::YBEAM)
  {
    m_YBEAM = nullptr;
    m_YBEAMCleanup = false;
  }
  //  if(name == ebsdlib::H5Esprit::XSAMPLE)
  //  {
  //    m_XSAMPLE = nullptr;
  //    m_XSAMPLECleanup = false;
  //  }
  //  if(name == ebsdlib::H5Esprit::YSAMPLE)
  //  {
  //    m_YSAMPLE = nullptr;
  //    m_YSAMPLECleanup = false;
  //  }
  if(name == ebsdlib::H5Esprit::phi1)
  {
    m_phi1 = nullptr;
    m_phi1Cleanup = false;
  }
  if(name == ebsdlib::H5Esprit::phi2)
  {
    m_phi2 = nullptr;
    m_phi2Cleanup = false;
  }
}

// -----------------------------------------------------------------------------
void* H5EspritReader::getPointerByName(const std::string& featureName)
{
  //  if(featureName == ebsdlib::H5Esprit::DD)
  //  {
  //    return static_cast<void*>(m_DD);
  //  }
  if(featureName == ebsdlib::H5Esprit::MAD)
  {
    return static_cast<void*>(m_MAD);
  }
  //  if(featureName == ebsdlib::H5Esprit::MADPhase)
  //  {
  //    return static_cast<void*>(m_MADPhase);
  //  }
  if(featureName == ebsdlib::H5Esprit::NIndexedBands)
  {
    return static_cast<void*>(m_NIndexedBands);
  }
  //  if(featureName == ebsdlib::H5Esprit::PCX)
  //  {
  //    return static_cast<void*>(m_PCX);
  //  }
  //  if(featureName == ebsdlib::H5Esprit::PCY)
  //  {
  //    return static_cast<void*>(m_PCY);
  //  }
  if(featureName == ebsdlib::H5Esprit::PHI)
  {
    return static_cast<void*>(m_PHI);
  }
  if(featureName == ebsdlib::H5Esprit::Phase)
  {
    return static_cast<void*>(m_Phase);
  }
  if(featureName == ebsdlib::H5Esprit::RadonBandCount)
  {
    return static_cast<void*>(m_RadonBandCount);
  }
  if(featureName == ebsdlib::H5Esprit::RadonQuality)
  {
    return static_cast<void*>(m_RadonQuality);
  }
  if(featureName == ebsdlib::H5Esprit::RawPatterns)
  {
    return static_cast<void*>(m_PatternData);
  }
  if(featureName == ebsdlib::H5Esprit::XBEAM)
  {
    return static_cast<void*>(m_XBEAM);
  }
  if(featureName == ebsdlib::H5Esprit::YBEAM)
  {
    return static_cast<void*>(m_YBEAM);
  }
  //  if(featureName == ebsdlib::H5Esprit::XSAMPLE)
  //  {
  //    return static_cast<void*>(m_XSAMPLE);
  //  }
  //  if(featureName == ebsdlib::H5Esprit::YSAMPLE)
  //  {
  //    return static_cast<void*>(m_YSAMPLE);
  //  }
  if(featureName == ebsdlib::H5Esprit::phi1)
  {
    return static_cast<void*>(m_phi1);
  }
  if(featureName == ebsdlib::H5Esprit::phi2)
  {
    return static_cast<void*>(m_phi2);
  }

  return nullptr;
}

// -----------------------------------------------------------------------------
ebsdlib::NumericTypes::Type H5EspritReader::getPointerType(const std::string& featureName)
{

  //  if(featureName == ebsdlib::H5Esprit::DD)
  //  {
  //    return ebsdlib::NumericTypes::Type::Float;
  //  }
  if(featureName == ebsdlib::H5Esprit::MAD)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  //  if(featureName == ebsdlib::H5Esprit::MADPhase)
  //  {
  //    return ebsdlib::NumericTypes::Type::Int32;
  //  }
  if(featureName == ebsdlib::H5Esprit::NIndexedBands)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  //  if(featureName == ebsdlib::H5Esprit::PCX)
  //  {
  //    return ebsdlib::NumericTypes::Type::Float;
  //  }
  //  if(featureName == ebsdlib::H5Esprit::PCY)
  //  {
  //    return ebsdlib::NumericTypes::Type::Float;
  //  }
  if(featureName == ebsdlib::H5Esprit::PHI)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::H5Esprit::Phase)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  if(featureName == ebsdlib::H5Esprit::RadonBandCount)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  if(featureName == ebsdlib::H5Esprit::RadonQuality)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::H5Esprit::XBEAM)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  if(featureName == ebsdlib::H5Esprit::YBEAM)
  {
    return ebsdlib::NumericTypes::Type::Int32;
  }
  //  if(featureName == ebsdlib::H5Esprit::XSAMPLE)
  //  {
  //    return ebsdlib::NumericTypes::Type::Float;
  //  }
  //  if(featureName == ebsdlib::H5Esprit::YSAMPLE)
  //  {
  //    return ebsdlib::NumericTypes::Type::Float;
  //  }
  if(featureName == ebsdlib::H5Esprit::phi1)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }
  if(featureName == ebsdlib::H5Esprit::phi2)
  {
    return ebsdlib::NumericTypes::Type::Float;
  }

  if(featureName == ebsdlib::H5Esprit::RawPatterns)
  {
    return ebsdlib::NumericTypes::Type::UInt8;
  }

  return ebsdlib::NumericTypes::Type::UnknownNumType;
}

// -----------------------------------------------------------------------------
H5EspritReader::Pointer H5EspritReader::NullPointer()
{
  return Pointer(static_cast<Self*>(nullptr));
}

// -----------------------------------------------------------------------------
void H5EspritReader::setHDF5Path(const std::string& value)
{
  m_HDF5Path = value;
}

// -----------------------------------------------------------------------------
std::string H5EspritReader::getHDF5Path() const
{
  return m_HDF5Path;
}

// -----------------------------------------------------------------------------
std::string H5EspritReader::getNameOfClass() const
{
  return std::string("H5EspritReader");
}

// -----------------------------------------------------------------------------
std::string H5EspritReader::ClassName()
{
  return std::string("H5EspritReader");
}
