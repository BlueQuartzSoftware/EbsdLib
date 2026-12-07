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

#include "H5OIMReader.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <numeric>
#include <vector>

//<====== REPLACE std::list<std::string> with an Alias from a global header
#include <iostream>
#include <vector>

#include "AngConstants.h"
#include "AngReader.h"

#include "H5Support/H5Lite.h"
#include "H5Support/H5ScopedSentinel.h"
#include "H5Support/H5Utilities.h"

#include "EbsdLib/Core/EbsdLibConstants.h"
#include "EbsdLib/Core/EbsdMacros.h"
#include "EbsdLib/IO/ScanGridOrder.h"
#include "EbsdLib/Utilities/EbsdStringUtils.hpp"

using namespace H5Support;

using namespace ebsdlib;

// -----------------------------------------------------------------------------
H5OIMReader::H5OIMReader()
{
  // Initialize the map of header key to header value
  m_HeaderMap[ebsdlib::Ang::TEMPIXPerUM] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::TEMPIXPerUM);
  m_HeaderMap[ebsdlib::Ang::XStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::XStar);
  m_HeaderMap[ebsdlib::Ang::YStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::YStar);
  m_HeaderMap[ebsdlib::Ang::ZStar] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZStar);
  m_HeaderMap[ebsdlib::Ang::Working_Distance] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::Working_Distance);
  m_HeaderMap[ebsdlib::Ang::GridType] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::GridType);
  m_HeaderMap[ebsdlib::Ang::StepX] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::StepX);
  m_HeaderMap[ebsdlib::Ang::StepY] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::StepY);
  //  m_HeaderMap[ebsdlib::Ang::ZStep] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZStep); // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  //  m_HeaderMap[ebsdlib::Ang::ZPos] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZPos); // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  //  m_HeaderMap[ebsdlib::Ang::ZMax] = AngHeaderEntry<float>::NewEbsdHeaderEntry(ebsdlib::Ang::ZMax); // NOT actually in the file>::NewEbsdHeaderEntry(); , but may be needed
  m_HeaderMap[ebsdlib::Ang::nColumns] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::nColumns);
  m_HeaderMap[ebsdlib::Ang::nRows] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::nRows);
  m_HeaderMap[ebsdlib::Ang::Operator] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::Operator);
  m_HeaderMap[ebsdlib::Ang::SampleID] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::SampleID);
  m_HeaderMap[ebsdlib::Ang::ScanID] = AngStringHeaderEntry::NewEbsdHeaderEntry(ebsdlib::Ang::ScanID);

  m_HeaderMap[ebsdlib::Ang::PatternWidth] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::PatternWidth);
  m_HeaderMap[ebsdlib::Ang::PatternHeight] = AngHeaderEntry<int>::NewEbsdHeaderEntry(ebsdlib::Ang::PatternHeight);

  m_PatternDims[0] = 0;
  m_PatternDims[1] = 0;
}

// -----------------------------------------------------------------------------
H5OIMReader::~H5OIMReader()
{
  // A pattern buffer that the caller took ownership of belongs to the caller.
  if(m_PatternDataCleanup)
  {
    this->deallocateArrayData<uint8_t>(m_PatternData);
  }
}

// -----------------------------------------------------------------------------
int H5OIMReader::readFile()
{
  // Clear the error of a previous read: readFile() returns getErrorCode() when it succeeds.
  setErrorCode(0);
  setErrorMessage("");
  int err = -1;
  if(m_HDF5Path.empty())
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: HDF5 Path is empty.";
    setErrorCode(-1);
    setErrorMessage(ss.str());
    return err;
  }

  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-2);
    setErrorMessage(ss.str());
    return err;
  }

  H5ScopedFileSentinel sentinel(fileId, false);
  hid_t gid = H5Gopen(fileId, m_HDF5Path.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open path '" << m_HDF5Path << "'";
    setErrorCode(-90020);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(gid);

  hid_t ebsdGid = H5Gopen(gid, ebsdlib::H5OIM::EBSD.c_str(), H5P_DEFAULT);
  if(ebsdGid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open 'EBSD' Group";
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
    setErrorCode(-900021);
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  // Read data
  err = readData(ebsdGid);
  if(err < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << " Error: could not read data. " << getErrorMessage();
    setErrorCode(-900022);
    setErrorMessage(ss.str());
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
      setErrorCode(applyErr);
      return applyErr;
    }
    // A validated permutation is sorted only when it is the identity.
    if(getPatternData() != nullptr && !std::is_sorted(indexMap.begin(), indexMap.end()))
    {
      std::array<int32_t, 2> patternDims = {0, 0};
      getPatternDims(patternDims);
      const size_t patternComponents = static_cast<size_t>(patternDims[0]) * static_cast<size_t>(patternDims[1]);
      const size_t numTuples = static_cast<size_t>(getNumOddCols()) * static_cast<size_t>(getNumRows());
      ReorderScanTuples<uint8_t>(getPatternData(), numTuples, patternComponents, indexMap);
    }
  }
  return getErrorCode();
}

// -----------------------------------------------------------------------------
int H5OIMReader::readHeaderOnly()
{
  int err = -1;

  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-10);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  H5ScopedFileSentinel sentinel(fileId, false);

  if(m_HDF5Path.empty())
  {
    std::list<std::string> names;
    err = H5Utilities::getGroupObjects(fileId, H5Utilities::CustomHDFDataTypes::Group, names);

    std::stringstream ss;
    ss << getNameOfClass() << "Error (Internal HDF5 Path is empty): The name of the scan was not specified. There are " << names.size() << " scans available. ";
    int nameCount = static_cast<int>(names.size());
    if(nameCount < 10)
    {
      ss << " The scan names are: ";
    }
    else
    {
      nameCount = 10;
      ss << " The first 10 scan names are: ";
    }
    for(const auto& name : names)
    {
      ss << name << "\n";
    }
    setErrorCode(-11);
    setErrorMessage(ss.str());
    return getErrorCode();
  }

  // Read and parse the OIM Analysis version that created the file.
  if(H5Lite::datasetExists(fileId, ebsdlib::H5OIM::Version7))
  {
    err = H5Lite::readStringDataset(fileId, ebsdlib::H5OIM::Version7, m_OIMVersion);
  }
  // Read and parse the OIM Analysis version that created the file.
  if(H5Lite::datasetExists(fileId, ebsdlib::H5OIM::Version8))
  {
    err = H5Lite::readStringDataset(fileId, ebsdlib::H5OIM::Version8, m_OIMVersion);
  }
  hid_t gid = H5Gopen(fileId, m_HDF5Path.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open path '" << m_HDF5Path << "'";
    setErrorCode(-12);
    setErrorMessage(ss.str());
    return getErrorCode();
  }
  sentinel.addGroupId(gid);

  hid_t ebsdGid = H5Gopen(gid, ebsdlib::H5OIM::EBSD.c_str(), H5P_DEFAULT);
  if(ebsdGid < 0)
  {
    setErrorMessage("H5OIMReader Error: Could not open 'EBSD' Group");
    setErrorCode(-90007);
    return getErrorCode();
  }
  sentinel.addGroupId(ebsdGid);

  err = readHeader(ebsdGid);

  return getErrorCode();
}

// -----------------------------------------------------------------------------
int H5OIMReader::readScanNames(std::list<std::string>& names)
{
  int err = -1;
  hid_t fileId = H5Utilities::openFile(getFileName(), true);
  if(fileId < 0)
  {
    std::stringstream ss;
    ss << getNameOfClass() << "Error: Could not open HDF5 file '" << getFileName() << "'";
    setErrorCode(-20);
    setErrorMessage(ss.str());
    names.clear();
    return getErrorCode();
  }
  H5ScopedFileSentinel sentinel(fileId, false);

  err = H5Utilities::getGroupObjects(fileId, H5Utilities::CustomHDFDataTypes::Group, names);
  setErrorCode(err);
  return err;
}

// -----------------------------------------------------------------------------
int H5OIMReader::readHeader(hid_t parId)
{
  using AngHeaderFloatType = AngHeaderEntry<float>;
  using AngHeaderIntType = AngHeaderEntry<int>;
  int err = -1;

  hid_t gid = H5Gopen(parId, ebsdlib::H5OIM::Header.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    setErrorCode(-90008);
    setErrorMessage("H5OIMReader Error: Could not open 'Header' Group");
    return -1;
  }
  H5ScopedGroupSentinel sentinel(gid, false);

  // std::string path = ebsdlib::H5OIM::PatternCenterCalibration + "/" + ebsdlib::Ang::XStar;
  hid_t patternCenterCalibrationGid = H5Gopen(gid, ebsdlib::H5OIM::PatternCenterCalibration.c_str(), H5P_DEFAULT);
  if(patternCenterCalibrationGid < 0)
  {
    setErrorCode(-90008);
    setErrorMessage("H5OIMReader Error: Could not open 'Pattern Center Calibration' Group");
    return -1;
  }
  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::XStar, patternCenterCalibrationGid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::YStar, patternCenterCalibrationGid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::ZStar, patternCenterCalibrationGid, m_HeaderMap);
  err = H5Gclose(patternCenterCalibrationGid);
  patternCenterCalibrationGid = -1;

  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::Working_Distance, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::StepX, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, float, AngHeaderFloatType>(this, ebsdlib::Ang::StepY, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, int, AngHeaderIntType>(this, ebsdlib::Ang::nColumns, gid, m_HeaderMap);
  ReadH5EbsdHeaderData<H5OIMReader, int, AngHeaderIntType>(this, ebsdlib::Ang::nRows, gid, m_HeaderMap);

  {
    AngHeaderIntType::Pointer intValuePtr = std::dynamic_pointer_cast<AngHeaderIntType>(m_HeaderMap[ebsdlib::Ang::nColumns]);
    setNumOddCols(intValuePtr->getValue());
    setNumEvenCols(intValuePtr->getValue());

    intValuePtr = std::dynamic_pointer_cast<AngHeaderIntType>(m_HeaderMap[ebsdlib::Ang::nRows]);
    setNumRows(intValuePtr->getValue());

    AngHeaderFloatType::Pointer floatValuePtr = std::dynamic_pointer_cast<AngHeaderFloatType>(m_HeaderMap[ebsdlib::Ang::StepX]);
    setXStep(floatValuePtr->getValue());
    floatValuePtr = std::dynamic_pointer_cast<AngHeaderFloatType>(m_HeaderMap[ebsdlib::Ang::StepY]);
    setYStep(floatValuePtr->getValue());
  }

  HDF_ERROR_HANDLER_OFF
  int value = 0;
  if(H5Lite::datasetExists(gid, ebsdlib::Ang::PatternWidth))
  {
    // Read the Pattern Width - This may not exist
    err = H5Lite::readScalarDataset(gid, ebsdlib::Ang::PatternWidth, value);
    EbsdHeaderEntry::Pointer p = m_HeaderMap[ebsdlib::Ang::PatternWidth];
    AngHeaderIntType::Pointer c = std::dynamic_pointer_cast<AngHeaderIntType>(p);
    c->setValue(value);
    m_PatternDims[1] = value;
  }

  // Read the Pattern Height - This may not exist
  value = 0;
  if(H5Lite::datasetExists(gid, ebsdlib::Ang::PatternHeight))
  {
    err = H5Lite::readScalarDataset(gid, ebsdlib::Ang::PatternHeight, value);
    EbsdHeaderEntry::Pointer p = m_HeaderMap[ebsdlib::Ang::PatternHeight];
    AngHeaderIntType::Pointer c = std::dynamic_pointer_cast<AngHeaderIntType>(p);
    c->setValue(value);
    m_PatternDims[0] = value;
  }
  HDF_ERROR_HANDLER_ON

  // Version 7/8
  ReadH5EbsdHeaderStringData<H5OIMReader, std::string, AngStringHeaderEntry>(this, ebsdlib::Ang::GridType, gid, m_HeaderMap);
  {
    AngStringHeaderEntry::Pointer strValuePtr = std::dynamic_pointer_cast<AngStringHeaderEntry>(m_HeaderMap[ebsdlib::Ang::GridType]);
    setGrid(strValuePtr->getValue());
  }

  // Version 7 Only
  if(m_OIMVersion.find(ebsdlib::H5OIM::OIMAnalysisVersion7) != std::string::npos)
  {
    ReadH5EbsdHeaderStringData<H5OIMReader, std::string, AngStringHeaderEntry>(this, ebsdlib::Ang::Operator, gid, m_HeaderMap);
    ReadH5EbsdHeaderStringData<H5OIMReader, std::string, AngStringHeaderEntry>(this, ebsdlib::Ang::SampleID, gid, m_HeaderMap);
    ReadH5EbsdHeaderStringData<H5OIMReader, std::string, AngStringHeaderEntry>(this, ebsdlib::Ang::ScanID, gid, m_HeaderMap);
  }

  hid_t phasesGid = H5Gopen(gid, ebsdlib::H5OIM::Phase.c_str(), H5P_DEFAULT);
  if(phasesGid < 0)
  {
    setErrorCode(-90007);
    setErrorMessage("H5OIMReader Error: Could not open Header/Phase HDF Group.");
    H5Gclose(gid);
    return getErrorCode();
  }
  sentinel.addGroupId(phasesGid);

  std::list<std::string> names;
  err = H5Utilities::getGroupObjects(phasesGid, H5Utilities::CustomHDFDataTypes::Group, names);
  if(err < 0 || names.empty())
  {
    setErrorCode(-90009);
    setErrorMessage("H5OIMReader Error: There were no Phase groups present in the HDF5 file");
    H5Gclose(phasesGid);
    H5Gclose(gid);
    return getErrorCode();
  }
  // m_Phases.clear();
  std::vector<AngPhase::Pointer> phaseVector;

  for(const auto& phaseGroupName : names)
  {
    hid_t pid = H5Gopen(phasesGid, phaseGroupName.c_str(), H5P_DEFAULT);

    AngPhase::Pointer currentPhase = AngPhase::New();
    currentPhase->setPhaseIndex(std::stoi(phaseGroupName));
    READ_PHASE_STRING_DATA("H5OIMReader", pid, ebsdlib::Ang::MaterialName, MaterialName, currentPhase)
    READ_PHASE_STRING_DATA("H5OIMReader", pid, ebsdlib::Ang::Formula, Formula, currentPhase)
    // READ_PHASE_STRING_DATA("H5OIMReader", pid, ebsdlib::Ang::Info, Info, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, int32_t, ebsdlib::Ang::Symmetry, Symmetry, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, int32_t, ebsdlib::Ang::NumberFamilies, NumberFamilies, currentPhase)

    std::vector<float> fillerValues(6, 0.0);
    currentPhase->setLatticeConstants(fillerValues);
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantA, LatticeConstantA, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantB, LatticeConstantB, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantC, LatticeConstantC, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantAlpha, LatticeConstantAlpha, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantBeta, LatticeConstantBeta, currentPhase)
    READ_PHASE_HEADER_DATA("H5OIMReader", pid, float, ebsdlib::Ang::LatticeConstantGamma, LatticeConstantGamma, currentPhase)

    if(currentPhase->getNumberFamilies() > 0)
    {
      // hid_t hklGid = H5Gopen(pid, ebsdlib::Ang::HKLFamilies.c_str(), H5P_DEFAULT);
      // Only read the HKL Families if they are there. Trying to open the group will tell us if there
      // are any families to read

      err = readHKLFamilies(pid, currentPhase);
      if(getErrorCode() < 0)
      {
        err = H5Gclose(pid);
        return -1;
      }
    }
    /* The 'Categories' header may actually be missing from certain types of .ang files */
    if(H5Lite::datasetExists(pid, ebsdlib::Ang::Categories))
    {
      READ_PHASE_HEADER_ARRAY("H5OIMReader", pid, int, ebsdlib::Ang::Categories, Categories, currentPhase)
    }
    phaseVector.push_back(currentPhase);
    err = H5Gclose(pid);
  }

  setPhaseVector(phaseVector);

  std::string completeHeader;
  setOriginalHeader(completeHeader);

  return getErrorCode();
}

// -----------------------------------------------------------------------------
int H5OIMReader::readHKLFamilies(hid_t hklGid, const AngPhase::Pointer& phase)
{

  herr_t status = 1;
  // HKLFamily_t data;
  std::vector<HKLFamily_t> data;
  std::vector<HKLFamily::Pointer> families;

  // setup compound memory type
  hid_t memtype = H5Tcreate(H5T_COMPOUND, sizeof(HKLFamily_t));
  H5Tinsert(memtype, "H", HOFFSET(HKLFamily_t, h), H5T_NATIVE_INT);
  H5Tinsert(memtype, "K", HOFFSET(HKLFamily_t, k), H5T_NATIVE_INT);
  H5Tinsert(memtype, "L", HOFFSET(HKLFamily_t, l), H5T_NATIVE_INT);
  H5Tinsert(memtype, "Diffraction Intensity", HOFFSET(HKLFamily_t, diffractionIntensity), H5T_NATIVE_FLOAT);
  H5Tinsert(memtype, "Use in Indexing", HOFFSET(HKLFamily_t, s1), H5T_NATIVE_CHAR);
  H5Tinsert(memtype, "Show bands", HOFFSET(HKLFamily_t, s2), H5T_NATIVE_CHAR);

  // Create dataspace & dataset
  hid_t dataset = H5Dopen(hklGid, ebsdlib::Ang::HKL_Families.c_str(), H5P_DEFAULT);
  hid_t dataspace = H5Dget_space(dataset);
  int rank = H5Sget_simple_extent_ndims(dataspace);
  if(rank == 1)
  {
    hsize_t dimsFam[1];
    int nDims = H5Sget_simple_extent_dims(dataspace, dimsFam, nullptr);
    if(nDims > 0)
    {
      data.resize(dimsFam[0]);
      status = H5Dread(dataset, memtype, H5S_ALL, H5S_ALL, H5P_DEFAULT, (void*)(data.data()));
      if(status < 0)
      {
        setErrorCode(-90011);
        std::stringstream ss;
        ss << "H5OIMReader Error: Could not read the HKLFamily data";
        setErrorMessage(ss.str());
        return getErrorCode();
      }
    }
  }

  for(int i = 0; i < phase->getNumberFamilies(); ++i)
  {
    HKLFamily::Pointer f = HKLFamily::New();
    HKLFamily_t* ptr = data.data() + i;
    f->copyFromStruct(ptr);
    families.push_back(f);
  }

  //// close resources
  H5Tclose(memtype);
  H5Sclose(dataspace);
  H5Dclose(dataset);

  phase->setHKLFamilies(families);
  return status;
}

// -----------------------------------------------------------------------------
int H5OIMReader::readData(hid_t parId)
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

  size_t nColumns = getNumOddCols();
  size_t nRows = getNumRows();

  if(nRows < 1)
  {
    err = -200;
    setErrorMessage("H5OIMReader Error: The number of Rows was < 1.");
    setErrorCode(err);
    return err;
  }
  if(grid.find(ebsdlib::Ang::SquareGrid) == 0)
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
  else if(grid.find(ebsdlib::Ang::HexGrid) == 0)
  {
    setErrorCode(-90400);
    setErrorMessage("Ang Files with Hex Grids Are NOT currently supported. Please convert them to Square Grid files first");
    return -400;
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

  hid_t gid = H5Gopen(parId, ebsdlib::H5OIM::Data.c_str(), H5P_DEFAULT);
  if(gid < 0)
  {
    setErrorMessage("H5OIMReader Error: Could not open 'Data' Group");
    setErrorCode(-90012);
    return -90012;
  }
  // Closes the 'Data' group on every return path.
  const H5ScopedGroupSentinel groupSentinel(gid, false);

  setNumberOfElements(totalDataRows);

  if(m_ArrayNames.empty() && !m_ReadAllArrays)
  {
    err = -90013;
    setErrorMessage("H5OIMReader Error: ReadAllArrays was FALSE and no other arrays were requested to be read.");
    setErrorCode(err);
    return err;
  }

  // Release the arrays of any scan read before, so an array that this scan does not read stays nullptr.
  freePhi1Pointer();
  freePhiPointer();
  freePhi2Pointer();
  freeImageQualityPointer();
  freeConfidenceIndexPointer();
  freePhaseDataPointer();
  freeXPositionPointer();
  freeYPositionPointer();
  freeFitPointer();
  freeSEMSignalPointer();

  // Reads one array when the caller asked for it (or for all arrays). An array nobody asked for is skipped
  // whether or not the file holds it. The X and Y positions are always read, because readFile() uses them to
  // place every tuple on the raster grid.
  const auto readArray = [&](const std::string& name, DatasetPresence presence, auto setPointer) -> bool {
    const bool alwaysRead = name == ebsdlib::Ang::XPosition || name == ebsdlib::Ang::YPosition;
    if(!alwaysRead && !m_ReadAllArrays && m_ArrayNames.find(name) == m_ArrayNames.end())
    {
      return true;
    }
    return readH5DataArray(gid, m_HDF5Path, name, presence, totalDataRows, setPointer) >= 0;
  };

  // Some OIM exports, such as files written by third party tools, do not hold the 'Fit' and 'SEM Signal' arrays.
  bool allArraysRead = readArray(ebsdlib::Ang::Phi1, DatasetPresence::Required, [this](float* ptr) { setPhi1Pointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::Phi, DatasetPresence::Required, [this](float* ptr) { setPhiPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::Phi2, DatasetPresence::Required, [this](float* ptr) { setPhi2Pointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::IQ, DatasetPresence::Required, [this](float* ptr) { setImageQualityPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::CI, DatasetPresence::Required, [this](float* ptr) { setConfidenceIndexPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::Phase, DatasetPresence::Required, [this](int* ptr) { setPhaseDataPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::XPosition, DatasetPresence::Required, [this](float* ptr) { setXPositionPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::YPosition, DatasetPresence::Required, [this](float* ptr) { setYPositionPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::Fit, DatasetPresence::Optional, [this](float* ptr) { setFitPointer(ptr); });
  allArraysRead = allArraysRead && readArray(ebsdlib::Ang::SEMSignal, DatasetPresence::Optional, [this](float* ptr) { setSEMSignalPointer(ptr); });
  if(!allArraysRead)
  {
    return getErrorCode();
  }

  // The pattern data is optional: it is read only when it was requested and the file holds it.
  if(m_ReadPatternData && H5Lite::datasetExists(gid, ebsdlib::Ang::PatternData))
  {
    H5T_class_t typeClass = H5T_NO_CLASS;
    std::vector<hsize_t> dims;
    size_t typeSize = 0;
    const herr_t infoErr = H5Lite::getDatasetInfo(gid, ebsdlib::Ang::PatternData, dims, typeClass, typeSize);

    // The pattern dataset must hold one 2D pattern of integer pixels for each scan point.
    int patternErr = 0;
    std::stringstream patternMsg;
    patternMsg << getNameOfClass() << " Error: The '" << ebsdlib::Ang::PatternData << "' dataset of scan '" << m_HDF5Path << "' in file '" << getFileName() << "'";
    if(infoErr < 0)
    {
      patternErr = -90433;
      patternMsg << " could not be read.";
    }
    else if(dims.size() != 3)
    {
      patternErr = -90430;
      patternMsg << " has " << dims.size() << " dimensions but 3 (points x pattern height x pattern width) are required.";
    }
    else if(dims[0] != totalDataRows)
    {
      patternErr = -90431;
      patternMsg << " holds " << dims[0] << " patterns but the scan has " << totalDataRows << " points (" << nColumns << " x " << nRows << ").";
    }
    else if(typeClass != H5T_INTEGER)
    {
      patternErr = -90432;
      patternMsg << " does not hold integer pixel values.";
    }
    if(patternErr < 0)
    {
      setErrorCode(patternErr);
      setErrorMessage(patternMsg.str());
      return getErrorCode();
    }

    const size_t numPatternElements = std::accumulate(dims.cbegin(), dims.cend(), static_cast<size_t>(1), std::multiplies<>());
    m_PatternDims[0] = static_cast<int>(dims[1]);
    m_PatternDims[1] = static_cast<int>(dims[2]);

    m_PatternData = this->allocateArray<uint8_t>(numPatternElements);
    // The reader allocated this buffer, so it frees it, even after a caller took the buffer of an earlier read.
    m_PatternDataCleanup = true;
    if(H5Lite::readPointerDataset(gid, ebsdlib::Ang::PatternData, m_PatternData) < 0)
    {
      this->deallocateArrayData<uint8_t>(m_PatternData);
      patternMsg << " could not be read.";
      setErrorCode(-90433);
      setErrorMessage(patternMsg.str());
      return getErrorCode();
    }
  }

  return 0;
}

// -----------------------------------------------------------------------------
void H5OIMReader::setArraysToRead(const std::set<std::string>& names)
{
  m_ArrayNames = names;
}

// -----------------------------------------------------------------------------
void H5OIMReader::readAllArrays(bool b)
{
  m_ReadAllArrays = b;
}

// -----------------------------------------------------------------------------
H5OIMReader::Pointer H5OIMReader::NullPointer()
{
  return Pointer(static_cast<Self*>(nullptr));
}

// -----------------------------------------------------------------------------
void H5OIMReader::setHDF5Path(const std::string& value)
{
  m_HDF5Path = value;
}

// -----------------------------------------------------------------------------
std::string H5OIMReader::getHDF5Path() const
{
  return m_HDF5Path;
}

// -----------------------------------------------------------------------------
std::string H5OIMReader::getNameOfClass() const
{
  return std::string("H5OIMReader");
}

// -----------------------------------------------------------------------------
std::string H5OIMReader::ClassName()
{
  return std::string("H5OIMReader");
}
