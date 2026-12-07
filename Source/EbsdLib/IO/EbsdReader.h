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

#pragma once

#include <functional>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "EbsdLib/Core/EbsdLibConstants.h"
#include "EbsdLib/Core/EbsdSetGetMacros.h"
#include "EbsdLib/EbsdLib.h"
#include "EbsdLib/IO/EbsdHeaderEntry.h"

#ifdef EbsdLib_ENABLE_HDF5
#include "H5Support/H5Lite.h"
using namespace H5Support;
#endif

namespace ebsdlib
{
namespace ebsd_reader_detail
{
/**
 * @brief Gives the element type of a lambda that takes one pointer, such as `[this](float* ptr) { ... }`.
 */
template <typename CallableType>
struct PointerSetterTraits : PointerSetterTraits<decltype(&CallableType::operator())>
{
};

template <typename ClassType, typename T>
struct PointerSetterTraits<void (ClassType::*)(T*) const>
{
  using ValueType = T;
};
} // namespace ebsd_reader_detail

/**
 * @class EbsdReader EbsdReader.h EbsdLib/EbsdReader.h
 * @brief This class is the super class to read an Ebsd data file. This class is
 * meant to be subclassed for each manufacturer so that custom readers and parsers
 * can be written for those data files. The current subclasses are for TSL (.ang)
 * and HKL (.ctf) data files and their HDF5 versions also.
 *
 *
 * @date Aug 24, 2011
 * @version 1.0
 */
class EbsdLib_EXPORT EbsdReader
{
public:
  EbsdReader();
  /**
   * @brief Returns the name of the class for EbsdReader
   */
  virtual std::string getNameOfClass() const;
  /**
   * @brief Returns the name of the class for EbsdReader
   */
  static std::string ClassName();

  virtual ~EbsdReader();

  /**
   * @brief These get filled out if there are errors. Negative values are error codes
   */
  EBSD_INSTANCE_PROPERTY(int, ErrorCode)

  /**
   * @brief Setter property for ErrorMessage
   */
  void setErrorMessage(const std::string& value);
  /**
   * @brief Getter property for ErrorMessage
   * @return Value of ErrorMessage
   */
  std::string getErrorMessage() const;

  using TransformationType = std::array<float, 3>;

  /** @brief Allow the user to set the origin of the scan */
  EBSD_INSTANCE_PROPERTY(uint32_t, UserZDir)
  EBSD_INSTANCE_PROPERTY(float, SampleTransformationAngle)
  EBSD_INSTANCE_PROPERTY(TransformationType, SampleTransformationAxis)
  EBSD_INSTANCE_PROPERTY(float, EulerTransformationAngle)
  EBSD_INSTANCE_PROPERTY(TransformationType, EulerTransformationAxis)

  /** @brief Sets the file name of the ebsd file to be read */
  /**
   * @brief Setter property for FileName
   */
  void setFileName(const std::string& value);
  /**
   * @brief Getter property for FileName
   * @return Value of FileName
   */
  std::string getFileName() const;

  /** @brief The Number of Columns of Data in the Ebsd Data file */
  EBSD_INSTANCE_PROPERTY(int, NumFeatures)

  /** @brief The unchanged header from the data file */
  /**
   * @brief Setter property for OriginalHeader
   */
  void setOriginalHeader(const std::string& value);
  /**
   * @brief Getter property for OriginalHeader
   * @return Value of OriginalHeader
   */
  std::string getOriginalHeader() const;

  /**
   * @brief Appends text to the current Original Header Text
   * @param more The text to be appended
   */
  void appendOriginalHeader(const std::string& more);

  /* These variables pertain to the memory that this class or subclass will allocate
   * for the various columns of data and how that memory is managed.
   */
  /** @brief Will this class be responsible for deallocating the memory for the data arrays */
  EBSD_INSTANCE_PROPERTY(bool, ManageMemory)
  /** @brief Has the complete header been read */
  EBSD_INSTANCE_PROPERTY(bool, HeaderIsComplete)
  /** @brief The number of elements in a column of data. This should be rows * columns */
  EBSD_INSTANCE_PROPERTY(size_t, NumberOfElements)

  /*
   * Different manufacturers call this value different thingsl. TSL = NumRows | NumCols,
   * HKL=XCells. These methods should be implemented by subclasses to return the proper value.
   */

  /**
   * @brief Returns the X Dimension of the data. This method is pure virtual
   * and should be implemented by subclasses.
   */
  virtual int getXDimension() = 0;
  /**
   * @brief Sets the X Dimension of the data. This method is pure virtual
   * and should be implemented by subclasses.
   */
  virtual void setXDimension(int xdim) = 0;
  /**
   * @brief Returns the Y Dimension of the data. This method is pure virtual
   * and should be implemented by subclasses.
   */
  virtual int getYDimension() = 0;
  /**
   * @brief Sets the Y Dimension of the data. This method is pure virtual
   * and should be implemented by subclasses.
   */
  virtual void setYDimension(int ydim) = 0;

  /**
   * @brief Returns the pointer to the data for a given feature
   * @param featureName The name of the feature to return the pointer to.
   */
  virtual void* getPointerByName(const std::string& featureName) = 0;

  /**
   * @brief Returns an enumeration value that depicts the numerical
   * primitive type that the data is stored as (Int, Float, etc).
   * @param featureName The name of the feature.
   */
  virtual ebsdlib::NumericTypes::Type getPointerType(const std::string& featureName) = 0;

  /**
   * @brief freePointerByName
   * @param featureName
   */
  //  virtual void freePointerByName(const std::string& featureName) = 0;

  /**
   * @brief Reads the complete EBSD data file storing all columns of data and the
   * header values in memory
   * @return 0 or positive value on success
   */
  virtual int readFile() = 0;

  /**
   * @brief Reads ONLY the header portion of the EBSD Data file.
   * @return 0 or positive value on success
   */
  virtual int readHeaderOnly() = 0;

  /**
   * @brief Allocats a contiguous chunk of memory to store values from the .ang file
   * @param numberOfElements The number of elements in the Array. This method can
   * also optionally produce SSE aligned memory for use with SSE intrinsics
   * @return Pointer to allocated memory
   */
  template <typename T>
  T* allocateArray(size_t numberOfElements)
  {
    T* m_buffer = new T[numberOfElements]();
    return m_buffer;
  }

  /**
   * @brief Deallocates memory that has been previously allocated. This will set the
   * value of the pointer passed in as the argument to nullptr.
   * @param ptr The pointer to be freed.
   */
  template <typename T>
  void deallocateArrayData(T*& ptr)
  {
    if(ptr != nullptr && this->m_ManageMemory)
    {
      delete[](ptr);
      ptr = nullptr;
    }
  }

#ifdef EbsdLib_ENABLE_HDF5

  /**
   * @brief
   */
  template <typename ClassType, typename T, typename HeaderEntryClass>
  int ReadH5EbsdHeaderData(ClassType* c, const std::string& key, hid_t gid, std::map<std::string, EbsdHeaderEntry::Pointer>& headerMap)
  {
    T t;
    herr_t err = H5Lite::readScalarDataset(gid, key, t);
    if(err < 0)
    {
      std::stringstream ss;
      ss << c->getNameOfClass() << ": The header value for '" << key << "' was not found in the HDF5 file. Was this header originally found in the files that were imported into this H5EBSD File?";
      c->setErrorCode(-90001);
      c->setErrorMessage(ss.str());
      setErrorCode(err);
      return err;
    }
    EbsdHeaderEntry::Pointer p = headerMap[key];
    typename HeaderEntryClass::Pointer hec = std::dynamic_pointer_cast<HeaderEntryClass>(p);
    hec->setValue(t);
    return 0;
  }

  /**
   * @brief
   */
  template <typename ClassType, typename T, typename HeaderEntryClass>
  int ReadH5EbsdHeaderStringData(ClassType* c, const std::string& key, hid_t gid, std::map<std::string, EbsdHeaderEntry::Pointer>& headerMap)
  {

    T t;
    herr_t err = H5Lite::readStringDataset(gid, key, t);
    if(err < 0)
    {
      std::stringstream ss;
      ss << c->getNameOfClass() << ": The header value for '" << key << "' was not found in the HDF5 file. Was this header originally found in the files that were imported into this H5EBSD File?";
      c->setErrorCode(-90002);
      c->setErrorMessage(ss.str());
      setErrorCode(err);
      return err;
    }

    EbsdHeaderEntry::Pointer p = headerMap[key];
    typename HeaderEntryClass::Pointer hec = std::dynamic_pointer_cast<HeaderEntryClass>(p);
    hec->setValue(t);

    return 0;
  }

#endif

  std::map<std::string, EbsdHeaderEntry::Pointer>& getHeaderMap()
  {
    return m_HeaderMap;
  }

protected:
  std::map<std::string, EbsdHeaderEntry::Pointer> m_HeaderMap;

#ifdef EbsdLib_ENABLE_HDF5
  /**
   * @brief Says whether a scan's HDF5 file must hold a data array.
   */
  enum class DatasetPresence
  {
    Required, ///< A missing dataset is an error.
    Optional  ///< A missing dataset is skipped, and its array pointer stays nullptr.
  };

  /**
   * @brief Reads one data array of a scan from an HDF5 group into a new buffer and hands the buffer to the reader.
   *
   * The dataset must hold exactly one value per scan point. The values are converted to ValueType by HDF5.
   * @param gid The HDF5 group that holds the scan's data arrays.
   * @param scanName The scan's name or HDF5 path, used in error messages.
   * @param datasetName The name of the dataset in the group.
   * @param presence Whether the group must hold the dataset.
   * @param numElements The number of points in the scan.
   * @param setPointer A lambda that takes ownership of the buffer, for example `[this](float* ptr) { setPhi1Pointer(ptr); }`.
   * The type of its parameter sets the type of the buffer.
   * @return 0 when the array was read or an optional dataset is missing. Otherwise a negative error code, with the
   * error code and message of this reader set.
   */
  template <typename SetPointerType>
  int readH5DataArray(hid_t gid, const std::string& scanName, const std::string& datasetName, DatasetPresence presence, size_t numElements, SetPointerType&& setPointer)
  {
    using ValueType = typename ebsd_reader_detail::PointerSetterTraits<std::decay_t<SetPointerType>>::ValueType;
    const auto setDatasetError = [&](int code, const std::string& problem) {
      std::stringstream ss;
      ss << getNameOfClass() << " Error: The '" << datasetName << "' dataset of scan '" << scanName << "' in file '" << getFileName() << "' " << problem;
      setErrorCode(code);
      setErrorMessage(ss.str());
      return code;
    };

    if(!H5Lite::datasetExists(gid, datasetName))
    {
      if(presence == DatasetPresence::Optional)
      {
        return 0;
      }
      return setDatasetError(-90021, "is missing, but the reader requires it.");
    }

    std::vector<hsize_t> dims;
    H5T_class_t typeClass = H5T_NO_CLASS;
    size_t typeSize = 0;
    if(H5Lite::getDatasetInfo(gid, datasetName, dims, typeClass, typeSize) < 0)
    {
      return setDatasetError(-90020, "could not be read.");
    }
    // The read below fills the whole buffer from the whole dataset, so the two sizes must match.
    const size_t numValues = std::accumulate(dims.cbegin(), dims.cend(), static_cast<size_t>(1), std::multiplies<>());
    if(numValues != numElements)
    {
      return setDatasetError(-90023, "holds " + std::to_string(numValues) + " values but the scan has " + std::to_string(numElements) + " points.");
    }

    ValueType* data = allocateArray<ValueType>(numElements);
    if(H5Lite::readPointerDataset(gid, datasetName, data) < 0)
    {
      // This buffer was never handed out, so free it even when the reader does not manage its memory.
      delete[] data;
      return setDatasetError(-90020, "could not be read.");
    }
    setPointer(data);
    return 0;
  }
#endif

public:
  EbsdReader(const EbsdReader&) = delete;            // Copy Constructor Not Implemented
  EbsdReader(EbsdReader&&) = delete;                 // Move Constructor Not Implemented
  EbsdReader& operator=(const EbsdReader&) = delete; // Copy Assignment Not Implemented
  EbsdReader& operator=(EbsdReader&&) = delete;      // Move Assignment Not Implemented

private:
  std::string m_ErrorMessage = {};
  std::string m_FileName = {};
  std::string m_OriginalHeader = {};
};
} // namespace ebsdlib
