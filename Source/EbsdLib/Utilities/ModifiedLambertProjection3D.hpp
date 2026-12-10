/* ============================================================================
 * Copyright (c) 2015 BlueQuartz Software, LLC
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
#pragma once

#include <algorithm>
#include <cassert>
#include <limits>

#include "EbsdLib/Core/EbsdLibConstants.h"
#include "EbsdLib/Core/EbsdSetGetMacros.h"
#include "EbsdLib/EbsdLib.h"
#include "EbsdLib/Math/ArrayHelpers.hpp"

namespace LPs = ebsdlib::LambertParametersType;

namespace ebsdlib
{
/**
 * @brief The ModifiedLambertProjection3D class provides methods to convert between
 * a 3D Lambert Cube and a Sphere (XYZ) coordinates.
 */
template <typename T, typename K>
class ModifiedLambertProjection3D
{
public:
  using Self = ModifiedLambertProjection3D<T, K>;
  using Pointer = std::shared_ptr<Self>;
  using ConstPointer = std::shared_ptr<const Self>;
  using WeakPointer = std::weak_ptr<Self>;
  using ConstWeakPointer = std::weak_ptr<const Self>;
  static Pointer NullPointer()
  {
    return Pointer(static_cast<Self*>(nullptr));
  }

  /**
   * @brief Returns the name of the class for AbstractMessage
   */
  std::string getNameOfClass() const
  {
    return std::string("ModifiedLambertProjection3D<T, K>");
  }
  /**
   * @brief Returns the name of the class for AbstractMessage
   */
  static std::string ClassName()
  {
    return std::string("ModifiedLambertProjection3D<T, K>");
  }

  static Pointer New()
  {
    Pointer sharedPtr(new(Self));
    return sharedPtr;
  }

  virtual ~ModifiedLambertProjection3D();

  using OMHelperType = ArrayHelpers<T, K>;

  /**
   * @brief GetPyramid
   * @param xyz
   * @return
   */
  static int GetPyramid(const T& xyz)
  {
    if((fabs(xyz[0]) <= xyz[2]) && (fabs(xyz[1]) <= xyz[2]))
    {
      return 1; // pyramid 1
    }
    if((fabs(xyz[0]) <= -xyz[2]) && (fabs(xyz[1]) <= -xyz[2]))
    {
      return 2; // pyramid 2
    }

    if((fabs(xyz[2]) <= xyz[0]) && (fabs(xyz[1]) <= xyz[0]))
    {
      return 3; // pyramid 3
    }

    if((fabs(xyz[2]) <= -xyz[0]) && (fabs(xyz[1]) <= -xyz[0]))
    {
      return 4; // pyramid 4
    }

    if((fabs(xyz[0]) <= xyz[1]) && (fabs(xyz[2]) <= xyz[1]))
    {
      return 5; // pyramid 5
    }

    if((fabs(xyz[0]) <= -xyz[1]) && (fabs(xyz[2]) <= -xyz[1]))
    {
      return 6; // pyramid 6
    }

    assert(false);

    return 0; // THIS HAD BETTER NOT HAPPEN!!
  }

  /**
   * @brief Returns how far a point may lie past the surface of the ball or a face of the cube
   * and still be accepted.
   *
   * The surface of the ball and the faces of the cube hold the rotations by pi, and rounding can
   * put such a point slightly outside. The tolerance is 1e-8, or 16 rounding steps of K when K
   * has less precision than that (float).
   */
  static double edgeTolerance()
  {
    return std::max(1.0E-8, 16.0 * static_cast<double>(std::numeric_limits<K>::epsilon()));
  }

  /**
   * @brief LambertCubeToBall Converts a 3D Cube Coordinate to a 3D Sphere
   * coordinate.
   * @param xyzin
   * @param ierr
   * @return
   */
  static T LambertCubeToBall(const T& xyzin, int& ierr)
  {
    T XYZ(3), sXYZ(3), LamXYZ(3);
    K T1, T2, c, s, q;
    int p = 0;
    T res(3);

    ierr = 0;
    if(OMHelperType::maxval(OMHelperType::absValue(xyzin)) > ((LPs::ap / 2.0) + edgeTolerance()))
    {
      OMHelperType::splat(res, 0.0);
      ierr = -1;
      return res;
    }

    // determine which pyramid pair the point lies in and copy coordinates in correct order (see paper)
    p = ModifiedLambertProjection3D<T, K>::GetPyramid(xyzin);

    switch(p)
    {
    case 1:
    case 2:
      sXYZ = xyzin;
      break;
    case 3:
    case 4:
      sXYZ[0] = xyzin[1];
      sXYZ[1] = xyzin[2];
      sXYZ[2] = xyzin[0];
      break;
    case 5:
    case 6:
      sXYZ[0] = xyzin[2];
      sXYZ[1] = xyzin[0];
      sXYZ[2] = xyzin[1];
      break;
    default:
      assert(false);
      break;
    }

    // scale by grid parameter ratio sc
    OMHelperType::scalarMultiply(sXYZ, LPs::sc);
    XYZ = sXYZ;
    // transform to the sphere grid via the curved square, and intercept the zero point
    if(OMHelperType::maxval(OMHelperType::absValue(XYZ)) == 0.0)
    {
      OMHelperType::splat(LamXYZ, 0.0);
    }
    else
    {
      T temp(2);
      temp[0] = XYZ[0];
      temp[1] = XYZ[1];
      // intercept all the points along the z-axis
      if(OMHelperType::maxval(OMHelperType::absValue(temp)) == 0.0)
      {
        LamXYZ[0] = 0.0;
        LamXYZ[1] = 0.0;
        LamXYZ[2] = LPs::pref * XYZ[2];
      }
      else
      { // this is a general grid point
        if(fabs(XYZ[1]) <= fabs(XYZ[0]))
        {
          q = LPs::pi12 * XYZ[1] / XYZ[0];
          c = cos(q);
          s = sin(q);
          q = LPs::prek * XYZ[0] / sqrt(LPs::r2 - c);
          T1 = (LPs::r2 * c - 1.0) * q;
          T2 = LPs::r2 * s * q;
        }
        else
        {
          q = LPs::pi12 * XYZ[0] / XYZ[1];
          c = cos(q);
          s = sin(q);
          q = LPs::prek * XYZ[1] / sqrt(LPs::r2 - c);
          T1 = LPs::r2 * s * q;
          T2 = (LPs::r2 * c - 1.0) * q;
        }

        // transform to sphere grid (inverse Lambert)
        // [note that there is no need to worry about dividing by zero, since XYZ[2] can not become zero]
        c = T1 * T1 + T2 * T2;
        s = M_PI * c / (24.0 * XYZ[2] * XYZ[2]);
        c = LPs::sPi * c / LPs::r24 / XYZ[2];
        q = sqrt(1.0 - s);

        LamXYZ[0] = T1 * q;
        LamXYZ[1] = T2 * q;
        LamXYZ[2] = LPs::pref * XYZ[2] - c;
      }
    }

    // reverst the coordinates back to the regular order according to the original pyramid number
    switch(p)
    {
    case 1:
    case 2:
      res = LamXYZ;
      break;
    case 3:
    case 4:
      res[0] = LamXYZ[2];
      res[1] = LamXYZ[0];
      res[2] = LamXYZ[1];
      break;
    case 5:
    case 6:
      res[0] = LamXYZ[1];
      res[1] = LamXYZ[2];
      res[2] = LamXYZ[0];
      break;
    default:
      assert(false);
      break;
    }
    return res;
  }

  /**
   * @brief Converts a point in the homochoric ball to the matching point in the cubochoric cube.
   *
   * The ball has radius R1. Its surface holds the rotations by pi, and rounding can put such a
   * point slightly outside it. A point within edgeTolerance() of the surface is moved back
   * onto the surface. This loses nothing, because opposite points on the surface are the same
   * rotation. LambertCubeToBall allows the same tolerance at the faces of the cube.
   * @param xyzIn The homochoric coordinates.
   * @param ierr Set to 0 on success, or to -1 when the point lies outside the ball.
   * @return The cubochoric coordinates, or (0, 0, 0) when the point lies outside the ball.
   */
  static T LambertBallToCube(const T& xyzIn, int& ierr)
  {
    K rs;
    T xyz(xyzIn);
    T xyz3(3), xyz2(3), xyz1(3);
    K qxy, q2xy, sq2xy, q, ac, T1inv, T2inv, sx, sy, qx2y, sqx2y, tt;
    int p = 0;
    T res(3);

    ierr = 0;

    rs = sqrt(OMHelperType::sumofSquares(xyz));
    if(rs > LPs::R1 + edgeTolerance())
    {
      OMHelperType::splat(res, 0.0);
      ierr = -1;
      return res;
    }
    if(rs > LPs::R1)
    {
      OMHelperType::scalarMultiply(xyz, static_cast<K>(LPs::R1 / rs));
      rs = static_cast<K>(LPs::R1);
    }

    if(OMHelperType::maxval(OMHelperType::absValue(xyz)) == 0.0)
    {
      OMHelperType::splat(res, 0.0);
      return res;
    }

    // determine pyramid
    p = ModifiedLambertProjection3D<T, K>::GetPyramid(xyz);

    switch(p)
    {
    case 1:
    case 2:
      xyz3 = xyz;
      break;
    case 3:
    case 4:
      xyz3[0] = xyz[1];
      xyz3[1] = xyz[2];
      xyz3[2] = xyz[0];
      break;
    case 5:
    case 6:
      xyz3[0] = xyz[2];
      xyz3[1] = xyz[0];
      xyz3[2] = xyz[1];
      break;

    default:
      break;
    }

    // inverse M_3
    q = static_cast<K>(std::sqrt(2.0 * rs / (rs + std::fabs(xyz3[2]))));
    xyz2[0] = xyz3[0] * q;
    xyz2[1] = xyz3[1] * q;
    xyz2[2] = static_cast<K>((std::fabs(xyz3[2]) / xyz3[2]) * rs / LPs::pref);

    // inverse M_2
    qxy = xyz2[0] * xyz2[0] + xyz2[1] * xyz2[1];
    sx = 1.0;
    if(xyz2[0] != 0.0)
      sx = std::fabs(xyz2[0]) / xyz2[0];
    sy = 1.0;
    if(xyz2[1] != 0.0)
      sy = std::fabs(xyz2[1]) / xyz2[1];

    if(qxy != 0.0)
    {
      if(std::fabs(xyz2[1]) <= std::fabs(xyz2[0]))
      {
        q2xy = qxy + xyz2[0] * xyz2[0];
        sq2xy = sqrt(q2xy);
        q = static_cast<K>((LPs::beta / LPs::r2 / LPs::R1) * std::sqrt(q2xy * qxy / (q2xy - std::fabs(xyz2[0]) * sq2xy)));
        tt = static_cast<K>((xyz2[1] * xyz2[1] + std::fabs(xyz2[0]) * sq2xy) / LPs::r2 / qxy);
        if(tt > 1.0)
          tt = 1.0;
        if(tt < -1.0)
          tt = -1.0;
        ac = std::acos(tt);
        T1inv = q * sx;
        T2inv = static_cast<K>(q * sy * ac / LPs::pi12);
      }
      else
      {
        qx2y = qxy + xyz2[1] * xyz2[1];
        sqx2y = std::sqrt(qx2y);
        q = static_cast<K>((LPs::beta / LPs::r2 / LPs::R1) * std::sqrt(qx2y * qxy / (qx2y - std::fabs(xyz2[1]) * sqx2y)));
        tt = static_cast<K>((xyz2[0] * xyz2[0] + std::fabs(xyz2[1]) * sqx2y) / LPs::r2 / qxy);
        if(tt > 1.0)
          tt = 1.0;
        if(tt < -1.0)
          tt = -1.0;
        ac = std::acos(tt);
        T1inv = static_cast<K>(q * sx * ac / LPs::pi12);
        T2inv = q * sy;
      }
    }
    else
    {
      T1inv = 0.0;
      T2inv = 0.0;
    }
    xyz1[0] = T1inv;
    xyz1[1] = T2inv;
    xyz1[2] = xyz2[2];

    // inverse M_1
    OMHelperType::scalarDivide(xyz1, static_cast<K>(LPs::sc));

    // reverse the coordinates back to the regular order according to the original pyramid number
    switch(p)
    {
    case 1:
    case 2:
      res = xyz1;
      break;
    case 3:
    case 4:
      res[0] = xyz1[2];
      res[1] = xyz1[0];
      res[2] = xyz1[1];
      break;
    case 5:
    case 6:
      res[0] = xyz1[1];
      res[1] = xyz1[2];
      res[2] = xyz1[0];
      break;

    default:
      break;
    }
    return res;
  }

protected:
  ModifiedLambertProjection3D();

private:
  ModifiedLambertProjection3D(const ModifiedLambertProjection3D&); // Copy Constructor Not Implemented
  void operator=(const ModifiedLambertProjection3D&);              // Move assignment Not Implemented
};
} // namespace ebsdlib
