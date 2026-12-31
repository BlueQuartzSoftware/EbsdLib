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
#include <catch2/catch.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <type_traits>
#include <vector>

#include "EbsdLib/Core/EbsdMacros.h"
#include "EbsdLib/LaueOps/CubicLowOps.h"
#include "EbsdLib/LaueOps/CubicOps.h"
#include "EbsdLib/LaueOps/HexagonalLowOps.h"
#include "EbsdLib/LaueOps/HexagonalOps.h"
#include "EbsdLib/LaueOps/MonoclinicOps.h"
#include "EbsdLib/LaueOps/OrthoRhombicOps.h"
#include "EbsdLib/LaueOps/TetragonalLowOps.h"
#include "EbsdLib/LaueOps/TetragonalOps.h"
#include "EbsdLib/LaueOps/TriclinicOps.h"
#include "EbsdLib/LaueOps/TrigonalLowOps.h"
#include "EbsdLib/LaueOps/TrigonalOps.h"
#include "EbsdLib/Math/Matrix3X3.hpp"
#include "EbsdLib/Texture/StatsGen.hpp"
#include "EbsdLib/Texture/Texture.hpp"

#include "UnitTestSupport.hpp"

#include "EbsdLib/Test/EbsdLibTestFileLocations.h"

using namespace ebsdlib;
#if 0
template <class LaueOps>
void TestTextureMdf()
{
  LaueOps ops;
  std::cout << "======================================================" << std::endl;
  std::cout << ops.getNameOfClass() << " MDF Plot Values" << std::endl;

  int size = 10000;


  // Calculate the ODF Data
  using OdfValueType = double;
  using OdfContainerType = std::vector<OdfValueType>;

  std::cout << "   Generating ODF....." << std::endl;
  const Texture::ODFTableEntries odfTableEntries;

  OdfContainerType odf = Texture::CalculateODFData<OdfValueType, LaueOps, OdfContainerType>(odfTableEntries, true);

  // Allocate a new vector to hold the mdf data
  std::vector<float> mdf;
  int32_t err = 0;
  std::cout << "   Generating MDF....." << std::endl;
  try
  {
    // Calculate the MDF Data using the ODF data and the rows from the MDF Table model
    Texture::CalculateMDFData<float, LaueOps, std::vector<float>>(angles, axes, weights, odf, mdf, static_cast<size_t>(angles.size()));
    // Now generate the actual XY point data that gets plotted.
    // These are the output vectors

    int npoints = 36;
    std::vector<float> x(npoints);
    std::vector<float> y(npoints);
    std::cout << "   Generating MDF Plot Data....." << std::endl;

    err = StatsGen::GenMDFPlotData<float, LaueOps, std::vector<float>>(mdf, x, y, size);
    if(err < 0)
    {
      std::cout << "Error Generating MDF Plot Values" << std::endl;
      return;
    }
    std::cout << "    npoints: " << x.size() << std::endl;
    for(size_t i = 0; i < x.size(); i++)
    {
      std::cout << i << ": " << x[i] << ", " << y[i] << std::endl;
    }
  } catch([[maybe_unused]] const ebsdlib::method_not_implemented& exception)
  {
    std::cout << "   MDF Plot Values NOT implemented" << std::endl;
  }
}

TEST_CASE("ebsdlib::TextureTest::TestMdfGeneration", "[EbsdLib][TextureTest]")
{
  TestTextureMdf<CubicLowOps>();
  TestTextureMdf<CubicOps>();
  TestTextureMdf<HexagonalLowOps>();
  TestTextureMdf<HexagonalOps>();
  TestTextureMdf<TetragonalLowOps>();
  TestTextureMdf<TetragonalOps>();
  TestTextureMdf<TrigonalLowOps>();
  TestTextureMdf<TrigonalOps>();

  try
  {
    TestTextureMdf<TriclinicOps>();
  } catch(std::runtime_error e)
  {
  }
  try
  {
    TestTextureMdf<MonoclinicOps>();
  } catch(std::runtime_error e)
  {
  }
  try
  {
    TestTextureMdf<OrthoRhombicOps>();
  } catch(std::runtime_error e)
  {
  }
}

template <class LaueOps>
void TestTextureOdf()
{
  std::vector<float> e1s;
  std::vector<float> e2s;
  std::vector<float> e3s;
  std::vector<float> weights;
  std::vector<float> sigmas;
  std::vector<float> odf;

  LaueOps ops;
  size_t numEntries = e1s.size();
  Texture::CalculateODFData<float, LaueOps, std::vector<float>>(e1s, e2s, e3s, weights, sigmas, true, odf, numEntries);
}

TEST_CASE("ebsdlib::TextureTest::TestOdfGeneration", "[EbsdLib][TextureTest]")
{
  TestTextureOdf<CubicLowOps>();
  TestTextureOdf<CubicOps>();
  TestTextureOdf<HexagonalLowOps>();
  TestTextureOdf<HexagonalOps>();
  TestTextureOdf<MonoclinicOps>();
  TestTextureOdf<OrthoRhombicOps>();
  TestTextureOdf<TetragonalLowOps>();
  TestTextureOdf<TetragonalOps>();
  TestTextureOdf<TriclinicOps>();
  TestTextureOdf<TrigonalLowOps>();
  TestTextureOdf<TrigonalOps>();
}

TEST_CASE("ebsdlib::TextureTest::TestMatrix3X3", "[EbsdLib][TextureTest]")
{
  ebsdlib::Matrix3X3F matrix(1.0f, 2.0f, 3.0, 4.0f, 5.0f, 6.0f, 7.0, 8.0f, 9.0f);
  matrix[0] = 10.0f;
  matrix.data()[0] = 12.0f;
  matrix = matrix * matrix;
  matrix = matrix.multiplyInPlace(matrix);
  matrix = matrix + matrix;
  matrix = matrix - matrix;
  matrix = matrix * 22.0f;

  matrix = matrix.transpose();
  matrix = matrix.invert();
  matrix = matrix.adjoint();
  matrix = matrix.cofactor();
  matrix = matrix.minors();
  float det = matrix.determinant();
  matrix = matrix.normalize();
  matrix = ebsdlib::Matrix3X3F::Identity();
}

TEST_CASE("ebsdlib::TextureTest::DirectStructureMatrix", "[EbsdLib][DirectStructureMatrix]")
{
  std::array<double, 6> latticeParameters = {0.5, 0.5, 1.0, 90.0, 90.0, 90.0};

  Matrix3X3<double> dsm = Matrix3X3<double>::DirectStructureMatrix(latticeParameters);

  Matrix3X1<double> latticePoint(0.0, 0.0, 1.0);
  auto cartesian = dsm * latticePoint;
  std::cout << cartesian << std::endl;

  latticePoint = Matrix3X1<double>(1.0, 0.0, 0.0);
  std::cout << dsm * latticePoint << std::endl;

  latticePoint = Matrix3X1<double>(0.0, 1.0, 0.0);
  std::cout << dsm * latticePoint << std::endl;

  latticePoint = Matrix3X1<double>(0.0, 0.0, 1.0);
  std::cout << dsm * latticePoint << std::endl;
}

#endif

namespace
{
constexpr float k_Sigma3Angle = 60.0f * ebsdlib::constants::k_PiOver180F;
constexpr std::array<float, 3> k_Sigma3Axis = {1.0f, 1.0f, 1.0f};

std::vector<float> createUniformCubicOdf()
{
  const Texture::ODFTableEntries entries;
  return Texture::CalculateODFData<float, CubicOps, std::vector<float>>(entries, true);
}

int sigma3MdfBin()
{
  CubicOps ops;
  RodriguesDType rod = AxisAngleDType(k_Sigma3Axis[0], k_Sigma3Axis[1], k_Sigma3Axis[2], k_Sigma3Angle).toRodrigues();
  rod = ops.getMDFFZRod(rod);
  return ops.getMisoBin(rod);
}

std::vector<float> calculateCubicMdf(const std::vector<float>& inputWeights)
{
  std::vector<float> angles(inputWeights.size(), k_Sigma3Angle);
  std::vector<float> axes(inputWeights.size() * 3);
  for(size_t index = 0; index < inputWeights.size(); index++)
  {
    axes[index * 3] = k_Sigma3Axis[0];
    axes[index * 3 + 1] = k_Sigma3Axis[1];
    axes[index * 3 + 2] = k_Sigma3Axis[2];
  }

  std::vector<float> weights = inputWeights;
  const std::vector<float> odf = createUniformCubicOdf();
  std::vector<float> mdf;
  Texture::CalculateMDFData<float, CubicOps>(angles, axes, weights, odf, mdf, angles.size());
  return mdf;
}

std::vector<float> calculateSeededCubicMdf(const std::vector<float>& inputWeights, uint64_t seed)
{
  std::vector<float> angles(inputWeights.size(), k_Sigma3Angle);
  std::vector<float> axes(inputWeights.size() * 3);
  for(size_t index = 0; index < inputWeights.size(); index++)
  {
    axes[index * 3] = k_Sigma3Axis[0];
    axes[index * 3 + 1] = k_Sigma3Axis[1];
    axes[index * 3 + 2] = k_Sigma3Axis[2];
  }

  std::vector<float> weights = inputWeights;
  const std::vector<float> odf = createUniformCubicOdf();
  std::vector<float> mdf;
  std::mt19937_64 generator(seed);
  Texture::CalculateMDFData<float, CubicOps>(angles, axes, weights, odf, mdf, angles.size(), generator);
  return mdf;
}

void requireBitwiseEqual(const std::vector<float>& first, const std::vector<float>& second)
{
  REQUIRE(first.size() == second.size());
  for(size_t index = 0; index < first.size(); index++)
  {
    CAPTURE(index);
    REQUIRE(std::bit_cast<uint32_t>(first[index]) == std::bit_cast<uint32_t>(second[index]));
  }
}

float sumMdf(const std::vector<float>& mdf)
{
  return std::accumulate(mdf.cbegin(), mdf.cend(), 0.0f);
}
} // namespace

TEST_CASE("ebsdlib::TextureTest::CalculateMDFData normalizes weighted targets", "[EbsdLib][TextureTest]")
{
  const int targetBin = sigma3MdfBin();

  SECTION("One row reserves half of a cubic MDF")
  {
    const std::vector<float> mdf = calculateCubicMdf({2916.0f});
    REQUIRE(mdf[targetBin] == Approx(0.5f).margin(1.0e-6f));
    REQUIRE(sumMdf(mdf) == Approx(1.0f).margin(1.0e-5f));
  }

  SECTION("An overflowing row clamps the reserved mass")
  {
    const std::vector<float> mdf = calculateCubicMdf({500000.0f});
    REQUIRE(mdf[targetBin] == Approx(1.0f).margin(1.0e-6f));
    REQUIRE(sumMdf(mdf) == Approx(1.0f).margin(1.0e-5f));
    REQUIRE(std::none_of(mdf.cbegin(), mdf.cend(), [](float value) { return value < 0.0f; }));
  }

  SECTION("Duplicate rows accumulate in the folded bin")
  {
    const std::vector<float> mdf = calculateCubicMdf({1458.0f, 1458.0f});
    REQUIRE(mdf[targetBin] == Approx(0.5f).margin(1.0e-6f));
    REQUIRE(sumMdf(mdf) == Approx(1.0f).margin(1.0e-5f));
  }

  SECTION("Empty weights produce a random normalized MDF")
  {
    const std::vector<float> mdf = calculateCubicMdf({});
    REQUIRE(sumMdf(mdf) == Approx(1.0f).margin(1.0e-5f));
  }
}

TEST_CASE("ebsdlib::TextureTest::CalculateMDFData seeded generator is reproducible", "[EbsdLib][TextureTest]")
{
  constexpr uint64_t k_Seed = 0x5EED1234ULL;

  SECTION("Empty weights")
  {
    const std::vector<float> first = calculateSeededCubicMdf({}, k_Seed);
    const std::vector<float> second = calculateSeededCubicMdf({}, k_Seed);
    requireBitwiseEqual(first, second);
    REQUIRE(sumMdf(first) == Approx(1.0f).margin(1.0e-5f));
  }

  SECTION("Weighted target")
  {
    const std::vector<float> first = calculateSeededCubicMdf({2916.0f}, k_Seed);
    const std::vector<float> second = calculateSeededCubicMdf({2916.0f}, k_Seed);
    requireBitwiseEqual(first, second);
    REQUIRE(sumMdf(first) == Approx(1.0f).margin(1.0e-5f));
  }

  SECTION("Legacy overload")
  {
    const std::vector<float> legacy = calculateCubicMdf({});
    REQUIRE_FALSE(legacy.empty());
    REQUIRE(sumMdf(legacy) == Approx(1.0f).margin(1.0e-5f));
  }

  SECTION("Seeded plot data")
  {
    std::vector<float> firstMdf = calculateSeededCubicMdf({}, k_Seed);
    std::vector<float> secondMdf = firstMdf;
    std::vector<float> firstAngles;
    std::vector<float> firstFrequencies;
    std::vector<float> secondAngles;
    std::vector<float> secondFrequencies;
    std::mt19937_64 firstGenerator(k_Seed);
    std::mt19937_64 secondGenerator(k_Seed);
    REQUIRE(StatsGen::GenMDFPlotData<float, CubicOps>(firstMdf, firstAngles, firstFrequencies, 100000, firstGenerator) == 0);
    REQUIRE(StatsGen::GenMDFPlotData<float, CubicOps>(secondMdf, secondAngles, secondFrequencies, 100000, secondGenerator) == 0);
    requireBitwiseEqual(firstAngles, secondAngles);
    requireBitwiseEqual(firstFrequencies, secondFrequencies);
  }
}

namespace
{
/**
 * @struct OdfGridFixture
 * @brief Independent grid dimensions and expected bin counts for one Laue class.
 */
struct OdfGridFixture
{
  const char* className;
  std::array<size_t, 3> bins;
  std::array<double, 3> halfWidths;
  int rotations;
  int limitDegrees;
};

const std::array<OdfGridFixture, 11> k_OdfGridFixtures = {{
    {"HexagonalOps", {36, 36, 12}, {0.75366927563336727, 0.75366927563336727, 0.26060550051600867}, 12, 30},
    {"CubicOps", {18, 18, 18}, {0.38867959478510306, 0.38867959478510306, 0.38867959478510306}, 24, 45},
    {"HexagonalLowOps", {72, 72, 12}, {1.3306700394914688, 1.3306700394914688, 0.26060550051600867}, 6, 30},
    {"CubicLowOps", {36, 36, 36}, {0.75366927563336727, 0.75366927563336727, 0.75366927563336727}, 12, 60},
    {"TriclinicOps", {72, 72, 72}, {1.3306700394914688, 1.3306700394914688, 1.3306700394914688}, 1, 90},
    {"MonoclinicOps", {72, 36, 72}, {1.3306700394914688, 0.75366927563336727, 1.3306700394914688}, 2, 90},
    {"OrthorhombicOps", {36, 36, 36}, {0.75366927563336727, 0.75366927563336727, 0.75366927563336727}, 4, 90},
    {"TetragonalLowOps", {72, 72, 18}, {1.3306700394914688, 1.3306700394914688, 0.75366927563336727}, 4, 45},
    {"TetragonalOps", {36, 36, 18}, {0.75366927563336727, 0.75366927563336727, 0.38867959478510306}, 8, 45},
    {"TrigonalLowOps", {72, 72, 24}, {1.3306700394914688, 1.3306700394914688, 0.51410390002343753}, 3, 60},
    {"TrigonalOps", {36, 36, 24}, {0.75366927563336727, 0.8159809447929894, 0.51410390002343753}, 6, 60},
}};
} // namespace

TEMPLATE_TEST_CASE("ebsdlib::TextureTest::FundamentalZoneVolumeAndSampling", "[EbsdLib][TextureTest][OdfFundamentalZone]", HexagonalOps, CubicOps, HexagonalLowOps, CubicLowOps, TriclinicOps,
                   MonoclinicOps, OrthoRhombicOps, TetragonalLowOps, TetragonalOps, TrigonalLowOps, TrigonalOps)
{
  struct GridProbe : TestType
  {
    using TestType::m_OdfDimInit;
  };
  GridProbe ops;
  const auto fixtureIter = std::find_if(k_OdfGridFixtures.begin(), k_OdfGridFixtures.end(), [&ops](const auto& fixture) { return fixture.className == ops.getNameOfClass(); });
  REQUIRE(fixtureIter != k_OdfGridFixtures.end());
  const auto& fixture = *fixtureIter;
  REQUIRE(ops.getOdfNumBins() == fixture.bins);
  CHECK(ops.odfBinFundamentalZoneFraction(-1) == 0.0);
  CHECK(ops.odfBinFundamentalZoneFraction(static_cast<int>(ops.getODFSize())) == 0.0);
  CHECK_FALSE(ops.isOdfBinReachable(-1));
  CHECK_FALSE(ops.isOdfBinReachable(static_cast<int>(ops.getODFSize())));

  double gridError = 0;
  for(size_t axis = 0; axis < 3; ++axis)
  {
    gridError = std::max(gridError, std::abs(ops.m_OdfDimInit[axis] - fixture.halfWidths[axis]));
  }
  CHECK(gridError < 1.e-14);
  const auto odf = Texture::CalculateODFData<double, TestType, std::vector<double>>({}, true);
  const auto floatOdf = Texture::CalculateODFData<float, TestType, std::vector<float>>({}, true);
  REQUIRE(odf.size() == ops.getODFSize());
  const double doubleSumError = std::abs(std::accumulate(odf.begin(), odf.end(), 0.0) - 1.0);
  const double floatSumError = std::abs(std::accumulate(floatOdf.begin(), floatOdf.end(), 0.0) - 1.0);
  CHECK(doubleSumError < 1.e-10);
  CHECK(floatSumError < 1.e-6);

  const auto textured = Texture::CalculateODFData<double, TestType, std::vector<double>>({{EulerDType(0, 0, 0), 8, 0}}, true);
  const int peak = static_cast<int>(fixture.bins[0] / 2 + fixture.bins[0] * (fixture.bins[1] / 2 + fixture.bins[1] * fixture.bins[2] / 2));
  double total = 0.0;
  double maxWeightError = 0.0;
  std::vector<double> fractions(odf.size());
  for(size_t i = 0; i < odf.size(); ++i)
  {
    const double fraction = ops.odfBinFundamentalZoneFraction(static_cast<int>(i));
    REQUIRE((fraction >= 0 && fraction <= 1));
    fractions[i] = fraction;
    total += fraction;
  }
  for(size_t i = 0; i < odf.size(); ++i)
  {
    const double weight = fractions[i] / total;
    maxWeightError = std::max(maxWeightError, std::abs(odf[i] - weight));
    const double peakWeight = 8.0 / odf.size();
    maxWeightError = std::max(maxWeightError, std::abs(textured[i] - (weight * (1 - peakWeight) + (i == peak ? peakWeight : 0))));
  }
  CHECK(maxWeightError < 1.e-14);
  const double volume = 8 * ops.m_OdfDimInit[0] * ops.m_OdfDimInit[1] * ops.m_OdfDimInit[2] * total / odf.size();
  const double volumeError = std::abs(volume * fixture.rotations / (constants::k_PiD * constants::k_PiD) - 1);
  // Six midpoint subdivisions resolve the monoclinic volume to 0.005%;
  // the largest midpoint error among the other groups is 0.045%.
  const double volumeTolerance = fixture.rotations == 2 ? 0.0001 : 0.0008;
  CHECK(volumeError < volumeTolerance);

  // The adjacent central bin lies entirely inside the inscribed angular cap.
  // Its theoretical background mass is its volume divided by pi^2/N.
  const double binVolume = 8.0 * fixture.halfWidths[0] * fixture.halfWidths[1] * fixture.halfWidths[2] / static_cast<double>(odf.size());
  const double interiorMass = binVolume * fixture.rotations / (constants::k_PiD * constants::k_PiD);
  const double expectedBackground = interiorMass * (1.0 - 8.0 / static_cast<double>(odf.size()));
  const double backgroundError = std::abs(textured[static_cast<size_t>(peak + 1)] / expectedBackground - 1.0);
  CHECK(backgroundError < volumeTolerance);

  constexpr int draws = 40000;
  std::mt19937_64 generator(5489);
  std::discrete_distribution<int> select(odf.begin(), odf.end());
  std::uniform_real_distribution<double> unit;
  std::normal_distribution<double> normal;
  std::array<std::vector<double>, 4> observed;
  std::array<std::vector<double>, 4> reference;
  int wrongBins = 0;
  for(int i = 0; i < draws; ++i)
  {
    const int bin = select(generator);
    double offsets[] = {unit(generator), unit(generator), unit(generator)};
    const auto euler = ops.determineEulerAngles(offsets, bin);
    REQUIRE((std::isfinite(euler[0]) && std::isfinite(euler[1]) && std::isfinite(euler[2])));
    const auto sampleRod = ops.getODFFZRod(euler.toRodrigues());
    wrongBins += ops.getOdfBin(sampleRod) != bin;
    // Symmetry operators specify the group for both samples. Neither the Gaussian
    // reference nor the analytic cap probability depends on the histogram or its sampler.
    std::array<double, 4> components;
    for(auto& component : components)
    {
      component = normal(generator);
    }
    const auto referenceRod = ops.getODFFZRod(QuatD(components[0], components[1], components[2], components[3]).normalize().getPositiveOrientation().toRodrigues());
    const auto sampleHomochoric = sampleRod.toHomochoric();
    const auto referenceHomochoric = referenceRod.toHomochoric();
    for(int axis = 0; axis < 3; ++axis)
    {
      REQUIRE(std::isfinite(sampleHomochoric[axis]));
      observed[axis].push_back(sampleHomochoric[axis]);
      reference[axis].push_back(referenceHomochoric[axis]);
    }
    observed[3].push_back(sampleRod.toAxisAngle()[3]);
    reference[3].push_back(referenceRod.toAxisAngle()[3]);
  }
  // Rounding in the Euler angle conversion moves about one sample in a million across a bin edge, and the
  // draws differ between standard libraries. Sampling outside the zone gives at least 816 wrong bins.
  CHECK(wrongBins <= 5);
  CHECK(ops.clampFallbackCount() == 0);
  double maxKS = 0;
  for(size_t axis = 0; axis < 4; ++axis)
  {
    auto& sampleValues = observed[axis];
    auto& referenceValues = reference[axis];
    std::sort(sampleValues.begin(), sampleValues.end());
    std::sort(referenceValues.begin(), referenceValues.end());
    size_t sampleIndex = 0;
    size_t referenceIndex = 0;
    while(sampleIndex < sampleValues.size() && referenceIndex < referenceValues.size())
    {
      const double threshold = std::min(sampleValues[sampleIndex], referenceValues[referenceIndex]);
      while(sampleIndex < sampleValues.size() && sampleValues[sampleIndex] <= threshold)
      {
        ++sampleIndex;
      }
      while(referenceIndex < referenceValues.size() && referenceValues[referenceIndex] <= threshold)
      {
        ++referenceIndex;
      }
      maxKS = std::max(maxKS, std::abs(static_cast<double>(sampleIndex) - static_cast<double>(referenceIndex)) / draws);
    }
  }
  // Two-sample KS tail bound 2 exp(-draws D^2) for equal sample sizes.
  CHECK(maxKS < 0.02);
  double maxZ = 0;
  std::vector<int> limits = {fixture.limitDegrees};
  if(fixture.rotations == 1)
  {
    limits.push_back(120);
  }
  for(const int degrees : limits)
  {
    const double theta = degrees * constants::k_PiD / 180;
    const double capProbability = fixture.rotations * (theta - std::sin(theta)) / constants::k_PiD;
    const double measured = static_cast<double>(std::upper_bound(observed[3].begin(), observed[3].end(), theta) - observed[3].begin()) / draws;
    maxZ = std::max(maxZ, std::abs(measured - capProbability) / std::sqrt(capProbability * (1 - capProbability) / draws));
  }
  CHECK(maxZ < 5);
  std::cout << "FZ " << fixture.className << " volumeError=" << volumeError << " z=" << maxZ << " KS=" << maxKS << " weightError=" << maxWeightError << " backgroundError=" << backgroundError
            << " gridError=" << gridError << " doubleSumError=" << doubleSumError << " floatSumError=" << floatSumError << " wrongBins=" << wrongBins << std::endl;
}

TEST_CASE("ebsdlib::TextureTest::UnreachableBinClampsOnlyAnOutsideInitialPoint", "[EbsdLib][TextureTest]")
{
  TriclinicOps ops;
  // In units of R1/36 the near corner is (0,8,35), inside the ball.
  // Even the nearest midpoint (1/12,8+1/12,35+1/12) lies outside.
  constexpr int bin = 36 + 72 * (44 + 72 * 71);
  REQUIRE_FALSE(ops.isOdfBinReachable(bin));
  double nearCorner[] = {0.001, 0.001, 0.001};
  double center[] = {0.5, 0.5, 0.5};
  const auto initial = ops.determineEulerAngles(nearCorner, bin);
  CHECK(ops.clampFallbackCount() == 0);
  CHECK(ops.getOdfBin(initial.toRodrigues()) == bin);
  const auto clamped = ops.determineEulerAngles(center, bin);
  CHECK(std::isfinite(clamped[0]));
  CHECK(std::isfinite(clamped[1]));
  CHECK(std::isfinite(clamped[2]));
  CHECK(ops.clampFallbackCount() == 1);
  ops.resetClampFallbackCount();
  CHECK(ops.clampFallbackCount() == 0);
}
