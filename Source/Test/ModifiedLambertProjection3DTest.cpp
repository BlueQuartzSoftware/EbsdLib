#include <catch2/catch.hpp>

#include "EbsdLib/Core/EbsdLibConstants.h"
#include "EbsdLib/Utilities/ModifiedLambertProjection3D.hpp"

#include <cmath>
#include <numbers>
#include <vector>

using namespace ebsdlib;
using MLP3D = ModifiedLambertProjection3D<std::vector<double>, double>;

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::GetPyramid", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // +Z axis -> pyramid 1
  {
    std::vector<double> xyz = {0.0, 0.0, 1.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 1);
  }
  // -Z axis -> pyramid 2
  {
    std::vector<double> xyz = {0.0, 0.0, -1.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 2);
  }
  // +X axis -> pyramid 3
  {
    std::vector<double> xyz = {1.0, 0.0, 0.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 3);
  }
  // -X axis -> pyramid 4
  {
    std::vector<double> xyz = {-1.0, 0.0, 0.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 4);
  }
  // +Y axis -> pyramid 5
  {
    std::vector<double> xyz = {0.0, 1.0, 0.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 5);
  }
  // -Y axis -> pyramid 6
  {
    std::vector<double> xyz = {0.0, -1.0, 0.0};
    REQUIRE(MLP3D::GetPyramid(xyz) == 6);
  }
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertCubeToBall_Origin", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  std::vector<double> origin = {0.0, 0.0, 0.0};
  int ierr = 0;
  auto result = MLP3D::LambertCubeToBall(origin, ierr);

  REQUIRE(ierr == 0);
  REQUIRE(result.size() == 3);
  CHECK(result[0] == Approx(0.0).margin(1.0e-10));
  CHECK(result[1] == Approx(0.0).margin(1.0e-10));
  CHECK(result[2] == Approx(0.0).margin(1.0e-10));
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertCubeToBall_OutOfRange", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // ap/2 ≈ 1.0725, so values > ap/2 + epsilon should return ierr=-1
  std::vector<double> outOfRange = {10.0, 0.0, 0.0};
  int ierr = 0;
  auto result = MLP3D::LambertCubeToBall(outOfRange, ierr);

  REQUIRE(ierr == -1);
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertBallToCube_Origin", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  std::vector<double> origin = {0.0, 0.0, 0.0};
  int ierr = 0;
  auto result = MLP3D::LambertBallToCube(origin, ierr);

  REQUIRE(ierr == 0);
  REQUIRE(result.size() == 3);
  CHECK(result[0] == Approx(0.0).margin(1.0e-10));
  CHECK(result[1] == Approx(0.0).margin(1.0e-10));
  CHECK(result[2] == Approx(0.0).margin(1.0e-10));
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertBallToCube_OutOfRange", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // R1 ≈ 1.33, so values with magnitude > R1 should return ierr=-1
  std::vector<double> outOfRange = {10.0, 0.0, 0.0};
  int ierr = 0;
  auto result = MLP3D::LambertBallToCube(outOfRange, ierr);

  REQUIRE(ierr == -1);
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::RoundTrip_CubeToBallToCube", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // Test round-trip for several valid cube points
  std::vector<std::vector<double>> testPoints = {
      {0.1, 0.0, 0.5}, {0.0, 0.3, 0.4}, {-0.2, 0.1, 0.6}, {0.3, -0.3, 0.5}, {0.0, 0.0, 0.8},
  };

  for(const auto& pt : testPoints)
  {
    int ierr1 = 0;
    auto ball = MLP3D::LambertCubeToBall(pt, ierr1);
    REQUIRE(ierr1 == 0);

    int ierr2 = 0;
    auto cube = MLP3D::LambertBallToCube(ball, ierr2);
    REQUIRE(ierr2 == 0);

    CHECK(cube[0] == Approx(pt[0]).margin(1.0e-6));
    CHECK(cube[1] == Approx(pt[1]).margin(1.0e-6));
    CHECK(cube[2] == Approx(pt[2]).margin(1.0e-6));
  }
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::BallOutputBounded", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // Ball output should have magnitude <= R1
  std::vector<std::vector<double>> testPoints = {
      {0.5, 0.5, 0.5},
      {-0.5, 0.3, 0.2},
      {0.0, 0.0, 1.0},
  };

  for(const auto& pt : testPoints)
  {
    int ierr = 0;
    auto ball = MLP3D::LambertCubeToBall(pt, ierr);
    REQUIRE(ierr == 0);

    double mag = std::sqrt(ball[0] * ball[0] + ball[1] * ball[1] + ball[2] * ball[2]);
    CHECK(mag <= LambertParametersType::R1 + 1.0e-8);
  }
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertBallToCube_JustOutsideSurface", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // The surface of the ball (radius R1) holds the rotations by pi. Rounding can push
  // such a point slightly past R1. It must still map into the cube and back.
  const std::vector<std::vector<double>> directions = {
      {-0.8314696123025452, -0.5555702330196026, 0.0},
      {0.0, 0.0, 1.0},
      {std::numbers::inv_sqrt3, std::numbers::inv_sqrt3, std::numbers::inv_sqrt3},
  };
  const std::vector<double> radii = {LambertParametersType::R1 * (1.0 + 2.2e-16), LambertParametersType::R1 + 5.0e-9};

  for(const auto& dir : directions)
  {
    const double length = std::sqrt((dir[0] * dir[0]) + (dir[1] * dir[1]) + (dir[2] * dir[2]));
    for(const double radius : radii)
    {
      const double scale = radius / length;
      const std::vector<double> ball = {dir[0] * scale, dir[1] * scale, dir[2] * scale};
      INFO("direction: " << dir[0] << ", " << dir[1] << ", " << dir[2] << "  radius - R1: " << radius - LambertParametersType::R1);

      int ierr = 0;
      const auto cube = MLP3D::LambertBallToCube(ball, ierr);
      REQUIRE(ierr == 0);
      REQUIRE_FALSE((cube[0] == 0.0 && cube[1] == 0.0 && cube[2] == 0.0));
      for(const double value : cube)
      {
        CHECK(std::abs(value) <= (LambertParametersType::ap / 2.0) + 1.0e-8);
      }

      int ierrBack = 0;
      const auto ballBack = MLP3D::LambertCubeToBall(cube, ierrBack);
      REQUIRE(ierrBack == 0);
      const double surfaceScale = LambertParametersType::R1 / length;
      CHECK(ballBack[0] == Approx(dir[0] * surfaceScale).margin(1.0e-6));
      CHECK(ballBack[1] == Approx(dir[1] * surfaceScale).margin(1.0e-6));
      CHECK(ballBack[2] == Approx(dir[2] * surfaceScale).margin(1.0e-6));
    }
  }
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertBallToCube_BeyondTolerance", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // A point clearly outside the ball is not a rounding error and must still be rejected.
  const std::vector<double> outside = {0.0, 0.0, LambertParametersType::R1 + 1.0e-6};
  int ierr = 0;
  MLP3D::LambertBallToCube(outside, ierr);
  REQUIRE(ierr == -1);
}

// -----------------------------------------------------------------------------
TEST_CASE("ebsdlib::ModifiedLambertProjection3DTest::LambertBallToCube_JustOutsideSurface_Float", "[EbsdLib][ModifiedLambertProjection3DTest]")
{
  // In float, the next representable value above R1 is about 8e-8 past the surface.
  using FloatProjectionType = ModifiedLambertProjection3D<std::vector<float>, float>;
  const float radius = std::nextafter(static_cast<float>(LambertParametersType::R1), 2.0f);
  REQUIRE(static_cast<double>(radius) > LambertParametersType::R1);

  const std::vector<float> ball = {0.0f, 0.0f, radius};
  int ierr = 0;
  const auto cube = FloatProjectionType::LambertBallToCube(ball, ierr);
  REQUIRE(ierr == 0);
  REQUIRE_FALSE((cube[0] == 0.0f && cube[1] == 0.0f && cube[2] == 0.0f));
}
