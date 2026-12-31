// Copyright 2026 Open Space Systems
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// Covers: SIL-01, SIL-02

#include <gtest/gtest.h>

#include <cmath>

#include "astrobot_sim_lite/world.hpp"

using astrobot_sim_lite::Box;
using astrobot_sim_lite::Crater;
using astrobot_sim_lite::Rock;
using astrobot_sim_lite::RockFieldConfig;
using astrobot_sim_lite::World;
using astrobot_sim_lite::WorldConfig;
using Eigen::Vector3d;

namespace
{

WorldConfig flat(double size = 20.0)
{
  WorldConfig config;
  config.size_x = size;
  config.size_y = size;
  return config;
}

}  // namespace

TEST(World, RayOnFlatGroundHasTheAnalyticRange)
{
  const World world(flat());
  const Vector3d origin(10.0, 10.0, 0.6);
  for (const double elevation_deg : {-5.0, -15.0, -30.0, -60.0, -89.0}) {
    const double e = elevation_deg * M_PI / 180.0;
    const Vector3d direction(std::cos(e) * 0.6, std::cos(e) * 0.8, std::sin(e));
    const auto hit = world.cast(origin, direction, 0.1, 100.0);
    ASSERT_TRUE(hit.has_value()) << elevation_deg;
    EXPECT_NEAR(hit->range, 0.6 / std::sin(-e), 1e-6) << elevation_deg;
    EXPECT_NEAR(hit->point.z(), 0.0, 1e-6);
  }
}

TEST(World, RayAboveTheHorizonLeavesTheWorld)
{
  const World world(flat());
  EXPECT_FALSE(world.cast(Vector3d(10.0, 10.0, 0.6), Vector3d(1.0, 0.0, 0.0), 0.1, 100.0));
  const Vector3d up = Vector3d(1.0, 0.0, 0.1).normalized();
  EXPECT_FALSE(world.cast(Vector3d(10.0, 10.0, 0.6), up, 0.1, 100.0));
}

TEST(World, RayStopsAtMaxRange)
{
  const World world(flat(60.0));
  const double e = -1.0 * M_PI / 180.0;  // ground at 34.4 m
  const Vector3d direction(std::cos(e), 0.0, std::sin(e));
  EXPECT_TRUE(world.cast(Vector3d(5.0, 30.0, 0.6), direction, 0.1, 40.0));
  EXPECT_FALSE(world.cast(Vector3d(5.0, 30.0, 0.6), direction, 0.1, 30.0));
}

TEST(World, RayOnASlopeHasTheAnalyticRange)
{
  WorldConfig config = flat(40.0);
  config.slope_x = std::tan(10.0 * M_PI / 180.0);
  const World world(config);
  // Horizontal ray towards +x from 1 m above the ground at x = 10: meets z = slope * x.
  const double z0 = config.slope_x * 10.0 + 1.0;
  const auto hit = world.cast(Vector3d(10.0, 20.0, z0), Vector3d(1.0, 0.0, 0.0), 0.1, 100.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->range, 1.0 / config.slope_x, 2e-3);
}

TEST(World, RockIsHitOnItsNearSideAndHidesTheGroundBehind)
{
  WorldConfig config = flat();
  Rock rock;
  rock.x = 12.0;
  rock.y = 10.0;
  rock.radius_xy = 0.4;
  rock.height = 0.4;
  config.rocks.push_back(rock);
  const World world(config);
  // A level ray 0.2 m above the ground meets the hemisphere where sqrt(1 - d^2) = 0.5.
  const auto hit = world.cast(Vector3d(10.0, 10.0, 0.2), Vector3d(1.0, 0.0, 0.0), 0.1, 100.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->range, 2.0 - 0.4 * std::sqrt(0.75), 0.03);
  // The rock top is where the config says.
  EXPECT_NEAR(world.surface(12.0, 10.0), 0.4, 1e-3);
  EXPECT_NEAR(world.ground(12.0, 10.0), 0.0, 1e-12);
}

TEST(World, BoxWallIsHitWithinACell)
{
  WorldConfig config = flat();
  Box box;
  box.x = 14.0;
  box.y = 10.0;
  box.half_x = 0.5;
  box.half_y = 1.0;
  box.height = 1.5;
  config.boxes.push_back(box);
  const World world(config);
  const auto hit = world.cast(Vector3d(10.0, 10.0, 0.6), Vector3d(1.0, 0.0, 0.0), 0.1, 100.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->range, 3.5, config.resolution);
}

TEST(World, CraterHasItsDepthRimAndAContinuousProfile)
{
  WorldConfig config = flat(40.0);
  Crater crater;
  crater.x = 20.0;
  crater.y = 20.0;
  crater.radius = 5.0;
  crater.depth = 1.2;
  crater.rim_height = 0.3;
  config.craters.push_back(crater);
  const World world(config);
  EXPECT_NEAR(world.ground(20.0, 20.0), -1.2, 1e-12);
  EXPECT_NEAR(world.ground(25.0, 20.0), 0.3, 1e-9);
  EXPECT_NEAR(world.ground(39.0, 20.0), 0.0, 1e-3);
  // The analytic gradient matches a finite difference, inside and outside the rim.
  for (const double x : {21.0, 23.5, 24.9, 25.5, 27.0}) {
    const double numeric = (world.ground(x + 1e-5, 20.0) - world.ground(x - 1e-5, 20.0)) / 2e-5;
    EXPECT_NEAR(world.ground_gradient(x, 20.0).x(), numeric, 1e-6) << x;
  }
  // The slope is continuous across the rim crest and level on it: a kink there would make the
  // pose of a rover driving over it jump (and its simulated IMU with it).
  EXPECT_NEAR(world.ground_gradient(25.0 - 1e-6, 20.0).x(), 0.0, 1e-5);
  EXPECT_NEAR(world.ground_gradient(25.0 + 1e-6, 20.0).x(), 0.0, 1e-5);
  EXPECT_NEAR(world.ground_gradient(22.5, 20.0).x(), 1.5 * 1.5 / 5.0, 1e-9);  // steepest
}

TEST(World, CoarseSkipDoesNotChangeTheResult)
{
  // Long shallow rays over relief: compare with a brute-force march on the surface.
  WorldConfig config = flat(60.0);
  config.waves.push_back({0.15, 0.4, 0.1, 0.3});
  config.waves.push_back({0.08, -0.2, 0.7, 1.1});
  RockFieldConfig rocks;
  rocks.seed = 5;
  rocks.count = 150;
  config.rocks = astrobot_sim_lite::make_rock_field(config, rocks);
  const World world(config);
  const Vector3d origin(30.0, 30.0, world.ground(30.0, 30.0) + 0.6);
  int hits = 0;
  for (int i = 0; i < 360; i += 7) {
    for (const double elevation_deg : {-1.0, -3.0, -8.0, -20.0}) {
      const double a = i * M_PI / 180.0, e = elevation_deg * M_PI / 180.0;
      const Vector3d direction(std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e));
      double expected = -1.0;
      for (double s = 0.5; s < 80.0; s += 0.005) {
        const Vector3d p = origin + s * direction;
        if (!world.inside(p.x(), p.y())) {break;}
        if (p.z() <= world.surface(p.x(), p.y())) {
          expected = s;
          break;
        }
      }
      const auto hit = world.cast(origin, direction, 0.5, 80.0);
      ASSERT_EQ(hit.has_value(), expected > 0.0) << i << " " << elevation_deg;
      if (hit) {
        EXPECT_NEAR(hit->range, expected, 0.006) << i << " " << elevation_deg;
        ++hits;
      }
    }
  }
  EXPECT_GT(hits, 100);
}

TEST(World, RockFieldIsDeterministicAndRespectsKeepOut)
{
  const WorldConfig config = flat(60.0);
  RockFieldConfig rocks;
  rocks.seed = 42;
  rocks.count = 200;
  rocks.keep_out.push_back(Vector3d(30.0, 30.0, 4.0));
  const auto a = astrobot_sim_lite::make_rock_field(config, rocks);
  const auto b = astrobot_sim_lite::make_rock_field(config, rocks);
  ASSERT_EQ(a.size(), 200u);
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].x, b[i].x);
    EXPECT_EQ(a[i].height, b[i].height);
    EXPECT_GT(std::hypot(a[i].x - 30.0, a[i].y - 30.0), 4.0);
  }
  rocks.seed = 43;
  const auto c = astrobot_sim_lite::make_rock_field(config, rocks);
  EXPECT_NE(a[0].x, c[0].x);
}

TEST(World, InvalidConfigIsRejected)
{
  WorldConfig config = flat();
  config.resolution = 0.0;
  EXPECT_THROW(World{config}, std::invalid_argument);
}
