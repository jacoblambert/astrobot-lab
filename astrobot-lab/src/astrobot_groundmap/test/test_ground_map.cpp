// Copyright 2026 Jacob Lambert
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

// Covers: GMP-01, GMP-02, GMP-03, GMP-04, GMP-05, GMP-13

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

#include "astrobot_groundmap/ground_map.hpp"

using astrobot_groundmap::Composed;
using astrobot_groundmap::Config;
using astrobot_groundmap::GroundMap;
using astrobot_groundmap::Pose;
using astrobot_groundmap::Vector3;

namespace
{

/// Points on z = surface(x, y), base frame, on a grid of `step` over [-half, half]^2.
std::vector<float> surface_points(
  const std::function<double(double, double)> & surface, double half, double step)
{
  std::vector<float> out;
  for (double x = -half + 0.5 * step; x < half; x += step) {
    for (double y = -half + 0.5 * step; y < half; y += step) {
      out.push_back(static_cast<float>(x));
      out.push_back(static_cast<float>(y));
      out.push_back(static_cast<float>(surface(x, y)));
    }
  }
  return out;
}

void add(
  GroundMap * map, uint64_t keyframe, const Pose & odom_from_base,
  const std::vector<float> & points, const Vector3 & up = Vector3::UnitZ())
{
  map->add_sweep(
    keyframe, true, odom_from_base, Pose::Identity(), up, 0.0, points.data(),
    points.size() / 3);
}

Composed at(const GroundMap & map, double x, double y)
{
  Composed out;
  map.compose(x - 0.05, y - 0.05, 1, 1, &out);
  return out;
}

}  // namespace

TEST(GroundMap, RefusesAnInvalidConfiguration)
{
  Config config;
  config.resolution = 0.0;
  EXPECT_THROW(GroundMap{config}, std::invalid_argument);
  config = Config{};
  config.patch_blocks = 8;   // reach 6.4 m < spacing + range
  EXPECT_THROW(GroundMap{config}, std::invalid_argument);
  config = Config{};
  config.floor_sigma = 0.0;
  EXPECT_THROW(GroundMap{config}, std::invalid_argument);
  EXPECT_NO_THROW(GroundMap{Config{}});
}

TEST(GroundMap, KeepsMomentsNotPoints)
{
  GroundMap map{Config{}};
  // Nothing before the first keyframe.
  const std::vector<float> flat = surface_points([](double, double) {return -0.15;}, 3.0, 0.05);
  map.add_sweep(
    0, false, Pose::Identity(), Pose::Identity(), Vector3::UnitZ(), 0.0, flat.data(),
    flat.size() / 3);
  EXPECT_EQ(map.stats().returns_used, 0u);
  EXPECT_TRUE(std::isnan(at(map, 1.0, 1.0).height));

  add(&map, 0, Pose::Identity(), flat);
  const size_t bytes = map.stats().bytes;
  EXPECT_GT(bytes, 0u);
  Composed cell = at(map, 1.0, 1.0);
  EXPECT_NEAR(cell.height, -0.15, 1e-5);
  EXPECT_NEAR(cell.spread, 0.0, 1e-4);
  EXPECT_TRUE(std::isnan(at(map, 5.0, 5.0).height));   // never seen

  // The same ground 2 cm higher, as often: mean in the middle, thickness 1 cm, no more memory.
  const std::vector<float> higher =
    surface_points([](double, double) {return -0.13;}, 3.0, 0.05);
  add(&map, 0, Pose::Identity(), higher);
  cell = at(map, 1.0, 1.0);
  EXPECT_NEAR(cell.height, -0.14, 5e-4);   // nearly: the weights follow the rays
  EXPECT_NEAR(cell.spread, 0.01, 1e-4);
  EXPECT_NEAR(cell.low, -0.15, 1.5e-3);
  EXPECT_NEAR(cell.high, -0.13, 1.5e-3);
  EXPECT_EQ(map.stats().bytes, bytes);
  EXPECT_EQ(map.stats().patches, 1u);
}

TEST(GroundMap, ASlopeIsNotThickness)
{
  // 20 % slope: heights inside a 0.1 m cell differ by 2 cm, yet the surface is thin; and the
  // height read between cell centres follows the slope.
  GroundMap map{Config{}};
  add(
    &map, 0, Pose::Identity(), surface_points(
      [](double x, double y) {return 0.2 * x - 0.1 * y;}, 3.0, 0.02));
  const Composed cell = at(map, 1.0, -1.0);
  EXPECT_NEAR(cell.height, 0.2 * 1.0 + 0.1 * 1.0, 1e-3);
  EXPECT_LT(cell.spread, 1e-3);
  Composed shifted;
  map.compose(1.03 - 0.05, -1.0 - 0.05, 1, 1, &shifted);
  EXPECT_NEAR(shifted.height, 0.2 * 1.03 + 0.1, 1e-3);
}

TEST(GroundMap, ATiltedKeyframeGivesALevelPatch)
{
  // The rover pitched 10 degrees on level ground: seen from the base the ground is tilted,
  // the patch is level and the map height is right.
  const double pitch = 10.0 * M_PI / 180.0;
  Pose odom_from_base = Pose::Identity();
  odom_from_base.linear() = Eigen::AngleAxisd(pitch, Vector3::UnitY()).toRotationMatrix();
  odom_from_base.translation() = Vector3(2.0, 1.0, 0.15);
  const Pose base_from_odom = odom_from_base.inverse();
  std::vector<float> points;
  for (double x = 0.0; x < 4.0; x += 0.03) {
    for (double y = -1.0; y < 3.0; y += 0.03) {
      const Vector3 p = base_from_odom * Vector3(x, y, 0.0);
      points.insert(
        points.end(), {static_cast<float>(p.x()), static_cast<float>(p.y()),
          static_cast<float>(p.z())});
    }
  }
  GroundMap map{Config{}};
  add(&map, 0, odom_from_base, points, base_from_odom.linear() * Vector3::UnitZ());
  for (const double x : {0.5, 2.0, 3.5}) {
    const Composed cell = at(map, x, 1.0);
    EXPECT_NEAR(cell.height, 0.0, 1e-3) << x;
    EXPECT_LT(cell.spread, 1e-3) << x;
  }
}

TEST(GroundMap, ACorrectionMovesThePatchAndRewritesNothing)
{
  GroundMap map{Config{}};
  // A bump at (1, 0.5) of the keyframe.
  const auto bump = [](double x, double y) {
    return -0.15 + 0.2 * std::exp(-((x - 1.0) * (x - 1.0) + (y - 0.5) * (y - 0.5)) / 0.08);
  };
  add(&map, 7, Pose::Identity(), surface_points(bump, 3.0, 0.02));
  const float top = at(map, 1.0, 0.5).height;
  EXPECT_GT(top, 0.0f);
  const astrobot_groundmap::Stats before = map.stats();
  const uint64_t revision = map.revision();

  EXPECT_FALSE(map.correct(8, Pose::Identity()));   // no patch on that keyframe
  Pose moved = Pose::Identity();
  moved.linear() = Eigen::AngleAxisd(M_PI / 2, Vector3::UnitZ()).toRotationMatrix();
  moved.translation() = Vector3(10.0, -4.0, 0.3);
  EXPECT_TRUE(map.correct(7, moved));
  EXPECT_GT(map.revision(), revision);
  // (1, 0.5) of the keyframe is now at (10 - 0.5, -4 + 1) and 0.3 m higher.
  EXPECT_NEAR(at(map, 9.5, -3.0).height, top + 0.3, 1e-3);
  EXPECT_TRUE(std::isnan(at(map, 1.0, 0.5).height));
  EXPECT_EQ(map.stats().bytes, before.bytes);
  EXPECT_EQ(map.stats().returns_used, before.returns_used);
  EXPECT_EQ(map.stats().patches, before.patches);
}

TEST(GroundMap, TheGroundAroundTheRoverDoesNotMoveInTheOdometryFrame)
{
  // The map <- odom transform jumps by 0.5 m (a loop closure) and the keyframe's patch moves
  // with it in the map. Seen in the odometry frame, where the controller works, nothing moved.
  GroundMap map{Config{}};
  const auto bump = [](double x, double y) {
    return -0.15 + 0.2 * std::exp(-((x - 1.0) * (x - 1.0) + (y - 0.5) * (y - 0.5)) / 0.08);
  };
  add(&map, 3, Pose::Identity(), surface_points(bump, 3.0, 0.02));
  const Pose identity = Pose::Identity();
  Composed before, after, in_map;
  map.compose(0.95, 0.45, 1, 1, &before, &identity);
  Pose map_from_odom = Pose::Identity();
  map_from_odom.translation() = Vector3(0.5, -0.2, 0.1);
  EXPECT_TRUE(map.correct(3, map_from_odom));
  map.compose(0.95, 0.45, 1, 1, &after, &map_from_odom);
  map.compose(1.45, 0.25, 1, 1, &in_map);
  EXPECT_FLOAT_EQ(after.height, before.height);
  EXPECT_NEAR(in_map.height, before.height + 0.1, 1e-3);
}

TEST(GroundMap, PatchesFollowTheRoverAndTheirSeamsAgree)
{
  // 20 m along x over a wavy surface: a patch every 4 m, no step where they meet.
  const auto ground = [](double x, double y) {return 0.1 * std::sin(0.7 * x) + 0.05 * y;};
  GroundMap map{Config{}};
  for (int k = 0; k <= 40; ++k) {
    Pose pose = Pose::Identity();
    pose.translation() = Vector3(0.5 * k, 0.0, 0.15);
    const double x0 = pose.translation().x();
    add(
      &map, k, pose, surface_points(
        [&](double x, double y) {return ground(x + x0, y) - 0.15;}, 5.0, 0.04));
  }
  EXPECT_EQ(map.stats().patches, 5u);
  std::vector<Composed> strip(240);
  map.compose(-2.0, -0.05, 240, 1, strip.data());
  for (int i = 0; i < 240; ++i) {
    const double x = -2.0 + (i + 0.5) * 0.1;
    ASSERT_FALSE(std::isnan(strip[i].height)) << x;
    EXPECT_NEAR(strip[i].height, ground(x, 0.0), 2e-3) << x;
    EXPECT_LT(strip[i].step, 2e-3) << x;
  }
}

TEST(GroundMap, MemoryStopsAtItsCeilingAndTheFarthestGroundGoesFirst)
{
  Config config;
  config.max_blocks = 64;     // 256 KiB
  GroundMap map{config};
  const std::vector<float> flat = surface_points([](double, double) {return -0.15;}, 4.0, 0.05);
  for (int k = 0; k <= 200; ++k) {
    Pose pose = Pose::Identity();
    pose.translation() = Vector3(0.5 * k, 0.0, 0.15);
    add(&map, k, pose, flat);
    ASSERT_LE(map.stats().blocks, 64u);
  }
  EXPECT_LE(map.stats().bytes, 64u * 4096u);
  EXPECT_GT(map.stats().patches_dropped, 0u);
  EXPECT_TRUE(std::isnan(at(map, 0.0, 0.0).height));       // the start was let go
  EXPECT_NEAR(at(map, 99.0, 0.0).height, 0.0, 1e-4);       // around the rover: kept
}

TEST(GroundMap, GroundDrivenAgainIsWrittenToThePatchAlreadyThere)
{
  // Out 12 m and back, the estimate tied to the map: no patch is opened on the way back.
  GroundMap map{Config{}};
  const std::vector<float> flat = surface_points([](double, double) {return -0.15;}, 4.0, 0.05);
  for (int k = 0; k <= 48; ++k) {
    Pose pose = Pose::Identity();
    pose.translation() = Vector3(k <= 24 ? 0.5 * k : 0.5 * (48 - k), 0.0, 0.15);
    add(&map, k, pose, flat);
  }
  EXPECT_EQ(map.stats().patches, 3u);
  EXPECT_EQ(map.stats().patches_opened, 3u);
  // Not tied (drifted since the last closure): a new patch is opened instead.
  Config config;
  config.chain = 1;
  GroundMap drifting{config};
  for (int k = 0; k <= 48; ++k) {
    Pose pose = Pose::Identity();
    pose.translation() = Vector3(k <= 24 ? 0.5 * k : 0.5 * (48 - k), 0.0, 0.15);
    drifting.add_sweep(
      k, true, pose, Pose::Identity(), Vector3::UnitZ(), 100.0, flat.data(), flat.size() / 3);
  }
  EXPECT_GT(drifting.stats().patches_opened, 3u);
  EXPECT_EQ(drifting.stats().patches_reattached, 0u);
}
