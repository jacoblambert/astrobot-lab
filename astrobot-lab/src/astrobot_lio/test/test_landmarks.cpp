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

// Covers: LIO-050, LIO-051

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "astrobot_lio/landmarks.hpp"
#include "scenario.hpp"

using astrobot_lio::Pose;
using astrobot_lio::Rock;
using astrobot_lio::Rocks;
using astrobot_lio::Vector3;

namespace
{

/// The cloud of a 1.5 m drive from (x, y, yaw), in the frame of the first base pose.
std::vector<float> drive_cloud(
  const astrobot_sim_lite::World & world, double x, double y, double yaw, Pose * base)
{
  using astrobot_sim_lite::Segment;
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(x, y, yaw, {Segment::stop(0.2), Segment::line(1.5)}));
  astrobot_sim_lite::LidarConfig config;
  config.column_stride = 4;
  config.range_noise = 0.01;
  const astrobot_sim_lite::Lidar lidar(config);
  *base = trajectory.sample(0);
  std::vector<float> out;
  for (int k = 1; k < lidar.sweeps(trajectory); k += 5) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    for (size_t i = 0; i < sweep.size(); i += 2) {
      const Pose at = trajectory.pose(sweep.t_start + sweep.offset[i]);
      const Vector3 p = base->inverse() * (at * (config.base_from_lidar *
        Vector3(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2])));
      for (int c = 0; c < 3; ++c) {
        out.push_back(static_cast<float>(p[c]));
      }
    }
  }
  return out;
}

Rocks random_rocks(std::mt19937 & rng, int count, double extent)
{
  std::uniform_real_distribution<double> u(-extent, extent), h(0.1, 0.5);
  Rocks rocks;
  for (int i = 0; i < count; ++i) {
    Rock rock;
    rock.position = Vector3(u(rng), u(rng), 0.0);
    rock.height = h(rng);
    rocks.push_back(rock);
  }
  return rocks;
}

Pose planar(double x, double y, double yaw)
{
  Pose pose = Pose::Identity();
  pose.linear() = Eigen::AngleAxisd(yaw, Vector3::UnitZ()).toRotationMatrix();
  pose.translation() = Vector3(x, y, 0.0);
  return pose;
}

}  // namespace

TEST(Rocks, AreFoundWhereTheWorldHasThem)
{
  const astrobot_sim_lite::WorldConfig config = scenario::rock_field(61, 200, 0.05);
  const astrobot_sim_lite::World world(config);
  Pose base;
  const std::vector<float> cloud = drive_cloud(world, 30.0, 30.0, 0.4, &base);
  const Rocks found = astrobot_lio::extract_rocks(
    cloud.data(), cloud.size() / 3, base.linear().transpose() * Vector3::UnitZ());
  // Rocks of the world within 8 m, at least 0.15 m tall: most are found, and what is found is
  // a rock.
  int expected = 0, recalled = 0;
  for (const auto & rock : config.rocks) {
    const Vector3 local = base.inverse() * Vector3(rock.x, rock.y, world.ground(rock.x, rock.y));
    if (local.head<2>().norm() > 8.0 || rock.height < 0.15) {continue;}
    ++expected;
    for (const auto & f : found) {
      if ((f.position - local).head<2>().norm() < rock.radius_xy + 0.15) {
        ++recalled;
        break;
      }
    }
  }
  int real = 0;
  for (const auto & f : found) {
    const Vector3 w = base * f.position;
    for (const auto & rock : config.rocks) {
      if (std::hypot(w.x() - rock.x, w.y() - rock.y) < rock.radius_xy + 0.2) {
        ++real;
        break;
      }
    }
  }
  std::printf(
    "[rocks] %zu found; %d of %d within 8 m recalled; %d of the found are real\n", found.size(),
    recalled, expected, real);
  ASSERT_GE(expected, 5);
  EXPECT_GE(recalled, static_cast<int>(0.7 * expected));
  EXPECT_GE(real, static_cast<int>(0.9 * found.size()));
}

TEST(Rocks, BareSlopingGroundHasNone)
{
  astrobot_sim_lite::WorldConfig config = scenario::rock_field(61, 0, 0.08);
  config.slope_x = 0.15;
  const astrobot_sim_lite::World world(config);
  Pose base;
  const std::vector<float> cloud = drive_cloud(world, 30.0, 30.0, 1.0, &base);
  const Rocks found = astrobot_lio::extract_rocks(
    cloud.data(), cloud.size() / 3, base.linear().transpose() * Vector3::UnitZ());
  EXPECT_EQ(found.size(), 0u);
}

TEST(Constellation, RecoversALargeOffset)
{
  // 14 rocks seen again after 6 m and 20 degrees of drift, with noise, 3 missed and 4 new.
  std::mt19937 rng(7);
  const Rocks target = random_rocks(rng, 14, 9.0);
  const Pose truth = planar(4.5, -4.0, 0.35);   // target <- source
  std::normal_distribution<double> n(0.0, 0.08);
  Rocks source;
  for (size_t i = 3; i < target.size(); ++i) {
    Rock rock = target[i];
    rock.position = truth.inverse() * target[i].position + Vector3(n(rng), n(rng), 0.0);
    rock.height *= 1.0 + 0.2 * n(rng);
    source.push_back(rock);
  }
  for (const auto & extra : random_rocks(rng, 4, 9.0)) {
    source.push_back(extra);
  }
  const astrobot_lio::ConstellationMatch match = astrobot_lio::match_constellations(
    source, target, Pose::Identity(), 8.0, 0.6);
  ASSERT_TRUE(match.found);
  EXPECT_GE(match.inliers, 9);
  const astrobot_lio::Vector6 error = astrobot_lio::pose_error(truth, match.target_from_source);
  EXPECT_LT(error.tail<3>().norm(), 0.15);
  EXPECT_LT(std::abs(error[2]), 0.03);
  // The same search bounded to 3 m does not reach it.
  EXPECT_FALSE(
    astrobot_lio::match_constellations(source, target, Pose::Identity(), 3.0, 0.6).found);
}

TEST(Constellation, UnrelatedRocksDoNotMatch)
{
  int found = 0;
  for (int seed = 0; seed < 30; ++seed) {
    std::mt19937 rng(100 + seed);
    const Rocks a = random_rocks(rng, 14, 9.0);
    const Rocks b = random_rocks(rng, 14, 9.0);
    found += astrobot_lio::match_constellations(a, b, Pose::Identity(), 8.0, 0.6).found ? 1 : 0;
  }
  EXPECT_EQ(found, 0);
}

TEST(Constellation, TooFewRocksAreNotAMatch)
{
  std::mt19937 rng(9);
  const Rocks few = random_rocks(rng, 4, 5.0);
  // Four rocks match themselves perfectly, and that is not enough to call it a place.
  EXPECT_FALSE(astrobot_lio::match_constellations(few, few, Pose::Identity(), 5.0, 0.5).found);
  EXPECT_FALSE(
    astrobot_lio::match_constellations(Rocks(), few, Pose::Identity(), 5.0, 0.5).found);
}
