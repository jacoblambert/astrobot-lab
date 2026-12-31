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

// Covers: LIO-040, LIO-044

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "astrobot_lio/mapper.hpp"
#include "astrobot_lio/registration.hpp"
#include "scenario.hpp"

using astrobot_lio::Pose;
using astrobot_lio::Registration;
using astrobot_lio::Vector3;
using astrobot_lio::Vector6;

namespace
{

/// A submap as the mapper builds one: the sweeps of a 1.5 m drive from (x, y, yaw), put
/// together in the frame of the first pose with the true poses, one point per 0.15 m cell.
std::vector<float> view(
  const astrobot_sim_lite::World & world, double x, double y, double yaw, Pose * base,
  double range_noise = 0.01)
{
  using astrobot_sim_lite::Segment;
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(x, y, yaw, {Segment::stop(0.2), Segment::line(1.5)}));
  astrobot_sim_lite::LidarConfig config;
  config.column_stride = 4;
  config.range_noise = range_noise;
  const astrobot_sim_lite::Lidar lidar(config);
  *base = trajectory.sample(0);
  std::vector<float> out;
  std::vector<int64_t> cells;
  for (int k = 1; k < lidar.sweeps(trajectory); k += 6) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    for (size_t i = 0; i < sweep.size(); ++i) {
      const Pose at = trajectory.pose(sweep.t_start + sweep.offset[i]);
      const Vector3 p = base->inverse() * (at * (config.base_from_lidar *
        Vector3(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2])));
      if (p.norm() > 15.0) {continue;}
      const int64_t cell = (static_cast<int64_t>(std::floor(p.x() / 0.15) + 512) << 40) |
        (static_cast<int64_t>(std::floor(p.y() / 0.15) + 512) << 20) |
        static_cast<int64_t>(std::floor(p.z() / 0.15) + 512);
      if (std::find(cells.end() - std::min<size_t>(cells.size(), 64), cells.end(), cell) !=
        cells.end())
      {
        continue;
      }
      cells.push_back(cell);
      for (int c = 0; c < 3; ++c) {
        out.push_back(static_cast<float>(p[c]));
      }
    }
  }
  return out;
}

}  // namespace

TEST(Registration, RecoversTheRelativePoseOfTwoViews)
{
  const astrobot_sim_lite::World world(scenario::rock_field(41, 200));
  Pose a, b;
  const std::vector<float> target = view(world, 30.0, 30.0, 0.3, &a);
  const std::vector<float> source = view(world, 30.5, 29.7, 0.55, &b);
  Registration registration;
  registration.set_target(target.data(), target.size() / 3);
  const Pose truth = a.inverse() * b;
  // First guess off by 0.4 m and 6 degrees, as accumulated drift would leave it.
  Vector6 offset;
  offset << 0.0, 0.0, 0.10, 0.30, -0.25, 0.0;
  const astrobot_lio::RegistrationResult result = registration.align(
    source.data(), source.size() / 3, astrobot_lio::pose_plus(truth, offset));
  ASSERT_TRUE(result.converged);
  const Vector6 error = astrobot_lio::pose_error(truth, result.target_from_source);
  EXPECT_LT(error.tail<3>().norm(), 0.05) << error.transpose();
  EXPECT_LT(error.head<3>().norm(), 0.01) << error.transpose();
  std::printf(
    "[registration] two views: inliers %.2f off-surface %.3f rms %.3f info %.4f %.3f, "
    "%d source points\n", result.inlier_ratio, result.outlier_ratio, result.rms,
    result.observability[0], result.observability[3], result.source_points);
  EXPECT_GT(result.inlier_ratio, 0.4);
  EXPECT_LT(result.outlier_ratio, 0.05);
  EXPECT_LT(result.rms, 0.05);
  // Rocks constrain every direction.
  EXPECT_GT(result.observability[0], 2e-3);
  EXPECT_GT(result.observability[3], 2e-2);
  EXPECT_LE(result.source_points, 6000);
}

TEST(Registration, BareGroundIsSeenAsUnconstrained)
{
  // No rocks: the fit is good and says nothing about horizontal position or heading. The
  // caller must read the observability, not the fit.
  const astrobot_sim_lite::World world(scenario::rock_field(41, 0, 0.0));
  Pose a, b;
  const std::vector<float> target = view(world, 30.0, 30.0, 0.0, &a);
  const std::vector<float> source = view(world, 30.4, 30.0, 0.0, &b);
  Registration registration;
  registration.set_target(target.data(), target.size() / 3);
  const astrobot_lio::RegistrationResult result =
    registration.align(source.data(), source.size() / 3, Pose::Identity());
  ASSERT_TRUE(result.converged);
  EXPECT_LT(result.rms, 0.03);
  EXPECT_LT(result.observability[1], 1e-3);   // two horizontal directions
  EXPECT_LT(result.observability[3], 5e-3);   // heading
  EXPECT_GT(result.observability[2], 0.5);    // height is well constrained
}

TEST(Registration, ADifferentPlaceDoesNotFit)
{
  // Same world, 12 m away, proposed as the same place: fewer matches and a poor fit.
  const astrobot_sim_lite::World world(scenario::rock_field(41, 200));
  Pose a, b;
  const std::vector<float> target = view(world, 30.0, 30.0, 0.3, &a);
  const std::vector<float> same = view(world, 30.3, 30.2, 0.4, &b);
  const std::vector<float> other = view(world, 42.0, 31.0, 0.3, &b);
  Registration registration;
  registration.set_target(target.data(), target.size() / 3);
  const auto good = registration.align(same.data(), same.size() / 3, Pose::Identity());
  const auto bad = registration.align(other.data(), other.size() / 3, Pose::Identity());
  std::printf(
    "[registration] same place: inliers %.2f off-surface %.3f rms %.3f info %.4f %.3f | "
    "other place: inliers %.2f off-surface %.3f rms %.3f info %.4f %.3f converged %d\n",
    good.inlier_ratio, good.outlier_ratio, good.rms, good.observability[0],
    good.observability[3], bad.inlier_ratio, bad.outlier_ratio, bad.rms, bad.observability[0],
    bad.observability[3], bad.converged);
  EXPECT_TRUE(good.converged);
  EXPECT_LT(good.outlier_ratio, 0.004);
  EXPECT_LT(good.rms, 0.02);
  // The wrong place fits the ground and little else: its rocks hang off the target's surface
  // and the residual is several times larger.
  EXPECT_GT(bad.outlier_ratio, 0.008);
  EXPECT_GT(bad.rms, 2.0 * good.rms);
}

TEST(Registration, TheFitLimitFollowsTheSensorNoise)
{
  // The same place and a place 12 m away, at range noise 0, 10 and 30 mm. The fit error and the
  // thickness of the target's surfaces grow together, so their ratio separates the two places
  // at every level; a fixed limit on the error does not (0.02 m refuses the true fit at 30 mm).
  const astrobot_sim_lite::World world(scenario::rock_field(41, 200));
  const astrobot_lio::MapperConfig mapper;
  double last_surface = 0.0;
  for (const double noise : {0.0, 0.01, 0.03}) {
    Pose a, b;
    const std::vector<float> target = view(world, 30.0, 30.0, 0.3, &a, noise);
    const std::vector<float> same = view(world, 30.3, 30.2, 0.4, &b, noise);
    const Pose truth = a.inverse() * b;
    const std::vector<float> other = view(world, 42.0, 31.0, 0.3, &b, noise);
    Registration registration;
    registration.set_target(target.data(), target.size() / 3);
    const auto good = registration.align(same.data(), same.size() / 3, truth);
    const auto bad = registration.align(other.data(), other.size() / 3, truth);
    std::printf(
      "[registration] noise %.2f: same place rms %.4f surface %.4f ratio %.2f off %.4f | "
      "other place rms %.4f surface %.4f ratio %.2f off %.4f\n",
      noise, good.rms, good.surface_rms, good.rms / good.surface_rms, good.outlier_ratio,
      bad.rms, bad.surface_rms, bad.rms / bad.surface_rms, bad.outlier_ratio);
    ASSERT_TRUE(good.converged);
    EXPECT_GT(good.surface_rms, last_surface);
    last_surface = good.surface_rms;
    const double limit = std::max(mapper.max_rms, mapper.max_rms_over_surface * good.surface_rms);
    EXPECT_LT(good.rms, limit);
    const Vector6 error = astrobot_lio::pose_error(truth, good.target_from_source);
    EXPECT_LT(error.tail<3>().norm(), 0.05);
    const bool refused = !bad.converged ||
      bad.rms > std::max(mapper.max_rms, mapper.max_rms_over_surface * bad.surface_rms) ||
      bad.outlier_ratio > mapper.max_off_surface || bad.inlier_ratio < mapper.min_inlier_ratio;
    EXPECT_TRUE(refused);
  }
}

TEST(Registration, EmptyInputsDoNotConverge)
{
  Registration registration;
  const float point[3] = {1.0f, 2.0f, 3.0f};
  EXPECT_FALSE(registration.align(point, 1, Pose::Identity()).converged);
  registration.set_target(point, 1);
  EXPECT_FALSE(registration.align(nullptr, 0, Pose::Identity()).converged);
  EXPECT_FALSE(registration.align(point, 1, Pose::Identity()).converged);
}
