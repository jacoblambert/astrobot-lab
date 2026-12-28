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

// The back end alone, fed with true poses to which a known drift is added.
// Covers: LIO-042, LIO-043, LIO-052, LIO-053, LIO-054, LIO-056

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "astrobot_lio/mapper.hpp"
#include "scenario.hpp"

using astrobot_lio::Mapper;
using astrobot_lio::MapperConfig;
using astrobot_lio::Pose;
using astrobot_lio::Vector3;

namespace
{

struct Drift
{
  double x{0.0}, y{0.0}, yaw{0.0};   ///< reached at the end of the run, grown linearly
};

struct Result
{
  int keyframes{0};
  int accepted{0};
  int rejected{0};
  int from_landmarks{0};
  int clouds{0};
  double final_error{0.0};     ///< m, live estimate at the end
  double drift_error{0.0};     ///< m, what the odometry alone would give at the end
  double ate_rms{0.0};
  double mean_rocks{0.0};
  double tilt{0.0};            ///< rad, of the map frame
};

/// `reset_at` (fraction of the run): the odometry restarts there, after `outage` seconds without
/// any pose, in a new frame.
Result drive(
  uint64_t seed, int rocks, double side, const Drift & drift, MapperConfig config,
  double reset_at = -1.0, double outage = 0.0, int laps = 1)
{
  astrobot_sim_lite::WorldConfig world_config = scenario::rock_field(seed, 0, 0.05);
  const double x = 30.0 - 0.25 * side, y = 30.0 - 0.5 * side;
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = seed;
  field.count = rocks;
  field.keep_out.push_back(Eigen::Vector3d(x, y, 1.5));
  world_config.rocks = astrobot_sim_lite::make_rock_field(world_config, field);
  const astrobot_sim_lite::World world(world_config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(x, y, 0.0, scenario::square_loop(side, 2.0, laps)));
  astrobot_sim_lite::LidarConfig lidar_config;
  lidar_config.column_stride = 4;
  lidar_config.range_noise = 0.01;
  const astrobot_sim_lite::Lidar lidar(lidar_config);

  config.cloud_sweep_stride = 1;   // one sweep in five is generated here
  Mapper mapper(config);
  const Pose origin = trajectory.pose(0.0);
  // The map frame the mapper will make: the first pose's frame, levelled.
  Pose level = Pose::Identity();
  {
    const Vector3 up = origin.linear().transpose() * Vector3::UnitZ();
    const Vector3 axis = up.cross(Vector3::UnitZ());
    if (axis.norm() > 1e-12) {
      level.linear() = astrobot_lio::exp_so3(
        axis.normalized() * std::atan2(axis.norm(), up.z()));
    }
  }
  const auto truth = [&](double t) {return Pose(level * origin.inverse() * trajectory.pose(t));};
  const double duration = trajectory.duration();
  Result out;
  std::vector<float> points;
  int traced = -1;
  Pose last_odom = Pose::Identity(), last_truth = Pose::Identity();
  Pose frame = Pose::Identity();   // the odometry frame in use, seen from the first one
  bool reset_done = false;
  for (int k = 1; k < lidar.sweeps(trajectory); k += 5) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    if (reset_at >= 0.0 && !reset_done && sweep.t_end >= reset_at * duration) {
      if (sweep.t_end < reset_at * duration + outage) {continue;}
      reset_done = true;
      frame.linear() = Eigen::AngleAxisd(1.0, Vector3::UnitZ()).toRotationMatrix();
      frame.translation() = Vector3(5.0, -3.0, 0.0);
      mapper.odometry_reset();
    }
    const Pose at_end = trajectory.pose(sweep.t_end);
    points.clear();
    for (size_t i = 0; i < sweep.size(); ++i) {
      const Vector3 p = at_end.inverse() * (trajectory.pose(sweep.t_start + sweep.offset[i]) *
        (lidar_config.base_from_lidar *
        Vector3(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2])));
      for (int c = 0; c < 3; ++c) {
        points.push_back(static_cast<float>(p[c]));
      }
    }
    const double f = sweep.t_end / duration;
    Pose drifted = Pose::Identity();
    drifted.linear() =
      Eigen::AngleAxisd(drift.yaw * f, Vector3::UnitZ()).toRotationMatrix();
    drifted.translation() = Vector3(drift.x * f, drift.y * f, 0.0);
    const Pose odom_from_base = frame * drifted * origin.inverse() * at_end;
    mapper.add_sweep(
      sweep.t_end, odom_from_base, at_end.linear().transpose() * Vector3::UnitZ(), 0.003,
      points.data(), points.size() / 3);
    if (std::getenv("MAPPER_TRACE") != nullptr && !mapper.busy() &&
      mapper.last_attempt().newer != traced)
    {
      const astrobot_lio::ClosureAttempt & a = mapper.last_attempt();
      traced = a.newer;
      std::printf(
        "  attempt %d-%d verdict %d landmarks %d (%d) matched %d inliers %.2f off %.3f "
        "rms %.3f obs %.4f/%.4f chi2 %.1f moved %.2f\n", a.older, a.newer,
        static_cast<int>(a.verdict), a.from_landmarks, a.landmark_inliers, a.fit.matched,
        a.fit.inlier_ratio, a.fit.outlier_ratio, a.fit.rms, a.fit.observability[0],
        a.fit.observability[3], a.chi2, a.correction);
    }
    const Pose reference = truth(sweep.t_end);
    last_odom = odom_from_base;
    last_truth = reference;
    out.drift_error = ((level * frame.inverse() * odom_from_base).translation() -
      reference.translation()).norm();
  }
  mapper.wait();   // with the search in the background: let the last one finish
  out.final_error =
    ((mapper.map_from_odom() * last_odom).translation() - last_truth.translation()).norm();
  if (std::getenv("MAPPER_TRACE") != nullptr) {
    std::printf(
      "  constellations tried %d, matched %d\n", mapper.landmark_trials(),
      mapper.landmark_matches());
  }
  out.keyframes = static_cast<int>(mapper.keyframes());
  out.accepted = mapper.closures_accepted();
  out.rejected = mapper.closures_rejected();
  out.from_landmarks = mapper.closures_from_landmarks();
  out.clouds = mapper.stored_clouds();
  double sum = 0.0;
  for (int i = 0; i < out.keyframes; ++i) {
    const double error = (mapper.graph().pose(i).translation() -
      truth(mapper.keyframe_stamp(i)).translation()).norm();
    sum += error * error;
    out.mean_rocks += static_cast<double>(mapper.keyframe_rocks(i).size()) / out.keyframes;
  }
  out.ate_rms = std::sqrt(sum / std::max(1, out.keyframes));
  // Tilt of the map frame: the first keyframe's up against the true one.
  out.tilt = std::acos(
    std::min(
      1.0, (mapper.graph().pose(0).linear() *
      (origin.linear().transpose() * Vector3::UnitZ())).z()));
  return out;
}

void print(const char * name, const Result & r)
{
  std::printf(
    "[mapper] %-34s keyframes %d  closures %d accepted (%d by landmarks) %d rejected  "
    "home error %.3f m (odometry alone %.3f)  ATE rms %.3f  rocks/keyframe %.1f  "
    "map tilt %.2f deg\n",
    name, r.keyframes, r.accepted, r.from_landmarks, r.rejected, r.final_error, r.drift_error,
    r.ate_rms, r.mean_rocks, r.tilt * 180.0 / M_PI);
}

}  // namespace

TEST(Mapper, ClosesASmallLoopFromItsOwnEstimate)
{
  const Result r = drive(71, 150, 14.0, Drift{0.3, -0.2, 0.01}, MapperConfig());
  print("50 m, drift 0.36 m", r);
  EXPECT_GE(r.accepted, 1);
  // What is left: the closure's share (9 % of 0.33 m) and the drift injected after it.
  EXPECT_LT(r.final_error, 0.08);
  EXPECT_LT(r.ate_rms, 0.15);
  EXPECT_LT(r.tilt, 0.005);
}

TEST(Mapper, LandmarksCloseALoopRegistrationCannotStartFrom)
{
  // 2.7 m of drift over 100 m: beyond what registration can start from. The heading drift is
  // kept to what the graph holds possible (0.0004 rad a keyframe): with 3 degrees the closure
  // is found and then refused as inconsistent, which is the check doing its work.
  const Drift drift{2.0, -1.8, 0.008};
  const Result with = drive(72, 150, 27.0, drift, MapperConfig());
  print("100 m, drift 2.7 m", with);
  EXPECT_GE(with.from_landmarks, 1);
  // The injected drift is 18 sigma of what the graph expects from the odometry, so the robust
  // kernel holds the closure back and a share of the drift stays. Real drift is far smaller.
  EXPECT_LT(with.final_error, 0.30);
  EXPECT_LT(with.ate_rms, 0.30);

  MapperConfig no_landmarks;
  no_landmarks.use_landmarks = false;
  const Result without = drive(72, 150, 27.0, drift, no_landmarks);
  print("100 m, drift 2.7 m, no landmarks", without);
  // Without them the loop stays open, or closes right: never a wrong closure.
  if (without.accepted > 0) {
    EXPECT_LT(without.final_error, 0.10);
  } else {
    EXPECT_GT(without.final_error, 2.0);
  }
}

TEST(Mapper, KeepsTheMapThroughAnOdometryReset)
{
  // Halfway round the loop the odometry restarts in another frame after 8 s (1.4 m) without
  // poses. The map goes on from where it was; the closure at home puts the second half right.
  const Result r = drive(71, 150, 14.0, Drift{0.3, -0.2, 0.01}, MapperConfig(), 0.5, 8.0);
  print("50 m, reset halfway", r);
  EXPECT_GE(r.accepted, 1);
  EXPECT_LT(r.final_error, 0.10);
  EXPECT_LT(r.ate_rms, 0.25);
  EXPECT_LT(r.tilt, 0.005);
}

TEST(Mapper, SearchInTheBackgroundGivesTheSameMap)
{
  // The node runs the search and the solve on the mapper's own thread, so that a sweep never
  // waits for them. Same loop, same bounds; and with a restart of the odometry, whose first
  // keyframe may have to wait for a search to end.
  const Result inline_run = drive(71, 150, 14.0, Drift{0.3, -0.2, 0.01}, MapperConfig());
  MapperConfig config;
  config.background = true;
  const Result r = drive(71, 150, 14.0, Drift{0.3, -0.2, 0.01}, config);
  print("50 m, search in the background", r);
  // A keyframe waits for a running search, so their number follows the machine's speed a
  // little (thread sanitizer build: 47 for 50).
  EXPECT_NEAR(r.keyframes, inline_run.keyframes, 8);
  EXPECT_GE(r.accepted, 1);
  EXPECT_LT(r.final_error, 0.08);
  EXPECT_LT(r.ate_rms, 0.15);
  EXPECT_LT(r.tilt, 0.005);
  const Result reset = drive(71, 150, 14.0, Drift{0.3, -0.2, 0.01}, config, 0.5, 8.0);
  print("50 m, reset, in the background", reset);
  EXPECT_GE(reset.accepted, 1);
  EXPECT_LT(reset.final_error, 0.10);
  EXPECT_LT(reset.ate_rms, 0.25);
}

TEST(Mapper, GroundDrivenAgainAddsNoClouds)
{
  // Three laps of the same loop: the clouds kept are those of one lap, give or take.
  const Result r = drive(71, 150, 14.0, Drift{0.5, -0.4, 0.02}, MapperConfig(), -1.0, 0.0, 3);
  print("3 x 50 m", r);
  std::printf("[mapper] clouds kept: %d of %d keyframes\n", r.clouds, r.keyframes);
  EXPECT_GT(r.keyframes, 140);
  EXPECT_LT(r.clouds, 75);
  EXPECT_GE(r.accepted, 3);
  EXPECT_LT(r.final_error, 0.08);
  EXPECT_LT(r.ate_rms, 0.10);
}

TEST(Mapper, BareGroundNeverCloses)
{
  // No rocks: nothing fixes a place, so nothing may be accepted, drift or not.
  const Result r = drive(73, 0, 14.0, Drift{0.3, 0.2, 0.01}, MapperConfig());
  print("50 m, bare ground", r);
  EXPECT_EQ(r.accepted, 0);
  EXPECT_LT(r.final_error, r.drift_error + 0.05);
}

TEST(Mapper, StopsAddingKeyframesAtItsCapacity)
{
  MapperConfig config;
  config.max_keyframes = 20;
  const Result r = drive(71, 150, 14.0, Drift{}, config);
  EXPECT_EQ(r.keyframes, 20);
}
