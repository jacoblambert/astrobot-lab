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

// Covers: GMP-08, GMP-09

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "accumulate.hpp"
#include "astrobot_lio/estimator.hpp"

using astrobot_groundmap::Pose;
using astrobot_groundmap::Vector3;
using astrobot_sim_lite::Segment;

namespace
{

astrobot_sim_lite::WorldConfig rocky(uint64_t seed)
{
  astrobot_sim_lite::WorldConfig world;
  world.size_x = 60.0;
  world.size_y = 60.0;
  world.waves.push_back({0.05, 0.40, 0.13, 0.3});
  world.waves.push_back({0.03, -0.17, 0.45, 1.1});
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = seed;
  field.count = 200;
  field.keep_out.push_back(Eigen::Vector3d(24.0, 24.0, 1.5));
  world.rocks = astrobot_sim_lite::make_rock_field(world, field);
  return world;
}

/// A closed square of about 50 m, starting with a turn in place.
std::vector<Segment> loop()
{
  std::vector<Segment> segments{Segment::stop(2.0), Segment::turn(2.0 * M_PI),
    Segment::line(4.5)};
  for (int side = 0; side < 4; ++side) {
    segments.push_back(Segment::arc(0.5 * M_PI * 2.0, 2.0));
    segments.push_back(Segment::line(side < 3 ? 9.0 : 4.5));
  }
  segments.push_back(Segment::stop(2.0));
  return segments;
}

/// Odometry that drifts with the distance travelled: 0.2 % sideways, 0.1 % up, 0.03 deg/m of
/// heading (several times what astrobot_lio shows on the recorded drives).
Pose drifted(const Pose & truth, double travelled)
{
  Pose out = truth;
  out.linear() =
    Eigen::AngleAxisd(5e-4 * travelled, Vector3::UnitZ()).toRotationMatrix() * truth.linear();
  out.translation() += Vector3(0.0, 2e-3 * travelled, 1e-3 * travelled);
  return out;
}

/// The loop with astrobot_lio in front of the map, as the node will run them.
accumulate::Score with_slam(const astrobot_sim_lite::WorldConfig & world_config)
{
  const astrobot_sim_lite::World world(world_config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(24.0, 24.0, 0.0, loop()));
  astrobot_sim_lite::ImuConfig imu_config;
  imu_config.base_from_imu.linear() =
    Eigen::AngleAxisd(M_PI, Vector3::UnitZ()).toRotationMatrix();
  imu_config.base_from_imu.translation() = Vector3(0.264, 0.0173, 0.2625);
  imu_config.gyro_noise = 1e-3;
  imu_config.accel_noise = 1e-2;
  imu_config.gyro_bias = Vector3(2e-3, -1e-3, 1.5e-3);
  imu_config.accel_bias = Vector3(0.02, -0.01, 0.015);
  imu_config.gyro_bias_walk = 1e-5;
  imu_config.accel_bias_walk = 1e-4;
  astrobot_sim_lite::LidarConfig lidar_config;
  lidar_config.range_noise = 0.01;
  lidar_config.column_stride = 4;
  astrobot_lio::EstimatorConfig config;
  config.odometry.gravity = astrobot_sim_lite::kLunarGravity;
  config.odometry.base_from_imu = imu_config.base_from_imu;
  config.odometry.base_from_lidar = lidar_config.base_from_lidar;
  config.odometry.max_speed = 0.25;
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, imu_config);
  const astrobot_sim_lite::Lidar lidar(lidar_config);
  astrobot_lio::Estimator estimator(config);
  astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};

  accumulate::Score score;
  Pose world_from_map = Pose::Identity();
  bool aligned = false;
  size_t next_imu = 0;
  double spent = 0.0;
  int closures = 0;
  for (int k = 0; k < lidar.sweeps(trajectory); ++k) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    while (next_imu < imu.size() && imu[next_imu].t <= sweep.t_end + 1e-9) {
      astrobot_lio::ImuMeasurement m;
      m.t = imu[next_imu].t;
      m.gyro = imu[next_imu].gyro;
      m.accel = imu[next_imu].accel;
      estimator.add_imu(m);
      ++next_imu;
    }
    const astrobot_lio::EstimatorOutput & o = estimator.add_sweep(
      sweep.t_start, sweep.t_end, sweep.xyz.data(), sweep.offset.data(), sweep.size());
    if (o.restarted) {map.restart();}
    if (!o.has_pose) {continue;}
    if (!aligned) {
      // The map frame is level: tie its position and heading to the world, not its tilt.
      world_from_map = accumulate::level_tie(
        trajectory.pose(sweep.t_end), o.map_from_odom * o.odom_from_base);
      aligned = true;
    }
    if (o.revised && o.changed != nullptr) {
      for (const astrobot_lio::KeyframeUpdate & update : *o.changed) {
        map.correct(update.id, update.map_from_base);
      }
      closures += o.correction ? 1 : 0;
    }
    if (!o.registered || o.points == nullptr) {continue;}
    const auto began = std::chrono::steady_clock::now();
    map.add_sweep(
      o.keyframe_id, o.is_keyframe, o.odom_from_base, o.map_from_odom, o.up_in_base,
      o.distance_since_anchor, o.points->data(), o.points->size() / 3);
    spent += std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    ++score.sweeps;
  }
  estimator.wait_for_back_end();
  score.ms_per_sweep = 1e3 * spent / std::max(1, score.sweeps);
  accumulate::assess(world, trajectory, map, &score, world_from_map);
  accumulate::print("loop 50 m, astrobot_lio", score);
  std::printf("[groundmap] closures reported to the map: %d\n", closures);
  return score;
}

}  // namespace

TEST(Corrections, ACorrectedMapIsTheMapOfTheCorrectedPoses)
{
  // The 50 m loop three ways: true poses; drifting poses; drifting poses, then every keyframe
  // corrected to its true pose. The third is the first, within what drift does inside a patch.
  const astrobot_sim_lite::WorldConfig config = rocky(41);
  const astrobot_sim_lite::World world(config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(24.0, 24.0, 0.0, loop()));
  accumulate::Drive drive;
  drive.sweep_stride = 3;

  astrobot_groundmap::GroundMap reference{astrobot_groundmap::Config()};
  accumulate::Score truth;
  accumulate::feed(world, trajectory, drive, &reference, &truth);
  accumulate::assess(world, trajectory, reference, &truth);
  accumulate::print("loop, true poses", truth);

  // Drift never lets the map reuse a patch: the estimate is not tied (as before a closure).
  std::vector<std::pair<uint64_t, Pose>, Eigen::aligned_allocator<std::pair<uint64_t, Pose>>>
  keyframes;
  drive.estimate = drifted;
  drive.keyframes = &keyframes;
  drive.tie_distance = 1e9;
  astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};
  accumulate::Score before, after;
  accumulate::feed(world, trajectory, drive, &map, &before);
  accumulate::assess(world, trajectory, map, &before);
  accumulate::print("loop, drifting poses", before);
  const size_t bytes = map.stats().bytes;

  const auto began = std::chrono::steady_clock::now();
  int moved = 0;
  for (const auto & keyframe : keyframes) {
    moved += map.correct(keyframe.first, keyframe.second) ? 1 : 0;
  }
  const double ms =
    1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  accumulate::assess(world, trajectory, map, &after);
  accumulate::print("loop, corrected", after);
  std::printf(
    "[groundmap] correction: %zu keyframes, %d patches moved, %.3f ms\n", keyframes.size(),
    moved, ms);

  EXPECT_GT(before.rms, 0.02);            // the drift is in the map
  EXPECT_GT(before.step_p95, 0.02);       // and patches disagree where the loop meets itself
  EXPECT_LT(after.rms, truth.rms + 0.004);
  EXPECT_LT(after.p95, truth.p95 + 0.008);
  EXPECT_LT(after.step_p95, 0.012);
  EXPECT_EQ(map.stats().bytes, bytes);    // nothing rewritten
  EXPECT_GT(moved, 5);
  EXPECT_LT(ms, 5.0);
}

TEST(WithSlam, TheMapOfALoopIsThinAndRight)
{
  // astrobot_lio in front (IMU with biases, 10 mm LiDAR noise), one loop closed at home.
  const accumulate::Score s = with_slam(rocky(41));
  EXPECT_GT(s.coverage, 0.9);
  EXPECT_LT(s.thickness, 0.005);
  EXPECT_LT(s.rms, 0.02);
  EXPECT_LT(s.p95, 0.04);
  EXPECT_LT(s.step_p95, 0.02);
}
