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

// The estimator as the node will drive it. Covers: LIO-060, LIO-061, LIO-062

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "astrobot_lio/estimator.hpp"
#include "scenario.hpp"

using astrobot_lio::EstimatorOutput;
using astrobot_lio::Health;
using astrobot_lio::Pose;
using astrobot_sim_lite::Segment;

namespace
{

struct Drive
{
  uint64_t epochs{1};
  int registered{0};
  int restarts{0};
  int lost{0};
  int unfounded{0};   ///< sweeps reported as tracking that had no pose behind them
  int id_errors{0};
  int keyframes{0};
  int revisions{0};
  size_t reported{0};
  double final_error{0.0};      ///< m, map frame, base position
  double max_error{0.0};
  double max_ms{0.0};
  double keyframe_mismatch{0.0};  ///< m, between what was reported and what the map holds
};

/// Drive the segments; between `blind_from` and `blind_to` (s) the LiDAR returns nothing.
Drive drive(const std::vector<Segment> & segments, double blind_from, double blind_to)
{
  scenario::Scenario s;
  s.world = scenario::rock_field(81, 150);
  s.segments = segments;
  const astrobot_sim_lite::World world(s.world);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(s.x, s.y, s.yaw, s.segments, s.limits));
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, s.imu);
  const astrobot_sim_lite::Lidar lidar(s.lidar);
  astrobot_lio::EstimatorConfig config;
  config.odometry = s.odometry;
  astrobot_lio::Estimator estimator(config);

  const Pose start = trajectory.sample(0);
  Eigen::Matrix3d tilt;
  astrobot_lio::attitude_from_gravity(
    start.linear().transpose() * Eigen::Vector3d::UnitZ(), 1.0, &tilt);
  Pose map_from_world = Pose::Identity();
  map_from_world.linear() = tilt * start.linear().transpose();
  map_from_world.translation() = -(map_from_world.linear() * start.translation());

  Drive out;
  std::vector<Pose, Eigen::aligned_allocator<Pose>> reported;
  size_t next_imu = 0;
  uint64_t last_sweep_id = 0, last_keyframe = 0, last_revision = 0, epoch = 1;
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
    const bool blind = sweep.t_start >= blind_from && sweep.t_start < blind_to;
    const EstimatorOutput & o = estimator.add_sweep(
      sweep.t_start, sweep.t_end, sweep.xyz.data(), sweep.offset.data(),
      blind ? 0 : sweep.size());
    out.max_ms = std::max(out.max_ms, o.sweep.update_ms);
    out.restarts += o.restarted ? 1 : 0;
    out.lost += o.health == Health::LOST ? 1 : 0;
    out.unfounded += (o.health == Health::TRACKING || o.health == Health::DEGENERATE) &&
      !estimator.odometry().initialized() ? 1 : 0;
    if (o.epoch != epoch) {
      epoch = o.epoch;
      last_sweep_id = 0;
    }
    if (o.revised) {
      out.id_errors += o.revision == last_revision + 1 ? 0 : 1;
      last_revision = o.revision;
      ++out.revisions;
      for (const auto & update : *o.changed) {
        out.id_errors += update.id <= reported.size() ? 0 : 1;   // no keyframe skipped
        if (update.id == reported.size()) {
          reported.push_back(update.map_from_base);
        } else if (update.id < reported.size()) {
          reported[update.id] = update.map_from_base;
        }
      }
    }
    if (!o.registered) {continue;}
    ++out.registered;
    out.id_errors += o.sweep_id == last_sweep_id + 1 ? 0 : 1;
    last_sweep_id = o.sweep_id;
    out.id_errors += o.keyframe_id >= last_keyframe ? 0 : 1;
    out.id_errors += o.is_keyframe == (o.keyframe_id != last_keyframe || out.registered == 1) ?
      0 : 1;
    last_keyframe = o.keyframe_id;
    // The sweep's keyframe is known to the receiver, and the two ways to the map agree.
    out.id_errors += o.keyframe_id < reported.size() ? 0 : 1;
    const Pose map_from_base = o.map_from_odom * o.odom_from_base;
    const Pose truth = map_from_world * trajectory.pose(sweep.t_end);
    out.final_error = (map_from_base.translation() - truth.translation()).norm();
    out.max_error = std::max(out.max_error, out.final_error);
    if (std::getenv("ESTIMATOR_TRACE") != nullptr && out.registered % 50 == 0) {
      const Eigen::Vector3d e = map_from_base.translation() - truth.translation();
      const Pose odom_only = o.odom_from_base;
      std::printf(
        "  t %.1f kf %lu err xy %.3f z %+.3f | odom-frame err %.3f\n", sweep.t_end,
        static_cast<unsigned long>(o.keyframe_id), e.head<2>().norm(), e.z(),  // NOLINT
        (odom_only.translation() - truth.translation()).norm());
    }
  }
  out.epochs = estimator.epoch();
  out.keyframes = static_cast<int>(estimator.mapper().keyframes());
  out.reported = reported.size();
  for (size_t i = 0; i < reported.size() && i < estimator.mapper().keyframes(); ++i) {
    out.keyframe_mismatch = std::max(
      out.keyframe_mismatch, (reported[i].translation() -
      estimator.mapper().graph().pose(static_cast<int>(i)).translation()).norm());
  }
  return out;
}

void print(const char * name, const Drive & r)
{
  std::printf(
    "[estimator] %-22s registered %d  keyframes %d (reported %zu in %d revisions, mismatch "
    "%.4f m)  epochs %lu restarts %d lost %d  id errors %d  error final %.3f max %.3f m  "
    "max %.1f ms\n", name, r.registered, r.keyframes, r.reported, r.revisions,
    r.keyframe_mismatch, static_cast<unsigned long>(r.epochs), r.restarts, r.lost,  // NOLINT
    r.id_errors, r.final_error, r.max_error, r.max_ms);
}

}  // namespace

TEST(Estimator, ReportsEverySweepAndKeyframeInOrder)
{
  const Drive r = drive(
    {Segment::stop(2.0), Segment::line(6.0), Segment::arc(2.0, 3.0), Segment::line(3.0),
      Segment::stop(1.0)}, -1.0, -1.0);
  print("11 m", r);
  EXPECT_EQ(r.id_errors, 0);
  EXPECT_EQ(r.epochs, 1u);
  EXPECT_EQ(r.lost, 0);
  EXPECT_GE(r.keyframes, 10);
  EXPECT_EQ(r.reported, static_cast<size_t>(r.keyframes));
  EXPECT_LT(r.keyframe_mismatch, 0.003);
  // Until the first turn the accelerometer bias reads as tilt: 1 cm of height per metre.
  EXPECT_LT(r.max_error, 0.10);
}

TEST(Estimator, RestartsTheOdometryAndKeepsTheMap)
{
  // The rover stops; the LiDAR gives nothing for 2.5 s. After 2 s the odometry is restarted,
  // finds its attitude again standing still, and the map goes on under a new epoch.
  // The turn before the stop lets the odometry tell accelerometer bias from tilt, which the
  // restart then inherits. Speed 0.18 m/s: the stop begins near 42 s.
  const Drive r = drive(
    {Segment::stop(2.0), Segment::line(3.0), Segment::arc(2.0, 3.0), Segment::line(2.0),
      Segment::stop(9.0), Segment::line(5.0), Segment::stop(1.0)}, 44.5, 47.0);
  print("7 m, blind, 5 m", r);
  EXPECT_EQ(r.id_errors, 0);
  EXPECT_EQ(r.restarts, 1);
  EXPECT_EQ(r.unfounded, 0);
  EXPECT_EQ(r.epochs, 2u);
  EXPECT_GT(r.lost, 5);
  EXPECT_GE(r.keyframes, 10);
  EXPECT_EQ(r.reported, static_cast<size_t>(r.keyframes));
  EXPECT_LT(r.keyframe_mismatch, 0.003);
  EXPECT_LT(r.final_error, 0.08);
}
