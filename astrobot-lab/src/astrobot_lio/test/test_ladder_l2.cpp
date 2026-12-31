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

// Ladder L2, full tier: where the front end is hard.
// Covers: LIO-020, LIO-021, LIO-022, LIO-023, LIO-024, LIO-025

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <vector>

#include "scenario.hpp"

using astrobot_sim_lite::Segment;
using scenario::Outcome;
using scenario::Scenario;

namespace
{

void expect_l2(const Outcome & out, double max_horizontal = 0.25)
{
  EXPECT_EQ(out.faults, 0);
  EXPECT_EQ(out.gated, 0);
  EXPECT_LT(out.drift_percent(), 2.0);
  EXPECT_LT(out.max_horizontal_error, max_horizontal);
  EXPECT_EQ(out.map_refused, 0u);
}

}  // namespace

TEST(LadderL2, FeaturelessPlainIsReportedDegenerate)
{
  // Nothing but a plane: no LiDAR-inertial estimator can know how far it has driven. What is
  // required here is the report, and that the error stays within what the speed limit allows.
  Scenario s;
  s.world = scenario::rock_field(1, 0, 0.0);
  s.segments = scenario::loop_path();
  const Outcome out = scenario::run(s);
  out.print("featureless plain, no hint");
  EXPECT_EQ(out.faults, 0);
  EXPECT_GT(out.degenerate, 0.95 * out.tracked);
  EXPECT_LT(out.max_horizontal_error, 0.25 * 120.0);
  EXPECT_LT(out.final_tilt_error, 0.01);
  EXPECT_LT(std::abs(out.final_height_error), 0.05);
}

TEST(LadderL2, FeaturelessPlainWithASpeedHint)
{
  // The same plain with wheel odometry (3 % slip, noise): heading still comes from the gyro.
  Scenario s;
  s.world = scenario::rock_field(1, 0, 0.0);
  s.segments = scenario::loop_path();
  s.speed_hint = true;
  const Outcome out = scenario::run(s);
  out.print("featureless plain, speed hint");
  expect_l2(out, 0.8);
  EXPECT_GT(out.degenerate, 0.95 * out.tracked);
}

TEST(LadderL2, OneCorruptSweepIsRefused)
{
  // One sweep whose points are 0.2 m too high: the ground would pull the pose down by as much
  // in a tenth of a second, which the IMU rules out. Covers: LSN-02
  Scenario s;
  s.world = scenario::rock_field(36, 150);
  s.segments = scenario::short_path();
  s.corrupt_sweep = 300;
  const Outcome out = scenario::run(s);
  out.print("one corrupt sweep");
  EXPECT_EQ(out.gated, 1);
  EXPECT_LT(out.drift_percent(), 1.0);
  EXPECT_LT(out.max_error, 0.08);
}

TEST(LadderL2, ASidewaysCorruptSweepCannotYankThePose)
{
  // Shifted sideways within the matching distance: the rocks pull, the filter's prior holds.
  Scenario s;
  s.world = scenario::rock_field(36, 150);
  s.segments = scenario::short_path();
  s.corrupt_sweep = 300;
  s.corrupt_shift = Eigen::Vector3d(0.0, 0.12, 0.0);
  const Outcome out = scenario::run(s);
  out.print("one sideways sweep");
  EXPECT_LT(out.drift_percent(), 1.0);
  EXPECT_LT(out.max_horizontal_error, 0.08);
}

TEST(LadderL2, RollingGroundWithoutRocks)
{
  Scenario s;
  s.world = scenario::rock_field(1, 0, 0.10);
  s.segments = scenario::loop_path();
  const Outcome out = scenario::run(s);
  out.print("rolling ground, no rocks");
  // Every sweep is degenerate here, so the outcome moves with small changes (0.16 to 0.29 m
  // seen). The bound is the L2 target itself: 2 % of the 20 m.
  expect_l2(out, 0.40);
}

TEST(LadderL2, LongGentleSlope)
{
  Scenario s;
  s.world = scenario::rock_field(31, 60, 0.03);
  s.world.slope_x = 0.12;
  s.world.slope_y = 0.05;
  s.segments = {Segment::stop(2.0), Segment::line(12.0), Segment::turn(2.2), Segment::line(10.0),
    Segment::stop(1.0)};
  const Outcome out = scenario::run(s);
  out.print("slope 13 %");
  expect_l2(out);
}

TEST(LadderL2, CraterTraverse)
{
  Scenario s;
  s.world = scenario::rock_field(32, 80, 0.03);
  s.world.craters.push_back({40.0, 30.0, 6.0, 1.0, 0.2});
  s.segments = {Segment::stop(2.0), Segment::line(18.0), Segment::turn(2.0), Segment::line(4.0),
    Segment::stop(1.0)};
  const Outcome out = scenario::run(s);
  out.print("crater traverse");
  expect_l2(out);
}

TEST(LadderL2, PhysicsEngineImu)
{
  // The IMU as OmniLRS gives it, and rougher: about 60 Hz, wheel-contact jolts of 1 m/s^2 and
  // 0.025 rad/s per axis while moving (OmniLRS: 0.35 to 0.5 driving, bursts of 1 in turns;
  // gravity is 1.62), the accelerometer one sample late, no bias. The rover starts on a
  // 5-degree slope and turns in place first, as on the recorded seed 7, where a filter that
  // took the accelerometer for a quiet one (0.01) moved its gravity state by 4.8 degrees at
  // that turn. Measured here with 0.01: 2.1 degrees (0.9 with jolts of 0.45); with 0.1: 0.33.
  Scenario s;
  s.world = scenario::rock_field(36, 150, 0.03);
  s.world.slope_x = 0.07;
  s.world.slope_y = 0.05;
  s.imu.decimation = 3;
  s.imu.accel_jolt = 1.0;
  s.imu.gyro_jolt = 0.025;
  s.imu.accel_lag = 1;
  s.imu.accel_bias = Eigen::Vector3d::Zero();
  s.imu.gyro_bias = Eigen::Vector3d::Zero();
  s.segments = {Segment::stop(6.0), Segment::line(0.7), Segment::turn(1.2), Segment::line(6.0),
    Segment::turn(-2.0), Segment::line(5.0), Segment::arc(4.0, 0.9), Segment::line(4.0),
    Segment::stop(1.0)};
  const Outcome quiet = scenario::run(s);
  quiet.print("physics IMU, noise 0.01");
  std::printf(
    "[ladder] physics IMU: worst tilt error %.2f deg with accelerometer noise 0.01\n",
    quiet.max_tilt_error_all * 180.0 / M_PI);
  s.odometry.imu_noise.accel = 0.1;   // what the rover's configuration sets
  const Outcome out = scenario::run(s);
  out.print("physics IMU, noise 0.1");
  std::printf(
    "[ladder] physics IMU: worst tilt error %.2f deg with accelerometer noise 0.1\n",
    out.max_tilt_error_all * 180.0 / M_PI);
  expect_l2(out);
  EXPECT_LT(out.max_tilt_error_all, 1.0 * M_PI / 180.0);
}

TEST(LadderL2, FastTurns)
{
  Scenario s;
  s.world = scenario::rock_field(33, 150);
  s.segments = {Segment::stop(2.0), Segment::line(2.0), Segment::turn(3.0), Segment::turn(-5.0),
    Segment::line(2.0), Segment::turn(6.0), Segment::arc(3.0, 0.8), Segment::turn(-3.0),
    Segment::line(2.0), Segment::stop(1.0)};
  const Outcome out = scenario::run(s);
  out.print("fast turns");
  expect_l2(out);
}

TEST(LadderL2, PointTimesAreUsed)
{
  // A real sensor sweeps its field of view during the 0.1 s of a sweep; the simulated one
  // here does too (one time per column). The estimator places every point with the pose at
  // its own time. Without the times, the same turns smear each sweep.
  Scenario s;
  s.world = scenario::rock_field(33, 150);
  s.segments = {Segment::stop(2.0), Segment::line(2.0), Segment::turn(3.0), Segment::turn(-5.0),
    Segment::line(2.0), Segment::turn(6.0), Segment::arc(3.0, 0.8), Segment::turn(-3.0),
    Segment::line(2.0), Segment::stop(1.0)};
  const Outcome timed = scenario::run(s);
  timed.print("fast turns, point times");
  s.drop_point_times = true;
  const Outcome untimed = scenario::run(s);
  untimed.print("fast turns, no point times");
  expect_l2(timed);
  // Measured: 0.046 against 0.023 m rms, 0.140 against 0.058 m at worst.
  EXPECT_GT(untimed.rms_error, 1.5 * timed.rms_error);
  EXPECT_GT(untimed.max_horizontal_error, 1.5 * timed.max_horizontal_error);
}

TEST(LadderL2, ImuBiasStep)
{
  Scenario s;
  s.world = scenario::rock_field(34, 150);
  s.segments = scenario::loop_path();
  s.imu.bias_step_time = 40.0;
  s.imu.gyro_bias_step = Eigen::Vector3d(0.01, -0.008, 0.012);
  s.imu.accel_bias_step = Eigen::Vector3d(0.05, 0.04, -0.03);
  const Outcome out = scenario::run(s);
  out.print("imu bias step");
  expect_l2(out);
}

TEST(LadderL2, HalfTheFieldOfViewLost)
{
  Scenario s;
  s.world = scenario::rock_field(35, 150);
  s.segments = scenario::loop_path();
  s.blind_from = 30.0;
  s.blind_to = 60.0;
  const Outcome out = scenario::run(s);
  out.print("half blind for 30 s");
  // On this field the heading is pulled by about a degree in the first metres, blind or not
  // (open item in the progress file); the drift target stands.
  expect_l2(out, 0.30);
}

TEST(LadderL2, SparseRocks)
{
  // About one rock per 240 m^2.
  Scenario s;
  s.world = scenario::rock_field(21, 15);
  s.segments = scenario::loop_path();
  const Outcome out = scenario::run(s);
  out.print("15 rocks, 20 m");
  expect_l2(out);
}
