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

// Ladder L1, full tier (scripts/check_core.sh full): 20 m loops on several fields, then one
// sensor error at a time. Covers: LIO-010, LIO-011, LIO-012

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "scenario.hpp"

using scenario::Outcome;
using scenario::Scenario;

namespace
{

void expect_l1(const Outcome & out, double max_horizontal = 0.10)
{
  EXPECT_EQ(out.faults, 0);
  EXPECT_EQ(out.dead_reckoned, 0);
  EXPECT_LT(out.drift_percent(), 1.0);
  EXPECT_LT(out.max_horizontal_error, max_horizontal);
  EXPECT_LT(std::abs(out.final_yaw_error), 0.01);
  EXPECT_LT(out.final_tilt_error, 0.003);
  EXPECT_EQ(out.map_refused, 0u);
}

}  // namespace

class LadderL1Fields : public ::testing::TestWithParam<int> {};

TEST_P(LadderL1Fields, LoopWithNoiseAndBias)
{
  Scenario s;
  s.world = scenario::rock_field(100 + GetParam(), 150);
  s.segments = scenario::loop_path();
  s.yaw = 0.9 * GetParam();
  s.imu.seed = s.lidar.seed = 7 + GetParam();
  const Outcome out = scenario::run(s);
  out.print("field " + std::to_string(GetParam()) + ", 20 m");
  expect_l1(out);
}

INSTANTIATE_TEST_SUITE_P(Seeds, LadderL1Fields, ::testing::Values(0, 1, 2, 3));

TEST(LadderL1, FullResolutionSweep)
{
  // Every column of the sensor (64k rays per sweep), as on the rover.
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::short_path();
  s.lidar.column_stride = 1;
  const Outcome out = scenario::run(s);
  out.print("full sweep, 10 m");
  expect_l1(out);
  EXPECT_LT(out.max_ms, 60.0);
}

TEST(LadderL1, LidarNoiseOnly)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::loop_path();
  scenario::make_perfect(&s);
  s.lidar.range_noise = 0.03;
  const Outcome out = scenario::run(s);
  out.print("lidar noise 3 cm");
  expect_l1(out);
}

TEST(LadderL1, ImuNoiseOnly)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::loop_path();
  scenario::make_perfect(&s);
  s.imu.gyro_noise = 5e-3;
  s.imu.accel_noise = 5e-2;
  const Outcome out = scenario::run(s);
  out.print("imu noise x5");
  expect_l1(out);
}

TEST(LadderL1, ImuBiasOnly)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::loop_path();
  scenario::make_perfect(&s);
  s.imu.gyro_bias = Eigen::Vector3d(8e-3, -6e-3, 5e-3);
  s.imu.accel_bias = Eigen::Vector3d(0.05, -0.04, 0.03);
  const Outcome out = scenario::run(s);
  out.print("imu bias, large");
  expect_l1(out);
}

TEST(LadderL1, LidarDropoutOnly)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::loop_path();
  scenario::make_perfect(&s);
  s.lidar.dropout = 0.5;
  const Outcome out = scenario::run(s);
  out.print("lidar dropout 50 %");
  expect_l1(out);
}
