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

// Ladder L1, quick tier: easy synthetic ground. Covers: LIO-010, LIO-011, LIO-012

#include <gtest/gtest.h>

#include <cmath>

#include "scenario.hpp"

using astrobot_sim_lite::Segment;
using scenario::Outcome;
using scenario::Scenario;

TEST(OdometryL1, RequiresGravity)
{
  astrobot_lio::OdometryConfig config;
  EXPECT_THROW(astrobot_lio::Odometry odometry(config), std::invalid_argument);
  config.gravity = 1.62;
  EXPECT_NO_THROW(astrobot_lio::Odometry odometry(config));
}

TEST(OdometryL1, StationaryRoverDoesNotDrift)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = {Segment::stop(15.0)};
  const Outcome out = scenario::run(s);
  out.print("stationary 15 s");
  EXPECT_EQ(out.faults, 0);
  EXPECT_EQ(out.dead_reckoned, 0);
  EXPECT_GT(out.tracked, 130);
  EXPECT_LT(out.max_error, 0.01);
  EXPECT_LT(std::abs(out.final_yaw_error), 0.002);
}

TEST(OdometryL1, PerfectSensorsLeaveOnlyTheMethodError)
{
  Scenario s;
  s.world = scenario::rock_field(12, 150);
  s.segments = scenario::short_path();
  scenario::make_perfect(&s);
  const Outcome out = scenario::run(s);
  out.print("perfect sensors, 10 m");
  EXPECT_EQ(out.faults, 0);
  EXPECT_EQ(out.dead_reckoned, 0);
  EXPECT_LT(out.max_error, 0.04);
  EXPECT_LT(out.final_tilt_error, 0.003);
}

TEST(OdometryL1, NoisyBiasedSensorsStayWithinOnePercent)
{
  Scenario s;
  s.world = scenario::rock_field(11, 150);
  s.segments = scenario::short_path();
  const Outcome out = scenario::run(s);
  out.print("noise and bias, 10 m");
  EXPECT_EQ(out.faults, 0);
  EXPECT_EQ(out.dead_reckoned, 0);
  EXPECT_GT(out.distance, 9.5);
  EXPECT_LT(out.drift_percent(), 1.0);
  EXPECT_LT(out.max_horizontal_error, 0.08);
  EXPECT_LT(std::abs(out.final_yaw_error), 0.01);
  // Gravity and accelerometer bias separate once the rover has turned.
  EXPECT_LT(out.final_tilt_error, 0.003);
  EXPECT_EQ(out.map_refused, 0u);
}
