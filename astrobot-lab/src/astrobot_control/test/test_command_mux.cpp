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

// Covers: CTL-01, CTL-02, CTL-04

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "astrobot_control/command_mux.hpp"

namespace astrobot_control
{

namespace
{

/// A mux with a fresh permission and a fresh navigation command of 0.1 m/s at t = 0.05.
CommandMux localized_mux()
{
  CommandMux mux;
  mux.localization(true, 0.0);
  mux.localization(true, 0.05);
  mux.nav({0.1, 0.0}, 0.05);
  return mux;
}

/// Step the mux every 50 ms from `from` to `to`, feeding it `command` and, when `status` is
/// set, the permission; returns the largest rise of the linear output between two steps.
double run(
  CommandMux & mux, double from, double to, const Command & command, bool status = true,
  bool permitted = true)
{
  double rise = 0.0;
  for (double t = from; t < to - 1e-9; t += 0.05) {
    if (status) {mux.localization(permitted, t);}
    mux.nav(command, t);
    const double before = std::abs(mux.last_output().linear);
    rise = std::max(rise, std::abs(mux.step(t).linear) - before);
  }
  return rise;
}

}  // namespace

TEST(CommandMux, LocalizationLossInhibitsNavAndTeleop) {
  auto mux = localized_mux();
  EXPECT_EQ(mux.select(0.06, nullptr).linear, 0.1);
  EXPECT_EQ(mux.select(1.0, nullptr).linear, 0.0);  // permission heartbeat stale
  mux.localization(false, 0.07);
  EXPECT_EQ(mux.select(0.08, nullptr).linear, 0.0);  // denied: the cached command is dropped
  mux.localization(true, 0.09);
  EXPECT_EQ(mux.select(0.10, nullptr).linear, 0.0);  // and does not come back with permission
  mux.nav({0.1, 0.0}, 0.11);
  EXPECT_EQ(mux.select(0.12, nullptr).linear, 0.1);
}

TEST(CommandMux, NonfiniteCommandIsZero) {
  CommandMux mux;
  for (double value : {std::nan(""), std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()})
  {
    EXPECT_EQ(mux.limit({value, 0.0}).linear, 0.0);
  }
}

// CTL-04
TEST(CommandMux, DefaultsAreTheRoversLimitsAndNeedPermission) {
  const MuxConfig config;
  EXPECT_EQ(config.max_linear, 0.18);
  EXPECT_EQ(config.max_angular, 0.8);
  EXPECT_EQ(config.max_linear_accel, 0.25);
  EXPECT_EQ(config.max_angular_accel, 1.0);
  EXPECT_TRUE(config.require_localization);
  CommandMux mux;
  mux.nav({0.1, 0.0}, 0.0);
  std::string source;
  EXPECT_EQ(mux.select(0.01, &source).linear, 0.0);  // no permission yet
  EXPECT_EQ(source, "hold");
}

// CTL-01
TEST(CommandMux, OutputRampsUpAfterAHoldAndStopsAtOnce) {
  CommandMux mux;
  const Command full{0.18, 0.8};
  // From rest the command is approached within the acceleration limits.
  EXPECT_LE(run(mux, 0.0, 2.0, full), 0.25 * 0.05 + 1e-9);
  EXPECT_DOUBLE_EQ(mux.last_output().linear, 0.18);
  EXPECT_DOUBLE_EQ(mux.last_output().angular, 0.8);
  // Permission dropped for 0.15 s mid-stream: zero at once.
  run(mux, 2.0, 2.15, full, true, false);
  EXPECT_EQ(mux.last_output().linear, 0.0);
  EXPECT_EQ(mux.last_output().angular, 0.0);
  // Granted again: the first output is one acceleration step, not the full command.
  mux.localization(true, 2.15);
  mux.nav(full, 2.15);
  const Command first = mux.step(2.15);
  EXPECT_NEAR(first.linear, 0.25 * 0.05, 1e-9);
  EXPECT_NEAR(first.angular, 1.0 * 0.05, 1e-9);
  EXPECT_LE(run(mux, 2.2, 4.0, full), 0.25 * 0.05 + 1e-9);
  EXPECT_DOUBLE_EQ(mux.last_output().linear, 0.18);
  // A slower command goes out at once; the other direction starts from zero.
  mux.nav({0.05, 0.0}, 4.0);
  mux.localization(true, 4.0);
  EXPECT_DOUBLE_EQ(mux.step(4.0).linear, 0.05);
  mux.nav({-0.08, 0.0}, 4.05);
  mux.localization(true, 4.05);
  EXPECT_NEAR(mux.step(4.05).linear, -0.25 * 0.05, 1e-9);
  // A loop that stalled for a second releases no more than 0.1 s of acceleration.
  mux.nav({-0.08, 0.0}, 5.05);
  mux.localization(true, 5.05);
  EXPECT_GE(mux.step(5.05).linear, -0.25 * 0.05 - 0.25 * 0.1 - 1e-9);
}

// CTL-02
TEST(CommandMux, ALatePermissionHoldsOnlyWhileItIsLate) {
  MuxConfig config;
  config.localization_timeout_s = 0.5;
  CommandMux mux(config);
  const Command command{0.1, 0.0};
  run(mux, 0.0, 2.0, command);
  // Permissions at 50 Hz with gaps of up to 150 ms: never a zero output.
  int zeros = 0;
  double t = 2.0, last_status = 2.0;
  for (int i = 0; i < 400; ++i, t += 0.01) {
    const double gap = (i % 7 == 0) ? 0.15 : 0.02;
    if (t - last_status >= gap) {
      mux.localization(true, t);
      last_status = t;
    }
    mux.nav(command, t);
    if (i % 5 == 0 && mux.step(t).linear == 0.0) {++zeros;}
  }
  EXPECT_EQ(zeros, 0);
  // No permission for longer than the timeout: held, though commands keep coming.
  std::string source;
  for (double end = t + 0.7; t < end; t += 0.05) {
    mux.nav(command, t);
    mux.step(t, &source);
  }
  EXPECT_EQ(mux.last_output().linear, 0.0);
  EXPECT_EQ(source, "hold");
  // Back: the command that is still fresh resumes, ramping up.
  mux.localization(true, t);
  mux.nav(command, t);
  const double first = mux.step(t).linear;
  EXPECT_GT(first, 0.0);
  EXPECT_LE(first, 0.25 * 0.05 + 1e-9);
}

TEST(CommandMux, TeleopOverridesNavInAutoAndLimitsApply) {
  MuxConfig config;
  config.require_localization = false;
  CommandMux mux(config);
  mux.nav({0.1, 0.0}, 0.0);
  mux.teleop({5.0, -9.0}, 0.0);
  std::string source;
  const auto out = mux.select(0.1, &source);
  EXPECT_EQ(source, "teleop");
  EXPECT_EQ(out.linear, 0.18);
  EXPECT_EQ(out.angular, -0.8);
  mux.set_mode("nav");
  EXPECT_EQ(mux.select(0.1, &source).linear, 0.1);
  mux.set_estop(true);
  EXPECT_EQ(mux.select(0.1, &source).linear, 0.0);
}

}  // namespace astrobot_control
