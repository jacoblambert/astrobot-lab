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

// The supervisor's decisions, on scripted estimator reports.
// Covers: LOC-01, LOC-02, LOC-05, LOC-06, LOC-08, LOC-09, SUP-01, SUP-02

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "astrobot_supervisor/health_supervisor.hpp"

using astrobot_supervisor::Config;
using astrobot_supervisor::EstimatorHealth;
using astrobot_supervisor::EstimatorSample;
using astrobot_supervisor::Recovery;
using astrobot_supervisor::Report;
using astrobot_supervisor::State;

namespace
{

struct Rig : astrobot_supervisor::Effects
{
  explicit Rig(const Config & config = Config())
  : core(config, *this) {}

  void start_estimator(uint64_t id, bool rebuild) override
  {
    starts.emplace_back(id, rebuild);
    if (answer) {core.estimator_started(id, accept, "configuration");}
  }
  void log_error(const std::string & message) override {errors.push_back(message);}

  /// Run for `seconds` in steps of 0.1 s, the estimator reporting `health` at each step.
  const Report & run(double seconds, EstimatorHealth health, double speed = 0.0)
  {
    sample.health = health;
    for (int i = 0; i < static_cast<int>(seconds * 10.0 + 0.5); ++i) {
      now += 0.1;
      sample.distance_since_anchor += 0.1 * speed;
      core.estimator(sample, now);
      core.tick(now, now);
    }
    return core.report();
  }
  /// Run with a silent estimator.
  const Report & silent(double seconds)
  {
    for (int i = 0; i < static_cast<int>(seconds * 10.0 + 0.5); ++i) {
      now += 0.1;
      core.tick(now, now);
    }
    return core.report();
  }
  void closure()
  {
    ++sample.closures_accepted;
    sample.distance_since_anchor = 0.0;
  }
  const Report & to_healthy()
  {
    run(1.0, EstimatorHealth::INITIALIZING);
    return run(2.5, EstimatorHealth::TRACKING);
  }
  /// The odometry gives up, restarts standing still and tracks again.
  const Report & restart()
  {
    run(2.0, EstimatorHealth::LOST);
    ++sample.epoch;
    run(1.0, EstimatorHealth::INITIALIZING);
    return run(2.5, EstimatorHealth::TRACKING);
  }

  astrobot_supervisor::HealthSupervisor core;
  EstimatorSample sample{EstimatorHealth::INITIALIZING, 1, 0.01, 0.0, 0};
  std::vector<std::pair<uint64_t, bool>> starts;
  std::vector<std::string> errors;
  bool answer{true};
  bool accept{true};
  double now{100.0};
};

}  // namespace

TEST(HealthSupervisor, StartsAtHomeWithoutAnyFix)
{
  Rig rig;
  const Report & first = rig.run(1.0, EstimatorHealth::INITIALIZING);
  ASSERT_EQ(rig.starts.size(), 1u);
  EXPECT_FALSE(rig.starts[0].second);
  EXPECT_EQ(first.state, State::STARTING);
  EXPECT_EQ(first.reason, "waiting_for_standstill");
  EXPECT_FALSE(first.motion_permitted);

  const Report & settling = rig.run(1.0, EstimatorHealth::TRACKING);
  EXPECT_EQ(settling.state, State::STARTING);
  EXPECT_EQ(settling.reason, "settling");
  EXPECT_FALSE(settling.motion_permitted);

  const Report & healthy = rig.run(1.5, EstimatorHealth::TRACKING);
  EXPECT_EQ(healthy.state, State::HEALTHY);
  EXPECT_EQ(healthy.reason, "validated");
  EXPECT_TRUE(healthy.motion_permitted);
  EXPECT_EQ(healthy.recovery, Recovery::NONE);
  EXPECT_EQ(healthy.epoch, 1u);
  // No fix was ever given, and none is needed to stay healthy.
  EXPECT_EQ(rig.run(600.0, EstimatorHealth::TRACKING).state, State::HEALTHY);
  EXPECT_TRUE(rig.errors.empty());
}

TEST(HealthSupervisor, ErrorBudgetAsksToReturnThenHolds)
{
  Rig rig;
  rig.to_healthy();
  // 0.18 m/s for 150 m: 0.05 + 0.01 + 0.005 * 150 = 0.81 m, inside the budget.
  const Report & near = rig.run(150.0 / 0.18, EstimatorHealth::TRACKING, 0.18);
  EXPECT_EQ(near.state, State::HEALTHY);
  EXPECT_NEAR(near.position_error, 0.81, 0.01);
  // 200 m: 1.06 m. The mission is asked to go back to known ground; it may still move.
  const Report & far = rig.run(50.0 / 0.18, EstimatorHealth::TRACKING, 0.18);
  EXPECT_EQ(far.state, State::DEGRADED);
  EXPECT_EQ(far.reason, "error_budget");
  EXPECT_EQ(far.recovery, Recovery::RETURN_TO_ANCHOR);
  EXPECT_TRUE(far.motion_permitted);
  // A closure ties the estimate to the map again.
  rig.closure();
  EXPECT_EQ(rig.run(0.2, EstimatorHealth::TRACKING).state, State::HEALTHY);
  // Ignored for 1000 m, the budget is spent: motion is held.
  const Report & spent = rig.run(1000.0 / 0.18, EstimatorHealth::TRACKING, 0.18);
  EXPECT_EQ(spent.state, State::DEGRADED);
  EXPECT_EQ(spent.reason, "error_budget_exceeded");
  EXPECT_EQ(spent.recovery, Recovery::STOP);
  EXPECT_FALSE(spent.motion_permitted);
  EXPECT_GE(spent.position_error, 5.0);
}

TEST(HealthSupervisor, DegenerateAsksToLookAroundAndALandmarkRecovers)
{
  Rig rig;
  rig.to_healthy();
  const Report & brief = rig.run(1.0, EstimatorHealth::DEGENERATE, 0.18);
  EXPECT_EQ(brief.state, State::DEGRADED);
  EXPECT_EQ(brief.reason, "degenerate");
  EXPECT_EQ(brief.recovery, Recovery::NONE);
  EXPECT_TRUE(brief.motion_permitted);
  const Report & lasting = rig.run(3.0, EstimatorHealth::DEGENERATE, 0.18);
  EXPECT_EQ(lasting.recovery, Recovery::LOOK_AROUND);
  EXPECT_TRUE(lasting.motion_permitted);
  // Tracking again, but what was driven blind stays in the budget until a closure.
  const Report & tracking = rig.run(1.0, EstimatorHealth::TRACKING, 0.18);
  EXPECT_EQ(tracking.state, State::HEALTHY);
  EXPECT_GT(tracking.position_error, 0.05 + 0.01 + 0.2 * 0.6);
  rig.closure();
  const Report & tied = rig.run(0.2, EstimatorHealth::TRACKING);
  EXPECT_LT(tied.position_error, 0.07);
}

TEST(HealthSupervisor, DegenerateForTooLongIsHeld)
{
  Rig rig;
  rig.to_healthy();
  // 0.2 m of error per metre driven degenerate: the 5 m budget is spent after 25 m.
  const Report & held = rig.run(26.0 / 0.18, EstimatorHealth::DEGENERATE, 0.18);
  EXPECT_EQ(held.reason, "error_budget_exceeded");
  EXPECT_FALSE(held.motion_permitted);
  EXPECT_EQ(held.recovery, Recovery::STOP);
  EXPECT_EQ(held.state, State::DEGRADED);
  // Held is not faulted: a closure from where it stands frees it.
  rig.closure();
  EXPECT_TRUE(rig.run(0.2, EstimatorHealth::TRACKING).motion_permitted);
}

TEST(HealthSupervisor, RestartAwayFromHomeHoldsThenRelocalises)
{
  Rig rig;
  rig.to_healthy();
  rig.run(100.0, EstimatorHealth::TRACKING, 0.18);
  const Report & lost = rig.run(1.0, EstimatorHealth::LOST);
  EXPECT_EQ(lost.state, State::STOPPING);
  EXPECT_EQ(lost.reason, "estimator_lost");
  EXPECT_FALSE(lost.motion_permitted);
  EXPECT_EQ(lost.recovery, Recovery::STOP);

  ++rig.sample.epoch;
  const Report & again = rig.run(1.0, EstimatorHealth::INITIALIZING);
  EXPECT_EQ(again.state, State::REINITIALIZING);
  EXPECT_EQ(again.reason, "waiting_for_standstill");
  EXPECT_FALSE(again.motion_permitted);
  EXPECT_EQ(again.epoch, 2u);
  EXPECT_EQ(rig.run(1.0, EstimatorHealth::TRACKING).state, State::REINITIALIZING);

  // Tracking, but the new run is not tied to the map: move, and look for known ground.
  const Report & untied = rig.run(1.5, EstimatorHealth::TRACKING);
  EXPECT_EQ(untied.state, State::DEGRADED);
  EXPECT_EQ(untied.reason, "relocalising");
  EXPECT_EQ(untied.recovery, Recovery::LOOK_AROUND);
  EXPECT_TRUE(untied.motion_permitted);
  EXPECT_GT(untied.position_error, 1.0);

  rig.closure();
  const Report & tied = rig.run(0.2, EstimatorHealth::TRACKING);
  EXPECT_EQ(tied.state, State::HEALTHY);
  EXPECT_TRUE(tied.motion_permitted);
  EXPECT_EQ(tied.recovery, Recovery::NONE);
  // The estimator was never started again: the map was kept.
  EXPECT_EQ(rig.starts.size(), 1u);
}

TEST(HealthSupervisor, FlappingEstimatorReachesFaulted)
{
  Rig rig;
  rig.to_healthy();
  // Healthy between restarts: a count of consecutive failures would never trip.
  for (int i = 0; i < 3; ++i) {
    rig.restart();
    rig.closure();
    EXPECT_EQ(rig.run(20.0, EstimatorHealth::TRACKING).state, State::HEALTHY) << i;
  }
  const Report & fourth = rig.restart();
  EXPECT_EQ(fourth.state, State::FAULTED);
  EXPECT_EQ(fourth.reason, "restart_budget_exhausted");
  EXPECT_FALSE(fourth.motion_permitted);
  // Faulted stays faulted, whatever the estimator says next.
  rig.closure();
  EXPECT_EQ(rig.run(30.0, EstimatorHealth::TRACKING).state, State::FAULTED);
}

TEST(HealthSupervisor, RestartsFarApartNeverExhaustTheBudget)
{
  Rig rig;
  rig.to_healthy();
  for (int i = 0; i < 12; ++i) {
    rig.restart();
    rig.closure();
    EXPECT_EQ(rig.run(300.0, EstimatorHealth::TRACKING).state, State::HEALTHY) << i;
  }
}

TEST(HealthSupervisor, WhatIsNotALocalizationFaultNeverFaults)
{
  Rig rig;
  rig.to_healthy();
  // No sensor data for 61 s.
  const Report & quiet = rig.silent(0.9);
  EXPECT_TRUE(quiet.motion_permitted);
  const Report & silent = rig.silent(0.3);
  EXPECT_EQ(silent.state, State::STOPPING);
  EXPECT_EQ(silent.reason, "waiting_for_sensor_data");
  EXPECT_FALSE(silent.motion_permitted);
  const Report & still_silent = rig.silent(61.0);
  EXPECT_EQ(still_silent.state, State::STOPPING);
  EXPECT_EQ(still_silent.reason, "no_sensor_data");
  ASSERT_EQ(rig.errors.size(), 1u);   // said once, not every tick
  EXPECT_EQ(rig.run(2.5, EstimatorHealth::TRACKING).state, State::HEALTHY);

  // A terrain fault for 61 s.
  rig.core.terrain(false, "tile_capacity");
  const Report & terrain = rig.run(61.0, EstimatorHealth::TRACKING);
  EXPECT_EQ(terrain.state, State::DEGRADED);
  EXPECT_FALSE(terrain.motion_permitted);
  rig.core.terrain(true, "");
  EXPECT_EQ(rig.run(0.2, EstimatorHealth::TRACKING).state, State::HEALTHY);

  // The simulation paused for 61 s of wall time.
  double wall = rig.now;
  for (int i = 0; i < 610; ++i) {
    wall += 0.1;
    rig.core.tick(rig.now, wall);
  }
  EXPECT_EQ(rig.core.report().state, State::HEALTHY);
  EXPECT_FALSE(rig.core.report().motion_permitted);
  EXPECT_EQ(rig.core.report().reason, "clock_paused");
  rig.now += 0.1;
  rig.core.estimator(rig.sample, rig.now);
  EXPECT_TRUE(rig.core.tick(rig.now, wall + 0.1).motion_permitted);

  // None of it used the restart budget: three restarts are still allowed.
  for (int i = 0; i < 3; ++i) {
    rig.restart();
    rig.closure();
    EXPECT_EQ(rig.run(1.0, EstimatorHealth::TRACKING).state, State::HEALTHY) << i;
  }
}

TEST(HealthSupervisor, EstimatorStartMayTakeAnyWallTimeWhileTheClockStands)
{
  Rig rig;
  rig.answer = false;
  for (int i = 0; i < 610; ++i) {
    rig.core.tick(0.0, 0.1 * i);
  }
  EXPECT_EQ(rig.core.report().state, State::STARTING);
  EXPECT_EQ(rig.core.report().reason, "starting_estimator");
  ASSERT_EQ(rig.starts.size(), 1u);   // asked once
  rig.core.estimator_started(rig.starts[0].first, true, "");
  EXPECT_EQ(rig.core.tick(0.0, 61.1).reason, "clock_paused");
  EXPECT_EQ(rig.to_healthy().state, State::HEALTHY);
}

TEST(HealthSupervisor, AWaitDoesNotCountTheTimeBeforeTheClockArrived)
{
  // Seen online (seed 42, Isaac Sim 6.2): the node ticked once before /clock arrived, the
  // simulator was already 45 s in, and the start "timed out" on the clock's first value.
  Rig rig;
  rig.answer = false;
  rig.core.tick(0.0, 0.0);
  const Report & first = rig.core.tick(45.0, 0.02);
  EXPECT_EQ(first.state, State::STARTING);
  EXPECT_EQ(first.reason, "starting_estimator");
  EXPECT_EQ(rig.core.tick(74.0, 0.04).reason, "starting_estimator");
  EXPECT_EQ(rig.core.tick(76.0, 0.06).state, State::FAULTED);   // the timeout still holds
}

TEST(HealthSupervisor, EveryWaitHasATimeoutAndSaysWhatItWaitsFor)
{
  {
    // A start that does not answer within the timeout is a fault.
    Rig rig;
    rig.answer = false;
    EXPECT_EQ(rig.silent(29.0).reason, "starting_estimator");
    const Report & late = rig.silent(2.0);
    EXPECT_EQ(late.state, State::FAULTED);
    EXPECT_EQ(late.reason, "estimator_start_timeout");
    // The answer to the abandoned request changes nothing.
    rig.core.estimator_started(rig.starts[0].first, true, "");
    EXPECT_EQ(rig.silent(1.0).state, State::FAULTED);
  }
  {
    // A configuration the estimator refuses will not fix itself.
    Rig rig;
    rig.accept = false;
    const Report & refused = rig.silent(0.1);
    EXPECT_EQ(refused.state, State::FAULTED);
    EXPECT_EQ(refused.reason, "estimator_rejected:configuration");
  }
  {
    // A rover that never stands still: the reason changes and it is logged once.
    Rig rig;
    EXPECT_EQ(rig.run(29.0, EstimatorHealth::INITIALIZING).reason, "waiting_for_standstill");
    const Report & late = rig.run(5.0, EstimatorHealth::INITIALIZING);
    EXPECT_EQ(late.state, State::STARTING);
    EXPECT_EQ(late.reason, "rover_not_still");
    EXPECT_EQ(rig.errors.size(), 1u);
    EXPECT_EQ(rig.run(2.5, EstimatorHealth::TRACKING).state, State::HEALTHY);
  }
}

TEST(HealthSupervisor, TerrainFaultIsReportedWithItsReasonWithinOneTick)
{
  Rig rig;
  rig.to_healthy();
  rig.core.terrain(false, "pose_history_exhausted");
  const Report & held = rig.run(0.1, EstimatorHealth::TRACKING);
  EXPECT_EQ(held.reason, "terrain:pose_history_exhausted");
  EXPECT_FALSE(held.motion_permitted);
  EXPECT_EQ(held.recovery, Recovery::STOP);
  rig.core.terrain(true, "");
  const Report & freed = rig.run(0.1, EstimatorHealth::TRACKING);
  EXPECT_EQ(freed.reason, "validated");
  EXPECT_TRUE(freed.motion_permitted);
}

TEST(HealthSupervisor, OperatorResetRebuildsFromFaulted)
{
  Rig rig;
  rig.to_healthy();
  rig.now -= 50.0;   // the clock runs backwards: a new mission is needed
  const Report & reversed = rig.run(0.1, EstimatorHealth::TRACKING);
  EXPECT_EQ(reversed.state, State::FAULTED);
  EXPECT_EQ(reversed.reason, "clock_reversed");

  rig.answer = false;
  rig.core.reset();
  const Report & rebuilding = rig.run(1.0, EstimatorHealth::TRACKING);
  EXPECT_EQ(rebuilding.state, State::REBUILDING);
  EXPECT_EQ(rebuilding.reason, "starting_estimator");
  EXPECT_FALSE(rebuilding.motion_permitted);
  ASSERT_EQ(rig.starts.size(), 2u);
  EXPECT_TRUE(rig.starts[1].second);   // from nothing: a new map
  // Reports of the estimator being replaced were not taken for the new one's.
  rig.core.estimator_started(rig.starts[1].first, true, "");
  rig.sample = EstimatorSample{EstimatorHealth::INITIALIZING, 1, 0.01, 0.0, 0};
  EXPECT_EQ(rig.run(1.0, EstimatorHealth::INITIALIZING).state, State::REBUILDING);
  EXPECT_EQ(rig.run(1.0, EstimatorHealth::TRACKING).reason, "settling");
  const Report & healthy = rig.run(1.5, EstimatorHealth::TRACKING);
  EXPECT_EQ(healthy.state, State::HEALTHY);
  EXPECT_EQ(healthy.epoch, 2u);
}

TEST(HealthSupervisor, StatusThatIsNotFiniteIsAFault)
{
  Rig rig;
  rig.to_healthy();
  rig.sample.sigma_horizontal = std::nan("");
  const Report & report = rig.run(0.1, EstimatorHealth::TRACKING);
  EXPECT_EQ(report.state, State::FAULTED);
  EXPECT_EQ(report.reason, "estimator_status_not_finite");
}
