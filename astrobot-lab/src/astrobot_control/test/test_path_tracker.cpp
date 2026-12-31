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

// Covers: CTL-06, CTL-07, CTL-08, CTL-09, CTL-10, CTL-11, CTL-14, CTL-16, CTL-17, CTL-19

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "astrobot_control/path_tracker.hpp"

using astrobot_control::LocalCost;
using astrobot_control::PathTracker;
using astrobot_control::Pose2;
using astrobot_control::TrackerConfig;
using astrobot_control::TrackState;
using astrobot_control::Twist2;

namespace
{

// A 20 m square of ground centred on the origin.
struct Ground
{
  explicit Ground(uint8_t fill = 0)
  : cost(200 * 200, fill) {}
  void box(double x0, double y0, double x1, double y1, uint8_t value)
  {
    for (int r = 0; r < 200; ++r) {
      for (int c = 0; c < 200; ++c) {
        const double x = -10.0 + (c + 0.5) * 0.1;
        const double y = -10.0 + (r + 0.5) * 0.1;
        if (x > x0 && x < x1 && y > y0 && y < y1) {cost[r * 200 + c] = value;}
      }
    }
  }
  LocalCost grid() const {return {cost.data(), 200, 200, -10.0, -10.0, 0.1};}
  std::vector<uint8_t> cost;
};

std::vector<Pose2> line(double x0, double y0, double x1, double y1)
{
  std::vector<Pose2> out;
  const double length = std::hypot(x1 - x0, y1 - y0);
  const int n = static_cast<int>(std::ceil(length / 0.1));
  for (int i = 0; i <= n; ++i) {
    out.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, std::atan2(y1 - y0, x1 - x0)});
  }
  return out;
}

// The rover does what it is told.
void drive(Pose2 * pose, const Twist2 & u, double dt)
{
  pose->x += u.v * dt * std::cos(pose->yaw + 0.5 * u.w * dt);
  pose->y += u.v * dt * std::sin(pose->yaw + 0.5 * u.w * dt);
  pose->yaw += u.w * dt;
}

// Whether any part of the footprint is on a lethal cell.
bool touches(const Ground & ground, const Pose2 & pose, const TrackerConfig & c)
{
  for (double a = -c.half_length; a <= c.half_length + 1.0e-9; a += 0.05) {
    for (double b = -c.half_width; b <= c.half_width + 1.0e-9; b += 0.05) {
      const double x = pose.x + std::cos(pose.yaw) * a - std::sin(pose.yaw) * b;
      const double y = pose.y + std::sin(pose.yaw) * a + std::cos(pose.yaw) * b;
      const int ix = static_cast<int>(std::floor((x + 10.0) / 0.1));
      const int iy = static_cast<int>(std::floor((y + 10.0) / 0.1));
      if (ground.cost[iy * 200 + ix] == 100) {return true;}
    }
  }
  return false;
}

struct Drive
{
  TrackState state{TrackState::kIdle};
  double seconds{0.0};
  double worst_offset{0.0};
  bool touched{false};
  bool limits{true};
  double backed{0.0};
};

Drive follow(
  PathTracker * tracker, const Ground & ground, Pose2 * pose, double seconds,
  bool until_blocked = true)
{
  const TrackerConfig & c = tracker->config();
  Drive run;
  Twist2 previous;
  bool first = true;
  for (double t = 0.0; t < seconds; t += c.period) {
    Twist2 u;
    run.state = tracker->step(*pose, ground.grid(), &u);
    if (!first) {
      run.limits = run.limits && std::abs(u.v - previous.v) <= c.a_max * c.period + 1.0e-9 &&
        std::abs(u.w - previous.w) <= c.alpha_max * c.period + 1.0e-9;
    }
    run.limits = run.limits && u.v <= c.v_max + 1.0e-9 && u.v >= -c.v_reverse - 1.0e-9 &&
      std::abs(u.w) <= c.w_max + 1.0e-9;
    first = false;
    previous = u;
    drive(pose, u, c.period);
    run.backed += u.v < 0.0 ? -u.v * c.period : 0.0;
    run.touched = run.touched || touches(ground, *pose, c);
    run.seconds = t + c.period;
    if (run.state == TrackState::kTracking) {
      run.worst_offset = std::max(run.worst_offset, tracker->offset());
    }
    const bool still = u.v == 0.0 && u.w == 0.0;
    if (run.state == TrackState::kReached && still) {break;}
    if (run.state == TrackState::kBlocked && still && until_blocked) {break;}
  }
  return run;
}

}  // namespace

TEST(PathTracker, RefusesAConfigurationItCannotHonour)
{
  TrackerConfig config;
  config.w_samples = 12;   // no straight target
  EXPECT_THROW(PathTracker{config}, std::invalid_argument);
  config = TrackerConfig{};
  config.step = 0.05;      // finer than the control period
  EXPECT_THROW(PathTracker{config}, std::invalid_argument);
  config = TrackerConfig{};
  config.a_max = 0.0;
  EXPECT_THROW(PathTracker{config}, std::invalid_argument);
  PathTracker tracker{TrackerConfig{}};
  EXPECT_EQ(tracker.lattice(), 5 * 13 - 1 + 3);
  Twist2 u{1.0, 1.0};
  EXPECT_EQ(tracker.step({}, Ground().grid(), &u), TrackState::kIdle);
  EXPECT_DOUBLE_EQ(u.v, 0.0);
  EXPECT_DOUBLE_EQ(u.w, 0.0);
}

TEST(PathTracker, FollowsAStraightPathWithinItsLimitsAndStopsAtTheEnd)
{
  const Ground ground;
  PathTracker tracker{TrackerConfig{}};
  const auto path = line(-6.0, 0.0, 4.0, 0.0);
  tracker.set_path(path.data(), static_cast<int>(path.size()));
  Pose2 pose{-6.0, 0.06, 0.1};
  const Drive run = follow(&tracker, ground, &pose, 120.0);
  EXPECT_EQ(run.state, TrackState::kReached);
  EXPECT_TRUE(run.limits);
  EXPECT_LT(run.worst_offset, 0.15);   // from a start 0.06 m off and 6 degrees askew
  EXPECT_LT(std::abs(pose.y), 0.05);
  EXPECT_LE(std::hypot(pose.x - 4.0, pose.y), tracker.config().goal_tolerance);
  // 9.65 m at 0.18 m/s is 54 s; the ramps and the stop add a little.
  EXPECT_LT(run.seconds, 62.0);
  EXPECT_LT(tracker.remaining(), 0.4);
  EXPECT_DOUBLE_EQ(run.backed, 0.0);
}

TEST(PathTracker, TurnsOnTheSpotTowardAPathBehindIt)
{
  const Ground ground;
  PathTracker tracker{TrackerConfig{}};
  const auto path = line(0.0, 0.0, -5.0, 0.0);
  tracker.set_path(path.data(), static_cast<int>(path.size()));
  Pose2 pose{0.0, 0.0, 0.0};   // facing away
  double moved = 0.0;
  Twist2 u;
  for (int i = 0; i < 60 && std::abs(std::abs(pose.yaw) - M_PI) > 0.5; ++i) {
    tracker.step(pose, ground.grid(), &u);
    const Pose2 before = pose;
    drive(&pose, u, 0.1);
    moved += std::hypot(pose.x - before.x, pose.y - before.y);
  }
  EXPECT_LT(std::abs(std::abs(pose.yaw) - M_PI), 0.5);
  EXPECT_LT(moved, 0.6);
  const Drive run = follow(&tracker, ground, &pose, 120.0);
  EXPECT_EQ(run.state, TrackState::kReached);
  EXPECT_TRUE(run.limits);
}

TEST(PathTracker, TheSameInputsGiveTheSameCommands)
{
  Ground ground;
  ground.box(1.0, 0.5, 1.6, 1.1, 100);
  ground.box(-2.0, -1.0, -1.0, 1.0, 60);
  const auto path = line(-6.0, 0.0, 4.0, 0.5);
  std::vector<Twist2> first;
  for (int pass = 0; pass < 2; ++pass) {
    PathTracker tracker{TrackerConfig{}};
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{-6.0, -0.3, 0.4};
    for (int i = 0; i < 400; ++i) {
      Twist2 u;
      tracker.step(pose, ground.grid(), &u);
      drive(&pose, u, 0.1);
      if (pass == 0) {
        first.push_back(u);
      } else {
        ASSERT_EQ(u.v, first[i].v) << i;
        ASSERT_EQ(u.w, first[i].w) << i;
      }
    }
  }
}

TEST(PathTracker, GoesAroundWhatStandsBesideThePathAndStopsBeforeWhatStandsOnIt)
{
  const TrackerConfig config;
  {
    // A rock whose edge is 0.25 m from the path: the footprint (0.435 m) would clip it.
    Ground ground;
    ground.box(-0.3, 0.25, 0.3, 0.85, 100);
    PathTracker tracker{config};
    const auto path = line(-5.0, 0.0, 5.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{-5.0, 0.0, 0.0};
    const Drive run = follow(&tracker, ground, &pose, 200.0);
    EXPECT_EQ(run.state, TrackState::kReached);
    EXPECT_FALSE(run.touched);
    EXPECT_TRUE(run.limits);
    EXPECT_GT(run.worst_offset, 0.15);
  }
  {
    // A wall across the path: the rover stops short of it and says so.
    Ground ground;
    ground.box(0.0, -10.0, 0.4, 10.0, 100);
    PathTracker tracker{config};
    const auto path = line(-5.0, 0.0, 5.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{-5.0, 0.0, 0.0};
    const Drive run = follow(&tracker, ground, &pose, 200.0, false);
    EXPECT_FALSE(run.touched);
    EXPECT_TRUE(run.limits);
    EXPECT_NE(run.state, TrackState::kReached);
    EXPECT_LT(pose.x, -config.half_length + 0.05);
    EXPECT_GT(tracker.remaining(), 4.5);
  }
  {
    // Boxed in on every side, with no room for the turns of a coarse lattice: nothing is
    // admissible.
    Ground ground(100);
    ground.box(-0.7, -0.5, 0.7, 0.5, 0);
    TrackerConfig coarse;
    coarse.w_samples = 3;
    PathTracker tracker{coarse};
    const auto path = line(0.0, 0.0, 5.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{0.0, 0.0, 0.0};
    Twist2 u;
    EXPECT_EQ(tracker.step(pose, ground.grid(), &u), TrackState::kBlocked);
    EXPECT_EQ(tracker.admissible(), 0);
    EXPECT_DOUBLE_EQ(u.v, 0.0);
    EXPECT_DOUBLE_EQ(u.w, 0.0);
  }
}

TEST(PathTracker, StaysOnACornerWhenToldHowTheRoverAnswersItsCommands)
{
  // A skid-steered rover that turns at 0.45 of the commanded rate and drives 1.1 times as
  // fast (measured in the simulator), on a path that starts 80 degrees off its heading.
  const auto worst = [](double turn_response, double speed_response) {
    Ground ground;
    TrackerConfig config;
    config.turn_response = turn_response;
    config.speed_response = speed_response;
    PathTracker tracker{config};
    const auto path = line(0.0, 0.0, 0.7, 4.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{0.0, 0.0, 0.0};
    double offset = 0.0;
    TrackState state = TrackState::kIdle;
    for (double t = 0.0; t < 120.0 && state != TrackState::kReached; t += config.period) {
      Twist2 u;
      state = tracker.step(pose, ground.grid(), &u);
      drive(&pose, {1.1 * u.v, 0.45 * u.w}, config.period);
      offset = std::max(offset, tracker.offset());
    }
    EXPECT_EQ(state, TrackState::kReached);
    return offset;
  };
  const double unaware = worst(1.0, 1.0);
  const double aware = worst(0.45, 1.1);
  RecordProperty("offset_unaware", std::to_string(unaware));
  RecordProperty("offset_aware", std::to_string(aware));
  std::printf("worst offset: %.2f m unaware, %.2f m aware\n", unaware, aware);
  EXPECT_GT(unaware, aware + 0.1);
  EXPECT_LT(aware, 0.25);
}

TEST(PathTracker, MovesOffLethalCellsItAlreadyTouches)
{
  // The front of the footprint overlaps a rock by 0.15 m (the map marked it late); the path
  // leads away behind the rover.
  Ground ground;
  ground.box(0.45, -0.3, 1.2, 0.3, 100);
  const TrackerConfig config;
  PathTracker tracker{config};
  Pose2 pose{0.0, 0.0, 0.0};
  ASSERT_TRUE(touches(ground, pose, config));
  // The ground behind was driven over to get here.
  Twist2 u;
  for (double x = -3.0; x < 0.0; x += 0.1) {
    tracker.step({x, 0.0, 0.0}, Ground().grid(), &u);
  }
  tracker.held();
  const auto path = line(0.0, 0.0, -4.0, 1.0);
  tracker.set_path(path.data(), static_cast<int>(path.size()));
  EXPECT_NE(tracker.step(pose, ground.grid(), &u), TrackState::kBlocked);
  EXPECT_GT(tracker.admissible(), 0);
  const Drive run = follow(&tracker, ground, &pose, 200.0);
  EXPECT_EQ(run.state, TrackState::kReached);
  EXPECT_TRUE(run.limits);
  EXPECT_FALSE(touches(ground, pose, config));
}

// CTL-17
TEST(PathTracker, SlowsDownOverCostlyGroundInProportionToItsWorstCell)
{
  // Two bands across a straight path: half the highest crossable cost, then all of it.
  Ground ground;
  ground.box(-5.0, -3.0, -3.0, 3.0, 45);
  ground.box(0.0, -3.0, 2.0, 3.0, 90);
  TrackerConfig config;
  PathTracker tracker(config);
  const auto path = line(-8.0, 0.0, 6.0, 0.0);
  tracker.set_path(path.data(), static_cast<int>(path.size()));
  Pose2 pose{-8.0, 0.0, 0.0};
  double free_top = 0.0, half_top = 0.0, full_top = 0.0, after_top = 0.0;
  bool reached = false;
  for (double t = 0.0; t < 200.0 && !reached; t += config.period) {
    Twist2 u;
    reached = tracker.step(pose, ground.grid(), &u) == TrackState::kReached;
    // The footprint reaches half_length ahead of and behind the base.
    const double front = pose.x + config.half_length, back = pose.x - config.half_length;
    if (front < -5.1) {
      free_top = std::max(free_top, u.v);
    } else if (front > -4.9 && back < -3.1) {
      half_top = std::max(half_top, u.v);
    } else if (front > 0.1 && back < 1.9) {
      full_top = std::max(full_top, u.v);
    } else if (back > 2.1 && pose.x < 4.5) {
      after_top = std::max(after_top, u.v);
    }
    drive(&pose, u, config.period);
  }
  EXPECT_TRUE(reached);
  EXPECT_NEAR(free_top, config.v_max, 1.0e-9);
  EXPECT_LE(half_top, 0.5 * (config.v_max + config.costly_speed) + 1.0e-9);
  EXPECT_GT(half_top, config.costly_speed);
  EXPECT_LE(full_top, config.costly_speed + 1.0e-9);
  EXPECT_GT(full_top, 0.0);
  EXPECT_NEAR(after_top, config.v_max, 1.0e-9);   // and speeds up again
}

// CTL-16
TEST(PathTracker, TurnsTheLongWayOrBacksOffWhenARockStandsByACorner)
{
  // Seed 411, rough world: free ground under the rover, a rock just ahead of its front right
  // corner, and a path that starts off to the left behind it. The turn to the left would sweep
  // the corner through the rock.
  const TrackerConfig config;
  for (const bool both_sides : {false, true}) {
    Ground ground;
    ground.box(0.62, -0.52, 0.85, -0.28, 100);
    // With a second rock straight ahead the turn to the right is closed as well (the front
    // left corner would sweep through it): only backing straight makes room.
    if (both_sides) {ground.box(0.68, -0.1, 0.85, 0.1, 100);}
    PathTracker tracker{config};
    Pose2 pose{0.0, 0.0, 0.0};
    ASSERT_FALSE(touches(ground, pose, config));
    Twist2 u;
    for (double x = -3.0; x < 0.0; x += 0.1) {
      tracker.step({x, 0.0, 0.0}, Ground().grid(), &u);
    }
    tracker.held();
    const auto path = line(0.0, 0.0, -1.5, 3.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    const Drive run = follow(&tracker, ground, &pose, 200.0);
    std::printf(
      "rock by the corner%s: %s after %.0f s, %.2f m backed\n", both_sides ? "s" : "",
      run.state == TrackState::kReached ? "reached" : "not reached", run.seconds, run.backed);
    EXPECT_EQ(run.state, TrackState::kReached);
    EXPECT_FALSE(run.touched);
    EXPECT_TRUE(run.limits);
    EXPECT_LT(run.seconds, 90.0);
  }
}

TEST(PathTracker, CreepsBackTheWayItCameWhenThePaddedFootprintLeavesNoMotion)
{
  // The rover drives up to a place on clear ground. Then rocks grow in the map around it, as
  // they do when it comes near them: beside it under the padding, ahead of it, and behind it
  // where the padding would touch as soon as it backed. No motion keeps the padded footprint
  // off more lethal cells than it is on (seed 42, rough world: the rover stood for good).
  TrackerConfig body;
  body.half_length -= body.padding;
  body.half_width -= body.padding;
  for (const bool escape : {false, true}) {
    TrackerConfig config;
    if (!escape) {config.escape_padding = config.padding;}   // nothing to give up
    PathTracker tracker{config};
    Ground ground;
    auto path = line(-3.0, 0.0, 0.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{-3.0, 0.0, 0.0};
    ASSERT_EQ(follow(&tracker, ground, &pose, 60.0).state, TrackState::kReached);
    const double x = std::floor(pose.x * 10.0) / 10.0;      // cell edge at or behind the rover
    ground.box(x - 0.2, 0.4, x + 0.7, 0.6, 100);            // beside it, left and right
    ground.box(x - 0.2, -0.6, x + 0.7, -0.4, 100);
    ground.box(x + 0.7, -0.6, x + 0.9, 0.6, 100);           // ahead
    ground.box(x - 1.2, 0.4, x - 0.6, 0.6, 100);            // behind, beside its way back
    ground.box(x - 1.2, -0.6, x - 0.6, -0.4, 100);
    path = line(pose.x, pose.y, -3.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    int escapes = 0;
    int blocked = 0;
    bool body_touched = false;
    TrackState state = TrackState::kIdle;
    for (double t = 0.0; t < 120.0 && state != TrackState::kReached; t += config.period) {
      Twist2 u;
      state = tracker.step(pose, ground.grid(), &u);
      escapes += tracker.escaping() ? 1 : 0;
      blocked += state == TrackState::kBlocked ? 1 : 0;
      if (tracker.escaping()) {EXPECT_LE(std::abs(u.v), config.escape_speed + 1.0e-9);}
      drive(&pose, u, config.period);
      body_touched = body_touched || touches(ground, pose, body);
    }
    std::printf(
      "rocks grown around the rover, %s: %d escape steps, %d blocked steps, ends at x %.2f\n",
      escape ? "with the escape" : "without", escapes, blocked, pose.x);
    EXPECT_FALSE(body_touched);
    if (escape) {
      EXPECT_GT(escapes, 0);
      EXPECT_EQ(state, TrackState::kReached);
    } else {
      EXPECT_EQ(escapes, 0);
      EXPECT_GT(blocked, 1000);   // it stands there
    }
  }
}

TEST(PathTracker, DoesNotBackOntoGroundItNeverSawAndCreepsOntoItForward)
{
  const TrackerConfig config;
  // Everything unknown except a wall ahead: forward is closed, backing would be blind.
  {
    Ground ground(255);
    ground.box(0.7, -10.0, 1.2, 10.0, 100);
    PathTracker tracker{config};
    const auto path = line(0.0, 0.0, -4.0, 0.0);
    // A path straight behind, the rover between walls it cannot turn in.
    ground.box(-10.0, 0.5, 10.0, 0.9, 100);
    ground.box(-10.0, -0.9, 10.0, -0.5, 100);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{0.0, 0.0, 0.0};
    const Drive run = follow(&tracker, ground, &pose, 30.0);
    EXPECT_NE(run.state, TrackState::kReached);
    EXPECT_DOUBLE_EQ(run.backed, 0.0);
    EXPECT_LT(std::hypot(pose.x, pose.y), 0.1);
    EXPECT_FALSE(run.touched);
  }
  // The same corridor, but the rover drove in: it backs out over its own track.
  {
    Ground ground(255);
    ground.box(0.7, -10.0, 1.2, 10.0, 100);
    ground.box(-10.0, 0.5, 10.0, 0.9, 100);
    ground.box(-10.0, -0.9, 10.0, -0.5, 100);
    PathTracker tracker{config};
    Twist2 u;
    for (double x = -4.0; x < 0.0; x += 0.1) {
      tracker.step({x, 0.0, 0.0}, ground.grid(), &u);
    }
    tracker.held();
    const auto path = line(0.0, 0.0, -3.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{0.0, 0.0, 0.0};
    const Drive run = follow(&tracker, ground, &pose, 120.0);
    EXPECT_EQ(run.state, TrackState::kReached);
    EXPECT_GT(run.backed, 2.0);
    EXPECT_FALSE(run.touched);
  }
  // Forward onto unknown ground: no faster than the creep speed.
  {
    const Ground ground(255);
    PathTracker tracker{config};
    const auto path = line(0.0, 0.0, 3.0, 0.0);
    tracker.set_path(path.data(), static_cast<int>(path.size()));
    Pose2 pose{0.0, 0.0, 0.0};
    double fastest = 0.0;
    for (int i = 0; i < 200; ++i) {
      Twist2 u;
      tracker.step(pose, ground.grid(), &u);
      fastest = std::max(fastest, u.v);
      drive(&pose, u, 0.1);
    }
    EXPECT_GT(pose.x, 1.0);
    EXPECT_LE(fastest, config.unknown_speed + 1.0e-9);
  }
}
