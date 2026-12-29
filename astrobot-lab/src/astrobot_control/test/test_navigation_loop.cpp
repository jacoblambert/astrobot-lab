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

// Covers: CTL-12, CTL-18

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "astrobot_control/path_tracker.hpp"
#include "astrobot_planning/planner.hpp"

using astrobot_control::LocalCost;
using astrobot_control::PathTracker;
using astrobot_control::Pose2;
using astrobot_control::TrackerConfig;
using astrobot_control::TrackState;
using astrobot_control::Twist2;
using astrobot_planning::CostField;
using astrobot_planning::PlanCode;
using astrobot_planning::Planner;
using astrobot_planning::PlannerConfig;
using astrobot_planning::PlanStats;

// Every allocation of this program is counted, so a test can show that a call makes none.
static std::atomic<int> g_allocations{0};

void * operator new(std::size_t size)
{
  ++g_allocations;
  void * p = std::malloc(size == 0 ? 1 : size);
  if (p == nullptr) {throw std::bad_alloc();}
  return p;
}
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}

namespace
{

// Allocations and wall time of the calls made between start() and stop().
struct Budget
{
  void start()
  {
    allocations_before = g_allocations.load();
    began = std::chrono::steady_clock::now();
  }
  void stop()
  {
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - began).count();
    allocations += g_allocations.load() - allocations_before;
    worst_ms = std::max(worst_ms, ms);
    total_ms += ms;
    ++calls;
  }
  int allocations{0};
  int allocations_before{0};
  double worst_ms{0.0};
  double total_ms{0.0};
  int calls{0};
  std::chrono::steady_clock::time_point began;
};

constexpr int kSide = 400;          // a 40 m square centred on the origin
constexpr double kCell = 0.1;

int cell_of(double v) {return static_cast<int>(std::floor(v / kCell)) + kSide / 2;}

// The true ground and what the rover has seen of it: cells between the blind radius and the
// sensor range, as the LiDAR gives them.
struct Yard
{
  Yard()
  : truth(kSide * kSide, 0), seen(kSide * kSide, 255) {}

  void rock(double x, double y, double radius)
  {
    for (int r = 0; r < kSide; ++r) {
      for (int c = 0; c < kSide; ++c) {
        const double cx = (c - kSide / 2 + 0.5) * kCell;
        const double cy = (r - kSide / 2 + 0.5) * kCell;
        if (std::hypot(cx - x, cy - y) <= radius) {truth[r * kSide + c] = 100;}
      }
    }
  }
  void look(const Pose2 & pose, double blind = 0.9, double range = 8.0)
  {
    const int reach = static_cast<int>(range / kCell) + 1;
    const int c0 = cell_of(pose.x);
    const int r0 = cell_of(pose.y);
    for (int r = std::max(0, r0 - reach); r < std::min(kSide, r0 + reach); ++r) {
      for (int c = std::max(0, c0 - reach); c < std::min(kSide, c0 + reach); ++c) {
        const double d = std::hypot(
          (c - kSide / 2 + 0.5) * kCell - pose.x, (r - kSide / 2 + 0.5) * kCell - pose.y);
        if (d >= blind && d <= range) {seen[r * kSide + c] = truth[r * kSide + c];}
      }
    }
  }
  bool touches(const Pose2 & pose, const TrackerConfig & c) const
  {
    for (double a = -c.half_length + 0.1; a <= c.half_length - 0.1 + 1.0e-9; a += 0.05) {
      for (double b = -c.half_width + 0.1; b <= c.half_width - 0.1 + 1.0e-9; b += 0.05) {
        const double x = pose.x + std::cos(pose.yaw) * a - std::sin(pose.yaw) * b;
        const double y = pose.y + std::sin(pose.yaw) * a + std::cos(pose.yaw) * b;
        if (truth[cell_of(y) * kSide + cell_of(x)] == 100) {return true;}
      }
    }
    return false;
  }
  LocalCost grid() const
  {
    return {seen.data(), kSide, kSide, -0.5 * kSide * kCell, -0.5 * kSide * kCell, kCell};
  }

  std::vector<uint8_t> truth;
  std::vector<uint8_t> seen;
};

void drive(Pose2 * pose, const Twist2 & u, double dt)
{
  pose->x += u.v * dt * std::cos(pose->yaw + 0.5 * u.w * dt);
  pose->y += u.v * dt * std::sin(pose->yaw + 0.5 * u.w * dt);
  pose->yaw += u.w * dt;
}

std::vector<Pose2> as_poses(const Planner & planner)
{
  std::vector<Pose2> out;
  for (const auto & p : planner.path()) {
    out.push_back({p.x, p.y, p.yaw});
  }
  return out;
}

}  // namespace

TEST(NavigationLoop, CrossesARockFieldSeenOnlyWithinSensorRange)
{
  Yard yard;
  // 120 rocks of 0.15 to 0.5 m radius by a fixed sequence, none on the goals.
  const double goals[5][2] = {{-15.0, -15.0}, {14.0, -12.0}, {12.0, 14.0}, {-13.0, 11.0},
    {-15.0, -15.0}};
  uint32_t state = 2026U;
  const auto unit = [&state]() {
    state = state * 1664525U + 1013904223U;
    return static_cast<double>(state >> 8) / 16777216.0;
  };
  for (int i = 0; i < 120; ++i) {
    const double x = -19.0 + 38.0 * unit();
    const double y = -19.0 + 38.0 * unit();
    const double radius = 0.15 + 0.35 * unit();
    bool clear = true;
    for (const auto & goal : goals) {
      clear = clear && std::hypot(x - goal[0], y - goal[1]) > 2.0;
    }
    if (clear) {yard.rock(x, y, radius);}
  }

  const PlannerConfig planner_config;
  const TrackerConfig tracker_config;
  CostField field(planner_config);
  Planner planner(planner_config);
  PathTracker tracker(tracker_config);
  Pose2 pose{goals[0][0], goals[0][1], 0.0};
  double time = 0.0;
  double driven = 0.0;
  double backed = 0.0;
  int plans = 0;
  int failed_plans = 0;
  int blocked_ticks = 0;
  bool touched = false;
  bool limits = true;
  Twist2 previous;
  Budget plan_budget;
  Budget step_budget;
  for (int leg = 1; leg < 5; ++leg) {
    const double start_time = time;
    const double straight = std::hypot(goals[leg][0] - pose.x, goals[leg][1] - pose.y);
    double next_plan = time;
    double blocked_since = -1.0;
    bool reached = false;
    while (!reached && time - start_time < 4.0 * straight / tracker_config.v_max + 60.0) {
      yard.look(pose);
      if (time >= next_plan) {
        field.paste(-0.5 * kSide * kCell, -0.5 * kSide * kCell, kSide, kSide, yard.seen.data());
        plan_budget.start();
        const PlanStats stats = planner.plan(
          field, {pose.x, pose.y, pose.yaw}, {goals[leg][0], goals[leg][1], 0.0});
        plan_budget.stop();
        ++plans;
        if (stats.code == PlanCode::kOk) {
          const auto path = as_poses(planner);
          tracker.set_path(path.data(), static_cast<int>(path.size()));
        } else {
          ++failed_plans;
          tracker.clear();
        }
        next_plan = time + 5.0;
      }
      Twist2 u;
      const LocalCost grid = yard.grid();
      step_budget.start();
      const TrackState track = tracker.step(pose, grid, &u);
      step_budget.stop();
      limits = limits && std::abs(u.v - previous.v) <= tracker_config.a_max * 0.1 + 1.0e-9 &&
        std::abs(u.w - previous.w) <= tracker_config.alpha_max * 0.1 + 1.0e-9;
      previous = u;
      if (track == TrackState::kBlocked) {
        ++blocked_ticks;
        if (blocked_since < 0.0) {blocked_since = time;}
        if (time - blocked_since > 1.0) {next_plan = time;}
      } else {
        blocked_since = -1.0;
      }
      reached = track == TrackState::kReached && u.v == 0.0 && u.w == 0.0;
      const Pose2 before = pose;
      drive(&pose, u, 0.1);
      driven += std::hypot(pose.x - before.x, pose.y - before.y);
      backed += u.v < 0.0 ? -u.v * 0.1 : 0.0;
      touched = touched || yard.touches(pose, tracker_config);
      time += 0.1;
    }
    EXPECT_TRUE(reached) << "leg " << leg << " from " << pose.x << ", " << pose.y;
    EXPECT_LE(std::hypot(goals[leg][0] - pose.x, goals[leg][1] - pose.y), 0.8) << "leg " << leg;
  }
  std::printf(
    "[ loop ] 4 legs: %.0f s, %.1f m driven (%.1f m backed), %d plans (%d failed), "
    "%d blocked ticks\n", time, driven, backed, plans, failed_plans, blocked_ticks);
  std::printf(
    "[ budget ] tracker step: %d calls, mean %.3f ms, worst %.3f ms, %d allocations; "
    "plan: %d calls, mean %.2f ms, worst %.2f ms, %d allocations\n",
    step_budget.calls, step_budget.total_ms / step_budget.calls, step_budget.worst_ms,
    step_budget.allocations, plan_budget.calls, plan_budget.total_ms / plan_budget.calls,
    plan_budget.worst_ms, plan_budget.allocations);
  // Neither call allocates, and a control step is a small part of a 20 Hz period (50 ms).
  EXPECT_EQ(step_budget.allocations, 0);
  EXPECT_EQ(plan_budget.allocations, 0);
  EXPECT_LT(step_budget.worst_ms, 10.0);
  EXPECT_LT(plan_budget.worst_ms, 100.0);
  // The body itself (the footprint without its 0.10 m padding) is never on a rock.
  EXPECT_FALSE(touched);
  EXPECT_TRUE(limits);
  EXPECT_EQ(failed_plans, 0);
  // Four legs of 107 m in straight lines.
  EXPECT_LT(driven, 1.3 * 107.0);
  EXPECT_LT(time, 1.5 * 107.0 / tracker_config.v_max);
  EXPECT_LT(backed, 2.0);
}

TEST(NavigationLoop, KeepsTrackingAcrossACorrectionOfTheMapFrame)
{
  // The rover and its cost grid live in odom. The path is planned in map, and map -> odom
  // shifts by 0.3 m and 2 degrees in mid-path: the same path is expressed again in odom, the
  // tracker keeps its progress and ends at the goal's new place.
  Yard yard;
  yard.rock(0.0, 0.6, 0.4);
  yard.truth.swap(yard.seen);   // everything seen
  yard.truth = yard.seen;
  const PlannerConfig planner_config;
  const TrackerConfig tracker_config;
  CostField field(planner_config);
  field.paste(-0.5 * kSide * kCell, -0.5 * kSide * kCell, kSide, kSide, yard.seen.data());
  Planner planner(planner_config);
  ASSERT_EQ(planner.plan(field, {-6.0, 0.0, 0.0}, {6.0, 0.0, 0.0}).code, PlanCode::kOk);
  const std::vector<Pose2> in_map = as_poses(planner);
  PathTracker tracker(tracker_config);
  tracker.set_path(in_map.data(), static_cast<int>(in_map.size()));
  Pose2 pose{-6.0, 0.0, 0.0};
  // odom_from_map after the correction.
  const double shift_x = 0.25;
  const double shift_y = -0.17;
  const double turn = 2.0 * M_PI / 180.0;
  std::vector<Pose2> in_odom;
  for (const Pose2 & p : in_map) {
    in_odom.push_back(
      {shift_x + std::cos(turn) * p.x - std::sin(turn) * p.y,
        shift_y + std::sin(turn) * p.x + std::cos(turn) * p.y, p.yaw + turn});
  }
  bool corrected = false;
  double remaining_before = 0.0;
  double worst_offset_after = 0.0;
  TrackState track = TrackState::kIdle;
  Twist2 u;
  for (int i = 0; i < 1500; ++i) {
    if (!corrected && pose.x > -2.0) {
      remaining_before = tracker.remaining();
      tracker.move_path(in_odom.data(), static_cast<int>(in_odom.size()));
      corrected = true;
    }
    track = tracker.step(pose, yard.grid(), &u);
    if (corrected) {
      if (worst_offset_after == 0.0) {
        EXPECT_NEAR(tracker.remaining(), remaining_before, 0.3);   // progress kept
      }
      worst_offset_after = std::max(worst_offset_after, tracker.offset());
    }
    if (track == TrackState::kReached && u.v == 0.0 && u.w == 0.0) {break;}
    drive(&pose, u, 0.1);
    EXPECT_FALSE(yard.touches(pose, tracker_config));
  }
  ASSERT_TRUE(corrected);
  EXPECT_EQ(track, TrackState::kReached);
  EXPECT_LT(worst_offset_after, 0.45);
  EXPECT_LE(
    std::hypot(in_odom.back().x - pose.x, in_odom.back().y - pose.y),
    tracker_config.goal_tolerance);
}
