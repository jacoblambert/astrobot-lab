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

// Covers: PLN-01, PLN-02, PLN-03, PLN-04, PLN-05, PLN-06, PLN-07, PLN-08, PLN-09

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#include "astrobot_planning/planner.hpp"

using astrobot_planning::CostField;
using astrobot_planning::kLethal;
using astrobot_planning::kUnknown;
using astrobot_planning::PlanCode;
using astrobot_planning::Planner;
using astrobot_planning::PlannerConfig;
using astrobot_planning::PlanStats;
using astrobot_planning::Point;

namespace
{

// A square of ground centred on the origin, to draw on.
struct Ground
{
  explicit Ground(double side, uint8_t fill = 0)
  : n(static_cast<int>(std::lround(side / 0.1))), cost(static_cast<size_t>(n) * n, fill) {}

  void set(double x, double y, uint8_t value)
  {
    const int c = static_cast<int>(std::floor(x / 0.1)) + n / 2;
    const int r = static_cast<int>(std::floor(y / 0.1)) + n / 2;
    if (c >= 0 && r >= 0 && c < n && r < n) {cost[static_cast<size_t>(r) * n + c] = value;}
  }
  void box(double x0, double y0, double x1, double y1, uint8_t value)
  {
    for (double y = y0 + 0.05; y < y1; y += 0.1) {
      for (double x = x0 + 0.05; x < x1; x += 0.1) {set(x, y, value);}
    }
  }
  void disc(double x, double y, double radius, uint8_t value)
  {
    for (double v = y - radius; v <= y + radius; v += 0.05) {
      for (double u = x - radius; u <= x + radius; u += 0.05) {
        if (std::hypot(u - x, v - y) <= radius) {set(u, v, value);}
      }
    }
  }
  void into(CostField * field) const
  {
    field->paste(-0.05 * n, -0.05 * n, n, n, cost.data());
  }

  int n;
  std::vector<uint8_t> cost;
};

double nearest_lethal(const Ground & ground, const Point & p)
{
  double best = 1.0e9;
  for (int r = 0; r < ground.n; ++r) {
    for (int c = 0; c < ground.n; ++c) {
      if (ground.cost[static_cast<size_t>(r) * ground.n + c] != kLethal) {continue;}
      const double x = (c - ground.n / 2 + 0.5) * 0.1;
      const double y = (r - ground.n / 2 + 0.5) * 0.1;
      best = std::min(best, std::hypot(x - p.x, y - p.y));
    }
  }
  return best;
}

double length(const std::vector<Point> & path)
{
  double out = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    out += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return out;
}

}  // namespace

TEST(Planner, RefusesAConfigurationItCannotHonour)
{
  PlannerConfig config;
  config.soft_radius = 0.5;  // inside the clearance
  EXPECT_THROW(Planner{config}, std::invalid_argument);
  config = PlannerConfig{};
  config.max_window = 10.0;  // smaller than its own margins
  EXPECT_THROW(CostField{config}, std::invalid_argument);
  config = PlannerConfig{};
  config.max_expansions = 0;
  EXPECT_THROW(Planner{config}, std::invalid_argument);
  EXPECT_NO_THROW(Planner{PlannerConfig{}});
}

TEST(CostField, KeepsTilesUnderItsCeiling)
{
  PlannerConfig config;
  config.max_tiles = 4;
  CostField field(config);
  EXPECT_EQ(field.at(3, -7), kUnknown);
  const std::vector<uint8_t> tile(64 * 64, 7);
  for (int i = 0; i < 4; ++i) {
    field.paste(6.4 * i, 0.0, 64, 64, tile.data());
  }
  EXPECT_EQ(field.tiles(), 4);
  EXPECT_EQ(field.at(0, 0), 7);
  // A fifth, far to the right: the leftmost goes.
  field.paste(6.4 * 9, 0.0, 64, 64, tile.data());
  EXPECT_EQ(field.tiles(), 4);
  EXPECT_EQ(field.at(0, 0), kUnknown);
  EXPECT_EQ(field.at(64 * 9 + 5, 5), 7);
  EXPECT_EQ(field.at(64 * 3 + 5, 5), 7);
  // A block across tile borders and negative coordinates.
  std::vector<uint8_t> block(10 * 10);
  for (int i = 0; i < 100; ++i) {
    block[i] = static_cast<uint8_t>(i);
  }
  field.clear();
  field.paste(-0.5, -0.5, 10, 10, block.data());
  EXPECT_EQ(field.tiles(), 4);
  EXPECT_EQ(field.at(-5, -5), 0);
  EXPECT_EQ(field.at(4, 4), 99);
  EXPECT_EQ(field.at(-1, 0), 54);
  EXPECT_EQ(field.at(5, 0), kUnknown);
}

TEST(Planner, FreeGroundGivesTheStraightLine)
{
  PlannerConfig config;
  CostField field(config);
  Ground(30.0).into(&field);
  Planner planner(config);
  const Point start{-6.03, -2.02, 0.0};
  const Point goal{5.21, 3.33, 0.0};
  const PlanStats stats = planner.plan(field, start, goal);
  ASSERT_EQ(stats.code, PlanCode::kOk);
  const auto & path = planner.path();
  const double straight = std::hypot(goal.x - start.x, goal.y - start.y);
  EXPECT_NEAR(length(path), straight, 0.15);
  EXPECT_NEAR(stats.length, length(path), 1.0e-6);
  EXPECT_LT(std::hypot(path.front().x - start.x, path.front().y - start.y), 0.08);
  EXPECT_LE(
    std::hypot(path.back().x - goal.x, path.back().y - goal.y), 0.08);
  // A goal too near a rock to stand on: the path ends on the nearest ground the rover can
  // stand on, within the tolerance.
  Ground ground(30.0);
  ground.box(5.7, 3.3, 5.8, 3.4, 100);
  ground.into(&field);
  ASSERT_EQ(planner.plan(field, start, goal).code, PlanCode::kOk);
  const Point end = planner.path().back();
  const double off = std::hypot(end.x - goal.x, end.y - goal.y);
  EXPECT_GT(off, 0.1);
  EXPECT_LE(off, config.goal_tolerance + 0.08);
  EXPECT_GE(std::hypot(end.x - 5.75, end.y - 3.35), config.clearance - 0.08);
  // Farther than the tolerance from any such ground: refused.
  ground.box(5.0, 3.0, 5.4, 3.6, 100);
  ground.into(&field);
  EXPECT_EQ(planner.plan(field, start, goal).code, PlanCode::kGoalBlocked);
  const double yaw = std::atan2(goal.y - start.y, goal.x - start.x);
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_LE(
      std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y),
      config.spacing + 1.0e-9);
    // Distance from the straight line.
    const double off = std::abs(
      (path[i].x - start.x) * std::sin(yaw) - (path[i].y - start.y) * std::cos(yaw));
    EXPECT_LT(off, 0.15);
  }
  EXPECT_DOUBLE_EQ(stats.unknown_fraction, 0.0);
  EXPECT_DOUBLE_EQ(stats.min_clearance, config.soft_radius);
}

TEST(Planner, KeepsTheClearanceAndRefusesANarrowGap)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(30.0);
  // A wall across the way with a 1.2 m gap (too narrow) and, 6 m to the side, a 2.0 m gap.
  ground.box(-0.2, -12.0, 0.2, -0.6, kLethal);
  ground.box(-0.2, 0.6, 0.2, 6.0, kLethal);
  ground.box(-0.2, 8.0, 0.2, 12.0, kLethal);
  ground.into(&field);
  Planner planner(config);
  const PlanStats stats = planner.plan(field, {-5.0, 0.0, 0.0}, {5.0, 0.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  bool through_wide = false;
  for (const Point & p : planner.path()) {
    EXPECT_GE(nearest_lethal(ground, p), config.clearance - 0.08);
    through_wide = through_wide || (std::abs(p.x) < 0.2 && p.y > 6.0 && p.y < 8.0);
  }
  EXPECT_TRUE(through_wide);
  EXPECT_GE(stats.min_clearance, config.clearance);
  EXPECT_GT(stats.length, 15.0);

  // With the wide gap closed there is no way through.
  ground.box(-0.2, 6.0, 0.2, 8.0, kLethal);
  ground.box(-0.2, -15.0, 0.2, -12.0, kLethal);
  ground.box(-0.2, 12.0, 0.2, 15.0, kLethal);
  ground.box(-15.0, -15.0, 15.0, -14.6, kLethal);
  ground.box(-15.0, 14.6, 15.0, 15.0, kLethal);
  ground.into(&field);
  EXPECT_EQ(planner.plan(field, {-5.0, 0.0, 0.0}, {5.0, 0.0, 0.0}).code, PlanCode::kNoPath);
  EXPECT_TRUE(planner.path().empty());
}

TEST(Planner, LeavesTheClearanceOfARockItStartsBeside)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(30.0);
  ground.disc(0.0, 0.0, 0.3, kLethal);
  ground.into(&field);
  Planner planner(config);
  // 0.5 m from the rock's edge, the goal on its far side.
  const Point start{-0.8, 0.0, 0.0};
  const PlanStats stats = planner.plan(field, start, {4.0, 0.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  const auto & path = planner.path();
  const double first = nearest_lethal(ground, path.front());
  EXPECT_LT(first, config.clearance);
  bool out = false;
  for (const Point & p : path) {
    const double d = nearest_lethal(ground, p);
    if (out) {
      EXPECT_GE(d, config.clearance - 0.08);   // never back in
    } else {
      EXPECT_GE(d, first - 0.08);              // never nearer than where it stood
      out = d >= config.clearance;
    }
  }
  EXPECT_TRUE(out);
  EXPECT_LT(stats.min_clearance, config.clearance);

  // Standing on a lethal cell is reported, not planned.
  EXPECT_EQ(planner.plan(field, {0.0, 0.0, 0.0}, {4.0, 0.0, 0.0}).code, PlanCode::kStartBlocked);
  // A goal no cell near which can be stood on.
  EXPECT_EQ(planner.plan(field, start, {0.0, 0.3, 0.0}).code, PlanCode::kGoalBlocked);
  // A goal just inside the band is reached at its edge, within the tolerance.
  const PlanStats near = planner.plan(field, {-4.0, 0.0, 0.0}, {-1.25, 0.0, 0.0});
  ASSERT_EQ(near.code, PlanCode::kOk);
  EXPECT_GE(nearest_lethal(ground, planner.path().back()), config.clearance - 0.08);
}

// Seed 411 on the rough world, 2026-12-30: the rover stopped beside rocks and no path home was
// found. Between two rocks the way out runs level with one of them before it gains clearance,
// which a rule of never coming nearer, cell by cell and corner by corner, refuses.
TEST(Planner, LeavesAPlaceBetweenTwoRocks)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(30.0);
  // One cell each, 0.5 m and 0.78 m from the start, on opposite sides.
  ground.set(-0.25, -0.35, kLethal);
  ground.set(0.65, 0.55, kLethal);
  ground.into(&field);
  Planner planner(config);
  const PlanStats stats = planner.plan(field, {0.05, 0.05, 0.0}, {-5.0, 5.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  EXPECT_NEAR(stats.start_clearance, 0.5, 0.01);
  const auto & path = planner.path();
  bool out = false;
  for (const Point & p : path) {
    const double d = nearest_lethal(ground, p);
    if (out) {
      EXPECT_GE(d, config.clearance - 0.08);
    } else {
      EXPECT_GE(d, stats.start_clearance - 0.08);
      out = d >= config.clearance;
    }
  }
  EXPECT_TRUE(out);
}

TEST(Planner, PrefersCheaperGround)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(30.0);
  // A band of costly ground (cost 80) across the way, 2 m deep and 8 m wide: around is cheaper.
  ground.box(-1.0, -4.0, 1.0, 4.0, 80);
  ground.into(&field);
  Planner planner(config);
  PlanStats stats = planner.plan(field, {-5.0, 0.0, 0.0}, {5.0, 0.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  // Through: 10 m + 2 m * 3 * 0.8 = 14.8; around the end at y = 4: about 13.1.
  EXPECT_LT(stats.max_cell_cost, 1.0);
  EXPECT_LT(stats.cost, 14.0);
  // The same band 30 m wide: through is cheaper than around.
  ground.box(-1.0, -15.0, 1.0, 15.0, 80);
  ground.into(&field);
  stats = planner.plan(field, {-5.0, 0.0, 0.0}, {5.0, 0.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  EXPECT_DOUBLE_EQ(stats.max_cell_cost, 80.0);
  EXPECT_NEAR(stats.cost, 10.0 + 2.0 * 3.0 * 0.8, 0.5);
  EXPECT_NEAR(stats.length, 10.0, 0.3);
}

TEST(Planner, UnknownGroundIsPlannedThroughAtAPriceOrNotAtAll)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(20.0, kUnknown);
  ground.box(-8.0, -1.0, -2.0, 1.0, 0);   // known around the start only
  ground.into(&field);
  Planner planner(config);
  const PlanStats stats = planner.plan(field, {-6.0, 0.0, 0.0}, {6.0, 0.0, 0.0});
  ASSERT_EQ(stats.code, PlanCode::kOk);
  EXPECT_NEAR(stats.unknown_fraction, 8.0 / 12.0, 0.05);
  EXPECT_NEAR(stats.cost, 12.0 + 8.0 * config.unknown_weight, 0.6);

  config.allow_unknown = false;
  Planner strict(config);
  EXPECT_EQ(strict.plan(field, {-6.0, 0.0, 0.0}, {6.0, 0.0, 0.0}).code, PlanCode::kGoalBlocked);
  const PlanStats inside = strict.plan(field, {-6.0, 0.0, 0.0}, {-3.0, 0.5, 0.0});
  ASSERT_EQ(inside.code, PlanCode::kOk);
  EXPECT_DOUBLE_EQ(inside.unknown_fraction, 0.0);
}

TEST(Planner, OneCallIsBounded)
{
  PlannerConfig config;
  CostField field(config);
  Ground ground(60.0);
  // A rock field: 400 rocks of 0.15 to 0.6 m radius on a 60 m square, by a fixed sequence.
  uint32_t state = 12345U;
  const auto unit = [&state]() {
    state = state * 1664525U + 1013904223U;
    return static_cast<double>(state >> 8) / 16777216.0;
  };
  for (int i = 0; i < 400; ++i) {
    const double x = -29.0 + 58.0 * unit();
    const double y = -29.0 + 58.0 * unit();
    const double radius = 0.15 + 0.45 * unit();
    if (std::hypot(x + 20.0, y + 20.0) > 2.0 && std::hypot(x - 20.0, y - 20.0) > 2.0) {
      ground.disc(x, y, radius, kLethal);
    }
  }
  ground.into(&field);
  Planner planner(config);
  const Point start{-20.0, -20.0, 0.0};
  const Point goal{20.0, 20.0, 0.0};
  PlanStats stats = planner.plan(field, start, goal);   // first call touches the buffers
  const auto t0 = std::chrono::steady_clock::now();
  stats = planner.plan(field, start, goal);
  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_EQ(stats.code, PlanCode::kOk);
  std::printf(
    "[ plan ] 56.6 m through 400 rocks: %.1f ms, %d expansions, length %.1f m\n",
    ms, stats.expansions, stats.length);
  EXPECT_LT(ms, 100.0);
  EXPECT_LT(stats.length, 1.25 * 56.57);
  for (const Point & p : planner.path()) {
    EXPECT_GE(nearest_lethal(ground, p), config.clearance - 0.08);
  }

  // The budget is honoured and reported.
  config.max_expansions = 500;
  Planner small(config);
  const PlanStats cut = small.plan(field, start, goal);
  EXPECT_EQ(cut.code, PlanCode::kBudget);
  EXPECT_LE(cut.expansions, 501);
  // Start and goal farther apart than a window.
  EXPECT_EQ(planner.plan(field, {-50.0, 0.0, 0.0}, {50.0, 0.0, 0.0}).code, PlanCode::kTooFar);
}
