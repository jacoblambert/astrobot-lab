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

// Covers: GMP-18, GMP-19, GMP-20, GMP-21

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "accumulate.hpp"
#include "astrobot_groundmap/cost.hpp"
#include "astrobot_groundmap/ground_estimate.hpp"

using astrobot_groundmap::Composed;
using astrobot_groundmap::CostConfig;
using astrobot_groundmap::CostEstimator;
using astrobot_groundmap::Ground;
using astrobot_groundmap::GroundConfig;
using astrobot_groundmap::GroundEstimator;
using astrobot_groundmap::kCostLethal;
using astrobot_groundmap::kCostUnknown;
using astrobot_groundmap::Reason;
using astrobot_sim_lite::Segment;

namespace
{

const float kNaN = std::numeric_limits<float>::quiet_NaN();

struct Costed
{
  int n;
  std::vector<uint8_t> cost, reason;
  uint8_t at(int row, int column) const {return cost[row * n + column];}
  Reason why(int row, int column) const {return static_cast<Reason>(reason[row * n + column]);}
};

Costed cost_of(const std::vector<Ground> & ground, int n, const CostConfig & config = CostConfig())
{
  Costed out{n, std::vector<uint8_t>(ground.size()), std::vector<uint8_t>(ground.size())};
  CostEstimator estimator{config};
  estimator.estimate(ground.data(), n, n, 0.1, out.cost.data(), out.reason.data());
  return out;
}

/// Flat known ground at height 0.
std::vector<Ground> flat(int n)
{
  Ground g;
  g.support = 100.0f;
  return std::vector<Ground>(n * n, g);
}

/// The cost at the middle of a plane of that slope, through the ground estimator.
Costed plane(double degrees)
{
  const int n = 50;
  std::vector<Composed> cells(n * n);
  for (int row = 0; row < n; ++row) {
    for (int column = 0; column < n; ++column) {
      Composed & cell = cells[row * n + column];
      cell.height = static_cast<float>(std::tan(degrees * M_PI / 180.0) * 0.1 * column);
      cell.spread = 0.002f;
      cell.weight = 1.0f;
      cell.low = cell.height - 0.002f;
      cell.high = cell.height + 0.004f;
    }
  }
  std::vector<Ground> ground(cells.size());
  GroundEstimator estimator{GroundConfig()};
  estimator.estimate(cells.data(), n, n, 0.1, ground.data());
  return cost_of(ground, n);
}

}  // namespace

TEST(Cost, SlopesCostNothingThenMoreThenAreLethal)
{
  const Costed gentle = plane(8.0), middle = plane(12.5), steep = plane(16.0), wall = plane(20.0);
  EXPECT_EQ(gentle.at(25, 25), 0);
  EXPECT_EQ(gentle.why(25, 25), Reason::kGround);
  EXPECT_GT(middle.at(25, 25), 20);
  EXPECT_LT(middle.at(25, 25), 70);
  EXPECT_EQ(middle.why(25, 25), Reason::kGround);
  EXPECT_EQ(steep.at(25, 25), kCostLethal);
  EXPECT_EQ(steep.why(25, 25), Reason::kSlope);
  EXPECT_EQ(wall.at(25, 25), kCostLethal);
}

TEST(Cost, WhatStandsLowIsCostlyAndWhatStandsHighIsLethal)
{
  const int n = 30;
  std::vector<Ground> ground = flat(n);
  ground[5 * n + 5].relief = 0.04f;     // under the noise floor of the map
  ground[10 * n + 10].relief = 0.06f;   // a rock the rover drives over
  ground[20 * n + 20].relief = 0.08f;   // could be more than the body clears
  ground[25 * n + 5].roughness = 0.03f;
  const Costed out = cost_of(ground, n);
  EXPECT_EQ(out.at(5, 5), 0);
  EXPECT_EQ(out.why(5, 5), Reason::kGround);
  EXPECT_EQ(out.at(10, 10), 45);
  EXPECT_EQ(out.why(10, 10), Reason::kLow);
  EXPECT_EQ(out.at(20, 20), kCostLethal);
  EXPECT_EQ(out.why(20, 20), Reason::kStep);
  EXPECT_EQ(out.at(25, 5), 45);
  EXPECT_EQ(out.why(25, 5), Reason::kGround);
  // Nothing spreads to the ground around: inflation is the planner's and the controller's.
  EXPECT_EQ(out.at(20, 21), 0);
  EXPECT_EQ(out.at(0, 0), 0);
}

TEST(Cost, ADropIsLethalFromBothSides)
{
  const int n = 40;
  std::vector<Ground> ground = flat(n);
  for (int row = 0; row < n; ++row) {
    for (int column = 20; column < n; ++column) {
      ground[row * n + column].ground = -0.30f;
    }
  }
  const Costed out = cost_of(ground, n);
  for (int column : {18, 19, 20, 21}) {
    EXPECT_EQ(out.at(20, column), kCostLethal) << column;
    EXPECT_EQ(out.why(20, column), Reason::kDrop) << column;
  }
  EXPECT_EQ(out.at(20, 17), 0);
  EXPECT_EQ(out.at(20, 22), 0);
  // A step in the ground of less than the limit is not a drop.
  std::vector<Ground> low = flat(n);
  for (int row = 0; row < n; ++row) {
    for (int column = 20; column < n; ++column) {
      low[row * n + column].ground = -0.08f;
    }
  }
  EXPECT_EQ(cost_of(low, n).at(20, 19), 0);
}

TEST(Cost, UnknownStaysUnknownExceptBesideAStepOrADrop)
{
  const int n = 40;
  std::vector<Ground> ground = flat(n);
  // A rock whose far side was not seen, and a hole in open ground.
  ground[20 * n + 20].relief = 0.20f;
  for (int column = 21; column < 26; ++column) {
    ground[20 * n + column].ground = kNaN;
  }
  ground[5 * n + 5].ground = kNaN;
  Costed out = cost_of(ground, n);
  EXPECT_EQ(out.at(20, 21), kCostLethal);
  EXPECT_EQ(out.why(20, 21), Reason::kFlank);
  EXPECT_EQ(out.at(20, 22), kCostLethal);
  EXPECT_EQ(out.at(20, 23), kCostUnknown);
  EXPECT_EQ(out.why(20, 23), Reason::kUnknown);
  EXPECT_EQ(out.at(5, 5), kCostUnknown);
  // Seen again as ground, the flank is free: nothing of the old cost is kept.
  for (int column = 21; column < 26; ++column) {
    ground[20 * n + column].ground = 0.0f;
  }
  out = cost_of(ground, n);
  EXPECT_EQ(out.at(20, 21), 0);
  // A rim seen from above: the ground ends, lower ground is known across a gap. The edge, the
  // foot and the unseen gap between them are lethal.
  std::vector<Ground> rim = flat(n);
  for (int row = 0; row < n; ++row) {
    rim[row * n + 20].ground = kNaN;
    rim[row * n + 21].ground = kNaN;
    for (int column = 22; column < n; ++column) {
      rim[row * n + column].ground = -0.5f;
    }
  }
  CostConfig wide;
  wide.drop_reach = 0.35;
  out = cost_of(rim, n, wide);
  EXPECT_EQ(out.why(20, 19), Reason::kDrop);
  EXPECT_EQ(out.why(20, 20), Reason::kFlank);
  EXPECT_EQ(out.why(20, 21), Reason::kFlank);
  EXPECT_EQ(out.why(20, 22), Reason::kDrop);
}

TEST(Cost, RefusesAnInvalidConfiguration)
{
  CostConfig config;
  config.step_lethal = config.step_free;
  EXPECT_THROW(CostEstimator{config}, std::invalid_argument);
  config = CostConfig();
  config.cost_max = 100;
  EXPECT_THROW(CostEstimator{config}, std::invalid_argument);
  config = CostConfig();
  config.slope_lethal = 0.0;
  EXPECT_THROW(CostEstimator{config}, std::invalid_argument);
}

TEST(Cost, RocksSeenByTheRoverAtNominalNoise)
{
  // Rocks of 0.03 to 0.25 m on rolling ground, 10 mm of range noise, seen from a drive among
  // them. Tall rocks passed within 5 m are lethal, low ones are not, and open ground is never
  // lethal.
  const double heights[] = {0.03, 0.06, 0.08, 0.15, 0.20, 0.25};
  astrobot_sim_lite::WorldConfig config;
  config.size_x = 60.0;
  config.size_y = 60.0;
  config.waves.push_back({0.20, 0.55, 0.20, 0.3});
  config.waves.push_back({0.10, -0.25, 0.60, 1.1});
  const std::vector<Segment> segments{Segment::stop(1.0), Segment::line(4.0),
    Segment::arc(3.0, 3.0), Segment::turn(-1.2), Segment::line(5.0), Segment::stop(1.0)};
  {
    const astrobot_sim_lite::World bare(config);
    const astrobot_sim_lite::Trajectory path(
      bare, astrobot_sim_lite::plan_path(30.0, 30.0, 0.3, segments));
    uint32_t id = 0;
    for (double x = 23.0; x < 41.0; x += 1.3) {
      for (double y = 23.0; y < 41.0; y += 1.3) {
        bool clear = true;
        for (double t = 0.0; t < path.duration(); t += 0.5) {
          const Eigen::Vector3d at = path.pose(t).translation();
          clear = clear && std::hypot(at.x() - x, at.y() - y) > 1.0;
        }
        if (!clear) {continue;}
        astrobot_sim_lite::Rock rock;
        rock.x = x;
        rock.y = y;
        rock.height = heights[id % 6];
        rock.radius_xy = std::max(0.10, rock.height);
        rock.id = ++id;
        config.rocks.push_back(rock);
      }
    }
  }
  const astrobot_sim_lite::World world(config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(30.0, 30.0, 0.3, segments));
  astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};
  accumulate::Score score;
  accumulate::Drive drive;
  drive.range_noise = 0.01;
  drive.column_stride = 4;
  drive.sweep_stride = 2;
  accumulate::feed(world, trajectory, drive, &map, &score);

  const double ox = 22.0, oy = 22.0;
  const int n = 200;
  std::vector<Composed> cells(n * n);
  map.compose(ox, oy, n, n, cells.data());
  GroundEstimator estimator{GroundConfig()};
  std::vector<Ground> ground(cells.size());
  estimator.estimate(cells.data(), n, n, 0.1, ground.data());
  const Costed out = cost_of(ground, n);

  int rocks[6] = {}, lethal[6] = {};
  std::vector<char> near_rock(cells.size(), 0);
  for (const astrobot_sim_lite::Rock & rock : config.rocks) {
    const int column = static_cast<int>((rock.x - ox) / 0.1), row =
      static_cast<int>((rock.y - oy) / 0.1);
    bool seen = false, found = false;
    for (int r = row - 6; r <= row + 6; ++r) {
      for (int c = column - 6; c <= column + 6; ++c) {
        if (r < 15 || c < 15 || r >= n - 15 || c >= n - 15) {continue;}
        const double d = std::hypot(ox + (c + 0.5) * 0.1 - rock.x, oy + (r + 0.5) * 0.1 - rock.y);
        if (d < rock.radius_xy + 0.5) {near_rock[r * n + c] = 1;}
        if (d > rock.radius_xy + 0.05) {continue;}
        seen = seen || cells[r * n + c].weight > 0.0f;
        found = found || out.why(r, c) == Reason::kStep;
      }
    }
    if (!seen) {continue;}
    // Rocks seen from far only are sampled by a ring or two and can read low: not counted.
    double nearest = 1e9;
    for (double t = 0.0; t < trajectory.duration(); t += 0.5) {
      const Eigen::Vector3d at = trajectory.pose(t).translation();
      nearest = std::min(nearest, std::hypot(at.x() - rock.x, at.y() - rock.y));
    }
    if (nearest > 5.0) {continue;}
    ++rocks[(rock.id - 1) % 6];
    lethal[(rock.id - 1) % 6] += found ? 1 : 0;
  }
  int open = 0, open_lethal = 0, open_costly = 0, open_low = 0, open_most = 0;
  for (int row = 15; row < n - 15; ++row) {
    for (int column = 15; column < n - 15; ++column) {
      if (near_rock[row * n + column] || out.at(row, column) == kCostUnknown) {continue;}
      ++open;
      open_lethal += out.at(row, column) == kCostLethal ? 1 : 0;
      open_costly += out.at(row, column) > 0 ? 1 : 0;
      open_low += out.why(row, column) == Reason::kLow ? 1 : 0;
      // Beyond 5 m of the path the ground is sampled thinly and reads rough: costly there,
      // until the rover comes nearer.
      double nearest = 1e9;
      for (double t = 0.0; t < trajectory.duration(); t += 0.5) {
        const Eigen::Vector3d at = trajectory.pose(t).translation();
        nearest = std::min(
          nearest, std::hypot(at.x() - ox - (column + 0.5) * 0.1, at.y() - oy - (row + 0.5) * 0.1));
      }
      if (nearest < 5.0) {open_most = std::max<int>(open_most, out.at(row, column));}
    }
  }
  std::printf(
    "[groundmap] cost, 10 mm noise: %d open cells, %d lethal, %d costly (highest within 5 m "
    "%d), %d by "
    "relief; lethal rocks within 5 m", open, open_lethal, open_costly, open_most, open_low);
  for (int h = 0; h < 6; ++h) {
    std::printf("  %.2f m: %d/%d", heights[h], lethal[h], rocks[h]);
  }
  std::printf("\n");
  EXPECT_GT(open, 5000);
  EXPECT_EQ(open_lethal, 0);
  // The ground rolls by up to 7 degrees: it costs a little by its slope, never by relief.
  EXPECT_EQ(open_low, 0);
  EXPECT_LT(open_most, 40);
  for (int h = 3; h < 6; ++h) {
    EXPECT_GT(rocks[h], 5);
    EXPECT_EQ(lethal[h], rocks[h]) << heights[h];   // 0.15 m and up: all lethal
  }
  EXPECT_EQ(lethal[0] + lethal[1], 0);             // 0.03 and 0.06 m: driven over
}
