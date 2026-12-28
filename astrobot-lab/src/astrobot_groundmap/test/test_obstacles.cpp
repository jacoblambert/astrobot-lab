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

// Covers: GMP-16

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "accumulate.hpp"
#include "astrobot_groundmap/ground_estimate.hpp"

using astrobot_groundmap::Composed;
using astrobot_groundmap::Ground;
using astrobot_groundmap::GroundConfig;
using astrobot_groundmap::GroundEstimator;
using astrobot_sim_lite::Segment;

namespace
{

const double kHeights[] = {0.03, 0.04, 0.05, 0.06, 0.08, 0.10, 0.15};
const double kThresholds[] = {0.02, 0.03, 0.04, 0.05, 0.06, 0.08};

struct Tally
{
  int rocks[7] = {0, 0, 0, 0, 0, 0, 0};
  int found[6][7] = {};
  int open{0};
  int false_cells[6] = {0, 0, 0, 0, 0, 0};
};

/// Small rocks of known heights on rolling ground, seen from a drive among them: how many are
/// found, and how much open ground is called an obstacle, per relief threshold.
Tally run(double range_noise, int column_stride, int sweep_stride)
{
  astrobot_sim_lite::WorldConfig config;
  config.size_x = 60.0;
  config.size_y = 60.0;
  config.waves.push_back({0.20, 0.55, 0.20, 0.3});
  config.waves.push_back({0.10, -0.25, 0.60, 1.1});
  const std::vector<Segment> segments{Segment::stop(1.0), Segment::line(4.0),
    Segment::arc(3.0, 3.0), Segment::turn(-1.2), Segment::line(5.0), Segment::stop(1.0)};
  {
    // The rocks stand on a 1.3 m lattice, clear of the rover's path.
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
        rock.height = kHeights[id % 7];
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
  drive.range_noise = range_noise;
  drive.column_stride = column_stride;
  drive.sweep_stride = sweep_stride;
  accumulate::feed(world, trajectory, drive, &map, &score);

  const double ox = 22.0, oy = 22.0;
  const int n = 200;
  std::vector<Composed> cells(n * n);
  map.compose(ox, oy, n, n, cells.data());
  GroundEstimator estimator{GroundConfig()};
  std::vector<Ground> ground(cells.size());
  estimator.estimate(cells.data(), n, n, 0.1, ground.data());

  Tally tally;
  std::vector<char> near_rock(cells.size(), 0);
  for (const astrobot_sim_lite::Rock & rock : config.rocks) {
    const int column = static_cast<int>((rock.x - ox) / 0.1), row =
      static_cast<int>((rock.y - oy) / 0.1);
    float relief = 0.0f;
    bool seen = false;
    for (int r = row - 4; r <= row + 4; ++r) {
      for (int c = column - 4; c <= column + 4; ++c) {
        if (r < 15 || c < 15 || r >= n - 15 || c >= n - 15) {continue;}
        const double x = ox + (c + 0.5) * 0.1, y = oy + (r + 0.5) * 0.1;
        const double d = std::hypot(x - rock.x, y - rock.y);
        if (d < rock.radius_xy + 0.3) {near_rock[r * n + c] = 1;}
        if (d > rock.radius_xy + 0.05 || std::isnan(ground[r * n + c].ground)) {continue;}
        seen = seen || cells[r * n + c].weight > 0.0f;
        relief = std::max(relief, ground[r * n + c].relief);
      }
    }
    if (!seen) {continue;}
    const int h = (rock.id - 1) % 7;
    ++tally.rocks[h];
    for (int t = 0; t < 6; ++t) {
      if (relief > kThresholds[t]) {++tally.found[t][h];}
    }
  }
  for (int row = 15; row < n - 15; ++row) {
    for (int column = 15; column < n - 15; ++column) {
      const size_t i = row * n + column;
      if (near_rock[i] || std::isnan(ground[i].ground) || !(cells[i].weight > 0.0f)) {continue;}
      ++tally.open;
      for (int t = 0; t < 6; ++t) {
        if (ground[i].relief > kThresholds[t]) {++tally.false_cells[t];}
      }
    }
  }
  std::printf(
    "[groundmap] obstacles, range noise %.0f mm, 1 column in %d, 1 sweep in %d: %d open cells\n"
    "  threshold  false cells   found by rock height (m):", 1e3 * range_noise, column_stride,
    sweep_stride, tally.open);
  for (double h : kHeights) {
    std::printf("  %.2f ", h);
  }
  std::printf("\n");
  for (int t = 0; t < 6; ++t) {
    std::printf(
      "  %8.2f  %6d %6.3f%%                          ", kThresholds[t],
      tally.false_cells[t], 100.0 * tally.false_cells[t] / std::max(1, tally.open));
    for (int h = 0; h < 7; ++h) {
      std::printf(" %2d/%-2d ", tally.found[t][h], tally.rocks[h]);
    }
    std::printf("\n");
  }
  return tally;
}

}  // namespace

TEST(Obstacles, SmallRocksAtNominalNoise)
{
  // 10 mm of range noise. What stands above the ground is measured from the mean and spread of
  // a cell's returns, so open ground is not called an obstacle however long it is looked at,
  // and the threshold can sit near the noise: 0.05 m finds the rocks from 0.08 m up, 0.03 m
  // most of those of 0.06 m.
  const Tally tally = run(0.01, 4, 2);
  EXPECT_GT(tally.open, 10000);
  EXPECT_EQ(tally.false_cells[1], 0);   // 0.03 m
  EXPECT_EQ(tally.false_cells[3], 0);   // 0.05 m
  int tall = 0, tall_found = 0;
  for (int h = 4; h < 7; ++h) {
    tall += tally.rocks[h];
    tall_found += tally.found[3][h];
  }
  EXPECT_GT(tall, 30);
  EXPECT_GE(tall_found, tall - tall / 10);
  EXPECT_GE(tally.found[1][3] * 3, tally.rocks[3] * 2);   // 0.06 m rocks at 0.03 m
  // Rocks under the threshold are not found: nothing is made up from noise.
  EXPECT_EQ(tally.found[5][0] + tally.found[5][1] + tally.found[5][2], 0);
}
