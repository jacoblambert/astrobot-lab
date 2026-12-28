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

// Covers: GMP-10, GMP-11, GMP-17

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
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

const float kNan = std::numeric_limits<float>::quiet_NaN();

/// A composed map of 8 m x 8 m: the plane z = 0.1 x + 0.05 y, a dome 0.3 m tall and 0.4 m in
/// radius at (4, 4), nothing known in the corner beyond x, y > 6.5.
std::vector<Composed> slope_with_a_rock(int * width, int * height)
{
  *width = *height = 80;
  std::vector<Composed> cells(80 * 80);
  for (int row = 0; row < 80; ++row) {
    for (int column = 0; column < 80; ++column) {
      const double x = (column + 0.5) * 0.1, y = (row + 0.5) * 0.1;
      Composed & cell = cells[row * 80 + column];
      if (x > 6.5 && y > 6.5) {
        cell = Composed{kNan, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        continue;
      }
      const double plane = 0.1 * x + 0.05 * y;
      const double d2 = ((x - 4.0) * (x - 4.0) + (y - 4.0) * (y - 4.0)) / 0.16;
      const double dome = d2 < 1.0 ? 0.3 * std::sqrt(1.0 - d2) : 0.0;
      cell.height = static_cast<float>(plane + dome);
      cell.spread = dome > 0.0 ? 0.03f : 0.002f;
      cell.weight = 5.0f;
      cell.low = cell.height - 0.01f;
      cell.high = cell.height + (dome > 0.0 ? 0.03f : 0.004f);
      cell.step = 0.0f;
    }
  }
  return cells;
}

}  // namespace

TEST(GroundEstimate, ARockOnASlopeDoesNotLiftTheGround)
{
  int width = 0, height = 0;
  const std::vector<Composed> cells = slope_with_a_rock(&width, &height);
  GroundEstimator estimator{GroundConfig()};
  std::vector<Ground> ground(cells.size());
  estimator.estimate(cells.data(), width, height, 0.1, ground.data());
  // Under the rock: the slope's own height, and the rock stands 0.3 m above it.
  const Ground & top = ground[40 * 80 + 40];
  EXPECT_NEAR(top.ground, 0.1 * 4.05 + 0.05 * 4.05, 0.01);
  EXPECT_NEAR(top.relief, 0.3, 0.05);
  EXPECT_NEAR(top.slope_x, 0.1, 0.02);
  EXPECT_NEAR(top.slope_y, 0.05, 0.02);
  // Away from it: the plane itself, flat relief, nothing rough.
  const Ground & away = ground[15 * 80 + 60];
  EXPECT_NEAR(away.ground, 0.1 * 6.05 + 0.05 * 1.55, 0.002);
  EXPECT_LT(away.relief, 0.01);
  EXPECT_LT(away.roughness, 0.005);
  EXPECT_NEAR(away.slope_x, 0.1, 0.005);
  // Where nothing is known around: no ground is invented.
  EXPECT_TRUE(std::isnan(ground[78 * 80 + 78].ground));
  // Next to the unknown corner the ground is still given, from the side that is known.
  EXPECT_NEAR(ground[60 * 80 + 60].ground, 0.1 * 6.05 + 0.05 * 6.05, 0.005);
}

TEST(GroundEstimate, ALowRockLyingThinOnThePlaneKeepsItsRelief)
{
  // A rock whose cells average 0.025 m above the ground, with a top near 0.055 m: thin and
  // close enough to the plane to pass for ground. Measured from its own height it would read
  // 0.03 m; measured from the plane around it, what it is.
  const int n = 60;
  std::vector<Composed> cells(n * n);
  for (int row = 0; row < n; ++row) {
    for (int column = 0; column < n; ++column) {
      Composed & cell = cells[row * n + column];
      const bool rock = row >= 30 && row < 32 && column >= 30 && column < 32;
      const float plane = 0.04f * 0.1f * column - 0.02f * 0.1f * row;
      cell.height = plane + (rock ? 0.025f : 0.0f);
      cell.spread = rock ? 0.015f : 0.002f;
      cell.weight = 1.0f;
      cell.low = plane;
      cell.high = plane + (rock ? 0.07f : 0.004f);
      cell.step = 0.0f;
    }
  }
  std::vector<Ground> ground(cells.size());
  GroundEstimator estimator{GroundConfig()};
  estimator.estimate(cells.data(), n, n, 0.1, ground.data());
  EXPECT_NEAR(ground[30 * n + 30].relief, 0.055, 0.01);
  EXPECT_LT(ground[20 * n + 20].relief, 0.01);
  GroundConfig from_cell;
  from_cell.relief_from_plane = false;
  GroundEstimator old{from_cell};
  old.estimate(cells.data(), n, n, 0.1, ground.data());
  EXPECT_LT(ground[30 * n + 30].relief, 0.04);
}

TEST(GroundEstimate, RefusesAnInvalidConfiguration)
{
  GroundConfig config;
  config.radius = 0.0;
  EXPECT_THROW(GroundEstimator{config}, std::invalid_argument);
  config = GroundConfig{};
  config.iterations = 1;
  EXPECT_THROW(GroundEstimator{config}, std::invalid_argument);
}

TEST(GroundEstimate, RocksOnRollingGroundSeenByTheRover)
{
  // Mounds 0.2 m high, 8 m apart (slopes to 9 degrees), 250 rocks, 10 mm of range noise: the
  // ground under and around the rocks against the world's smooth ground, and the rocks' height.
  astrobot_sim_lite::WorldConfig config;
  config.size_x = 60.0;
  config.size_y = 60.0;
  config.waves.push_back({0.20, 0.55, 0.20, 0.3});
  config.waves.push_back({0.10, -0.25, 0.60, 1.1});
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = 7;
  field.count = 250;
  field.min_height = 0.12;
  field.keep_out.push_back(Eigen::Vector3d(30.0, 30.0, 1.5));
  config.rocks = astrobot_sim_lite::make_rock_field(config, field);
  const astrobot_sim_lite::World world(config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(
      30.0, 30.0, 0.3, {Segment::stop(1.0), Segment::line(4.0), Segment::arc(3.0, 3.0),
        Segment::turn(-1.2), Segment::line(5.0), Segment::stop(1.0)}));
  astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};
  accumulate::Score score;
  accumulate::feed(world, trajectory, accumulate::Drive(), &map, &score);

  // 20 m around the middle of the drive.
  const double ox = 22.0, oy = 22.0;
  const int n = 200;
  std::vector<Composed> cells(n * n);
  map.compose(ox, oy, n, n, cells.data());
  GroundEstimator estimator{GroundConfig()};
  std::vector<Ground> ground(cells.size());
  const auto began = std::chrono::steady_clock::now();
  estimator.estimate(cells.data(), n, n, 0.1, ground.data());
  const double ms =
    1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();

  std::vector<double> open, under;
  // Scored 1.5 m inside the window: at its border the ground is known on one side only.
  for (int row = 15; row < n - 15; ++row) {
    for (int column = 15; column < n - 15; ++column) {
      const Ground & g = ground[row * n + column];
      if (std::isnan(g.ground)) {continue;}
      const double x = ox + (column + 0.5) * 0.1, y = oy + (row + 0.5) * 0.1;
      const double error = std::abs(g.ground - world.ground(x, y));
      (world.surface(x, y) - world.ground(x, y) > 0.05 ? under : open).push_back(error);
    }
  }
  int rocks = 0, found = 0;
  double worst_under = 0.0;
  for (const astrobot_sim_lite::Rock & rock : config.rocks) {
    const int column = static_cast<int>((rock.x - ox) / 0.1), row =
      static_cast<int>((rock.y - oy) / 0.1);
    if (column < 15 || row < 15 || column >= n - 15 || row >= n - 15) {continue;}
    const Composed & cell = cells[row * n + column];
    const Ground & g = ground[row * n + column];
    if (std::isnan(cell.height) || std::isnan(g.ground)) {continue;}   // its top was not seen
    ++rocks;
    worst_under = std::max(worst_under, std::abs(g.ground - world.ground(rock.x, rock.y)));
    if (g.relief > 0.6 * rock.height) {++found;}
  }
  std::printf(
    "[groundmap] ground estimate: open ground p50 %.1f p95 %.1f worst %.1f mm (%zu cells)  "
    "under rocks p50 %.1f p95 %.1f worst %.1f mm (%zu cells)  rocks with a seen top %d, "
    "relief found %d, worst ground under a rock centre %.1f mm  %.2f ms for 200 x 200\n",
    1e3 * accumulate::percentile(open, 0.5), 1e3 * accumulate::percentile(open, 0.95),
    1e3 * accumulate::percentile(open, 1.0), open.size(),
    1e3 * accumulate::percentile(under, 0.5), 1e3 * accumulate::percentile(under, 0.95),
    1e3 * accumulate::percentile(under, 1.0), under.size(), rocks, found, 1e3 * worst_under, ms);
  EXPECT_LT(accumulate::percentile(open, 0.95), 0.015);
  EXPECT_LT(accumulate::percentile(under, 0.95), 0.04);
  EXPECT_GT(rocks, 10);
  EXPECT_GE(found, rocks - rocks / 10);
  EXPECT_LT(worst_under, 0.06);
  EXPECT_LT(ms, 20.0);
}
