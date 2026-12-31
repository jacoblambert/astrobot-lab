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

// Covers: GMP-06, GMP-07

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "accumulate.hpp"

using astrobot_sim_lite::Segment;

namespace
{

astrobot_sim_lite::WorldConfig plain()
{
  astrobot_sim_lite::WorldConfig world;
  world.size_x = 60.0;
  world.size_y = 60.0;
  return world;
}

/// About 14 m: straight, a bend, a turn in place, straight.
std::vector<Segment> path()
{
  return {Segment::stop(1.0), Segment::line(4.0), Segment::arc(3.0, 3.0), Segment::turn(-1.2),
    Segment::line(5.0), Segment::stop(1.0)};
}

void expect_accurate(const accumulate::Score & s)
{
  // At 10 mm of range noise the ground is known to well under 2 cm, and it is thin.
  EXPECT_GT(s.coverage, 0.9);
  EXPECT_LT(std::abs(s.bias), 0.002);
  EXPECT_LT(s.rms, 0.005);
  EXPECT_LT(s.p95, 0.010);
  EXPECT_LT(s.thickness, 0.005);
  EXPECT_LT(s.step_p95, 0.010);
}

}  // namespace

TEST(Accumulation, FlatGround)
{
  expect_accurate(accumulate::run("flat", plain(), 30.0, 30.0, 0.3, path()));
}

TEST(Accumulation, Slopes)
{
  for (const double degrees : {5.0, 10.0, 15.0, 20.0}) {
    astrobot_sim_lite::WorldConfig world = plain();
    world.slope_x = std::tan(degrees * M_PI / 180.0);
    const std::string name = "slope " + std::to_string(static_cast<int>(degrees)) + " deg";
    expect_accurate(accumulate::run(name.c_str(), world, 30.0, 30.0, 0.6, path()));
  }
}

TEST(Accumulation, RollingGroundWithRocks)
{
  astrobot_sim_lite::WorldConfig world = plain();
  world.waves.push_back({0.05, 0.40, 0.13, 0.3});
  world.waves.push_back({0.03, -0.17, 0.45, 1.1});
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = 41;
  field.count = 200;
  field.keep_out.push_back(Eigen::Vector3d(30.0, 30.0, 1.5));
  world.rocks = astrobot_sim_lite::make_rock_field(world, field);
  expect_accurate(accumulate::run("rock field", world, 30.0, 30.0, 0.3, path()));
}

TEST(Accumulation, CraterSeenFromItsRim)
{
  // The rover passes 7 m from the centre of a 5 m crater: rim, wall and what it sees of the
  // floor are ground too.
  astrobot_sim_lite::WorldConfig world = plain();
  world.craters.push_back({37.0, 37.0, 5.0, 1.0, 0.2});
  const accumulate::Score s = accumulate::run("crater", world, 30.0, 30.0, 0.0, path());
  EXPECT_LT(std::abs(s.bias), 0.003);
  EXPECT_LT(s.rms, 0.008);
  EXPECT_LT(s.p95, 0.015);
}

TEST(Accumulation, AStepKeepsItsHeight)
{
  // A 0.10 m slab, 4 m square, 4 m ahead: its top is 0.10 m above the ground around it.
  astrobot_sim_lite::WorldConfig config = plain();
  config.boxes.push_back({36.0, 30.0, 2.0, 2.0, 0.10, 1});
  const astrobot_sim_lite::World world(config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(
      30.0, 30.0, 0.0, {Segment::stop(1.0), Segment::line(3.0), Segment::stop(1.0)}));
  astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};
  accumulate::Score score;
  accumulate::feed(world, trajectory, accumulate::Drive(), &map, &score);
  std::vector<astrobot_groundmap::Composed> row(80);
  map.compose(32.0, 29.95, 80, 1, row.data());
  for (int i = 0; i < 80; ++i) {
    const double x = 32.0 + (i + 0.5) * 0.1;
    if (std::abs(x - 34.0) < 0.2 || std::abs(x - 38.0) < 0.2) {continue;}   // the edges
    if (std::isnan(row[i].height)) {continue;}                              // behind the slab
    const double expected = x > 34.0 && x < 38.0 ? 0.10 : 0.0;
    EXPECT_NEAR(row[i].height, expected, 0.01) << x;
  }
  EXPECT_FALSE(std::isnan(row[30].height));   // on the slab
}

TEST(Accumulation, GroundDrivenThreeTimesCostsNoMoreThanOnce)
{
  // A 50 m loop, three laps: memory after the third lap is what it was after the first.
  astrobot_sim_lite::WorldConfig config = plain();
  config.waves.push_back({0.05, 0.40, 0.13, 0.3});
  const astrobot_sim_lite::World world(config);
  size_t bytes[2] = {0, 0};
  size_t patches[2] = {0, 0};
  accumulate::Score last;
  for (int k = 0; k < 2; ++k) {
    const int laps = k == 0 ? 1 : 3;
    std::vector<Segment> segments{Segment::stop(1.0), Segment::line(4.5)};
    for (int side = 0; side < 4 * laps; ++side) {
      segments.push_back(Segment::arc(0.5 * M_PI * 2.0, 2.0));
      segments.push_back(Segment::line(side < 4 * laps - 1 ? 9.0 : 4.5));
    }
    const astrobot_sim_lite::Trajectory trajectory(
      world, astrobot_sim_lite::plan_path(24.0, 24.0, 0.0, segments));
    astrobot_groundmap::GroundMap map{astrobot_groundmap::Config()};
    accumulate::Score score;
    accumulate::Drive drive;
    drive.sweep_stride = 4;
    accumulate::feed(world, trajectory, drive, &map, &score);
    accumulate::assess(world, trajectory, map, &score);
    accumulate::print(laps == 1 ? "loop 50 m, 1 lap" : "loop 50 m, 3 laps", score);
    bytes[k] = score.stats.bytes;
    patches[k] = score.stats.patches;
    last = score;
  }
  EXPECT_LE(patches[1], patches[0] + 1);
  EXPECT_LE(bytes[1], bytes[0] + bytes[0] / 10);
  EXPECT_LT(last.rms, 0.005);
}
