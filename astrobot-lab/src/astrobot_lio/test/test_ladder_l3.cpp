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

// Ladder L3, full tier: the back end. Covers: LIO-041, LIO-042, LIO-043, LIO-054, LIO-055

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <functional>

#include "scenario.hpp"

using astrobot_lio::ClosureVerdict;
using scenario::Outcome;
using scenario::Scenario;

namespace
{

Scenario loop(
  uint64_t seed, int rocks, double side, double world = 60.0, double clear_home = 1.5)
{
  Scenario s;
  s.world = scenario::rock_field(seed, 0);
  s.world.size_x = s.world.size_y = world;
  // The square is centred in the world; the run starts in the middle of its lower side.
  s.x = 0.5 * world;
  s.y = 0.5 * (world - side);
  s.world.rocks.clear();
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = seed;
  field.count = rocks;
  field.keep_out.push_back(Eigen::Vector3d(s.x, s.y, clear_home));
  s.world.rocks = astrobot_sim_lite::make_rock_field(s.world, field);
  s.segments = scenario::square_loop(side);
  s.mapping = true;
  return s;
}

void expect_closed(const Outcome & out, double ate_rms = 0.15, double ate_max = 0.30)
{
  EXPECT_EQ(out.faults, 0);
  EXPECT_GE(out.closures_accepted, 1);
  EXPECT_LT(out.map_final_error, 0.10);   // home error after the loop is closed
  EXPECT_LT(out.ate_rms, ate_rms);
  EXPECT_LT(out.ate_max, ate_max);
}

}  // namespace

TEST(LadderL3, LoopOf50mClosesAtHome)
{
  Scenario s = loop(51, 150, 14.0);
  const Outcome out = scenario::run(s);
  out.print("loop 50 m");
  out.print_map("loop 50 m");
  EXPECT_GT(out.distance, 45.0);
  expect_closed(out);
}

TEST(LadderL3, LoopOf200mClosesAtHome)
{
  // 150 rocks per 3,600 m2, as on the 60 m fields.
  Scenario s = loop(53, 340, 52.0, 90.0);
  const Outcome out = scenario::run(s);
  out.print("loop 200 m");
  out.print_map("loop 200 m");
  EXPECT_GT(out.distance, 195.0);
  expect_closed(out);
}

TEST(LadderL3, LoopOf1000mClosesAtHome)
{
  Scenario s = loop(54, 3750, 252.0, 300.0);
  s.segments = scenario::square_loop(252.0, 2.0, 1, true);   // with the look-around
  const Outcome out = scenario::run(s);
  out.print("loop 1000 m");
  out.print_map("loop 1000 m");
  EXPECT_GT(out.distance, 990.0);
  // One closure, at home: it brings home back (0.013 m) but cannot undo the heading error of
  // the first metres, which turns the far side of the loop about home (measured 0.45 m RMS,
  // 0.72 m at worst). Accepted by the maintainer on 2026-12-27 as long as home is right.
  expect_closed(out, 0.60, 1.00);
}

TEST(LadderL3, BareHomeNeverClosesWrong)
{
  // No rock within 7 m of home. The loop may close on the rocks further out or stay open; it
  // must not close wrong, and an open loop is no worse than the odometry.
  Scenario s = loop(55, 150, 14.0, 60.0, 7.0);
  const Outcome out = scenario::run(s);
  out.print("loop 50 m, bare home");
  out.print_map("loop 50 m, bare home");
  EXPECT_EQ(out.faults, 0);
  if (out.closures_accepted > 0) {
    EXPECT_LT(out.map_final_error, 0.10);
  } else {
    EXPECT_LT(out.map_final_error, out.final_error + 0.05);
  }
  EXPECT_LT(out.ate_max, 0.30);
}

TEST(LadderL3, SoakOf2kmStaysBounded)
{
  // Ten laps of the 200 m loop: three hours of driving over the same ground. Accuracy holds,
  // and time per sweep, solve time and memory do not grow with the distance driven.
  Scenario s = loop(53, 340, 52.0, 90.0);
  s.segments = scenario::square_loop(52.0, 2.0, 10);
  const Outcome out = scenario::run(s);
  out.print("soak 2 km");
  out.print_map("soak 2 km");
  EXPECT_GT(out.distance, 1990.0);
  expect_closed(out);
  EXPECT_LT(out.map_max_error, 0.40);
  EXPECT_LT(out.max_ms, 100.0);              // a sweep every 100 ms
  EXPECT_LT(out.max_solve_ms, 100.0);
  EXPECT_EQ(out.map_refused, 0u);
  EXPECT_LT(out.most_stored_points, 1400000u);   // one lap stores 0.9 million
  EXPECT_LT(out.stored_clouds, 300);
}

TEST(LadderL3, DISABLED_FirstStraightOfTheLongLoop)
{
  // Diagnosis tool: the first 40 m of the 1,000 m loop's world, front end only. Run with
  // SCENARIO_TRACE=1 --gtest_also_run_disabled_tests; LOOKAROUND=1 adds a turn in place first.
  Scenario s = loop(54, 3750, 252.0, 300.0);
  s.mapping = false;
  s.segments = {astrobot_sim_lite::Segment::stop(2.0)};
  if (std::getenv("LOOKAROUND") != nullptr) {
    s.segments.push_back(astrobot_sim_lite::Segment::turn(2.0 * M_PI));
  }
  s.segments.push_back(astrobot_sim_lite::Segment::line(40.0));
  const Outcome out = scenario::run(s);
  out.print("first 40 m of the long loop");
}

TEST(LadderL3, PlantedFalseClosureIsRejected)
{
  // After a clean loop, two keyframes on opposite sides of it are proposed as the same place.
  Scenario s = loop(52, 150, 14.0);
  ClosureVerdict verdict = ClosureVerdict::ACCEPTED;
  double moved = 0.0;
  int rejected_before = 0, rejected_after = 0;
  s.at_end = [&](astrobot_lio::Mapper & mapper,
    const std::function<Eigen::Isometry3d(double)> &) {
    const int count = static_cast<int>(mapper.keyframes());
    const int a = count / 8, b = a + count / 2;
    const astrobot_lio::Pose before = mapper.graph().pose(b);
    rejected_before = mapper.closures_rejected();
    const astrobot_lio::ClosureAttempt attempt =
      mapper.propose(a, b, astrobot_lio::Pose::Identity());
    verdict = attempt.verdict;
    rejected_after = mapper.closures_rejected();
    moved = (mapper.graph().pose(b).translation() - before.translation()).norm();
    std::printf(
      "[map] planted closure %d-%d: verdict %d, rms %.3f, off-surface %.3f, inliers %.2f, "
      "chi2 %.1f, graph moved %.4f m\n", a, b, static_cast<int>(verdict), attempt.fit.rms,
      attempt.fit.outlier_ratio, attempt.fit.inlier_ratio, attempt.chi2, moved);
  };
  const Outcome out = scenario::run(s);
  out.print_map("loop 50 m, planted closure");
  EXPECT_NE(verdict, ClosureVerdict::ACCEPTED);
  EXPECT_EQ(rejected_after, rejected_before + 1);
  EXPECT_LT(moved, 0.01);
  expect_closed(out);
}
