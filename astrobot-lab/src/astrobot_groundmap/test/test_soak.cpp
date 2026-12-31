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

// Covers: GMP-12

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include "accumulate.hpp"
#include "astrobot_groundmap/ground_estimate.hpp"

using astrobot_groundmap::Pose;
using astrobot_groundmap::Vector3;
using astrobot_sim_lite::Segment;

namespace
{

struct Leg
{
  size_t bytes{0};
  size_t patches{0};
  double add_ms{0.0};
  double window_ms{0.0};
  double worst_window_ms{0.0};
};

}  // namespace

TEST(Soak, TwoKilometresStayWithinTheBudget)
{
  // 500 m out and back, twice, over rolling ground: 2 km. Per leg: memory, the time to add a
  // sweep, and the time to compose and estimate the ground of the 20 m around the rover.
  astrobot_sim_lite::WorldConfig config;
  config.size_x = 520.0;
  config.size_y = 40.0;
  config.resolution = 0.1;
  config.waves.push_back({0.15, 0.31, 0.11, 0.3});
  config.waves.push_back({0.08, -0.13, 0.47, 1.1});
  const astrobot_sim_lite::World world(config);
  std::vector<Segment> segments{Segment::stop(1.0)};
  for (int leg = 0; leg < 4; ++leg) {
    segments.push_back(Segment::line(500.0));
    segments.push_back(Segment::turn(M_PI));
  }
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(10.0, 20.0, 0.0, segments));
  astrobot_sim_lite::LidarConfig lidar_config;
  lidar_config.column_stride = 8;
  lidar_config.range_noise = 0.01;
  const astrobot_sim_lite::Lidar lidar(lidar_config);

  astrobot_groundmap::Config map_config;
  map_config.max_blocks = 4096;   // 16 MiB: less than the 500 m strip needs
  astrobot_groundmap::GroundMap map{map_config};
  astrobot_groundmap::GroundEstimator estimator{astrobot_groundmap::GroundConfig()};
  std::vector<astrobot_groundmap::Composed> window(200 * 200);
  std::vector<astrobot_groundmap::Ground> ground(window.size());
  std::vector<float> points;
  std::vector<Leg> legs(4);
  std::vector<int> counts(4, 0), windows(4, 0);
  std::vector<double> errors;
  double next_keyframe = 0.0;
  uint64_t keyframe = 0;
  bool first = true;
  const int sweeps = lidar.sweeps(trajectory);
  for (int k = 1; k < sweeps; k += 10) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    const Pose end = trajectory.pose(sweep.t_end);
    const Pose base_from_world = end.inverse();
    points.clear();
    for (size_t i = 0; i < sweep.size(); ++i) {
      const Pose at = trajectory.pose(sweep.t_start + sweep.offset[i]);
      const Vector3 p = base_from_world * (at * (lidar_config.base_from_lidar *
        Vector3(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2])));
      points.insert(
        points.end(), {static_cast<float>(p.x()), static_cast<float>(p.y()),
          static_cast<float>(p.z())});
    }
    const double travelled = trajectory.distance(sweep.t_end);
    const bool is_keyframe = first || travelled >= next_keyframe;
    if (is_keyframe) {
      keyframe = first ? 0 : keyframe + 1;
      next_keyframe = travelled + 1.0;
      first = false;
    }
    const int leg = std::min(3, static_cast<int>(travelled / 500.0));
    auto began = std::chrono::steady_clock::now();
    map.add_sweep(
      keyframe, is_keyframe, end, Pose::Identity(), end.linear().transpose() * Vector3::UnitZ(),
      0.0, points.data(), points.size() / 3);
    legs[leg].add_ms +=
      1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    ++counts[leg];
    legs[leg].bytes = map.stats().bytes;
    legs[leg].patches = map.stats().patches;
    ASSERT_LE(map.stats().blocks, map_config.max_blocks);
    if ((k / 10) % 20 != 0) {continue;}
    // The controller's view: 20 m around the rover, composed and its ground estimated.
    const double ox = end.translation().x() - 10.0, oy = end.translation().y() - 10.0;
    began = std::chrono::steady_clock::now();
    map.compose(ox, oy, 200, 200, window.data());
    estimator.estimate(window.data(), 200, 200, 0.1, ground.data());
    const double ms =
      1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    legs[leg].window_ms += ms;
    legs[leg].worst_window_ms = std::max(legs[leg].worst_window_ms, ms);
    ++windows[leg];
    // The ground within 4 m of the rover is there and right, whatever was let go far behind.
    int known = 0, near = 0;
    for (int row = 60; row < 140; ++row) {
      for (int column = 60; column < 140; ++column) {
        const double x = ox + (column + 0.5) * 0.1, y = oy + (row + 0.5) * 0.1;
        if (std::hypot(x - end.translation().x(), y - end.translation().y()) > 4.0) {continue;}
        ++near;
        const astrobot_groundmap::Ground & g = ground[row * 200 + column];
        if (std::isnan(g.ground)) {continue;}
        ++known;
        errors.push_back(std::abs(g.ground - world.ground(x, y)));
      }
    }
    if (travelled > 5.0) {
      ASSERT_GT(known, near * 8 / 10) << "at " << travelled << " m";
    }
  }
  for (int leg = 0; leg < 4; ++leg) {
    legs[leg].add_ms /= std::max(1, counts[leg]);
    legs[leg].window_ms /= std::max(1, windows[leg]);
    std::printf(
      "[groundmap] soak leg %d: map %.1f MiB in %zu patches  add %.3f ms/sweep  "
      "20 m window + ground %.1f ms (worst %.1f)\n", leg + 1,
      static_cast<double>(legs[leg].bytes) / 1048576.0, legs[leg].patches, legs[leg].add_ms,
      legs[leg].window_ms, legs[leg].worst_window_ms);
  }
  const astrobot_groundmap::Stats & stats = map.stats();
  std::printf(
    "[groundmap] soak: %.0f m, ground near the rover p50 %.1f p95 %.1f worst %.1f mm, patches "
    "opened %lu reattached %lu dropped %lu\n", trajectory.distance(trajectory.duration()),
    1e3 * accumulate::percentile(errors, 0.5), 1e3 * accumulate::percentile(errors, 0.95),
    1e3 * accumulate::percentile(errors, 1.0),
    static_cast<unsigned long>(stats.patches_opened),       // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.patches_reattached),   // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.patches_dropped));     // NOLINT(runtime/int)
  // Memory stops at its ceiling; time does not grow with the distance driven.
  EXPECT_LE(legs[3].bytes, map_config.max_blocks * 4096u);
  EXPECT_LT(legs[3].add_ms, 1.5 * legs[0].add_ms + 0.05);
  EXPECT_LT(legs[3].window_ms, 1.5 * legs[0].window_ms + 1.0);
  EXPECT_LT(legs[3].worst_window_ms, 30.0);
  EXPECT_LT(accumulate::percentile(errors, 0.95), 0.01);
  EXPECT_GT(stats.patches_dropped, 0u);
}
