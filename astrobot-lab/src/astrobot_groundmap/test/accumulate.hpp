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

#ifndef ACCUMULATE_HPP_
#define ACCUMULATE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include "astrobot_groundmap/ground_map.hpp"
#include "astrobot_sim_lite/sensors.hpp"
#include "astrobot_sim_lite/trajectory.hpp"
#include "astrobot_sim_lite/world.hpp"

/// Drives of the synthetic rover with the ground map fed from its LiDAR, and the map scored
/// against the world's true ground. Shared by the accumulation tests.
namespace accumulate
{

struct Score
{
  int cells{0};                ///< ground cells scored
  double coverage{0.0};        ///< of the ground cells within 5 m of the path
  double bias{0.0};            ///< m, mean height error
  double rms{0.0};
  double p95{0.0};
  double worst{0.0};
  double thickness{0.0};       ///< m, median spread
  double thickness_p95{0.0};
  double step_p95{0.0};        ///< m, disagreement between patches
  double ms_per_sweep{0.0};
  double compose_ms{0.0};
  int sweeps{0};
  astrobot_groundmap::Stats stats;
};

struct Drive
{
  double range_noise{0.01};     ///< m
  int column_stride{4};
  int sweep_stride{2};
  double keyframe_distance{1.0};
  /// m since the estimate was tied to the map, as given to the map with every sweep.
  double tie_distance{0.0};
  /// Pose error given to the map, per sweep: returns the estimated odom <- base for the true
  /// one. Null: the true poses.
  astrobot_groundmap::Pose (* estimate)(const astrobot_groundmap::Pose &, double) = nullptr;
  /// Filled with every keyframe's id and true pose (for corrections).
  std::vector<std::pair<uint64_t, astrobot_groundmap::Pose>,
    Eigen::aligned_allocator<std::pair<uint64_t, astrobot_groundmap::Pose>>> * keyframes{nullptr};
};

inline double percentile(std::vector<double> values, double fraction)
{
  if (values.empty()) {return 0.0;}
  const size_t k = std::min(
    values.size() - 1, static_cast<size_t>(fraction * static_cast<double>(values.size())));
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(k), values.end());
  return values[k];
}

/// True when the world's surface around (x, y) is its smooth ground: no rock or box near.
inline bool is_ground(const astrobot_sim_lite::World & world, double x, double y)
{
  for (const double dx : {-0.15, 0.0, 0.15}) {
    for (const double dy : {-0.15, 0.0, 0.15}) {
      if (!world.inside(x + dx, y + dy) ||
        std::abs(world.surface(x + dx, y + dy) - world.ground(x + dx, y + dy)) > 1e-4)
      {
        return false;
      }
    }
  }
  return true;
}

/// world <- map for a map frame that is level (gravity): position and heading from one pose
/// known in both, roll and pitch trusted to the map.
inline astrobot_groundmap::Pose level_tie(
  const astrobot_groundmap::Pose & world_from_base, const astrobot_groundmap::Pose & map_from_base)
{
  const auto heading = [](const astrobot_groundmap::Pose & pose) {
    return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  };
  astrobot_groundmap::Pose out = astrobot_groundmap::Pose::Identity();
  out.linear() = Eigen::AngleAxisd(
    heading(world_from_base) - heading(map_from_base),
    astrobot_groundmap::Vector3::UnitZ()).toRotationMatrix();
  out.translation() = world_from_base.translation() - out.linear() * map_from_base.translation();
  return out;
}

/// Feed every sweep of the trajectory to the map (points deskewed with the true motion, as the
/// odometry hands them over).
inline void feed(
  const astrobot_sim_lite::World & world, const astrobot_sim_lite::Trajectory & trajectory,
  const Drive & drive, astrobot_groundmap::GroundMap * map, Score * score)
{
  using astrobot_groundmap::Pose;
  using astrobot_groundmap::Vector3;
  astrobot_sim_lite::LidarConfig config;
  config.column_stride = drive.column_stride;
  config.range_noise = drive.range_noise;
  const astrobot_sim_lite::Lidar lidar(config);
  std::vector<float> points;
  double next_keyframe = 0.0, spent = 0.0;
  uint64_t keyframe = 0;
  bool first = true;
  for (int k = 1; k < lidar.sweeps(trajectory); k += drive.sweep_stride) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    const Pose end = trajectory.pose(sweep.t_end);
    const Pose base_from_world = end.inverse();
    points.clear();
    for (size_t i = 0; i < sweep.size(); ++i) {
      const Pose at = trajectory.pose(sweep.t_start + sweep.offset[i]);
      const Vector3 p = base_from_world * (at * (config.base_from_lidar *
        Vector3(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2])));
      points.insert(
        points.end(), {static_cast<float>(p.x()), static_cast<float>(p.y()),
          static_cast<float>(p.z())});
    }
    const double travelled = trajectory.distance(sweep.t_end);
    const bool is_keyframe = first || travelled >= next_keyframe;
    if (is_keyframe) {
      keyframe = first ? 0 : keyframe + 1;
      next_keyframe = travelled + drive.keyframe_distance;
      first = false;
      if (drive.keyframes != nullptr) {drive.keyframes->emplace_back(keyframe, end);}
    }
    const Pose estimated = drive.estimate != nullptr ? drive.estimate(end, travelled) : end;
    const Vector3 up = estimated.linear().transpose() * Vector3::UnitZ();
    const auto began = std::chrono::steady_clock::now();
    map->add_sweep(
      keyframe, is_keyframe, estimated, Pose::Identity(), up, drive.tie_distance, points.data(),
      points.size() / 3);
    spent += std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    ++score->sweeps;
  }
  score->ms_per_sweep = 1e3 * spent / std::max(1, score->sweeps);
}

/// Compose everything and compare with the world's ground. `world_from_map`: where the map's
/// frame is in the world (identity when the map was fed with true poses).
inline void assess(
  const astrobot_sim_lite::World & world, const astrobot_sim_lite::Trajectory & trajectory,
  const astrobot_groundmap::GroundMap & map, Score * score,
  const astrobot_groundmap::Pose & world_from_map = astrobot_groundmap::Pose::Identity())
{
  double min_x, min_y, max_x, max_y;
  if (!map.bounds(&min_x, &min_y, &max_x, &max_y)) {return;}
  const double resolution = map.config().resolution;
  min_x = std::floor(min_x / resolution) * resolution;
  min_y = std::floor(min_y / resolution) * resolution;
  const int width = static_cast<int>(std::ceil((max_x - min_x) / resolution));
  const int height = static_cast<int>(std::ceil((max_y - min_y) / resolution));
  std::vector<astrobot_groundmap::Composed> cells(static_cast<size_t>(width) * height);
  const auto began = std::chrono::steady_clock::now();
  map.compose(min_x, min_y, width, height, cells.data());
  score->compose_ms =
    1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  // Near the path: within 5 m of a pose sampled every second.
  std::vector<Eigen::Vector2d> path;
  for (double t = 0.0; t <= trajectory.duration(); t += 1.0) {
    path.push_back(trajectory.pose(t).translation().head<2>());
  }
  std::vector<double> errors, spreads, steps;
  double sum = 0.0, sum2 = 0.0;
  int eligible = 0;
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const astrobot_groundmap::Composed & cell = cells[static_cast<size_t>(row) * width + column];
      const bool known = !std::isnan(cell.height);
      const astrobot_groundmap::Vector3 at = world_from_map * astrobot_groundmap::Vector3(
        min_x + (column + 0.5) * resolution, min_y + (row + 0.5) * resolution,
        known ? cell.height : 0.0f);
      const double x = at.x(), y = at.y();
      if (!is_ground(world, x, y)) {continue;}
      bool near = false;
      for (const auto & p : path) {
        if ((p - Eigen::Vector2d(x, y)).squaredNorm() < 25.0) {
          near = true;
          break;
        }
      }
      if (near) {
        ++eligible;
        if (known) {score->coverage += 1.0;}
      }
      if (!known || !near) {continue;}
      const double error = at.z() - world.ground(x, y);
      errors.push_back(std::abs(error));
      spreads.push_back(cell.spread);
      steps.push_back(cell.step);
      sum += error;
      sum2 += error * error;
    }
  }
  score->cells = static_cast<int>(errors.size());
  score->coverage /= std::max(1, eligible);
  if (!errors.empty()) {
    score->bias = sum / errors.size();
    score->rms = std::sqrt(sum2 / errors.size());
    score->p95 = percentile(errors, 0.95);
    score->worst = *std::max_element(errors.begin(), errors.end());
    score->thickness = percentile(spreads, 0.5);
    score->thickness_p95 = percentile(spreads, 0.95);
    score->step_p95 = percentile(steps, 0.95);
  }
  score->stats = map.stats();
}

inline void print(const char * name, const Score & s)
{
  std::printf(
    "[groundmap] %-22s cells %6d cover %.2f  height bias %+5.1f rms %4.1f p95 %4.1f worst %5.1f"
    " mm  thickness %4.1f / %4.1f mm  seam p95 %4.1f mm  patches %zu  %.0f KiB  "
    "%.2f ms/sweep  compose %.0f ms\n",
    name, s.cells, s.coverage, 1e3 * s.bias, 1e3 * s.rms, 1e3 * s.p95, 1e3 * s.worst,
    1e3 * s.thickness, 1e3 * s.thickness_p95, 1e3 * s.step_p95, s.stats.patches,
    static_cast<double>(s.stats.bytes) / 1024.0, s.ms_per_sweep, s.compose_ms);
}

inline Score run(
  const char * name, const astrobot_sim_lite::WorldConfig & world_config, double x, double y,
  double yaw, const std::vector<astrobot_sim_lite::Segment> & segments,
  const Drive & drive = Drive(),
  const astrobot_groundmap::Config & config = astrobot_groundmap::Config())
{
  const astrobot_sim_lite::World world(world_config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(x, y, yaw, segments));
  astrobot_groundmap::GroundMap map(config);
  Score score;
  feed(world, trajectory, drive, &map, &score);
  assess(world, trajectory, map, &score);
  print(name, score);
  return score;
}

}  // namespace accumulate

#endif  // ACCUMULATE_HPP_
