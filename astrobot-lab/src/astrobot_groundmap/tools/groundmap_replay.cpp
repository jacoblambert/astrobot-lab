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

// Replay a recorded fixture (ALF1, research/tools/bag_to_fixture.py) through the ground map,
// without ROS, and write the composed map for research/tools/terrain_score.py.
//
//   groundmap_replay <fixture.alf> <output prefix> truth|lio
//
// truth: the sweeps are placed with the fixture's ground-truth poses (what the map does with
//        perfect poses). The map is in the world frame.
// lio:   the fixture runs through astrobot_lio's estimator and the map is fed as the node will
//        be: registered sweeps, then keyframe corrections. The map frame is tied to the world
//        at the first pose by position and heading (it is level by itself).
// Writes <prefix>.json (geometry, frame, statistics, timings) and <prefix>.bin (float32 layers
// height, spread, weight, step, ground, relief, roughness, slope, cost, reason; rows along y).
#include <sys/resource.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "astrobot_groundmap/cost.hpp"
#include "astrobot_groundmap/ground_estimate.hpp"
#include "astrobot_groundmap/ground_map.hpp"
#include "astrobot_lio/estimator.hpp"

namespace
{

using astrobot_groundmap::Pose;
using astrobot_groundmap::Vector3;

struct Stamped
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double t{0.0};
  Vector3 position{Vector3::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};
using Track = std::vector<Stamped, Eigen::aligned_allocator<Stamped>>;

bool read(std::FILE * file, void * out, size_t size) {return std::fread(out, size, 1, file) == 1;}

bool read_pose(std::FILE * file, Stamped * pose)
{
  double v[7];
  if (!read(file, v, sizeof(v))) {return false;}
  pose->position = Vector3(v[0], v[1], v[2]);
  pose->rotation = Eigen::Quaterniond(v[6], v[3], v[4], v[5]).normalized();
  return true;
}

Pose as_pose(const Stamped & s)
{
  Pose out = Pose::Identity();
  out.linear() = s.rotation.toRotationMatrix();
  out.translation() = s.position;
  return out;
}

/// The pose at `t`, between the two samples around it. `hint` follows a rising `t`.
Pose at(const Track & track, double t, size_t * hint)
{
  size_t & i = *hint;
  while (i + 2 < track.size() && track[i + 1].t < t) {++i;}
  while (i > 0 && track[i].t > t) {--i;}
  const Stamped & a = track[i];
  const Stamped & b = track[std::min(i + 1, track.size() - 1)];
  const double w = b.t > a.t ? std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0) : 0.0;
  Pose out = Pose::Identity();
  out.linear() = a.rotation.slerp(w, b.rotation).toRotationMatrix();
  out.translation() = (1.0 - w) * a.position + w * b.position;
  return out;
}

struct Timer
{
  double total{0.0}, worst{0.0};
  int count{0};
  void add(double ms)
  {
    total += ms;
    worst = std::max(worst, ms);
    ++count;
  }
  double mean() const {return count > 0 ? total / count : 0.0;}
};

double since(const std::chrono::steady_clock::time_point & begin)
{
  return std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
}

void override_from(const char * name, double * value)
{
  if (std::getenv(name) != nullptr) {*value = std::atof(std::getenv(name));}
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s <fixture.alf> <output prefix> truth|lio\n", argv[0]);
    return 2;
  }
  const bool with_lio = std::string(argv[3]) == "lio";
  std::FILE * in = std::fopen(argv[1], "rb");
  if (in == nullptr) {
    std::fprintf(stderr, "cannot open %s\n", argv[1]);
    return 2;
  }
  char magic[4];
  astrobot_lio::EstimatorConfig lio_config;
  Stamped base_from_imu, base_from_lidar;
  if (!read(in, magic, 4) || std::memcmp(magic, "ALF1", 4) != 0 ||
    !read(in, &lio_config.odometry.gravity, 8) || !read_pose(in, &base_from_imu) ||
    !read_pose(in, &base_from_lidar))
  {
    std::fprintf(stderr, "not a fixture: %s\n", argv[1]);
    return 2;
  }
  const long body = std::ftell(in);   // NOLINT(runtime/int)
  lio_config.odometry.base_from_imu = as_pose(base_from_imu);
  lio_config.odometry.base_from_lidar = as_pose(base_from_lidar);
  lio_config.odometry.max_speed = 0.25;
  lio_config.odometry.imu_noise.accel = 0.1;   // config/lio.yaml
  override_from("LIO_ACCEL_NOISE", &lio_config.odometry.imu_noise.accel);
  override_from("LIO_SWEEP_DOWNSAMPLE", &lio_config.odometry.sweep_downsample);
  override_from("LIO_SWEEP_RANGE", &lio_config.odometry.sweep_range);

  // First pass: the ground truth.
  Track truth;
  uint8_t tag = 0;
  while (read(in, &tag, 1)) {
    if (tag == 1) {
      std::fseek(in, 56, SEEK_CUR);
    } else if (tag == 2) {
      double start = 0.0;
      uint32_t count = 0;
      if (!read(in, &start, 8) || !read(in, &count, 4)) {break;}
      std::fseek(in, 16L * count, SEEK_CUR);
    } else {
      Stamped pose;
      if (!read(in, &pose.t, 8) || !read_pose(in, &pose)) {break;}
      if (tag == 3 && (truth.empty() || pose.t > truth.back().t)) {truth.push_back(pose);}
    }
  }
  if (truth.size() < 2) {
    std::fprintf(stderr, "no ground truth in the fixture\n");
    return 2;
  }

  astrobot_groundmap::Config config;
  config.sensor_in_base = base_from_lidar.position;
  override_from("GM_RESOLUTION", &config.resolution);
  override_from("GM_PATCH_SPACING", &config.patch_spacing);
  override_from("GM_MAX_RANGE", &config.max_range);
  override_from("GM_RANGE_SIGMA", &config.range_sigma);
  override_from("GM_ANGLE_SIGMA", &config.angle_sigma);
  override_from("GM_FLOOR_SIGMA", &config.floor_sigma);
  override_from("GM_REATTACH_DISTANCE", &config.reattach_distance);
  astrobot_groundmap::GroundMap map(config);
  astrobot_lio::Estimator estimator(lio_config);

  const Pose lidar_pose = as_pose(base_from_lidar);
  std::vector<float> xyz, offsets, points;
  Timer add_ms, correct_ms, window_ms, lio_ms;
  Pose world_from_map = Pose::Identity();
  bool aligned = !with_lio;
  size_t hint = 0;
  int sweeps = 0, used = 0, corrections = 0;
  uint64_t point_total = 0, keyframe = 0, moved_total = 0;
  bool first = true;
  Vector3 last_keyframe_at = Vector3::Zero();
  Pose rover = Pose::Identity();
  std::vector<astrobot_groundmap::Composed> window(200 * 200);

  std::fseek(in, body, SEEK_SET);
  while (read(in, &tag, 1)) {
    if (tag == 1) {
      double v[7];
      if (!read(in, v, sizeof(v))) {break;}
      if (with_lio) {
        astrobot_lio::ImuMeasurement m;
        m.t = v[0];
        m.gyro = Vector3(v[1], v[2], v[3]);
        m.accel = Vector3(v[4], v[5], v[6]);
        estimator.add_imu(m);
      }
      continue;
    }
    if (tag != 2) {
      std::fseek(in, 64, SEEK_CUR);
      continue;
    }
    double t_start = 0.0;
    uint32_t count = 0;
    if (!read(in, &t_start, 8) || !read(in, &count, 4)) {break;}
    xyz.resize(3 * static_cast<size_t>(count));
    offsets.resize(count);
    if (count > 0 && (!read(in, xyz.data(), 4 * xyz.size()) ||
      !read(in, offsets.data(), 4 * offsets.size()))) {break;}
    if (count == 0) {continue;}
    const double t_end =
      t_start + static_cast<double>(*std::max_element(offsets.begin(), offsets.end()));
    ++sweeps;
    if (with_lio) {
      auto begin = std::chrono::steady_clock::now();
      const astrobot_lio::EstimatorOutput & o =
        estimator.add_sweep(t_start, t_end, xyz.data(), offsets.data(), count);
      lio_ms.add(since(begin));
      if (o.restarted) {map.restart();}
      if (!o.has_pose) {continue;}
      if (!aligned && t_end >= truth.front().t) {
        // The map frame is level: tie its position and heading to the world, not its tilt.
        const Pose world_from_base = at(truth, t_end, &hint);
        const Pose map_from_base = o.map_from_odom * o.odom_from_base;
        const auto heading = [](const Pose & pose) {
          return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
        };
        world_from_map = Pose::Identity();
        world_from_map.linear() = Eigen::AngleAxisd(
          heading(world_from_base) - heading(map_from_base), Vector3::UnitZ()).toRotationMatrix();
        world_from_map.translation() =
          world_from_base.translation() - world_from_map.linear() * map_from_base.translation();
        aligned = true;
      }
      if (o.revised && o.changed != nullptr) {
        begin = std::chrono::steady_clock::now();
        for (const astrobot_lio::KeyframeUpdate & k : *o.changed) {
          moved_total += map.correct(k.id, k.map_from_base) ? 1 : 0;
        }
        correct_ms.add(since(begin));
        corrections += o.correction ? 1 : 0;
      }
      if (!o.registered || o.points == nullptr) {continue;}
      begin = std::chrono::steady_clock::now();
      map.add_sweep(
        o.keyframe_id, o.is_keyframe, o.odom_from_base, o.map_from_odom, o.up_in_base,
        o.distance_since_anchor, o.points->data(), o.points->size() / 3);
      add_ms.add(since(begin));
      point_total += o.points->size() / 3;
      rover = o.map_from_odom * o.odom_from_base;
    } else {
      if (t_start < truth.front().t || t_end > truth.back().t) {continue;}
      // Each return at the pose of its own time, then into the base frame at the sweep's end.
      const Pose end = at(truth, t_end, &hint);
      const Pose base_from_world = end.inverse();
      constexpr int kBins = 10;
      Pose base_from_lidar_at[kBins];
      const double span = t_end - t_start + 1e-6;
      for (int b = 0; b < kBins; ++b) {
        base_from_lidar_at[b] =
          base_from_world * at(truth, t_start + (b + 0.5) * span / kBins, &hint) * lidar_pose;
      }
      points.resize(xyz.size());
      for (size_t i = 0; i < count; ++i) {
        const int b = std::min(kBins - 1, static_cast<int>(offsets[i] / span * kBins));
        const Vector3 p =
          base_from_lidar_at[b] * Vector3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
        points[3 * i] = static_cast<float>(p.x());
        points[3 * i + 1] = static_cast<float>(p.y());
        points[3 * i + 2] = static_cast<float>(p.z());
      }
      const bool is_keyframe = first || (end.translation() - last_keyframe_at).norm() >= 1.0;
      if (is_keyframe) {
        keyframe = first ? 0 : keyframe + 1;
        last_keyframe_at = end.translation();
        first = false;
      }
      const auto begin = std::chrono::steady_clock::now();
      map.add_sweep(
        keyframe, is_keyframe, end, Pose::Identity(), end.linear().transpose() * Vector3::UnitZ(),
        0.0, points.data(), count);
      add_ms.add(since(begin));
      point_total += count;
      rover = end;
    }
    ++used;
    if (used % 20 == 0) {
      // What the controller will ask for: 20 m around the rover.
      const auto begin = std::chrono::steady_clock::now();
      map.compose(
        rover.translation().x() - 10.0, rover.translation().y() - 10.0, 200, 200, window.data());
      window_ms.add(since(begin));
    }
  }
  std::fclose(in);
  if (with_lio) {estimator.wait_for_back_end();}

  double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
  if (!map.bounds(&min_x, &min_y, &max_x, &max_y)) {
    std::fprintf(stderr, "nothing was mapped\n");
    return 1;
  }
  const double resolution = config.resolution;
  min_x = std::floor(min_x / resolution) * resolution;
  min_y = std::floor(min_y / resolution) * resolution;
  const int width = static_cast<int>(std::ceil((max_x - min_x) / resolution));
  const int height = static_cast<int>(std::ceil((max_y - min_y) / resolution));
  std::vector<astrobot_groundmap::Composed> cells(static_cast<size_t>(width) * height);
  const auto begin = std::chrono::steady_clock::now();
  map.compose(min_x, min_y, width, height, cells.data());
  const double all_ms = since(begin);

  const std::string prefix = argv[2];
  std::FILE * bin = std::fopen((prefix + ".bin").c_str(), "wb");
  std::FILE * json = std::fopen((prefix + ".json").c_str(), "w");
  if (bin == nullptr || json == nullptr) {
    std::fprintf(stderr, "cannot write %s.*\n", argv[2]);
    return 2;
  }
  // The ground estimate over the whole map: what the rock scores are made from.
  std::vector<astrobot_groundmap::Ground> ground(cells.size());
  astrobot_groundmap::GroundConfig ground_config;
  override_from("GM_GROUND_RADIUS", &ground_config.radius);
  override_from("GM_GROUND_FINE_RADIUS", &ground_config.fine_radius);
  override_from("GM_GROUND_ABOVE", &ground_config.above);
  ground_config.relief_from_plane = std::getenv("GM_RELIEF_FROM_CELL") == nullptr;
  astrobot_groundmap::GroundEstimator ground_estimator{ground_config};
  ground_estimator.estimate(cells.data(), width, height, resolution, ground.data());
  astrobot_groundmap::CostConfig cost_config;
  override_from("GM_COST_STEP_FREE", &cost_config.step_free);
  override_from("GM_COST_STEP_LETHAL", &cost_config.step_lethal);
  override_from("GM_COST_ROUGHNESS_FREE", &cost_config.roughness_free);
  override_from("GM_COST_ROUGHNESS_FULL", &cost_config.roughness_full);
  astrobot_groundmap::CostEstimator cost_estimator{cost_config};
  std::vector<uint8_t> cost(cells.size()), reason(cells.size());
  cost_estimator.estimate(ground.data(), width, height, resolution, cost.data(), reason.data());
  std::vector<float> layer(cells.size());
  for (int k = 0; k < 10; ++k) {
    for (size_t i = 0; i < cells.size(); ++i) {
      layer[i] = k == 0 ? cells[i].height : k == 1 ? cells[i].spread : k == 2 ? cells[i].weight :
        k == 3 ? cells[i].step : k == 4 ? ground[i].ground : k == 5 ? ground[i].relief :
        k == 6 ? ground[i].roughness : k == 7 ? std::hypot(ground[i].slope_x, ground[i].slope_y) :
        k == 8 ? static_cast<float>(cost[i]) : static_cast<float>(reason[i]);
    }
    std::fwrite(layer.data(), sizeof(float), layer.size(), bin);
  }
  std::fclose(bin);
  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  const astrobot_groundmap::Stats & stats = map.stats();
  std::fprintf(
    json, "{\"origin\": [%.6f, %.6f], \"resolution\": %.6f, \"width\": %d, \"height\": %d,\n"
    " \"layers\": [\"height\", \"spread\", \"weight\", \"step\", \"ground\", \"relief\","
    " \"roughness\", \"slope\", \"cost\", \"reason\"], \"poses\": \"%s\",\n"
    " \"world_from_map\": [", min_x, min_y, resolution, width, height, argv[3]);
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      std::fprintf(json, "%.9f%s", world_from_map.matrix()(r, c), r == 3 && c == 3 ? "" : ", ");
    }
  }
  std::fprintf(
    json, "],\n \"sweeps\": %d, \"sweeps_used\": %d, \"points_per_sweep\": %.0f,\n"
    " \"patches\": %zu, \"patches_opened\": %lu, \"patches_reattached\": %lu,"
    " \"patches_dropped\": %lu,\n \"blocks\": %zu, \"map_bytes\": %zu,"
    " \"returns_used\": %lu, \"returns_dropped\": %lu,\n"
    " \"add_ms_mean\": %.3f, \"add_ms_worst\": %.3f, \"window_ms_mean\": %.3f,"
    " \"window_ms_worst\": %.3f,\n \"corrections\": %d, \"correction_reports\": %d,"
    " \"anchors_moved\": %lu, \"correct_ms_mean\": %.4f, \"correct_ms_worst\": %.4f,\n"
    " \"compose_all_ms\": %.1f, \"lio_ms_mean\": %.2f, \"peak_rss_mb\": %.1f}\n",
    sweeps, used, used > 0 ? static_cast<double>(point_total) / used : 0.0, stats.patches,
    static_cast<unsigned long>(stats.patches_opened),       // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.patches_reattached),   // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.patches_dropped),      // NOLINT(runtime/int)
    stats.blocks, stats.bytes,
    static_cast<unsigned long>(stats.returns_used),         // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.returns_dropped),      // NOLINT(runtime/int)
    add_ms.mean(), add_ms.worst, window_ms.mean(), window_ms.worst, corrections,
    correct_ms.count, static_cast<unsigned long>(moved_total),   // NOLINT(runtime/int)
    correct_ms.mean(), correct_ms.worst, all_ms, lio_ms.mean(),
    static_cast<double>(usage.ru_maxrss) / 1024.0);
  std::fclose(json);
  std::printf(
    "[groundmap_replay] %s: sweeps %d used %d  %.0f points/sweep  patches %zu (%lu reattached, "
    "%lu dropped)  map %.1f MiB  add %.2f ms (worst %.2f)  20 m window %.1f ms (worst %.1f)  "
    "corrections %d in %.3f ms (worst %.3f)  rss %.0f MiB\n",
    argv[3], sweeps, used, used > 0 ? static_cast<double>(point_total) / used : 0.0,
    stats.patches, static_cast<unsigned long>(stats.patches_reattached),   // NOLINT(runtime/int)
    static_cast<unsigned long>(stats.patches_dropped),                     // NOLINT(runtime/int)
    static_cast<double>(stats.bytes) / 1048576.0, add_ms.mean(), add_ms.worst, window_ms.mean(),
    window_ms.worst, corrections, correct_ms.mean(), correct_ms.worst,
    static_cast<double>(usage.ru_maxrss) / 1024.0);
  return 0;
}
