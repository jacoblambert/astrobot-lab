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

// Replay a recorded sensor stream through the estimator, with no ROS: for benchmarks on
// fixtures converted from bags (research/tools/bag_to_fixture.py on the development branch).
//
//   lio_replay <fixture> <output.csv> [max_speed]
//
// Fixture, little endian: "ALF1", gravity (f64), base_from_imu and base_from_lidar (each x y z
// qx qy qz qw, f64), then records in time order, each a tag (u8) and
//   1 IMU:   t, gyro xyz, accel xyz (f64)
//   2 sweep: t_start (f64), count (u32), xyz (f32 * 3 * count), offsets from t_start (f32 * count)
// Other tags carry a pose (t, x y z qx qy qz qw, f64) for the scorer and are skipped here.
// Output: one line per sweep with a pose: t, health, epoch, map_from_base (x y z qx qy qz qw),
// odom_from_base (same), update ms, keyframes, closures accepted, closures rejected.

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "astrobot_lio/estimator.hpp"

namespace
{

bool read(std::FILE * file, void * out, size_t size) {return std::fread(out, size, 1, file) == 1;}

bool read_pose(std::FILE * file, Eigen::Isometry3d * pose)
{
  double v[7];
  if (!read(file, v, sizeof(v))) {return false;}
  *pose = Eigen::Isometry3d::Identity();
  pose->linear() = Eigen::Quaterniond(v[6], v[3], v[4], v[5]).normalized().toRotationMatrix();
  pose->translation() = Eigen::Vector3d(v[0], v[1], v[2]);
  return true;
}

void print_pose(std::FILE * file, const Eigen::Isometry3d & pose)
{
  const Eigen::Quaterniond q(pose.linear());
  std::fprintf(
    file, ",%.6f,%.6f,%.6f,%.7f,%.7f,%.7f,%.7f", pose.translation().x(), pose.translation().y(),
    pose.translation().z(), q.x(), q.y(), q.z(), q.w());
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::fprintf(
      stderr, "usage: %s <fixture> <output.csv> [max_speed] [background]\n"
      "  LIO_ACCEL_NOISE=<m/s^2 per sqrt(Hz)> overrides the accelerometer noise\n", argv[0]);
    return 2;
  }
  std::FILE * in = std::fopen(argv[1], "rb");
  std::FILE * out = std::fopen(argv[2], "w");
  if (in == nullptr || out == nullptr) {
    std::fprintf(stderr, "cannot open the fixture or the output\n");
    return 2;
  }
  char magic[4];
  astrobot_lio::EstimatorConfig config;
  if (!read(in, magic, 4) || std::memcmp(magic, "ALF1", 4) != 0 ||
    !read(in, &config.odometry.gravity, 8) || !read_pose(in, &config.odometry.base_from_imu) ||
    !read_pose(in, &config.odometry.base_from_lidar))
  {
    std::fprintf(stderr, "not a fixture: %s\n", argv[1]);
    return 2;
  }
  config.odometry.max_speed = argc > 3 ? std::atof(argv[3]) : 0.25;
  config.mapper.background = argc > 4;
  // For diagnosis: override the accelerometer noise density (m/s^2 per sqrt(Hz)).
  if (std::getenv("LIO_ACCEL_NOISE") != nullptr) {
    config.odometry.imu_noise.accel = std::atof(std::getenv("LIO_ACCEL_NOISE"));
  }
  // Experiment overrides for the back end's weights (research only).
  const auto override_from = [](const char * name, double & value) {
    if (std::getenv(name) != nullptr) {value = std::atof(std::getenv(name));}
  };
  override_from("LIO_ODOM_T_SIGMA", config.mapper.odometry_translation_sigma);
  override_from("LIO_ODOM_R_SIGMA", config.mapper.odometry_rotation_sigma);
  override_from("LIO_CLOSURE_T_SIGMA", config.mapper.closure_translation_sigma);
  override_from("LIO_CLOSURE_R_SIGMA", config.mapper.closure_rotation_sigma);
  override_from("LIO_CLOUD_RESOLUTION", config.mapper.cloud_resolution);
  override_from("LIO_MAX_RMS", config.mapper.max_rms);
  override_from("LIO_MAX_RMS_OVER_SURFACE", config.mapper.max_rms_over_surface);
  override_from("LIO_MAX_OFF_SURFACE", config.mapper.max_off_surface);
  astrobot_lio::Estimator estimator(config);

  std::vector<float> xyz, offsets;
  int attempts_seen = 0;
  int sweeps = 0, posed = 0;
  double total_ms = 0.0, worst_ms = 0.0, last_imu = 0.0;
  uint8_t tag = 0;
  while (read(in, &tag, 1)) {
    if (tag == 1) {
      double v[7];
      if (!read(in, v, sizeof(v))) {break;}
      astrobot_lio::ImuMeasurement m;
      m.t = v[0];
      m.gyro = Eigen::Vector3d(v[1], v[2], v[3]);
      m.accel = Eigen::Vector3d(v[4], v[5], v[6]);
      estimator.add_imu(m);
      last_imu = m.t;
    } else if (tag == 2) {
      double t_start = 0.0;
      uint32_t count = 0;
      if (!read(in, &t_start, 8) || !read(in, &count, 4)) {break;}
      xyz.resize(3 * static_cast<size_t>(count));
      offsets.resize(count);
      if (count > 0 && (!read(in, xyz.data(), 4 * xyz.size()) ||
        !read(in, offsets.data(), 4 * offsets.size()))) {break;}
      const float last = count > 0 ? *std::max_element(offsets.begin(), offsets.end()) : 0.0f;
      const double t_end = t_start + static_cast<double>(last);
      const auto begin = std::chrono::steady_clock::now();
      const astrobot_lio::EstimatorOutput & o = estimator.add_sweep(
        t_start, t_end, xyz.data(), offsets.data(), count);
      const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count();
      ++sweeps;
      total_ms += ms;
      worst_ms = std::max(worst_ms, ms);
      if (!o.has_pose) {continue;}
      ++posed;
      // For diagnosis (LIO_CLOSURE_LOG): every closure attempt with its verdict and fit.
      const int attempts =
        estimator.mapper().closures_accepted() + estimator.mapper().closures_rejected();
      if (attempts != attempts_seen && std::getenv("LIO_CLOSURE_LOG") != nullptr) {
        const astrobot_lio::ClosureAttempt & c = estimator.mapper().last_attempt();
        std::printf(
          "[closure] t %.1f  %d-%d  verdict %d  rms %.4f  surface %.4f  off-surface %.4f  "
          "inliers %.2f  chi2 %.1f  moved %.3f m  landmarks %d\n",
          t_end, c.older, c.newer, static_cast<int>(c.verdict), c.fit.rms, c.fit.surface_rms,
          c.fit.outlier_ratio, c.fit.inlier_ratio, c.chi2, c.correction,
          c.from_landmarks ? 1 : 0);
      }
      attempts_seen = attempts;
      std::fprintf(
        out, "%.6f,%d,%lu", t_end, static_cast<int>(o.health),
        static_cast<unsigned long>(o.epoch));  // NOLINT(runtime/int)
      print_pose(out, o.map_from_odom * o.odom_from_base);
      print_pose(out, o.odom_from_base);
      std::fprintf(
        out, ",%.3f,%zu,%d,%d", ms, estimator.mapper().keyframes(),
        estimator.mapper().closures_accepted(), estimator.mapper().closures_rejected());
      // For diagnosis: the gravity state (up in the odometry frame), its sigma (rad), and the
      // accelerometer bias.
      const astrobot_lio::Vector3 up = estimator.odometry().state().up();
      const astrobot_lio::Vector3 bias = estimator.odometry().state().accel_bias;
      const astrobot_lio::Covariance & p = estimator.odometry().covariance();
      std::fprintf(
        out, ",%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n", up.x(), up.y(), up.z(),
        std::sqrt(
          std::max(
            0.0, p(astrobot_lio::kGrav, astrobot_lio::kGrav) +
            p(astrobot_lio::kGrav + 1, astrobot_lio::kGrav + 1))),
        bias.x(), bias.y(), bias.z());
    } else {
      double v[8];
      if (!read(in, v, sizeof(v))) {break;}
    }
  }
  std::fclose(in);
  std::fclose(out);
  estimator.wait_for_back_end();
  std::printf(
    "[replay] sweeps %d  with pose %d  epochs %lu  keyframes %zu  closures %d accepted %d "
    "rejected  ms/sweep mean %.1f max %.1f  last imu %.2f\n", sweeps, posed,
    static_cast<unsigned long>(estimator.epoch()), estimator.mapper().keyframes(),  // NOLINT
    estimator.mapper().closures_accepted(), estimator.mapper().closures_rejected(),
    sweeps > 0 ? total_ms / sweeps : 0.0, worst_ms, last_imu);
  return 0;
}
