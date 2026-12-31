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
#include "astrobot_sim_lite/sensors.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "astrobot_sim_lite/rng.hpp"

namespace astrobot_sim_lite
{

namespace
{

Eigen::Vector3d random_vector(Rng & rng, double sigma)
{
  if (sigma <= 0.0) {return Eigen::Vector3d::Zero();}
  const double x = rng.normal(), y = rng.normal(), z = rng.normal();
  return sigma * Eigen::Vector3d(x, y, z);
}

/// The derivative of a small bounded random motion: nearly white, heavy-tailed, and its sum
/// stays bounded (a first-order process, differenced).
class Vibration
{
public:
  Vibration(uint64_t seed, double step)
  : rng_(seed), step_(step) {}

  /// One sample of size `sigma` (1 sigma per axis).
  Eigen::Vector3d next(double sigma)
  {
    const Eigen::Vector3d before = motion_;
    for (int i = 0; i < 3; ++i) {
      // One innovation in ten is three times larger; 1.8 is the variance of that mixture.
      const double tail = rng_.uniform() < 0.1 ? 3.0 : 1.0;
      motion_[i] = kHold * motion_[i] +
        sigma * step_ * std::sqrt((1.0 + kHold) / (2.0 * 1.8)) * tail * rng_.normal();
    }
    return (motion_ - before) / step_;
  }

private:
  static constexpr double kHold = 0.9;
  Rng rng_;
  double step_;
  Eigen::Vector3d motion_{Eigen::Vector3d::Zero()};
};

/// Rotation vector of a rotation matrix.
Eigen::Vector3d log_so3(const Eigen::Matrix3d & rotation)
{
  const Eigen::AngleAxisd axis_angle(rotation);
  return axis_angle.angle() * axis_angle.axis();
}

}  // namespace

std::vector<ImuSample> simulate_imu(const Trajectory & trajectory, const ImuConfig & config)
{
  if (config.decimation < 1) {throw std::invalid_argument("IMU decimation must be at least 1");}
  Rng rng(config.seed);
  const size_t step = static_cast<size_t>(config.decimation);
  const double h = trajectory.dt() * static_cast<double>(step);
  const size_t count = (trajectory.size() - 1) / step + 1;
  const Eigen::Vector3d gravity(0.0, 0.0, -config.gravity);
  auto imu_pose = [&](size_t i) {return trajectory.sample(i * step) * config.base_from_imu;};
  std::vector<ImuSample> out;
  out.reserve(count);
  Eigen::Vector3d gyro_bias = config.gyro_bias, accel_bias = config.accel_bias;
  bool stepped = false;
  // Streams of their own: the other noises of a seed do not change when vibration is added.
  Vibration shake(config.seed ^ 0x9e3779b97f4a7c15ULL, h);
  Vibration wobble(config.seed ^ 0xc2b2ae3d27d4eb4fULL, h);
  const bool vibrating = config.accel_jolt > 0.0 || config.gyro_jolt > 0.0;
  for (size_t i = 0; i < count; ++i) {
    // Central differences; one-sided copies at the two ends (the rover starts and ends at rest).
    const size_t a = i == 0 ? 0 : i - 1;
    const size_t c = i + 1 >= count ? count - 1 : i + 1;
    const Eigen::Isometry3d before = imu_pose(a), now = imu_pose(i), after = imu_pose(c);
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    Eigen::Vector3d rate = Eigen::Vector3d::Zero();
    if (a != i && c != i) {
      acceleration = (after.translation() - 2.0 * now.translation() + before.translation()) /
        (h * h);
      // Body rate at the centre: half of each one-sided rotation, both in the frame of `now`.
      rate = (log_so3(now.linear().transpose() * after.linear()) -
        log_so3(now.linear().transpose() * before.linear())) / (2.0 * h);
    }
    ImuSample sample;
    sample.t = static_cast<double>(i) * h;
    if (!stepped && config.bias_step_time >= 0.0 && sample.t >= config.bias_step_time) {
      gyro_bias += config.gyro_bias_step;
      accel_bias += config.accel_bias_step;
      stepped = true;
    }
    sample.gyro = rate + gyro_bias + random_vector(rng, config.gyro_noise);
    sample.accel = now.linear().transpose() * (acceleration - gravity) + accel_bias +
      random_vector(rng, config.accel_noise);
    if (vibrating) {
      const bool moving = (after.translation() - before.translation()).norm() > 2e-3 * h ||
        rate.norm() > 1e-3;
      const double scale = moving ? 1.0 : config.jolt_at_rest;
      sample.accel += shake.next(scale * config.accel_jolt);
      sample.gyro += wobble.next(scale * config.gyro_jolt);
    }
    out.push_back(sample);
    gyro_bias += random_vector(rng, config.gyro_bias_walk * std::sqrt(h));
    accel_bias += random_vector(rng, config.accel_bias_walk * std::sqrt(h));
  }
  if (config.accel_lag < 0) {throw std::invalid_argument("IMU accelerometer lag is negative");}
  const size_t lag = static_cast<size_t>(config.accel_lag);
  for (size_t i = out.size(); lag > 0 && i-- > 0; ) {
    out[i].accel = out[i >= lag ? i - lag : 0].accel;
  }
  return out;
}

std::vector<double> ring_elevations(const LidarConfig & config)
{
  std::vector<double> out;
  const double to_rad = 3.141592653589793 / 180.0;
  for (const auto & band : config.bands) {
    const int count = static_cast<int>(std::lround(band[2]));
    for (int i = 0; i < count; ++i) {
      const double u = count > 1 ? static_cast<double>(i) / (count - 1) : 0.0;
      out.push_back((band[0] + u * (band[1] - band[0])) * to_rad);
    }
  }
  return out;
}

Lidar::Lidar(const LidarConfig & config)
: config_(config), elevations_(ring_elevations(config))
{
  if (config.columns < 1 || config.column_stride < 1 || !(config.rotation_hz > 0.0)) {
    throw std::invalid_argument("invalid LiDAR scan pattern");
  }
  if (elevations_.empty() || elevations_.size() > 255) {
    throw std::invalid_argument("the LiDAR needs between 1 and 255 rings");
  }
}

int Lidar::sweeps(const Trajectory & trajectory) const
{
  return static_cast<int>(std::floor(trajectory.duration() * config_.rotation_hz + 1e-9));
}

Sweep Lidar::sweep(const World & world, const Trajectory & trajectory, int index) const
{
  const double period = 1.0 / config_.rotation_hz;
  Sweep out;
  out.t_start = index * period;
  out.t_end = out.t_start + period;
  // Independent of the order in which sweeps are requested.
  Rng rng(config_.seed * 0x100000001B3ULL + static_cast<uint64_t>(index));
  const double step = config_.column_step_deg * 3.141592653589793 / 180.0;
  const size_t rings = elevations_.size();
  const size_t capacity = rings * static_cast<size_t>(config_.columns / config_.column_stride + 1);
  out.xyz.reserve(3 * capacity);
  out.offset.reserve(capacity);
  out.ring.reserve(capacity);
  for (int column = 0; column < config_.columns; column += config_.column_stride) {
    const double offset = period * static_cast<double>(column) / config_.columns;
    const Eigen::Isometry3d world_from_lidar =
      trajectory.pose(out.t_start + offset) * config_.base_from_lidar;
    const double azimuth = config_.start_azimuth_rad + step * column;
    const double ca = std::cos(azimuth), sa = std::sin(azimuth);
    for (size_t ring = 0; ring < rings; ++ring) {
      const double ce = std::cos(elevations_[ring]), se = std::sin(elevations_[ring]);
      const Eigen::Vector3d direction(ce * ca, ce * sa, se);
      // Always draw, so one lost return does not shift the noise of the others.
      const double noise = config_.range_noise > 0.0 ? rng.normal(0.0, config_.range_noise) : 0.0;
      const bool lost = config_.dropout > 0.0 && rng.uniform() < config_.dropout;
      const auto hit = world.cast(
        world_from_lidar.translation(), world_from_lidar.linear() * direction,
        config_.min_range, config_.max_range);
      if (!hit || lost) {continue;}
      const double range = hit->range + noise;
      if (range < config_.min_range || range > config_.max_range) {continue;}
      const Eigen::Vector3d point = range * direction;
      out.xyz.push_back(static_cast<float>(point.x()));
      out.xyz.push_back(static_cast<float>(point.y()));
      out.xyz.push_back(static_cast<float>(point.z()));
      out.offset.push_back(static_cast<float>(offset));
      out.ring.push_back(static_cast<uint8_t>(ring));
    }
  }
  return out;
}

}  // namespace astrobot_sim_lite
