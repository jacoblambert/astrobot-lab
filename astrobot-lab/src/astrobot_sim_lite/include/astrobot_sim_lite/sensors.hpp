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
#ifndef ASTROBOT_SIM_LITE__SENSORS_HPP_
#define ASTROBOT_SIM_LITE__SENSORS_HPP_

#include <Eigen/Geometry>

#include <array>
#include <cstdint>
#include <vector>

#include "astrobot_sim_lite/trajectory.hpp"
#include "astrobot_sim_lite/world.hpp"

namespace astrobot_sim_lite
{

/// Lunar surface gravity, m/s^2.
constexpr double kLunarGravity = 1.62;

struct ImuSample
{
  double t{0.0};
  Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};   ///< rad/s, IMU frame
  Eigen::Vector3d accel{Eigen::Vector3d::Zero()};  ///< specific force, m/s^2, IMU frame
};

struct ImuConfig
{
  uint64_t seed{1};
  /// The IMU samples every `decimation` trajectory samples (200 Hz with the default 5 ms).
  int decimation{1};
  double gravity{kLunarGravity};
  Eigen::Isometry3d base_from_imu{Eigen::Isometry3d::Identity()};
  double gyro_noise{0.0};       ///< rad/s, 1 sigma per sample
  double accel_noise{0.0};      ///< m/s^2, 1 sigma per sample
  double gyro_bias_walk{0.0};   ///< rad/s per sqrt(s)
  double accel_bias_walk{0.0};  ///< m/s^2 per sqrt(s)
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel_bias{Eigen::Vector3d::Zero()};
  /// A step added to the biases from `bias_step_time` on (a fault to detect); < 0 disables it.
  double bias_step_time{-1.0};
  Eigen::Vector3d gyro_bias_step{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel_bias_step{Eigen::Vector3d::Zero()};
  /// Wheel-contact vibration, as a physics engine's IMU shows it: while the rover moves, the
  /// accelerometer and the gyro carry a nearly white, heavy-tailed signal of this size (1 sigma
  /// per axis and sample). It is the derivative of a small bounded motion, so it integrates to
  /// nothing. Measured on OmniLRS at 60 Hz: 0.35 to 0.8 m/s^2 and 0.025 rad/s while moving, a
  /// sixth of that at rest.
  double accel_jolt{0.0};       ///< m/s^2
  double gyro_jolt{0.0};        ///< rad/s
  double jolt_at_rest{0.15};    ///< fraction of the above while standing still
  /// The accelerometer is reported this many samples late (OmniLRS: 1; its gyro is not late).
  int accel_lag{0};
};

/// IMU measurements along a trajectory, from finite differences of the IMU frame's own motion
/// (so the lever arm to the base is accounted for).
std::vector<ImuSample> simulate_imu(const Trajectory & trajectory, const ImuConfig & config);

struct LidarConfig
{
  uint64_t seed{1};
  /// Elevation bands: first ring (deg), last ring (deg), number of rings, evenly spaced and
  /// inclusive. Positive is up. The default is the simulated rover's sensor.
  std::vector<std::array<double, 3>> bands{{10.0, 0.0, 5}, {-2.0, -30.0, 20}, {-35.0, -60.0, 7}};
  int columns{1999};
  double column_step_deg{0.18000000715255737};
  double start_azimuth_rad{-3.141592653589793};
  double rotation_hz{10.0};
  double min_range{0.5};
  double max_range{100.0};
  Eigen::Isometry3d base_from_lidar{Eigen::Translation3d(0.4, 0.0, 0.45)};
  double range_noise{0.0};  ///< m, 1 sigma
  double dropout{0.0};      ///< probability that a return is lost
  /// Keep one column in `column_stride` (faster tests; the timing of the kept columns is the
  /// same as in a full sweep).
  int column_stride{1};
};

/// One revolution of the LiDAR. Each point is in the sensor frame at the instant it was
/// measured: the sweep carries the motion distortion of a moving sensor.
struct Sweep
{
  double t_start{0.0};
  double t_end{0.0};
  std::vector<float> xyz;       ///< x0 y0 z0 x1 y1 z1 ...
  std::vector<float> offset;    ///< seconds after t_start, per point
  std::vector<uint8_t> ring;    ///< ring index, top first
  size_t size() const {return ring.size();}
};

/// Elevation of every ring, rad, top first.
std::vector<double> ring_elevations(const LidarConfig & config);

class Lidar
{
public:
  explicit Lidar(const LidarConfig & config);
  int sweeps(const Trajectory & trajectory) const;
  /// The sweep that starts at index / rotation_hz. Deterministic for a given (seed, index).
  Sweep sweep(const World & world, const Trajectory & trajectory, int index) const;
  const LidarConfig & config() const {return config_;}

private:
  LidarConfig config_;
  std::vector<double> elevations_;
};

}  // namespace astrobot_sim_lite

#endif  // ASTROBOT_SIM_LITE__SENSORS_HPP_
