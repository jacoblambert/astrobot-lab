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
#ifndef ASTROBOT_LIO__IMU_HPP_
#define ASTROBOT_LIO__IMU_HPP_

#include <Eigen/Core>

#include "astrobot_lio/state.hpp"

namespace astrobot_lio
{

struct ImuMeasurement
{
  double t{0.0};
  Vector3 gyro{Vector3::Zero()};   ///< rad/s, IMU frame
  Vector3 accel{Vector3::Zero()};  ///< specific force, m/s^2, IMU frame
};

struct ImuNoise
{
  double gyro{1e-3};        ///< rad/s per sqrt(Hz): white noise density
  double accel{1e-2};       ///< m/s^2 per sqrt(Hz)
  double gyro_bias{1e-5};   ///< rad/s^2 per sqrt(Hz): bias random walk
  double accel_bias{1e-4};  ///< m/s^3 per sqrt(Hz)
};

/// Jacobian of the propagated error state with respect to the previous one.
using Transition = Eigen::Matrix<double, kStateDim, kStateDim>;

/// Advance the state by dt with one IMU measurement held constant over the step (the caller
/// passes the mean of the two measurements that bound the step). `gravity` is the magnitude,
/// m/s^2; its direction is part of the state. Returns the new state; `transition`, when
/// given, receives d(error out) / d(error in).
State propagate(
  const State & state, const Vector3 & gyro, const Vector3 & accel, double dt, double gravity,
  Transition * transition = nullptr);

/// Propagate the covariance over the same step: P <- F P F^T + Q(dt).
void propagate_covariance(
  Covariance & covariance, const Transition & transition, const Matrix3 & rotation,
  const ImuNoise & noise, double dt);

/// Attitude (odom <- imu) with zero yaw from the mean specific force of a stationary IMU:
/// the measured force points up. Returns false when the force is too far from `gravity`
/// (tolerance: 20 %), which means the sensor was not at rest or gravity is misconfigured.
bool attitude_from_gravity(const Vector3 & mean_accel, double gravity, Matrix3 * rotation);

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__IMU_HPP_
