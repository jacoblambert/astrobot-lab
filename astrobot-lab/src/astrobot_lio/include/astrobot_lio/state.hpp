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
#ifndef ASTROBOT_LIO__STATE_HPP_
#define ASTROBOT_LIO__STATE_HPP_

#include <Eigen/Core>

#include "astrobot_lio/so3.hpp"

namespace astrobot_lio
{

/// Dimension of the error state, and the offset of each block in it.
constexpr int kStateDim = 17;
constexpr int kRot = 0;
constexpr int kPos = 3;
constexpr int kVel = 6;
constexpr int kBg = 9;
constexpr int kBa = 12;
constexpr int kGrav = 15;  ///< two components: tilt of the gravity direction

using ErrorVector = Eigen::Matrix<double, kStateDim, 1>;
using Covariance = Eigen::Matrix<double, kStateDim, kStateDim>;

/// The estimated state: the pose and velocity of the IMU frame in the odometry frame, and the
/// IMU biases, and the direction of gravity in the odometry frame.
///
/// The odometry frame is fixed by the first IMU attitude, which is level only as far as the
/// accelerometer bias allows (0.02 m/s^2 of bias is 0.7 degrees under lunar gravity). So "down"
/// is estimated: gravity points along -z of the `level` frame, a rotation of the odometry frame
/// with two degrees of freedom.
///
/// Error convention: rotations are perturbed on the right, R = R_hat * exp(d_theta), `level`
/// about its own x and y axes only; everything else adds.
struct State
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Matrix3 rotation{Matrix3::Identity()};   ///< odom <- imu
  Vector3 position{Vector3::Zero()};       ///< of the IMU in odom, m
  Vector3 velocity{Vector3::Zero()};       ///< of the IMU in odom, m/s
  Vector3 gyro_bias{Vector3::Zero()};      ///< rad/s
  Vector3 accel_bias{Vector3::Zero()};     ///< m/s^2
  Matrix3 level{Matrix3::Identity()};      ///< odom <- level frame (z up along true gravity)

  /// Unit vector pointing up (against gravity) in the odometry frame.
  Vector3 up() const {return level.col(2);}

  /// The state moved by an error vector: this (+) delta.
  State plus(const ErrorVector & delta) const
  {
    State out;
    out.rotation = rotation * exp_so3(delta.segment<3>(kRot));
    out.position = position + delta.segment<3>(kPos);
    out.velocity = velocity + delta.segment<3>(kVel);
    out.gyro_bias = gyro_bias + delta.segment<3>(kBg);
    out.accel_bias = accel_bias + delta.segment<3>(kBa);
    out.level = level * exp_so3(Vector3(delta[kGrav], delta[kGrav + 1], 0.0));
    return out;
  }

  /// The error vector that moves `other` onto this state: this (-) other.
  ErrorVector minus(const State & other) const
  {
    ErrorVector delta;
    delta.segment<3>(kRot) = log_so3(other.rotation.transpose() * rotation);
    delta.segment<3>(kPos) = position - other.position;
    delta.segment<3>(kVel) = velocity - other.velocity;
    delta.segment<3>(kBg) = gyro_bias - other.gyro_bias;
    delta.segment<3>(kBa) = accel_bias - other.accel_bias;
    delta.segment<2>(kGrav) = log_so3(other.level.transpose() * level).head<2>();
    return delta;
  }
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__STATE_HPP_
