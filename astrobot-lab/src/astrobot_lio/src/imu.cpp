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
#include "astrobot_lio/imu.hpp"

#include <cmath>

namespace astrobot_lio
{

State propagate(
  const State & state, const Vector3 & gyro, const Vector3 & accel, double dt, double gravity,
  Transition * transition)
{
  const Vector3 rate = gyro - state.gyro_bias;
  const Vector3 force = accel - state.accel_bias;
  const Vector3 g = -gravity * state.up();
  const Matrix3 step = exp_so3(rate * dt);
  // The force rotates with the body during the step: use the attitude at mid-step.
  const Matrix3 mid = state.rotation * exp_so3(0.5 * rate * dt);
  const Vector3 acceleration = mid * force + g;

  State out;
  out.rotation = state.rotation * step;
  out.velocity = state.velocity + acceleration * dt;
  out.position = state.position + state.velocity * dt + 0.5 * acceleration * dt * dt;
  out.gyro_bias = state.gyro_bias;
  out.accel_bias = state.accel_bias;
  out.level = state.level;

  if (transition != nullptr) {
    // Error dynamics of this discrete step (exact derivative of the update above).
    Transition & f = *transition;
    f.setIdentity();
    // d(mid * force) / d(theta) = -mid * hat(force) * half^T, with half the half-step rotation;
    // d(mid * force) / d(gyro bias) = +0.5 * dt * mid * hat(force) * Jr(half step).
    const Matrix3 half = exp_so3(0.5 * rate * dt);
    const Matrix3 lever = mid * hat(force);
    const Matrix3 lever_bias = 0.5 * dt * lever * right_jacobian(0.5 * rate * dt);
    f.block<3, 3>(kRot, kRot) = step.transpose();
    f.block<3, 3>(kRot, kBg) = -right_jacobian(rate * dt) * dt;
    f.block<3, 3>(kVel, kRot) = -lever * half.transpose() * dt;
    f.block<3, 3>(kVel, kBg) = lever_bias * dt;
    f.block<3, 3>(kVel, kBa) = -mid * dt;
    f.block<3, 3>(kPos, kVel) = Matrix3::Identity() * dt;
    f.block<3, 3>(kPos, kRot) = -0.5 * lever * half.transpose() * dt * dt;
    f.block<3, 3>(kPos, kBg) = 0.5 * lever_bias * dt * dt;
    f.block<3, 3>(kPos, kBa) = -0.5 * mid * dt * dt;
    // Gravity -g * level * z: tilting `level` about its x moves it along +y, about y along -x.
    Eigen::Matrix<double, 3, 2> tilt;
    tilt.col(0) = gravity * state.level.col(1);
    tilt.col(1) = -gravity * state.level.col(0);
    f.block<3, 2>(kVel, kGrav) = tilt * dt;
    f.block<3, 2>(kPos, kGrav) = 0.5 * tilt * dt * dt;
  }
  return out;
}

void propagate_covariance(
  Covariance & covariance, const Transition & transition, const Matrix3 & rotation,
  const ImuNoise & noise, double dt)
{
  covariance = transition * covariance * transition.transpose();
  // Discrete process noise of white gyro and accelerometer noise and of the bias random walks.
  const double gyro = noise.gyro * noise.gyro * dt;
  const double accel = noise.accel * noise.accel * dt;
  covariance.block<3, 3>(kRot, kRot).diagonal().array() += gyro;
  covariance.block<3, 3>(kVel, kVel).diagonal().array() += accel;
  covariance.block<3, 3>(kPos, kPos).diagonal().array() += 0.25 * accel * dt * dt;
  covariance.block<3, 3>(kBg, kBg).diagonal().array() += noise.gyro_bias * noise.gyro_bias * dt;
  covariance.block<3, 3>(kBa, kBa).diagonal().array() += noise.accel_bias * noise.accel_bias * dt;
  (void)rotation;  // isotropic noise: its rotation into the odometry frame changes nothing
  covariance = 0.5 * (covariance + covariance.transpose().eval());
}

bool attitude_from_gravity(const Vector3 & mean_accel, double gravity, Matrix3 * rotation)
{
  const double norm = mean_accel.norm();
  if (!(gravity > 0.0) || !std::isfinite(norm) || std::abs(norm - gravity) > 0.2 * gravity) {
    return false;
  }
  // The body sees "up" along the measured force: find R with R * up_body = +z, zero yaw.
  const Vector3 up = mean_accel / norm;
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  *rotation = (Eigen::AngleAxisd(pitch, Vector3::UnitY()) *
    Eigen::AngleAxisd(roll, Vector3::UnitX())).toRotationMatrix();
  return true;
}

}  // namespace astrobot_lio
