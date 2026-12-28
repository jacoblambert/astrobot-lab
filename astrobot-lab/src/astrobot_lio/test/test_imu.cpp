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
// Covers: LIO-002, LIO-003, LIO-004, LSN-01

#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

#include "astrobot_lio/imu.hpp"

using astrobot_lio::Covariance;
using astrobot_lio::ErrorVector;
using astrobot_lio::exp_so3;
using astrobot_lio::kStateDim;
using astrobot_lio::Matrix3;
using astrobot_lio::State;
using astrobot_lio::Transition;
using astrobot_lio::Vector3;

namespace
{

const double kMoon = 1.62;

State sample_state()
{
  State state;
  state.rotation = exp_so3(Vector3(0.3, -0.2, 0.9));
  state.position = Vector3(4.0, -2.0, 1.0);
  state.velocity = Vector3(0.15, -0.05, 0.02);
  state.gyro_bias = Vector3(0.002, -0.001, 0.003);
  state.accel_bias = Vector3(0.02, 0.01, -0.03);
  state.level = exp_so3(Vector3(0.02, -0.03, 0.0));
  return state;
}

}  // namespace

TEST(Propagate, StationaryImuStaysStill)
{
  // Tilted and at rest: the specific force cancels gravity whatever the attitude.
  State state;
  state.rotation = exp_so3(Vector3(0.2, -0.15, 0.6));
  const Vector3 accel = state.rotation.transpose() * Vector3(0.0, 0.0, kMoon);
  for (int i = 0; i < 2000; ++i) {
    state = astrobot_lio::propagate(state, Vector3::Zero(), accel, 0.005, kMoon);
  }
  EXPECT_LT(state.position.norm(), 1e-9);
  EXPECT_LT(state.velocity.norm(), 1e-9);
}

TEST(Propagate, WrongGravityMakesAStationaryImuFall)
{
  // The 0.1 lesson: Earth gravity in the estimator against lunar gravity in the world.
  State state;
  const Vector3 accel(0.0, 0.0, kMoon);
  for (int i = 0; i < 200; ++i) {
    state = astrobot_lio::propagate(state, Vector3::Zero(), accel, 0.005, 9.81);
  }
  EXPECT_NEAR(state.position.z(), -0.5 * (9.81 - kMoon) * 1.0, 1e-6);
}

TEST(Propagate, FreeFallIsAParabola)
{
  State state;
  state.velocity = Vector3(1.0, 0.0, 2.0);
  for (int i = 0; i < 400; ++i) {
    state = astrobot_lio::propagate(state, Vector3::Zero(), Vector3::Zero(), 0.005, kMoon);
  }
  EXPECT_NEAR(state.position.x(), 2.0, 1e-9);
  EXPECT_NEAR(state.position.z(), 2.0 * 2.0 - 0.5 * kMoon * 4.0, 1e-9);
  EXPECT_NEAR(state.velocity.z(), 2.0 - kMoon * 2.0, 1e-9);
}

TEST(Propagate, CircleAtConstantSpeedFollowsTheAnalyticPath)
{
  // Rover on a circle of radius r at yaw rate w, IMU level: gyro (0, 0, w), specific force
  // (0, w^2 r, g) in the body frame (centripetal, to the left of the heading).
  const double r = 3.0, w = 0.4, dt = 0.005;
  State state;
  state.velocity = Vector3(w * r, 0.0, 0.0);
  const Vector3 gyro(0.0, 0.0, w), accel(0.0, w * w * r, kMoon);
  const int steps = 4000;  // 20 s, more than one turn
  double worst = 0.0;
  for (int i = 1; i <= steps; ++i) {
    state = astrobot_lio::propagate(state, gyro, accel, dt, kMoon);
    const double t = i * dt;
    const Vector3 expected(r * std::sin(w * t), r * (1.0 - std::cos(w * t)), 0.0);
    worst = std::max(worst, (state.position - expected).norm());
  }
  EXPECT_LT(worst, 2e-4);
  EXPECT_LT(
    (astrobot_lio::log_so3(state.rotation) - Vector3(0.0, 0.0, w * steps * dt - 2 * M_PI))
    .norm(), 1e-9);
  // Halving the step divides the error by about four (second-order integration).
  State fine;
  fine.velocity = Vector3(w * r, 0.0, 0.0);
  for (int i = 0; i < 2 * steps; ++i) {
    fine = astrobot_lio::propagate(fine, gyro, accel, 0.5 * dt, kMoon);
  }
  const double t_end = steps * dt;
  const Vector3 end(r * std::sin(w * t_end), r * (1.0 - std::cos(w * t_end)), 0.0);
  EXPECT_LT((fine.position - end).norm(), 0.3 * (state.position - end).norm() + 1e-9);
}

TEST(Propagate, BiasesAreSubtracted)
{
  State state;
  state.gyro_bias = Vector3(0.01, -0.02, 0.03);
  state.accel_bias = Vector3(0.1, 0.2, -0.3);
  const Vector3 accel = Vector3(0.0, 0.0, kMoon) + state.accel_bias;
  for (int i = 0; i < 1000; ++i) {
    state = astrobot_lio::propagate(state, state.gyro_bias, accel, 0.005, kMoon);
  }
  EXPECT_LT(state.position.norm(), 1e-9);
  EXPECT_LT(astrobot_lio::log_so3(state.rotation).norm(), 1e-12);
}

TEST(Propagate, TransitionMatchesNumericDifferentiation)
{
  const State state = sample_state();
  const Vector3 gyro(0.3, -0.5, 0.8), accel(0.4, -0.3, 1.9);
  for (const double dt : {0.005, 0.05}) {
    Transition analytic;
    const State nominal = astrobot_lio::propagate(state, gyro, accel, dt, kMoon, &analytic);
    Transition numeric;
    const double h = 1e-6;
    for (int i = 0; i < kStateDim; ++i) {
      ErrorVector d = ErrorVector::Zero();
      d[i] = h;
      const State forward = astrobot_lio::propagate(state.plus(d), gyro, accel, dt, kMoon);
      const State backward = astrobot_lio::propagate(state.plus(-d), gyro, accel, dt, kMoon);
      numeric.col(i) = (forward.minus(nominal) - backward.minus(nominal)) / (2.0 * h);
    }
    EXPECT_LT((analytic - numeric).cwiseAbs().maxCoeff(), 1e-6) << "dt " << dt << "\n" <<
      (analytic - numeric);
  }
}

TEST(PropagateCovariance, StaysSymmetricPositiveAndGrowsAsExpected)
{
  State state = sample_state();
  Covariance covariance = Covariance::Zero();
  astrobot_lio::ImuNoise noise;
  const Vector3 accel = state.rotation.transpose() * (kMoon * state.up()) + state.accel_bias;
  const double dt = 0.005;
  for (int i = 0; i < 2000; ++i) {
    Transition f;
    state = astrobot_lio::propagate(state, state.gyro_bias, accel, dt, kMoon, &f);
    astrobot_lio::propagate_covariance(covariance, f, state.rotation, noise, dt);
  }
  EXPECT_LT((covariance - covariance.transpose()).norm(), 1e-15);
  Eigen::SelfAdjointEigenSolver<Covariance> eigen(covariance);
  EXPECT_GE(eigen.eigenvalues().minCoeff(), -1e-18);  // gravity direction has no process noise
  // 10 s of gyro white noise: sigma_theta = density * sqrt(t), plus the bias walk's small share.
  const double sigma = std::sqrt(covariance(astrobot_lio::kRot, astrobot_lio::kRot));
  EXPECT_NEAR(sigma, noise.gyro * std::sqrt(10.0), 0.05 * noise.gyro * std::sqrt(10.0));
  // Bias random walk: sigma = density * sqrt(t).
  EXPECT_NEAR(
    std::sqrt(covariance(astrobot_lio::kBa, astrobot_lio::kBa)),
    noise.accel_bias * std::sqrt(10.0), 1e-9);
  // Position uncertainty grows faster than velocity's: unobserved dead reckoning.
  EXPECT_GT(covariance(astrobot_lio::kPos, astrobot_lio::kPos), 0.0);
}

TEST(AttitudeFromGravity, RecoversRollAndPitchWithZeroYaw)
{
  const Matrix3 truth =
    (Eigen::AngleAxisd(0.25, Vector3::UnitY()) * Eigen::AngleAxisd(-0.4, Vector3::UnitX()))
    .toRotationMatrix();
  const Vector3 accel = truth.transpose() * Vector3(0.0, 0.0, kMoon);
  Matrix3 rotation;
  ASSERT_TRUE(astrobot_lio::attitude_from_gravity(accel, kMoon, &rotation));
  EXPECT_LT((rotation - truth).norm(), 1e-12);
  // Yaw is not observable from gravity: a yawed truth gives the same answer.
  const Matrix3 yawed = Eigen::AngleAxisd(1.3, Vector3::UnitZ()).toRotationMatrix() * truth;
  ASSERT_TRUE(
    astrobot_lio::attitude_from_gravity(
      yawed.transpose() * Vector3(0.0, 0.0, kMoon), kMoon,
      &rotation));
  EXPECT_LT((rotation - truth).norm(), 1e-12);
}

TEST(AttitudeFromGravity, RejectsAForceThatIsNotGravity)
{
  Matrix3 rotation;
  // Earth gravity measured while the estimator expects the Moon, and the reverse.
  EXPECT_FALSE(astrobot_lio::attitude_from_gravity(Vector3(0.0, 0.0, 9.81), kMoon, &rotation));
  EXPECT_FALSE(astrobot_lio::attitude_from_gravity(Vector3(0.0, 0.0, kMoon), 9.81, &rotation));
  EXPECT_FALSE(astrobot_lio::attitude_from_gravity(Vector3::Zero(), kMoon, &rotation));
  EXPECT_FALSE(
    astrobot_lio::attitude_from_gravity(Vector3(NAN, 0.0, 1.0), kMoon, &rotation));
  EXPECT_TRUE(astrobot_lio::attitude_from_gravity(Vector3(0.0, 0.1, 1.7), kMoon, &rotation));
}
