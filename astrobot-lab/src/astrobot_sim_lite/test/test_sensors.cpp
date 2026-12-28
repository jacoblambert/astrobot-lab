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
// Covers: SIL-01, SIL-04, SIL-05, SIL-07

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "astrobot_sim_lite/sensors.hpp"

using astrobot_sim_lite::ImuConfig;
using astrobot_sim_lite::Lidar;
using astrobot_sim_lite::LidarConfig;
using astrobot_sim_lite::PlanarPath;
using astrobot_sim_lite::Segment;
using astrobot_sim_lite::Sweep;
using astrobot_sim_lite::Trajectory;
using astrobot_sim_lite::World;
using astrobot_sim_lite::WorldConfig;
using Eigen::Vector3d;

namespace
{

WorldConfig relief()
{
  WorldConfig config;
  config.size_x = 40.0;
  config.size_y = 40.0;
  config.waves.push_back({0.10, 0.35, 0.10, 0.2});
  config.waves.push_back({0.05, -0.15, 0.50, 1.0});
  astrobot_sim_lite::RockFieldConfig rocks;
  rocks.seed = 3;
  rocks.count = 80;
  rocks.keep_out.push_back(Vector3d(20.0, 20.0, 9.0));
  config.rocks = astrobot_sim_lite::make_rock_field(config, rocks);
  return config;
}

std::vector<Segment> figure()
{
  return {Segment::stop(1.0), Segment::line(3.0), Segment::arc(4.0, 3.0), Segment::turn(1.5),
    Segment::line(2.0), Segment::arc(3.0, -2.5), Segment::stop(1.0)};
}

Eigen::Matrix3d exp_so3(const Vector3d & w)
{
  const double angle = w.norm();
  if (angle < 1e-12) {return Eigen::Matrix3d::Identity();}
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

}  // namespace

TEST(Imu, StationaryRoverMeasuresGravityUpAndNoRotation)
{
  WorldConfig config;
  config.slope_y = 0.1;
  const World world(config);
  const Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(10.0, 10.0, 0.7, {Segment::stop(2.0)}));
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, ImuConfig{});
  ASSERT_EQ(imu.size(), trajectory.size());
  const Eigen::Matrix3d rotation = trajectory.sample(0).linear();
  for (const auto & sample : imu) {
    EXPECT_LT(sample.gyro.norm(), 1e-9);
    EXPECT_NEAR(sample.accel.norm(), astrobot_sim_lite::kLunarGravity, 1e-9);
    // Specific force points up in the world.
    EXPECT_LT((rotation * sample.accel - Vector3d(0.0, 0.0, 1.62)).norm(), 1e-9);
  }
}

TEST(Imu, IntegratingTheMeasurementsReproducesTheTrajectory)
{
  const World world(relief());
  const Trajectory trajectory(world, astrobot_sim_lite::plan_path(14.0, 16.0, 0.3, figure()));
  ImuConfig config;
  config.base_from_imu = Eigen::Translation3d(0.264, 0.017, 0.262) *
    Eigen::AngleAxisd(M_PI, Vector3d::UnitZ());
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, config);
  const double h = trajectory.dt();
  Eigen::Isometry3d start = trajectory.sample(0) * config.base_from_imu;
  Eigen::Matrix3d rotation = start.linear();
  Vector3d position = start.translation(), velocity = Vector3d::Zero();
  const Vector3d gravity(0.0, 0.0, -config.gravity);
  for (size_t i = 0; i + 1 < imu.size(); ++i) {
    // Midpoint strapdown integration.
    const Vector3d gyro = 0.5 * (imu[i].gyro + imu[i + 1].gyro);
    const Eigen::Matrix3d next = rotation * exp_so3(gyro * h);
    const Vector3d a0 = rotation * imu[i].accel + gravity;
    const Vector3d a1 = next * imu[i + 1].accel + gravity;
    position += velocity * h + 0.25 * (a0 + a1) * h * h;
    velocity += 0.5 * (a0 + a1) * h;
    rotation = next;
  }
  const Eigen::Isometry3d end = trajectory.sample(trajectory.size() - 1) * config.base_from_imu;
  ASSERT_GT(trajectory.duration(), 60.0);
  ASSERT_GT(trajectory.distance(trajectory.duration()), 11.9);
  EXPECT_LT((position - end.translation()).norm(), 0.02);
  EXPECT_LT(Eigen::AngleAxisd(rotation.transpose() * end.linear()).angle(), 2e-3);
  EXPECT_LT(velocity.norm(), 2e-3);
}

TEST(Imu, NoiseBiasAndBiasStepAreApplied)
{
  const World world(WorldConfig{});
  const Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(10.0, 10.0, 0.0, {Segment::stop(20.0)}));
  ImuConfig config;
  config.decimation = 2;
  config.gyro_noise = 1e-3;
  config.accel_noise = 1e-2;
  config.gyro_bias = Vector3d(0.01, 0.0, 0.0);
  config.bias_step_time = 10.0;
  config.accel_bias_step = Vector3d(0.0, 0.2, 0.0);
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, config);
  ASSERT_EQ(imu.size(), 2001u);
  EXPECT_NEAR(imu[1].t - imu[0].t, 0.01, 1e-12);
  Vector3d gyro_mean = Vector3d::Zero(), before = Vector3d::Zero(), after = Vector3d::Zero();
  double gyro_var = 0.0;
  for (size_t i = 0; i < imu.size(); ++i) {
    gyro_mean += imu[i].gyro / imu.size();
    (imu[i].t < 10.0 ? before : after) += imu[i].accel / 1000.0;
  }
  for (const auto & s : imu) {
    gyro_var += std::pow(s.gyro.y() - gyro_mean.y(), 2) / imu.size();
  }
  EXPECT_NEAR(gyro_mean.x(), 0.01, 2e-4);
  EXPECT_NEAR(std::sqrt(gyro_var), 1e-3, 1e-4);
  EXPECT_NEAR(after.y() - before.y(), 0.2, 5e-3);
  // Same seed, same samples; another seed, other noise.
  const auto again = astrobot_sim_lite::simulate_imu(trajectory, config);
  EXPECT_EQ(imu[777].gyro, again[777].gyro);
  config.seed = 2;
  EXPECT_NE(imu[777].gyro, astrobot_sim_lite::simulate_imu(trajectory, config)[777].gyro);
}

TEST(Imu, ContactVibrationIsLargeBoundedAndOnlyWhileMoving)
{
  // 6 s at rest, then a line: the jolts of a physics engine's IMU (SIL-07).
  const astrobot_sim_lite::World world{astrobot_sim_lite::WorldConfig()};
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(
      30.0, 30.0, 0.0,
      {astrobot_sim_lite::Segment::stop(6.0), astrobot_sim_lite::Segment::line(4.0)}));
  astrobot_sim_lite::ImuConfig quiet;
  quiet.decimation = 3;
  astrobot_sim_lite::ImuConfig rough = quiet;
  rough.accel_jolt = 0.45;
  rough.gyro_jolt = 0.025;
  const auto a = astrobot_sim_lite::simulate_imu(trajectory, quiet);
  const auto b = astrobot_sim_lite::simulate_imu(trajectory, rough);
  ASSERT_EQ(a.size(), b.size());
  double rest = 0.0, moving = 0.0, wobble = 0.0, drift = 0.0, sum4 = 0.0;
  int n_rest = 0, n_moving = 0;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  const double h = b[1].t - b[0].t;
  for (size_t i = 0; i < a.size(); ++i) {
    const Eigen::Vector3d jolt = b[i].accel - a[i].accel;
    velocity += jolt * h;
    drift = std::max(drift, velocity.norm());
    if (a[i].t < 5.5) {
      rest += jolt.squaredNorm() / 3.0;
      ++n_rest;
    } else if (a[i].t > 7.0 && a[i].t < trajectory.duration() - 1.0) {
      moving += jolt.squaredNorm() / 3.0;
      sum4 += jolt.x() * jolt.x() * jolt.x() * jolt.x();
      wobble += (b[i].gyro - a[i].gyro).squaredNorm() / 3.0;
      ++n_moving;
    }
  }
  ASSERT_GT(n_moving, 500);
  const double sigma = std::sqrt(moving / n_moving);
  EXPECT_NEAR(sigma, 0.45, 0.07);
  EXPECT_NEAR(std::sqrt(wobble / n_moving), 0.025, 0.004);
  EXPECT_NEAR(std::sqrt(rest / n_rest), 0.15 * 0.45, 0.02);
  // Heavy tails (a normal distribution has 3), and no velocity builds up from it.
  EXPECT_GT(sum4 / n_moving / (sigma * sigma * sigma * sigma), 3.5);
  EXPECT_LT(drift, 0.10);   // white noise of this size would reach 0.4 m/s here
}

TEST(Imu, AccelerometerLagDelaysOnlyTheAccelerometer)
{
  const astrobot_sim_lite::World world{astrobot_sim_lite::WorldConfig()};
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(
      30.0, 30.0, 0.0,
      {astrobot_sim_lite::Segment::stop(1.0), astrobot_sim_lite::Segment::arc(2.0, 1.0)}));
  astrobot_sim_lite::ImuConfig config;
  config.decimation = 3;
  astrobot_sim_lite::ImuConfig late = config;
  late.accel_lag = 1;
  const auto a = astrobot_sim_lite::simulate_imu(trajectory, config);
  const auto b = astrobot_sim_lite::simulate_imu(trajectory, late);
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 1; i < a.size(); ++i) {
    EXPECT_EQ(b[i].accel, a[i - 1].accel);
    EXPECT_EQ(b[i].gyro, a[i].gyro);
  }
  late.accel_lag = -1;
  EXPECT_THROW(astrobot_sim_lite::simulate_imu(trajectory, late), std::invalid_argument);
}

TEST(Lidar, ScanPatternIsTheSimulatedSensor)
{
  const LidarConfig config;
  const auto elevations = astrobot_sim_lite::ring_elevations(config);
  ASSERT_EQ(elevations.size(), 32u);
  EXPECT_NEAR(elevations.front(), 10.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(elevations[4], 0.0, 1e-12);
  EXPECT_NEAR(elevations[5], -2.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(elevations[24], -30.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(elevations.back(), -60.0 * M_PI / 180.0, 1e-12);
  for (size_t i = 1; i < elevations.size(); ++i) {
    EXPECT_LT(elevations[i], elevations[i - 1]);
  }
  // 1999 columns of 0.18 degrees cover one turn.
  EXPECT_NEAR(config.columns * config.column_step_deg, 360.0, 0.2);
}

TEST(Lidar, StationarySweepOnFlatGroundHasAnalyticRanges)
{
  const World world(WorldConfig{});
  const Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(30.0, 30.0, 0.0, {Segment::stop(1.0)}));
  LidarConfig config;
  config.max_range = 25.0;
  const Lidar lidar(config);
  EXPECT_EQ(lidar.sweeps(trajectory), 10);
  const Sweep sweep = lidar.sweep(world, trajectory, 3);
  EXPECT_NEAR(sweep.t_start, 0.3, 1e-12);
  const double height = 0.15 + 0.45;  // base above ground + sensor above base
  const auto elevations = astrobot_sim_lite::ring_elevations(config);
  // The 27 rings below the horizon return; -2 degrees reaches 17.2 m.
  EXPECT_EQ(sweep.size(), 27u * 1999u);
  for (size_t i = 0; i < sweep.size(); i += 97) {
    const Vector3d point(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2]);
    EXPECT_NEAR(point.norm(), height / std::sin(-elevations[sweep.ring[i]]), 1e-4);
    EXPECT_NEAR(point.z(), -height, 1e-4);
    EXPECT_GE(sweep.offset[i], 0.0f);
    EXPECT_LT(sweep.offset[i], 0.1f);
  }
}

TEST(Lidar, MovingSweepIsDistortedAndTruePosesUndoIt)
{
  const World world(relief());
  const Trajectory trajectory(world, astrobot_sim_lite::plan_path(14.0, 16.0, 0.3, figure()));
  LidarConfig config;
  config.column_stride = 9;
  config.max_range = 30.0;
  const Lidar lidar(config);
  // A sweep in the middle of the turn in place (fast rotation).
  int index = 0;
  double fastest = 0.0;
  for (int i = 1; i + 1 < lidar.sweeps(trajectory); ++i) {
    const double turned = Eigen::AngleAxisd(
      trajectory.pose(0.1 * i).linear().transpose() *
      trajectory.pose(0.1 * (i + 1)).linear()).angle();
    if (turned > fastest) {
      fastest = turned;
      index = i;
    }
  }
  ASSERT_GT(fastest, 0.07);  // 0.8 rad/s over one sweep
  const Sweep sweep = lidar.sweep(world, trajectory, index);
  ASSERT_GT(sweep.size(), 3000u);
  double worst_true = 0.0, worst_naive = 0.0;
  const Eigen::Isometry3d at_start = trajectory.pose(sweep.t_start) * config.base_from_lidar;
  for (size_t i = 0; i < sweep.size(); ++i) {
    const Vector3d point(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2]);
    const Eigen::Isometry3d at_point =
      trajectory.pose(sweep.t_start + sweep.offset[i]) * config.base_from_lidar;
    const Vector3d exact = at_point * point;
    const Vector3d naive = at_start * point;
    worst_true = std::max(worst_true, std::abs(exact.z() - world.surface(exact.x(), exact.y())));
    worst_naive = std::max(worst_naive, std::abs(naive.z() - world.surface(naive.x(), naive.y())));
  }
  EXPECT_LT(worst_true, 2e-3);    // every point lies on the surface at its own time
  EXPECT_GT(worst_naive, 0.05);   // ignoring the motion misplaces points
}

TEST(Lidar, NoiseAndDropoutAreAppliedAndDeterministic)
{
  const World world(WorldConfig{});
  const Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(30.0, 30.0, 0.0, {Segment::stop(1.0)}));
  LidarConfig config;
  config.column_stride = 4;
  config.max_range = 25.0;
  const size_t clean = Lidar(config).sweep(world, trajectory, 0).size();
  config.range_noise = 0.02;
  config.dropout = 0.25;
  const Lidar lidar(config);
  const Sweep sweep = lidar.sweep(world, trajectory, 0);
  EXPECT_NEAR(static_cast<double>(sweep.size()) / clean, 0.75, 0.02);
  const auto elevations = astrobot_sim_lite::ring_elevations(config);
  double sum = 0.0, squares = 0.0;
  for (size_t i = 0; i < sweep.size(); ++i) {
    const Vector3d point(sweep.xyz[3 * i], sweep.xyz[3 * i + 1], sweep.xyz[3 * i + 2]);
    const double error = point.norm() - 0.6 / std::sin(-elevations[sweep.ring[i]]);
    sum += error;
    squares += error * error;
  }
  EXPECT_NEAR(sum / sweep.size(), 0.0, 1e-3);
  EXPECT_NEAR(std::sqrt(squares / sweep.size()), 0.02, 1e-3);
  // Deterministic per (seed, index), whatever the order of the calls.
  const Sweep later = lidar.sweep(world, trajectory, 5);
  const Sweep again = lidar.sweep(world, trajectory, 0);
  EXPECT_EQ(sweep.xyz, again.xyz);
  EXPECT_NE(sweep.xyz, later.xyz);
  config.seed = 9;
  EXPECT_NE(sweep.xyz, Lidar(config).sweep(world, trajectory, 0).xyz);
}

TEST(Lidar, InvalidPatternIsRejected)
{
  LidarConfig config;
  config.columns = 0;
  EXPECT_THROW(Lidar{config}, std::invalid_argument);
  config = LidarConfig{};
  config.bands.clear();
  EXPECT_THROW(Lidar{config}, std::invalid_argument);
}
