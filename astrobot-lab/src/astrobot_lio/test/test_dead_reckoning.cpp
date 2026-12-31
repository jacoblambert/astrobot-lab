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

// The estimator's IMU model against the simulator's: Covers: LIO-002

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "scenario.hpp"

using astrobot_sim_lite::Segment;

namespace
{

/// Largest position error of pure IMU integration from the true start state, perfect IMU.
double dead_reckoning_error(
  const astrobot_sim_lite::WorldConfig & config, const std::vector<Segment> & segments,
  double * max_rotation_error)
{
  const astrobot_sim_lite::World world(config);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(30.0, 30.0, 0.0, segments));
  astrobot_sim_lite::ImuConfig imu_config;
  imu_config.base_from_imu = scenario::base_from_imu();
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, imu_config);
  astrobot_lio::State state;
  const Eigen::Isometry3d start = trajectory.sample(0) * imu_config.base_from_imu;
  state.rotation = start.linear();
  state.position = start.translation();
  double worst = 0.0;
  *max_rotation_error = 0.0;
  for (size_t i = 1; i < imu.size(); ++i) {
    state = astrobot_lio::propagate(
      state, 0.5 * (imu[i - 1].gyro + imu[i].gyro), 0.5 * (imu[i - 1].accel + imu[i].accel),
      imu[i].t - imu[i - 1].t, astrobot_sim_lite::kLunarGravity);
    const Eigen::Isometry3d truth = trajectory.pose(imu[i].t) * imu_config.base_from_imu;
    const double error = (state.position - truth.translation()).norm();
    const double rotation =
      astrobot_lio::log_so3(truth.linear().transpose() * state.rotation).norm();
    if (std::getenv("SCENARIO_TRACE") != nullptr && i % 1000 == 0) {
      std::printf(
        "[dr] t %5.1f d %5.2f  pos-err %.4f  rot-err %.5f rad  |accel| %.3f |gyro| %.3f\n",
        imu[i].t, trajectory.distance(imu[i].t), error, rotation, imu[i].accel.norm(),
        imu[i].gyro.norm());
    }
    worst = std::max(worst, error);
    *max_rotation_error = std::max(*max_rotation_error, rotation);
  }
  return worst;
}

}  // namespace

TEST(DeadReckoning, PerfectImuReproducesTheTrajectoryOnRollingGround)
{
  double rotation = 0.0;
  const double error = dead_reckoning_error(
    scenario::rock_field(1, 0, 0.10), scenario::short_path(), &rotation);
  std::printf("[dr] rolling ground: position %.4f m, rotation %.5f rad\n", error, rotation);
  EXPECT_LT(error, 0.05);
  EXPECT_LT(rotation, 1e-3);
}

TEST(DeadReckoning, PerfectImuReproducesTheTrajectoryOverACraterRim)
{
  astrobot_sim_lite::WorldConfig world = scenario::rock_field(32, 0, 0.03);
  world.craters.push_back({40.0, 30.0, 6.0, 1.0, 0.2});
  double rotation = 0.0;
  const double error = dead_reckoning_error(
    world, {Segment::stop(2.0), Segment::line(10.0), Segment::stop(1.0)}, &rotation);
  std::printf("[dr] crater rim: position %.4f m, rotation %.5f rad\n", error, rotation);
  EXPECT_LT(error, 0.05);
  EXPECT_LT(rotation, 1e-3);
}
