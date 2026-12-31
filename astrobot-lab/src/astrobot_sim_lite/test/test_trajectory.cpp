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
// Covers: SIL-03

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "astrobot_sim_lite/trajectory.hpp"

using astrobot_sim_lite::MotionLimits;
using astrobot_sim_lite::PlanarPath;
using astrobot_sim_lite::Segment;
using astrobot_sim_lite::Trajectory;
using astrobot_sim_lite::World;
using astrobot_sim_lite::WorldConfig;

TEST(PlanPath, SquareLoopReturnsToItsStart)
{
  std::vector<Segment> segments;
  for (int i = 0; i < 4; ++i) {
    segments.push_back(Segment::line(5.0));
    segments.push_back(Segment::turn(M_PI / 2.0));
  }
  const PlanarPath path = astrobot_sim_lite::plan_path(3.0, 4.0, 0.5, segments);
  EXPECT_NEAR(path.x.back(), 3.0, 1e-3);
  EXPECT_NEAR(path.y.back(), 4.0, 1e-3);
  EXPECT_NEAR(path.yaw.back(), 0.5 + 2.0 * M_PI, 1e-3);
  EXPECT_NEAR(path.distance.back(), 20.0, 1e-3);
}

TEST(PlanPath, SpeedAndAccelerationStayWithinLimits)
{
  const MotionLimits limits;
  const std::vector<Segment> segments{
    Segment::line(3.0), Segment::arc(4.0, 2.0), Segment::turn(-2.0), Segment::stop(1.0),
    Segment::arc(1.0, -0.1), Segment::line(0.02)};
  const PlanarPath path = astrobot_sim_lite::plan_path(0.0, 0.0, 0.0, segments, limits);
  double top_speed = 0.0, top_rate = 0.0;
  std::vector<double> speed, rate;
  for (size_t i = 1; i < path.size(); ++i) {
    speed.push_back(std::hypot(path.x[i] - path.x[i - 1], path.y[i] - path.y[i - 1]) / path.dt);
    rate.push_back((path.yaw[i] - path.yaw[i - 1]) / path.dt);
    top_speed = std::max(top_speed, speed.back());
    top_rate = std::max(top_rate, std::abs(rate.back()));
  }
  EXPECT_LE(top_speed, limits.speed + 1e-6);
  EXPECT_NEAR(top_speed, limits.speed, 1e-3);  // the long line reaches cruise speed
  EXPECT_LE(top_rate, limits.yaw_rate + 1e-6);
  for (size_t i = 1; i < speed.size(); ++i) {
    EXPECT_LE(std::abs(speed[i] - speed[i - 1]) / path.dt, limits.acceleration + 1e-3) << i;
    EXPECT_LE(std::abs(rate[i] - rate[i - 1]) / path.dt, limits.yaw_acceleration + 1e-3) << i;
  }
  EXPECT_NEAR(speed.back(), 0.0, 2e-3);  // ends at rest
}

TEST(PlanPath, ArcTurnsLeftForAPositiveRadius)
{
  const PlanarPath path =
    astrobot_sim_lite::plan_path(0.0, 0.0, 0.0, {Segment::arc(M_PI, 2.0)});
  EXPECT_NEAR(path.x.back(), 2.0, 1e-3);
  EXPECT_NEAR(path.y.back(), 2.0, 1e-3);
  EXPECT_NEAR(path.yaw.back(), M_PI / 2.0, 1e-3);
}

TEST(PlanPath, InvalidInputIsRejected)
{
  EXPECT_THROW(
    astrobot_sim_lite::plan_path(0.0, 0.0, 0.0, {Segment::arc(1.0, 0.0)}), std::invalid_argument);
  EXPECT_THROW(
    astrobot_sim_lite::plan_path(0.0, 0.0, 0.0, {Segment::line(-1.0)}), std::invalid_argument);
}

TEST(Trajectory, BaseFollowsTheGroundHeightAndTilt)
{
  WorldConfig config;
  config.size_x = 40.0;
  config.size_y = 40.0;
  config.slope_x = std::tan(10.0 * M_PI / 180.0);
  const World world(config);
  astrobot_sim_lite::RoverGeometry geometry;
  const PlanarPath path = astrobot_sim_lite::plan_path(5.0, 20.0, 0.0, {Segment::line(5.0)});
  const Trajectory trajectory(world, path, geometry);
  const Eigen::Isometry3d end = trajectory.pose(trajectory.duration());
  const Eigen::Vector3d up(-std::sin(10.0 * M_PI / 180.0), 0.0, std::cos(10.0 * M_PI / 180.0));
  EXPECT_LT((end.linear().col(2) - up).norm(), 1e-9);
  // Driving up the slope: pitched nose-up by 10 degrees, no roll.
  EXPECT_NEAR(end.linear().col(0).z(), std::sin(10.0 * M_PI / 180.0), 1e-9);
  EXPECT_NEAR(end.linear().col(1).z(), 0.0, 1e-9);
  const Eigen::Vector3d contact = end.translation() - geometry.base_height * up;
  EXPECT_NEAR(contact.x(), 10.0, 1e-3);
  EXPECT_NEAR(contact.z(), world.ground(contact.x(), contact.y()), 1e-9);
  EXPECT_NEAR(trajectory.distance(trajectory.duration()), 5.0, 1e-3);
}

TEST(Trajectory, PoseInterpolatesBetweenSamplesAndClampsAtTheEnds)
{
  const World world(WorldConfig{});
  const PlanarPath path = astrobot_sim_lite::plan_path(5.0, 5.0, 0.0, {Segment::line(2.0)});
  const Trajectory trajectory(world, path);
  const double t = 400.5 * trajectory.dt();
  const Eigen::Vector3d mid =
    0.5 * (trajectory.sample(400).translation() + trajectory.sample(401).translation());
  EXPECT_LT((trajectory.pose(t).translation() - mid).norm(), 1e-12);
  EXPECT_TRUE(trajectory.pose(-1.0).isApprox(trajectory.sample(0)));
  EXPECT_TRUE(trajectory.pose(1e9).isApprox(trajectory.sample(trajectory.size() - 1)));
}
