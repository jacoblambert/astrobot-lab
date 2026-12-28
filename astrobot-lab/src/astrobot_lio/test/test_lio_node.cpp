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

// The node, driven through its topics from the synthetic world. Covers: LIO-070, LIO-071, LOC-13

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/lio_status.hpp"
#include "astrobot_interfaces/msg/registered_sweep.hpp"
#include "astrobot_lio/lio_node.hpp"
#include "astrobot_testing/harness.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scenario.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::msg::LioStatus;
using astrobot_interfaces::msg::RegisteredSweep;
using astrobot_sim_lite::Segment;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

namespace
{

builtin_interfaces::msg::Time stamp_of(double t)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(t));
  stamp.nanosec = static_cast<uint32_t>(std::round((t - std::floor(t)) * 1e9));
  return stamp;
}

/// A cloud laid out as the OmniLRS stream lays it: x y z intensity (float32), time (float64,
/// seconds from the stamp), 32 bytes a point.
PointCloud2 cloud_of(const astrobot_sim_lite::Sweep & sweep, double time_base)
{
  PointCloud2 cloud;
  cloud.header.stamp = stamp_of(time_base + sweep.t_start);
  cloud.header.frame_id = "lidar";
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(sweep.size());
  cloud.point_step = 32;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  const auto field = [](const char * name, uint32_t offset, uint8_t type) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    return f;
  };
  cloud.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32), field("intensity", 12, PointField::FLOAT32),
    field("time", 16, PointField::FLOAT64)};
  cloud.data.assign(cloud.row_step, 0);
  for (size_t i = 0; i < sweep.size(); ++i) {
    uint8_t * p = cloud.data.data() + 32 * i;
    std::memcpy(p, &sweep.xyz[3 * i], 12);
    const double offset = sweep.offset[i];
    std::memcpy(p + 16, &offset, 8);
  }
  return cloud;
}

std::vector<rclcpp::Parameter> robot_parameters()
{
  const Eigen::Isometry3d imu = scenario::base_from_imu();
  const scenario::Scenario s;
  const Eigen::Vector3d lidar = s.lidar.base_from_lidar.translation();
  const Eigen::Vector3d rpy = imu.linear().eulerAngles(2, 1, 0);   // yaw pitch roll
  return {rclcpp::Parameter("gravity", astrobot_sim_lite::kLunarGravity),
    rclcpp::Parameter(
      "base_from_imu", std::vector<double>{imu.translation().x(), imu.translation().y(),
        imu.translation().z(), rpy[2], rpy[1], rpy[0]}),
    rclcpp::Parameter(
      "base_from_lidar", std::vector<double>{lidar.x(), lidar.y(), lidar.z(), 0.0, 0.0, 0.0}),
    rclcpp::Parameter("max_speed", 0.25)};
}

uint8_t state_of(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  return node->get_current_state().id();
}

}  // namespace

class LioNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(LioNodeTest, DoesNotConfigureWithoutGravityOrMounting)
{
  using lifecycle_msgs::msg::State;
  auto bare = astrobot_lio::make_lio_node(rclcpp::NodeOptions());
  bare->configure();
  EXPECT_EQ(state_of(bare), State::PRIMARY_STATE_UNCONFIGURED);

  std::vector<rclcpp::Parameter> parameters = robot_parameters();
  parameters[1] = rclcpp::Parameter("base_from_imu", std::vector<double>{0.0, 0.0, 0.0});
  auto short_pose = astrobot_lio::make_lio_node(
    rclcpp::NodeOptions().parameter_overrides(parameters));
  short_pose->configure();
  EXPECT_EQ(state_of(short_pose), State::PRIMARY_STATE_UNCONFIGURED);

  auto good = astrobot_lio::make_lio_node(
    rclcpp::NodeOptions().parameter_overrides(robot_parameters()));
  good->configure();
  EXPECT_EQ(state_of(good), State::PRIMARY_STATE_INACTIVE);
  good->activate();
  EXPECT_EQ(state_of(good), State::PRIMARY_STATE_ACTIVE);
  good->deactivate();
  good->cleanup();
  EXPECT_EQ(state_of(good), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(LioNodeTest, TracksADriveThroughItsTopics)
{
  scenario::Scenario s;
  s.world = scenario::rock_field(91, 150);
  s.segments = {Segment::stop(2.0), Segment::line(3.0), Segment::arc(2.0, 3.0),
    Segment::stop(1.0)};
  const astrobot_sim_lite::World world(s.world);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(s.x, s.y, s.yaw, s.segments, s.limits));
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, s.imu);
  const astrobot_sim_lite::Lidar lidar(s.lidar);

  astrobot_testing::Harness harness;
  auto node = astrobot_lio::make_lio_node(
    rclcpp::NodeOptions().parameter_overrides(robot_parameters()));
  harness.add(node->get_node_base_interface());
  node->configure();
  node->activate();
  auto status = harness.record<LioStatus>("status", rclcpp::QoS(1000));
  auto odom = harness.record<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(1000));
  auto sweeps = harness.record<RegisteredSweep>("registered_sweep", rclcpp::QoS(1000));
  auto corrections = harness.record<KeyframeCorrection>(
    "keyframe_correction", rclcpp::QoS(1000).reliable());
  auto tf = harness.record<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(1000));
  auto imu_pub = harness.publisher<sensor_msgs::msg::Imu>("imu", rclcpp::QoS(400));
  auto points_pub = harness.publisher<PointCloud2>("points", rclcpp::QoS(5));
  ASSERT_TRUE(
    harness.spin_until(
      [&] {
        return imu_pub->get_subscription_count() == 1 && points_pub->get_subscription_count() == 1;
      }));

  const double time_base = 1000.0;   // stamps are sensor time, far from zero
  size_t next_imu = 0;
  const int count = lidar.sweeps(trajectory);
  for (int k = 0; k < count; ++k) {
    const astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    while (next_imu < imu.size() && imu[next_imu].t <= sweep.t_end + 1e-9) {
      sensor_msgs::msg::Imu m;
      m.header.stamp = stamp_of(time_base + imu[next_imu].t);
      m.angular_velocity.x = imu[next_imu].gyro.x();
      m.angular_velocity.y = imu[next_imu].gyro.y();
      m.angular_velocity.z = imu[next_imu].gyro.z();
      m.linear_acceleration.x = imu[next_imu].accel.x();
      m.linear_acceleration.y = imu[next_imu].accel.y();
      m.linear_acceleration.z = imu[next_imu].accel.z();
      imu_pub->publish(m);
      ++next_imu;
    }
    harness.spin_for(3ms);   // the IMU first, as on the rover
    const size_t before = status->size();
    points_pub->publish(cloud_of(sweep, time_base));
    ASSERT_TRUE(harness.spin_until([&] {return status->size() > before;}, 5s)) << "sweep " << k;
  }
  harness.spin_for(50ms);

  ASSERT_EQ(status->size(), static_cast<size_t>(count));
  EXPECT_EQ(status->last().state, LioStatus::TRACKING);
  EXPECT_EQ(status->last().epoch, 1u);
  EXPECT_GE(status->last().keyframes, 4u);
  EXPECT_LT(status->last().update_ms, 100.0f);
  int tracking = 0;
  for (const auto & m : status->messages()) {
    tracking += m.state == LioStatus::TRACKING ? 1 : 0;
  }
  EXPECT_GT(tracking, count - 30);   // all but the standstill at the start

  // Sweeps in order, each with its keyframe announced before it.
  ASSERT_GT(sweeps->size(), static_cast<size_t>(count - 30));
  uint64_t last_id = 0;
  for (const auto & m : sweeps->messages()) {
    EXPECT_EQ(m.sweep_id, last_id + 1);
    last_id = m.sweep_id;
    EXPECT_GT(m.points.size(), 300u);
    EXPECT_NEAR(
      std::hypot(m.gravity_in_body.x, m.gravity_in_body.y, m.gravity_in_body.z), 1.0, 1e-6);
    EXPECT_LT(m.gravity_in_body.z, -0.9);
  }
  ASSERT_FALSE(corrections->empty());
  uint64_t revision = 0, keyframes_seen = 0;
  for (const auto & m : corrections->messages()) {
    EXPECT_EQ(m.revision, m.part == 0 ? revision + 1 : revision);
    EXPECT_EQ(m.parent_revision + 1, m.revision);
    revision = m.revision;
    for (const auto & pose : m.keyframes) {
      EXPECT_LE(pose.keyframe_id, keyframes_seen);
      keyframes_seen = std::max<uint64_t>(keyframes_seen, pose.keyframe_id + 1);
    }
  }
  EXPECT_EQ(keyframes_seen, status->last().keyframes);
  EXPECT_EQ(sweeps->last().keyframe_id + 1, keyframes_seen);

  // The pose, against the truth (odometry frame: the start, levelled).
  const Eigen::Isometry3d start = trajectory.sample(0);
  Eigen::Matrix3d tilt;
  astrobot_lio::attitude_from_gravity(
    start.linear().transpose() * Eigen::Vector3d::UnitZ(), 1.0, &tilt);
  Eigen::Isometry3d odom_from_world = Eigen::Isometry3d::Identity();
  odom_from_world.linear() = tilt * start.linear().transpose();
  odom_from_world.translation() = -(odom_from_world.linear() * start.translation());
  const auto & last = odom->last();
  const double t = rclcpp::Time(last.header.stamp).seconds() - time_base;
  const Eigen::Vector3d truth = (odom_from_world * trajectory.pose(t)).translation();
  const Eigen::Vector3d estimate(
    last.pose.pose.position.x, last.pose.pose.position.y, last.pose.pose.position.z);
  EXPECT_LT((estimate - truth).norm(), 0.10);
  EXPECT_EQ(last.header.frame_id, "odom");
  EXPECT_EQ(last.child_frame_id, "base_link");
  // Both transforms are broadcast.
  bool odom_tf = false, map_tf = false;
  for (const auto & m : tf->messages()) {
    for (const auto & transform : m.transforms) {
      odom_tf = odom_tf || (transform.header.frame_id == "odom" &&
        transform.child_frame_id == "base_link");
      map_tf = map_tf || (transform.header.frame_id == "map" &&
        transform.child_frame_id == "odom");
    }
  }
  EXPECT_TRUE(odom_tf);
  EXPECT_TRUE(map_tf);
}

TEST_F(LioNodeTest, RefusesCloudsThatDoNotAddUp)
{
  astrobot_testing::Harness harness;
  auto node = astrobot_lio::make_lio_node(
    rclcpp::NodeOptions().parameter_overrides(robot_parameters()));
  harness.add(node->get_node_base_interface());
  node->configure();
  node->activate();
  auto status = harness.record<LioStatus>("status", rclcpp::QoS(100));
  auto points_pub = harness.publisher<PointCloud2>("points", rclcpp::QoS(5));
  ASSERT_TRUE(harness.spin_until([&] {return points_pub->get_subscription_count() == 1;}));

  astrobot_sim_lite::Sweep sweep;
  for (int i = 0; i < 100; ++i) {
    sweep.xyz.insert(sweep.xyz.end(), {5.0f, 0.1f * i, -0.5f});
    sweep.offset.push_back(0.001f * i);
    sweep.ring.push_back(0);
  }
  sweep.t_start = 1.0;
  sweep.t_end = 1.1;
  PointCloud2 no_time = cloud_of(sweep, 0.0);
  no_time.fields.pop_back();
  PointCloud2 short_data = cloud_of(sweep, 1.0);
  short_data.data.resize(short_data.data.size() / 2);
  PointCloud2 wrong_step = cloud_of(sweep, 2.0);
  wrong_step.point_step = 20;
  PointCloud2 bad_time = cloud_of(sweep, 3.0);
  const double huge = 5.0;
  std::memcpy(bad_time.data.data() + 16, &huge, 8);
  PointCloud2 double_xyz = cloud_of(sweep, 4.0);
  double_xyz.fields[0].datatype = PointField::FLOAT64;
  for (const PointCloud2 & cloud : {no_time, short_data, wrong_step, bad_time, double_xyz}) {
    points_pub->publish(cloud);
    harness.spin_for(30ms);
  }
  // None reached the estimator: no status, and the node is still alive for a good one.
  EXPECT_TRUE(status->empty());
  points_pub->publish(cloud_of(sweep, 5.0));
  points_pub->publish(cloud_of(sweep, 5.2));
  points_pub->publish(cloud_of(sweep, 5.4));
  EXPECT_TRUE(harness.spin_until([&] {return !status->empty();}, 2s));
  EXPECT_EQ(status->last().state, LioStatus::INITIALIZING);
}
