// Copyright 2026 Jacob Lambert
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

// Covers: CTL-13, CTL-15

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "astrobot_control/path_tracker_node.hpp"
#include "astrobot_interfaces/action/follow_path.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/localization_status.hpp"
#include "astrobot_testing/harness.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using astrobot_interfaces::action::FollowPath;
using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::LocalizationStatus;
using geometry_msgs::msg::Twist;
using Handle = rclcpp_action::ClientGoalHandle<FollowPath>;

namespace
{

// The rover of the test: it does what the node commands, and reports where that puts it.
class PathTrackerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("blocked_patience", 0.5), rclcpp::Parameter("stale_patience", 0.5),
        rclcpp::Parameter("progress_patience", 6.0)});
    node_ = astrobot_control::make_path_tracker_node(options);
    harness_.add(node_);
    odom_ = harness_.publisher<nav_msgs::msg::Odometry>("lio/odom", rclcpp::QoS(10));
    grids_ = harness_.publisher<GroundGrid>("groundmap/local", rclcpp::QoS(1));
    status_ = harness_.publisher<LocalizationStatus>("localization/status", rclcpp::QoS(10));
    client_ = rclcpp_action::create_client<FollowPath>(harness_.node_ptr(), "follow_path");
    commands_ = harness_.node().create_subscription<Twist>(
      "cmd_vel_nav", 10, [this](const Twist & msg) {
        // Each command is driven for one control period, then the pose is reported.
        worst_v_ = std::max(worst_v_, std::abs(msg.linear.x));
        worst_step_ = std::max(worst_step_, std::abs(msg.linear.x - last_.linear.x));
        last_ = msg;
        ++count_;
        if (!frozen_) {
          // A wedged rover reports its pose and goes nowhere.
          const double moves = wedged_ ? 0.0 : 1.0;
          x_ += moves * msg.linear.x * 0.1 * std::cos(yaw_);
          y_ += moves * msg.linear.x * 0.1 * std::sin(yaw_);
          yaw_ += moves * msg.angular.z * 0.1;
          report();
        }
      });
    ground(false);
    report();
    harness_.spin_for(std::chrono::milliseconds(300));
  }

  void report()
  {
    nav_msgs::msg::Odometry msg;
    msg.header.frame_id = "odom";
    msg.pose.pose.position.x = x_;
    msg.pose.pose.position.y = y_;
    msg.pose.pose.orientation.z = std::sin(0.5 * yaw_);
    msg.pose.pose.orientation.w = std::cos(0.5 * yaw_);
    odom_->publish(msg);
  }

  /// A 20 m grid of free ground around the origin, with a wall across x = 1.5 m on request.
  void ground(bool wall)
  {
    GroundGrid msg;
    msg.header.frame_id = "odom";
    msg.kind = GroundGrid::LOCAL;
    msg.origin_x = -10.0;
    msg.origin_y = -10.0;
    msg.resolution = 0.1F;
    msg.width = 200;
    msg.height = 200;
    msg.cost.resize(200 * 200, static_cast<uint8_t>(0));
    if (wall) {
      for (int r = 0; r < 200; ++r) {
        for (int c = 115; c < 119; ++c) {msg.cost[r * 200 + c] = GroundGrid::COST_LETHAL;}
      }
    }
    grids_->publish(msg);
  }

  std::shared_ptr<Handle> send(double x1, double y1, const char * frame = "map")
  {
    FollowPath::Goal goal;
    goal.path.header.frame_id = frame;
    const int n = static_cast<int>(std::ceil(std::hypot(x1 - x_, y1 - y_) / 0.1));
    for (int i = 0; i <= n; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = x_ + (x1 - x_) * i / n;
      pose.pose.position.y = y_ + (y1 - y_) * i / n;
      pose.pose.orientation.w = 1.0;
      goal.path.poses.push_back(pose);
    }
    auto future = client_->async_send_goal(goal);
    harness_.spin_until(
      [&] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;});
    return future.get();
  }

  /// The result of a goal, with the ground republished while waiting (it must stay fresh).
  int result(const std::shared_ptr<Handle> & handle, double seconds, bool wall = false)
  {
    auto future = client_->async_get_result(handle);
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      ground(wall);
      if (harness_.spin_until(
          [&] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;},
          std::chrono::milliseconds(500)))
      {
        return future.get().result->code;
      }
    }
    return -1;
  }

  bool wedged_{false};
  astrobot_testing::Harness harness_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<GroundGrid>::SharedPtr grids_;
  rclcpp::Publisher<LocalizationStatus>::SharedPtr status_;
  rclcpp_action::Client<FollowPath>::SharedPtr client_;
  rclcpp::Subscription<Twist>::SharedPtr commands_;
  Twist last_;
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double worst_v_{0.0};
  double worst_step_{0.0};
  int count_{0};
  bool frozen_{false};
};

}  // namespace

TEST_F(PathTrackerNodeTest, FollowsAPathToItsEndAndReportsWhatStopsIt)
{
  ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(5)));
  // A path in another frame, or an empty one, is refused.
  EXPECT_EQ(send(1.0, 0.0, "odom"), nullptr);

  // 1.2 m straight ahead: reached, within the limits, and standing at the end.
  auto handle = send(1.2, 0.0);
  ASSERT_NE(handle, nullptr);
  EXPECT_EQ(result(handle, 30.0), FollowPath::Result::REACHED);
  EXPECT_NEAR(x_, 1.2, 0.36);
  EXPECT_LE(worst_v_, 0.18 + 1.0e-9);
  EXPECT_LE(worst_step_, 0.25 * 0.1 + 1.0e-9);
  EXPECT_DOUBLE_EQ(last_.linear.x, 0.0);

  // Motion not permitted: the rover stands and the goal waits; permitted again, it goes on.
  LocalizationStatus status;
  status.motion_permitted = false;
  status_->publish(status);
  harness_.spin_for(std::chrono::milliseconds(200));
  const double held_at = x_;
  handle = send(x_ + 1.0, 0.0);
  ASSERT_NE(handle, nullptr);
  EXPECT_EQ(result(handle, 2.0), -1);
  EXPECT_DOUBLE_EQ(x_, held_at);
  status.motion_permitted = true;
  status_->publish(status);
  EXPECT_EQ(result(handle, 30.0), FollowPath::Result::REACHED);
  EXPECT_GT(x_, held_at + 0.6);

  // A newer goal replaces the one being followed.
  handle = send(x_ + 3.0, 0.0);
  ASSERT_NE(handle, nullptr);
  harness_.spin_for(std::chrono::milliseconds(500));
  auto second = send(x_ + 0.8, 0.0);
  ASSERT_NE(second, nullptr);
  EXPECT_EQ(result(handle, 5.0), FollowPath::Result::REPLACED);
  EXPECT_EQ(result(second, 30.0), FollowPath::Result::REACHED);

  // The pose stops arriving: the rover is stopped and the goal ends as stale.
  handle = send(x_ + 3.0, 0.0);
  ASSERT_NE(handle, nullptr);
  harness_.spin_for(std::chrono::milliseconds(800));
  frozen_ = true;
  EXPECT_EQ(result(handle, 10.0), FollowPath::Result::STALE);
  EXPECT_DOUBLE_EQ(last_.linear.x, 0.0);
}

// CTL-15
TEST_F(PathTrackerNodeTest, ReplacedPathsDoNotHideARoverThatStandsStill)
{
  ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(5)));
  wedged_ = true;
  // The path is replaced every second, far more often than the patience of 6 s.
  auto handle = send(3.0, 0.0);
  ASSERT_NE(handle, nullptr);
  const auto start = std::chrono::steady_clock::now();
  int code = -1;
  for (int i = 0; i < 12 && code != FollowPath::Result::NO_PROGRESS; ++i) {
    ground(false);
    harness_.spin_for(std::chrono::seconds(1));
    auto next = send(3.0, 0.2 * (i % 2));
    if (next == nullptr) {break;}
    code = result(handle, 0.2);
    handle = next;
    // A path sent after the tracker gave up starts a new journey: stop at the first give-up.
    if (code != FollowPath::Result::REPLACED) {break;}
  }
  const double took =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  EXPECT_EQ(code, FollowPath::Result::NO_PROGRESS);
  EXPECT_LT(took, 10.0);
  EXPECT_GT(std::abs(last_.linear.x) + count_, 0.0);
}

TEST_F(PathTrackerNodeTest, ReportsAPathItCannotFollow)
{
  ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(5)));
  // A wall across the path at 1.5 m, too long to turn around: the rover stops short of it.
  ground(true);
  harness_.spin_for(std::chrono::milliseconds(300));
  auto handle = send(4.0, 0.0);
  ASSERT_NE(handle, nullptr);
  const int code = result(handle, 90.0, true);
  EXPECT_TRUE(code == FollowPath::Result::BLOCKED || code == FollowPath::Result::NO_PROGRESS);
  EXPECT_LT(x_ + 0.595, 1.5);
  // Cancelling a goal stops the rover.
  ground(false);
  handle = send(x_ - 2.0, 0.0);
  ASSERT_NE(handle, nullptr);
  harness_.spin_for(std::chrono::milliseconds(500));
  client_->async_cancel_goal(handle);
  EXPECT_EQ(result(handle, 5.0), FollowPath::Result::CANCELED);
  harness_.spin_for(std::chrono::seconds(1));
  EXPECT_DOUBLE_EQ(last_.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(last_.angular.z, 0.0);
}
