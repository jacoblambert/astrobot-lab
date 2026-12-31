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
// Covers: CTL-01, CTL-03, CTL-04, CTL-05

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "astrobot_interfaces/msg/localization_status.hpp"
#include "astrobot_testing/harness.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace astrobot_control
{
rclcpp::Node::SharedPtr make_command_mux(const rclcpp::NodeOptions & options);
}  // namespace astrobot_control

using astrobot_interfaces::msg::LocalizationStatus;
using geometry_msgs::msg::Twist;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

class CommandMuxNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(const std::vector<rclcpp::Parameter> & parameters)
  {
    std::vector<rclcpp::Parameter> all{{"publish_rate_hz", 50.0}, {"max_linear", 0.3},
      {"max_angular", 1.5}, {"max_linear_accel", 5.0}, {"max_angular_accel", 25.0},
      {"require_localization", false}, {"localization_timeout_sec", 0.1}};
    all.insert(all.end(), parameters.begin(), parameters.end());
    node_ = astrobot_control::make_command_mux(rclcpp::NodeOptions().parameter_overrides(all));
    harness_.add(node_);
    output_ = harness_.record<Twist>("cmd_vel");
    nav_ = harness_.publisher<Twist>("cmd_vel_nav");
    teleop_ = harness_.publisher<Twist>("cmd_vel_teleop");
    estop_ = harness_.publisher<std_msgs::msg::Bool>(
      "control/estop", rclcpp::QoS(1).reliable().transient_local());
    mode_ = harness_.publisher<std_msgs::msg::String>("control/mode");
    status_ = harness_.publisher<LocalizationStatus>("localization/status");
    ASSERT_TRUE(
      harness_.spin_until(
        [&] {
          return nav_->get_subscription_count() == 1 && status_->get_subscription_count() == 1 &&
                 estop_->get_subscription_count() == 1 && mode_->get_subscription_count() == 1 &&
                 teleop_->get_subscription_count() == 1 && !output_->empty();
        }));
  }

  /// Publish the inputs every 20 ms for `duration`, then return the last output.
  Twist drive(std::chrono::milliseconds duration, double nav, bool permitted, bool status = true)
  {
    Twist command;
    command.linear.x = nav;
    command.angular.z = 2.0 * nav;
    LocalizationStatus state;
    state.motion_permitted = permitted;
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      if (status) {status_->publish(state);}
      nav_->publish(command);
      harness_.spin_for(20ms);
    }
    return output_->last();
  }

  Twist settle(std::chrono::milliseconds duration)
  {
    harness_.spin_for(duration);
    return output_->last();
  }

  astrobot_testing::Harness harness_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<astrobot_testing::Recorder<Twist>> output_;
  rclcpp::Publisher<Twist>::SharedPtr nav_, teleop_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_;
  rclcpp::Publisher<LocalizationStatus>::SharedPtr status_;
};

TEST_F(CommandMuxNodeTest, ForwardsNavigationWithinTheLimitsAndStopsWhenItGoesStale)
{
  start({});
  EXPECT_EQ(output_->last().linear.x, 0.0);  // nothing commanded yet
  Twist out = drive(200ms, 0.1, true, false);
  EXPECT_DOUBLE_EQ(out.linear.x, 0.1);
  EXPECT_DOUBLE_EQ(out.angular.z, 0.2);
  out = drive(200ms, 1.0, true, false);
  EXPECT_DOUBLE_EQ(out.linear.x, 0.3);   // clamped
  EXPECT_DOUBLE_EQ(out.angular.z, 1.5);
  // No more commands: zero after the 0.5 s navigation timeout.
  EXPECT_DOUBLE_EQ(settle(300ms).linear.x, 0.3);
  out = settle(400ms);
  EXPECT_EQ(out.linear.x, 0.0);
  EXPECT_EQ(out.angular.z, 0.0);
}

TEST_F(CommandMuxNodeTest, HoldsWithoutMotionPermission)
{
  start({{"require_localization", true}});
  // Commands without any localization status: held.
  EXPECT_EQ(drive(200ms, 0.1, true, false).linear.x, 0.0);
  // Permission denied: held.
  EXPECT_EQ(drive(200ms, 0.1, false).linear.x, 0.0);
  // Permission granted: forwarded.
  EXPECT_DOUBLE_EQ(drive(200ms, 0.1, true).linear.x, 0.1);
  // Permission withdrawn: zero at the next cycles.
  EXPECT_EQ(drive(100ms, 0.1, false).linear.x, 0.0);
  // Granted again, then the status stops arriving: held after the heartbeat timeout although
  // commands keep coming.
  EXPECT_DOUBLE_EQ(drive(200ms, 0.1, true).linear.x, 0.1);
  EXPECT_EQ(drive(300ms, 0.1, true, false).linear.x, 0.0);
}

TEST_F(CommandMuxNodeTest, EmergencyStopAndModesOverrideNavigation)
{
  start({});
  EXPECT_DOUBLE_EQ(drive(200ms, 0.1, true, false).linear.x, 0.1);
  std_msgs::msg::Bool estop;
  estop.data = true;
  estop_->publish(estop);
  EXPECT_EQ(drive(200ms, 0.1, true, false).linear.x, 0.0);
  estop.data = false;
  estop_->publish(estop);
  EXPECT_DOUBLE_EQ(drive(200ms, 0.1, true, false).linear.x, 0.1);
  std_msgs::msg::String mode;
  mode.data = " HOLD\n";  // trimmed and lower-cased by the node
  mode_->publish(mode);
  EXPECT_EQ(drive(200ms, 0.1, true, false).linear.x, 0.0);
  mode.data = "bogus";  // ignored: still holding
  mode_->publish(mode);
  EXPECT_EQ(drive(200ms, 0.1, true, false).linear.x, 0.0);
  mode.data = "teleop";  // navigation is not the selected source
  mode_->publish(mode);
  EXPECT_EQ(drive(200ms, 0.1, true, false).linear.x, 0.0);
  Twist teleop;
  teleop.linear.x = -0.2;
  teleop_->publish(teleop);
  EXPECT_DOUBLE_EQ(settle(100ms).linear.x, -0.2);
  mode.data = "nav";
  mode_->publish(mode);
  EXPECT_DOUBLE_EQ(drive(200ms, 0.1, true, false).linear.x, 0.1);
}

// CTL-03
TEST_F(CommandMuxNodeTest, AMuxStartedAfterTheEmergencyStopHoldsFromItsFirstOutput)
{
  // The stop is raised before the mux exists.
  auto raised = harness_.publisher<std_msgs::msg::Bool>(
    "control/estop", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Bool estop;
  estop.data = true;
  raised->publish(estop);
  start({});
  EXPECT_EQ(drive(300ms, 0.1, true, false).linear.x, 0.0);
  estop.data = false;
  raised->publish(estop);
  EXPECT_DOUBLE_EQ(drive(300ms, 0.1, true, false).linear.x, 0.1);
}

// CTL-01, CTL-04
TEST_F(CommandMuxNodeTest, DefaultLimitsRampTheOutputAndNeedPermission)
{
  node_ = astrobot_control::make_command_mux(rclcpp::NodeOptions());
  EXPECT_EQ(node_->get_parameter("max_linear").as_double(), 0.18);
  EXPECT_EQ(node_->get_parameter("max_angular").as_double(), 0.8);
  EXPECT_EQ(node_->get_parameter("max_linear_accel").as_double(), 0.25);
  EXPECT_EQ(node_->get_parameter("max_angular_accel").as_double(), 1.0);
  EXPECT_TRUE(node_->get_parameter("require_localization").as_bool());
  EXPECT_EQ(node_->get_parameter("localization_timeout_sec").as_double(), 0.5);
  harness_.add(node_);
  output_ = harness_.record<Twist>("cmd_vel");
  nav_ = harness_.publisher<Twist>("cmd_vel_nav");
  status_ = harness_.publisher<LocalizationStatus>("localization/status");
  ASSERT_TRUE(
    harness_.spin_until(
      [&] {
        return nav_->get_subscription_count() == 1 && status_->get_subscription_count() == 1 &&
               !output_->empty();
      }));
  EXPECT_EQ(drive(200ms, 1.0, true, false).linear.x, 0.0);  // no permission
  // 0.3 s after permission the output is still on the ramp (0.25 m/s2), and after 1.2 s at
  // the limit.
  const double early = drive(300ms, 1.0, true).linear.x;
  EXPECT_GT(early, 0.0);
  EXPECT_LE(early, 0.25 * 0.4);
  EXPECT_DOUBLE_EQ(drive(1200ms, 1.0, true).linear.x, 0.18);
}
