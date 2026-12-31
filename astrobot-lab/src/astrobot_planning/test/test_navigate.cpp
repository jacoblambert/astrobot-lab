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

// Covers: PLN-11, PLN-12, PLN-13

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "astrobot_interfaces/action/follow_path.hpp"
#include "astrobot_interfaces/action/navigate_to.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_planning/planner_node.hpp"
#include "astrobot_testing/fake_action_server.hpp"
#include "astrobot_testing/harness.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using astrobot_interfaces::action::FollowPath;
using astrobot_interfaces::action::NavigateTo;
using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_testing::GoalBehaviour;
using namespace std::chrono_literals;

namespace
{

/// What a NavigateTo goal came to.
struct Outcome
{
  bool done{false};
  NavigateTo::Result result;
  rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr handle;
};

class NavigateTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    // The slow period is out of the way: every new path in these tests has its own cause.
    node_ = astrobot_planning::make_planner_node(
      rclcpp::NodeOptions().parameter_overrides(
        {{"replan_period", 60.0}, {"retry_wait", 0.3}, {"pose_timeout", 60.0},
          {"accept_timeout", 1.0}}));
    harness_.add(node_);
    tiles_ = harness_.publisher<GroundGrid>("groundmap/tiles", rclcpp::QoS(64));
    odom_ = harness_.publisher<nav_msgs::msg::Odometry>("lio/odom", rclcpp::QoS(10));
    correction_ = harness_.publisher<KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable().transient_local());
    tracker_ = std::make_unique<astrobot_testing::FakeActionServer<FollowPath>>(
      harness_.node(), "follow_path");
    tracker_->set_auto_finish(false);
    client_ = rclcpp_action::create_client<NavigateTo>(&harness_.node(), "navigate_to");
    harness_.spin_for(300ms);
    // Three tiles of free ground in a row: 19.2 m by 6.4 m.
    for (int i = 0; i < 3; ++i) {tile(6.4 * i, false);}
    rover(1.0, 3.2);
  }

  void tile(double x, bool rock)
  {
    GroundGrid msg;
    msg.header.frame_id = "map";
    msg.kind = GroundGrid::TILE;
    msg.epoch = 1;
    msg.revision = ++revision_;
    msg.origin_x = x;
    msg.origin_y = 0.0;
    msg.resolution = 0.1F;
    msg.width = 64;
    msg.height = 64;
    msg.cost.resize(64 * 64, static_cast<uint8_t>(0));
    if (rock) {
      // 0.8 m square in the middle of the tile, across the straight line.
      for (int r = 28; r < 36; ++r) {
        for (int c = 28; c < 36; ++c) {msg.cost[r * 64 + c] = GroundGrid::COST_LETHAL;}
      }
    }
    tiles_->publish(msg);
    harness_.spin_for(100ms);
  }

  /// The rover's pose in the odometry frame.
  void rover(double x, double y)
  {
    nav_msgs::msg::Odometry msg;
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.w = 1.0;
    odom_->publish(msg);
    harness_.spin_for(100ms);
  }

  std::shared_ptr<Outcome> navigate(double x, double y)
  {
    auto outcome = std::make_shared<Outcome>();
    NavigateTo::Goal goal;
    goal.goal.header.frame_id = "map";
    goal.goal.pose.position.x = x;
    goal.goal.pose.position.y = y;
    goal.goal.pose.orientation.w = 1.0;
    rclcpp_action::Client<NavigateTo>::SendGoalOptions options;
    options.goal_response_callback =
      [outcome](const rclcpp_action::ClientGoalHandle<NavigateTo>::SharedPtr & handle) {
        outcome->handle = handle;
      };
    options.result_callback =
      [outcome](const rclcpp_action::ClientGoalHandle<NavigateTo>::WrappedResult & wrapped) {
        outcome->done = true;
        if (wrapped.result) {outcome->result = *wrapped.result;}
      };
    client_->async_send_goal(goal, options);
    return outcome;
  }

  bool paths(size_t count, std::chrono::milliseconds within = 3000ms)
  {
    return harness_.spin_until([&] {return tracker_->goals().size() >= count;}, within);
  }

  /// End the path the tracker holds with this code.
  void tracker_ends(uint8_t code)
  {
    FollowPath::Result result;
    result.code = code;
    tracker_->set_result(result);
    tracker_->set_behaviour(
      code == FollowPath::Result::REACHED ? GoalBehaviour::SUCCEED : GoalBehaviour::ABORT);
    ASSERT_TRUE(harness_.spin_until([&] {return tracker_->active();}));
    // The behaviour of a goal is fixed when it is accepted: finish by hand accordingly.
    tracker_->finish();
    tracker_->set_behaviour(GoalBehaviour::SUCCEED);
  }

  /// Least distance of a path to the rock of the middle tile (9.2 to 10.0 m by 2.8 to 3.6 m).
  static double clearance(const nav_msgs::msg::Path & path)
  {
    double least = 1.0e9;
    for (const auto & pose : path.poses) {
      const double dx = std::max({9.2 - pose.pose.position.x, 0.0, pose.pose.position.x - 10.0});
      const double dy = std::max({2.8 - pose.pose.position.y, 0.0, pose.pose.position.y - 3.6});
      least = std::min(least, std::hypot(dx, dy));
    }
    return least;
  }

  astrobot_testing::Harness harness_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<GroundGrid>::SharedPtr tiles_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<KeyframeCorrection>::SharedPtr correction_;
  std::unique_ptr<astrobot_testing::FakeActionServer<FollowPath>> tracker_;
  rclcpp_action::Client<NavigateTo>::SharedPtr client_;
  uint64_t revision_{0};
};

}  // namespace

// PLN-11
TEST_F(NavigateTest, PlansHandsThePathToTheTrackerAndReportsTheGoalReached)
{
  auto outcome = navigate(16.0, 3.2);
  ASSERT_TRUE(paths(1));
  const auto & path = tracker_->goals()[0].path;
  EXPECT_EQ(path.header.frame_id, "map");
  ASSERT_GT(path.poses.size(), 100U);
  EXPECT_NEAR(path.poses.front().pose.position.x, 1.05, 0.06);
  EXPECT_NEAR(path.poses.back().pose.position.x, 16.0, 0.4);
  // The tracker ends its path 5 m short of the goal: the rest of the way is planned.
  rover(11.0, 3.2);
  tracker_ends(FollowPath::Result::REACHED);
  ASSERT_TRUE(paths(2));
  EXPECT_NEAR(tracker_->goals()[1].path.poses.front().pose.position.x, 11.05, 0.06);
  EXPECT_FALSE(outcome->done);
  rover(15.8, 3.2);
  tracker_ends(FollowPath::Result::REACHED);
  ASSERT_TRUE(harness_.spin_until([&] {return outcome->done;}));
  EXPECT_EQ(outcome->result.code, NavigateTo::Result::REACHED);
  EXPECT_EQ(outcome->result.plans, 2U);
  EXPECT_NEAR(outcome->result.distance, 0.2F, 0.05F);
  EXPECT_EQ(tracker_->cancels(), 0);
}

// PLN-12
TEST_F(NavigateTest, PlansAgainOnNewCostAheadAndOnAMapCorrectionAndNotOtherwise)
{
  rover(3.0, 3.2);
  auto outcome = navigate(16.0, 3.2);
  ASSERT_TRUE(paths(1));
  EXPECT_LT(clearance(tracker_->goals()[0].path), 0.1);   // straight through where the rock will be
  // Nothing changes: no second path.
  EXPECT_FALSE(paths(2, 2500ms));
  // A rock is seen on the path, 6 m ahead: a path around it replaces the first.
  tile(6.4, true);
  ASSERT_TRUE(paths(2, 2500ms));
  EXPECT_GE(clearance(tracker_->goals()[1].path), 0.6);
  EXPECT_FALSE(paths(3, 2500ms));                         // the new path is clear: it stays
  // A pose-graph correction moves the map by half a metre: planned again from where the rover
  // now is in the map.
  KeyframeCorrection correction;
  correction.header.frame_id = "map";
  correction.map_from_odom.position.x = 0.5;
  correction.map_from_odom.orientation.w = 1.0;
  correction_->publish(correction);
  ASSERT_TRUE(paths(3, 2500ms));
  EXPECT_NEAR(tracker_->goals()[2].path.poses.front().pose.position.x, 3.55, 0.06);
  EXPECT_FALSE(paths(4, 2500ms));
  EXPECT_FALSE(outcome->done);
  EXPECT_EQ(tracker_->cancels(), 0);                      // paths were replaced, never cancelled
}

// PLN-13
TEST_F(NavigateTest, GivesUpAfterTwoPathsTheTrackerGaveUp)
{
  auto outcome = navigate(16.0, 3.2);
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(paths(1));
  tracker_ends(FollowPath::Result::NO_PROGRESS);
  ASSERT_TRUE(paths(2));
  EXPECT_FALSE(outcome->done);
  tracker_ends(FollowPath::Result::BLOCKED);
  ASSERT_TRUE(harness_.spin_until([&] {return outcome->done;}));
  EXPECT_EQ(outcome->result.code, NavigateTo::Result::GAVE_UP);
  EXPECT_EQ(outcome->result.follow_code, FollowPath::Result::BLOCKED);
  EXPECT_EQ(outcome->result.plans, 2U);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 5s);
}

// PLN-13
TEST_F(NavigateTest, ReportsAGoalNoPathLeadsToAndStopsOnCancel)
{
  // A goal inside the rock: no cell near it can be stood on.
  tile(6.4, true);
  auto outcome = navigate(9.6, 3.2);
  ASSERT_TRUE(harness_.spin_until([&] {return outcome->done;}, 6000ms));
  EXPECT_EQ(outcome->result.code, NavigateTo::Result::NO_PATH);
  EXPECT_EQ(outcome->result.plan_code, 2U);   // ComputePath GOAL_BLOCKED
  EXPECT_TRUE(tracker_->goals().empty());

  // A goal in another frame is refused.
  NavigateTo::Goal odd;
  odd.goal.header.frame_id = "odom";
  auto refused = client_->async_send_goal(odd);
  ASSERT_TRUE(
    harness_.spin_until(
      [&] {return refused.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(refused.get(), nullptr);

  // Cancelled while the rover drives: the tracker is stopped.
  outcome = navigate(16.0, 0.8);
  ASSERT_TRUE(paths(1));
  ASSERT_TRUE(harness_.spin_until([&] {return outcome->handle && tracker_->active();}));
  client_->async_cancel_goal(outcome->handle);
  ASSERT_TRUE(harness_.spin_until([&] {return outcome->done;}));
  EXPECT_EQ(outcome->result.code, NavigateTo::Result::CANCELED);
  EXPECT_TRUE(harness_.spin_until([&] {return tracker_->cancels() >= 1;}));
}

// PLN-11
TEST_F(NavigateTest, ANewGoalReplacesTheOneBeingDrivenWithoutStoppingTheRover)
{
  auto first = navigate(16.0, 3.2);
  ASSERT_TRUE(paths(1));
  auto second = navigate(8.0, 5.0);
  ASSERT_TRUE(harness_.spin_until([&] {return first->done;}));
  EXPECT_EQ(first->result.code, NavigateTo::Result::REPLACED);
  ASSERT_TRUE(paths(2));
  EXPECT_NEAR(tracker_->goals()[1].path.poses.back().pose.position.y, 5.0, 0.4);
  EXPECT_EQ(tracker_->cancels(), 0);
  rover(8.0, 4.9);
  tracker_ends(FollowPath::Result::REACHED);
  ASSERT_TRUE(harness_.spin_until([&] {return second->done;}));
  EXPECT_EQ(second->result.code, NavigateTo::Result::REACHED);
}
