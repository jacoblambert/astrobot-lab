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

// The mission node against a navigator that this test scripts.
// Covers: EXP-18, EXP-19, EXP-20

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "astrobot_interfaces/action/navigate_to.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

namespace astrobot_exploration
{
rclcpp::Node::SharedPtr make_exploration_manager(const rclcpp::NodeOptions & options);

namespace
{

using astrobot_interfaces::action::NavigateTo;
using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateTo>;

struct Place
{
  double x, y;
};

// Publishes the rover's pose and a free map, and answers every goal as `arrive` says: true
// moves the rover onto the goal and succeeds, false leaves it where it is and aborts.
class Rig
{
public:
  explicit Rig(std::function<bool(size_t, const Place &)> arrive, bool tiles = false)
  : arrive_(std::move(arrive)), tiles_(tiles)
  {
    // A namespace of its own: other packages' node tests run at the same time and serve the
    // same names.
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/mission_node_test"});
    options.parameter_overrides(
      {{"require_localization", false}, {"cycle_period_sec", 0.05}, {"max_goals", 0},
        {"base_offset_x", 0.0}, {"base_offset_y", 0.0}, {"base_yaw_offset", 0.0},
        {"map_source", tiles ? "ground_tiles" : "occupancy"},
        {"pose_source", tiles ? "odometry" : "pose"}});
    mission_ = make_exploration_manager(options);
    node_ = std::make_shared<rclcpp::Node>("rig", "mission_node_test");
    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "slam/pose_corrected", 20);
    map_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "terrain/exploration_map", 5);
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("lio/odom", 20);
    correction_pub_ = node_->create_publisher<astrobot_interfaces::msg::KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable().transient_local());
    tile_pub_ = node_->create_publisher<astrobot_interfaces::msg::GroundGrid>(
      "groundmap/tiles", 64);
    status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "exploration/status", 10, [this](const std_msgs::msg::String & m) {status_ = m.data;});
    server_ = rclcpp_action::create_server<NavigateTo>(
      node_, "navigate_to",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateTo::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> handle) {
        const auto & p = handle->get_goal()->goal.pose.position;
        const Place place{p.x, p.y};
        goals.push_back(place);
        auto result = std::make_shared<NavigateTo::Result>();
        if (arrive_(goals.size(), place)) {
          publish_pose(place.x, place.y);
          handle->succeed(result);
        } else {
          handle->abort(result);
        }
      });
    if (tiles_) {
      // Kept for the mission whenever it connects, as the estimator keeps its corrections.
      astrobot_interfaces::msg::KeyframeCorrection correction;
      correction.map_from_odom.position.y = 1.0;
      correction.map_from_odom.orientation.w = 1.0;
      correction_pub_->publish(correction);
    }
    executor_.add_node(mission_);
    executor_.add_node(node_);
  }

  void pose(double x, double y)
  {
    publish_pose(x, y);
    spin(0.02);
  }

  // With the core's sources the pose goes out as odometry in an odometry frame that lies
  // 1 m along +y of the map, with the correction that says so.
  void publish_pose(double x, double y)
  {
    if (tiles_) {
      nav_msgs::msg::Odometry odom;
      odom.pose.pose.position.x = x;
      odom.pose.pose.position.y = y - 1.0;
      odom.pose.pose.orientation.w = 1.0;
      odom_pub_->publish(odom);
      return;
    }
    geometry_msgs::msg::PoseStamped m;
    m.header.frame_id = "map";
    m.pose.position.x = x;
    m.pose.position.y = y;
    m.pose.orientation.w = 1.0;
    pose_pub_->publish(m);
  }

  // Free ground from -12 m to 12 m: as the ground map's cost tile, or as an occupancy grid.
  void map()
  {
    if (tiles_) {
      astrobot_interfaces::msg::GroundGrid tile;
      tile.header.frame_id = "map";
      tile.kind = astrobot_interfaces::msg::GroundGrid::TILE;
      tile.origin_x = tile.origin_y = -12.0;
      tile.resolution = 0.1F;
      tile.width = tile.height = 240;
      tile.cost.assign(static_cast<size_t>(240 * 240), static_cast<uint8_t>(0));
      tile_pub_->publish(tile);
      return;
    }
    nav_msgs::msg::OccupancyGrid m;
    m.header.frame_id = "map";
    m.info.resolution = 0.1F;
    m.info.width = m.info.height = 240;
    m.info.origin.position.x = m.info.origin.position.y = -12.0;
    m.data.assign(240 * 240, 0);
    map_pub_->publish(m);
  }

  void spin(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  // Spins until the mission reports `state`, for `seconds` at most.
  bool wait_for(const std::string & state, double seconds)
  {
    const std::string wanted = "\"state\":\"" + state + "\"";
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      spin(0.05);
      if (status_.find(wanted) != std::string::npos) {return true;}
    }
    return false;
  }

  std::vector<Place> goals;

private:
  std::function<bool(size_t, const Place &)> arrive_;
  bool tiles_;
  rclcpp::Node::SharedPtr mission_, node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<astrobot_interfaces::msg::GroundGrid>::SharedPtr tile_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<astrobot_interfaces::msg::KeyframeCorrection>::SharedPtr correction_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp_action::Server<NavigateTo>::SharedPtr server_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::string status_;
};

// Drives the rover 6 m out along +x before the map arrives; with no goals allowed, the mission
// then goes straight to its return home.
void drive_out(Rig * rig)
{
  rig->spin(0.3);
  for (int i = 0; i <= 60; ++i) {
    rig->pose(0.1 * i, 0.0);
  }
  // Poses alone are no map: nothing is sent before the first tile or grid.
  rig->spin(0.3);
  EXPECT_TRUE(rig->goals.empty());
  rig->map();
}

class MissionNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(MissionNode, AFailedReturnIsRetriedByWayOfAPlaceOnTheWayOut)
{
  // The first try for home is refused; everything after it is reached.
  Rig rig([](size_t index, const Place &) {return index > 1;});
  drive_out(&rig);
  ASSERT_TRUE(rig.wait_for("finished", 20.0));
  ASSERT_EQ(rig.goals.size(), 3u);
  EXPECT_NEAR(rig.goals[0].x, 0.0, 0.05);          // home
  EXPECT_NEAR(rig.goals[1].x, 4.0, 0.15);          // 2 m back along the way out
  EXPECT_NEAR(rig.goals[1].y, 0.0, 0.05);
  EXPECT_NEAR(rig.goals[2].x, 0.0, 0.05);          // home again, from there
}

TEST_F(MissionNode, RunsOnTheCoresOwnTopics)
{
  Rig rig([](size_t, const Place &) {return true;}, true);
  drive_out(&rig);
  ASSERT_TRUE(rig.wait_for("finished", 20.0));
  // Home is where the rover started in the map: (0, 0), not the odometry frame's (0, -1).
  ASSERT_EQ(rig.goals.size(), 1u);
  EXPECT_NEAR(rig.goals[0].x, 0.0, 0.05);
  EXPECT_NEAR(rig.goals[0].y, 0.0, 0.05);
}

TEST_F(MissionNode, TheReturnFailsOnlyAfterItsLegsAreUsedUp)
{
  // Nothing is ever reached and the rover never moves.
  Rig rig([](size_t, const Place &) {return false;});
  drive_out(&rig);
  ASSERT_TRUE(rig.wait_for("failed", 30.0));
  // Home, then three times a place further back and home again.
  ASSERT_EQ(rig.goals.size(), 7u);
  for (size_t i = 0; i < rig.goals.size(); i += 2) {
    EXPECT_NEAR(rig.goals[i].x, 0.0, 0.05);
  }
  EXPECT_NEAR(rig.goals[1].x, 4.0, 0.15);
  EXPECT_LT(rig.goals[3].x, rig.goals[1].x - 0.5);
  EXPECT_LT(rig.goals[5].x, rig.goals[3].x - 0.5);
}

}  // namespace
}  // namespace astrobot_exploration
