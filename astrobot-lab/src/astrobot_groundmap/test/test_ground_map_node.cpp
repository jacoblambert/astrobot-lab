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

// Covers: GMP-14, GMP-15, GMP-18

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "astrobot_groundmap/ground_map_node.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/ground_map_status.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/registered_sweep.hpp"
#include "astrobot_testing/harness.hpp"

using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::GroundMapStatus;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::msg::KeyframePose;
using astrobot_interfaces::msg::RegisteredSweep;

namespace
{

/// Ground at -0.3 m under the rover with a 0.25 m rock at (2, 1).
double surface(double x, double y)
{
  return std::hypot(x - 2.0, y - 1.0) < 0.2 ? -0.05 : -0.3;
}

class GroundMapNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(int tiles_per_tick)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("tiles_per_tick", tiles_per_tick)});
    node_ = astrobot_groundmap::make_ground_map_node(options);
    harness_.add(node_);
    sweeps_ = harness_.publisher<RegisteredSweep>("lio/registered_sweep", rclcpp::QoS(10));
    corrections_ = harness_.publisher<KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable());
    local_ = harness_.record<GroundGrid>("groundmap/local", rclcpp::QoS(10));
    tiles_ = harness_.record<GroundGrid>("groundmap/tiles", rclcpp::QoS(200));
    status_ = harness_.record<GroundMapStatus>("groundmap/status", rclcpp::QoS(10));
    harness_.spin_for(std::chrono::milliseconds(300));
  }

  /// One sweep of the surface seen from the origin of the odometry frame, at `seconds`.
  void sweep(double seconds, bool keyframe)
  {
    RegisteredSweep msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
    msg.header.frame_id = "odom";
    msg.epoch = 1;
    msg.sweep_id = ++sweep_id_;
    msg.keyframe_id = 0;
    msg.is_keyframe = keyframe;
    msg.odom_from_body.orientation.w = 1.0;
    msg.keyframe_from_body.orientation.w = 1.0;
    msg.gravity_in_body.z = -1.0;
    for (double x = -5.975; x < 6.0; x += 0.05) {
      for (double y = -5.975; y < 6.0; y += 0.05) {
        msg.points.push_back(static_cast<float>(x));
        msg.points.push_back(static_cast<float>(y));
        msg.points.push_back(static_cast<float>(surface(x, y)));
      }
    }
    const size_t before = status_->size();
    sweeps_->publish(msg);
    ASSERT_TRUE(harness_.spin_until([&] {return status_->size() > before;}));
    harness_.spin_for(std::chrono::milliseconds(200));
  }

  /// Ground of a grid at (x, y) of its frame; NaN outside.
  static float ground_at(const GroundGrid & grid, double x, double y, float * relief = nullptr)
  {
    const int column = static_cast<int>(std::floor((x - grid.origin_x) / grid.resolution));
    const int row = static_cast<int>(std::floor((y - grid.origin_y) / grid.resolution));
    if (column < 0 || row < 0 || column >= static_cast<int>(grid.width) ||
      row >= static_cast<int>(grid.height))
    {
      return std::nanf("");
    }
    if (relief != nullptr) {*relief = grid.relief[row * grid.width + column];}
    return grid.ground[row * grid.width + column];
  }

  /// The newest tile that covers (x, y) of the map; nullptr when none was sent.
  const GroundGrid * tile_at(double x, double y) const
  {
    const GroundGrid * found = nullptr;
    for (const GroundGrid & tile : tiles_->messages()) {
      if (!std::isnan(ground_at(tile, x, y)) || (x >= tile.origin_x && y >= tile.origin_y &&
        x < tile.origin_x + tile.width * tile.resolution &&
        y < tile.origin_y + tile.height * tile.resolution))
      {
        found = &tile;
      }
    }
    return found;
  }

  astrobot_testing::Harness harness_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<RegisteredSweep>::SharedPtr sweeps_;
  rclcpp::Publisher<KeyframeCorrection>::SharedPtr corrections_;
  std::shared_ptr<astrobot_testing::Recorder<GroundGrid>> local_;
  std::shared_ptr<astrobot_testing::Recorder<GroundGrid>> tiles_;
  std::shared_ptr<astrobot_testing::Recorder<GroundMapStatus>> status_;
  uint64_t sweep_id_{0};
};

}  // namespace

TEST_F(GroundMapNodeTest, GroundAroundTheRoverAndTilesFollowACorrection)
{
  start(64);
  sweep(1.0, true);
  ASSERT_FALSE(local_->empty());
  const GroundGrid first = local_->last();
  EXPECT_EQ(first.kind, GroundGrid::LOCAL);
  EXPECT_EQ(first.header.frame_id, "odom");
  EXPECT_EQ(first.width, 200u);
  EXPECT_EQ(first.ground.size(), 40000u);
  EXPECT_NEAR(ground_at(first, -3.0, 0.5), -0.3, 0.005);
  // The rock stands on the ground: the ground under it stays down, its top is the relief.
  float relief = 0.0f;
  EXPECT_NEAR(ground_at(first, 2.0, 1.0, &relief), -0.3, 0.03);
  EXPECT_NEAR(relief, 0.25, 0.04);
  // Costed with it: the rock is lethal, the plain free.
  const auto cost_at = [](const GroundGrid & grid, double x, double y) {
    const int column = static_cast<int>(std::floor((x - grid.origin_x) / grid.resolution));
    const int row = static_cast<int>(std::floor((y - grid.origin_y) / grid.resolution));
    return grid.cost[row * grid.width + column];
  };
  ASSERT_EQ(first.cost.size(), 40000u);
  ASSERT_EQ(first.reason.size(), 40000u);
  EXPECT_EQ(cost_at(first, 2.0, 1.0), GroundGrid::COST_LETHAL);
  EXPECT_EQ(cost_at(first, -3.0, 0.5), 0);
  const GroundGrid * tile = tile_at(-3.0, 0.5);
  ASSERT_NE(tile, nullptr);
  EXPECT_EQ(tile->kind, GroundGrid::TILE);
  EXPECT_EQ(tile->header.frame_id, "map");
  EXPECT_EQ(tile->width, 64u);
  EXPECT_EQ(tile->tile_x, -1);
  EXPECT_EQ(tile->tile_y, 0);
  EXPECT_NEAR(ground_at(*tile, -3.0, 0.5), -0.3, 0.005);
  EXPECT_EQ(status_->last().revision, 0u);
  EXPECT_GT(status_->last().bytes, 0u);
  EXPECT_EQ(status_->last().tiles_pending, 0u);

  // A loop closure moves keyframe 0 by (0.5, 0, 0.1) in the map. It comes in two parts.
  KeyframeCorrection correction;
  correction.header.frame_id = "map";
  correction.epoch = 1;
  correction.revision = 1;
  correction.parent_revision = 0;
  correction.parts = 2;
  correction.part = 0;
  correction.correction = true;
  correction.map_from_odom.position.x = 0.5;
  correction.map_from_odom.position.z = 0.1;
  correction.map_from_odom.orientation.w = 1.0;
  KeyframePose keyframe;
  keyframe.keyframe_id = 0;
  keyframe.map_from_body = correction.map_from_odom;
  correction.keyframes.push_back(keyframe);
  corrections_->publish(correction);
  harness_.spin_for(std::chrono::milliseconds(200));
  sweep(3.0, false);
  // Half a revision changes nothing.
  EXPECT_EQ(status_->last().revision, 0u);
  EXPECT_NEAR(ground_at(*tile_at(-3.0, 0.5), -3.0, 0.5), -0.3, 0.005);

  correction.part = 1;
  correction.keyframes.clear();
  corrections_->publish(correction);
  harness_.spin_for(std::chrono::milliseconds(200));
  sweep(5.0, false);
  EXPECT_EQ(status_->last().revision, 1u);
  EXPECT_EQ(status_->last().revisions_missed, 0u);
  // In the map the ground moved with its keyframe; around the rover, in the odometry frame,
  // it is where it was.
  const GroundGrid * moved = tile_at(-2.5, 0.5);
  ASSERT_NE(moved, nullptr);
  EXPECT_EQ(moved->revision, 1u);
  EXPECT_NEAR(ground_at(*moved, -2.5, 0.5), -0.2, 0.005);
  float moved_relief = 0.0f;
  ground_at(*tile_at(2.5, 1.0), 2.5, 1.0, &moved_relief);
  EXPECT_NEAR(moved_relief, 0.25, 0.04);
  const GroundGrid & after = local_->last();
  EXPECT_NEAR(ground_at(after, -3.0, 0.5), -0.3, 0.005);
  EXPECT_NEAR(ground_at(after, 2.0, 1.0, &relief), -0.3, 0.03);
  EXPECT_NEAR(relief, 0.25, 0.04);
}

TEST_F(GroundMapNodeTest, TilesAreRecomposedWithinABudgetNearestFirst)
{
  start(2);
  sweep(1.0, true);
  // Two tiles a tick, and the first ones are those under the rover.
  ASSERT_EQ(tiles_->size(), 2u);
  for (const GroundGrid & tile : tiles_->messages()) {
    EXPECT_TRUE(tile.tile_x == 0 || tile.tile_x == -1);
    EXPECT_TRUE(tile.tile_y == 0 || tile.tile_y == -1);
  }
  const uint32_t waiting = status_->last().tiles_pending;
  EXPECT_GT(waiting, 0u);
  EXPECT_GT(status_->last().add_ms, 0.0f);
  EXPECT_GT(status_->last().local_ms, 0.0f);
  sweep(3.0, false);
  EXPECT_EQ(tiles_->size(), 4u);
}
