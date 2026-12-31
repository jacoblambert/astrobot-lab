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

// Covers: PLN-10

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/srv/compute_path.hpp"
#include "astrobot_planning/planner_node.hpp"
#include "astrobot_testing/harness.hpp"
#include "rclcpp/rclcpp.hpp"

using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::srv::ComputePath;

namespace
{

class PlannerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = astrobot_planning::make_planner_node(rclcpp::NodeOptions());
    harness_.add(node_);
    tiles_ = harness_.publisher<GroundGrid>("groundmap/tiles", rclcpp::QoS(64));
    client_ = harness_.node().create_client<ComputePath>("compute_path");
    harness_.spin_for(std::chrono::milliseconds(300));
  }

  /// One 6.4 m tile of free ground with its lower-left corner at (x, y), a rock on request.
  void tile(double x, double y, uint64_t epoch, uint64_t revision, bool rock = false)
  {
    GroundGrid msg;
    msg.header.frame_id = "map";
    msg.kind = GroundGrid::TILE;
    msg.epoch = epoch;
    msg.revision = revision;
    msg.origin_x = x;
    msg.origin_y = y;
    msg.resolution = 0.1F;
    msg.width = 64;
    msg.height = 64;
    msg.cost.resize(64 * 64, static_cast<uint8_t>(0));
    if (rock) {
      for (int r = 28; r < 36; ++r) {
        for (int c = 28; c < 36; ++c) {msg.cost[r * 64 + c] = GroundGrid::COST_LETHAL;}
      }
    }
    tiles_->publish(msg);
    harness_.spin_for(std::chrono::milliseconds(100));
  }

  ComputePath::Response::SharedPtr ask(double x0, double y0, double x1, double y1)
  {
    auto request = std::make_shared<ComputePath::Request>();
    request->start.pose.position.x = x0;
    request->start.pose.position.y = y0;
    request->start.pose.orientation.w = 1.0;
    request->goal.pose.position.x = x1;
    request->goal.pose.position.y = y1;
    request->goal.pose.orientation.w = 1.0;
    auto future = client_->async_send_request(request);
    const bool answered = harness_.spin_until(
      [&] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;});
    return answered ? future.get() : nullptr;
  }

  astrobot_testing::Harness harness_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<GroundGrid>::SharedPtr tiles_;
  rclcpp::Client<ComputePath>::SharedPtr client_;
};

}  // namespace

TEST_F(PlannerNodeTest, PlansOnTheTilesItReceivedAndStartsAgainOnANewEpoch)
{
  auto response = ask(1.0, 3.2, 12.0, 3.2);
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->code, ComputePath::Response::NO_MAP);

  // Two tiles side by side, a rock in the middle of the second.
  tile(0.0, 0.0, 1, 4);
  tile(6.4, 0.0, 1, 7, true);
  response = ask(1.0, 3.2, 12.0, 3.2);
  ASSERT_NE(response, nullptr);
  ASSERT_EQ(response->code, ComputePath::Response::OK);
  EXPECT_EQ(response->map_revision, 7U);
  EXPECT_EQ(response->path.header.frame_id, "map");
  ASSERT_GT(response->path.poses.size(), 100U);
  EXPECT_NEAR(response->path.poses.front().pose.position.x, 1.05, 0.06);
  EXPECT_GT(response->length, 11.0F);            // around the rock
  EXPECT_GE(response->min_clearance, 0.74F);
  EXPECT_FLOAT_EQ(response->unknown_fraction, 0.0F);
  for (const auto & pose : response->path.poses) {
    // The rock covers 9.2 to 10.0 m by 2.8 to 3.6 m.
    const double dx = std::max({9.2 - pose.pose.position.x, 0.0, pose.pose.position.x - 10.0});
    const double dy = std::max({2.8 - pose.pose.position.y, 0.0, pose.pose.position.y - 3.6});
    EXPECT_GE(std::hypot(dx, dy), 0.6);
  }
  // A tile of another kind or frame is not a map tile.
  GroundGrid local;
  local.header.frame_id = "odom";
  local.kind = GroundGrid::LOCAL;
  local.epoch = 1;
  local.resolution = 0.1F;
  local.width = 1;
  local.height = 1;
  local.cost.push_back(GroundGrid::COST_LETHAL);
  local.origin_x = 3.0;
  local.origin_y = 3.2;
  tiles_->publish(local);
  harness_.spin_for(std::chrono::milliseconds(100));
  response = ask(1.0, 3.2, 5.0, 3.2);
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->code, ComputePath::Response::OK);
  EXPECT_NEAR(response->length, 4.0F, 0.2F);

  // A new epoch: the old tiles are gone, the rock with them.
  tile(0.0, 0.0, 2, 1);
  response = ask(1.0, 3.2, 12.0, 3.2);
  ASSERT_NE(response, nullptr);
  ASSERT_EQ(response->code, ComputePath::Response::OK);
  EXPECT_EQ(response->map_revision, 1U);
  EXPECT_GT(response->unknown_fraction, 0.4F);
  EXPECT_NEAR(response->length, 11.0F, 0.2F);
}
