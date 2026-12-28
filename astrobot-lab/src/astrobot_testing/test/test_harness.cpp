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
// Covers: HAR-01, HAR-02

#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "astrobot_testing/fake_action_server.hpp"
#include "astrobot_testing/harness.hpp"
#include "std_msgs/msg/string.hpp"
#include "test_msgs/action/fibonacci.hpp"

using astrobot_testing::FakeActionServer;
using astrobot_testing::GoalBehaviour;
using astrobot_testing::Harness;
using test_msgs::action::Fibonacci;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

class HarnessTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(HarnessTest, RecorderReceivesWhatIsPublished)
{
  Harness harness;
  auto recorder = harness.record<std_msgs::msg::String>("chatter");
  auto publisher = harness.publisher<std_msgs::msg::String>("chatter");
  ASSERT_TRUE(harness.spin_until([&] {return publisher->get_subscription_count() == 1;}));
  std_msgs::msg::String message;
  message.data = "one";
  publisher->publish(message);
  message.data = "two";
  publisher->publish(message);
  ASSERT_TRUE(harness.spin_until([&] {return recorder->size() == 2;}));
  EXPECT_EQ(recorder->messages()[0].data, "one");
  EXPECT_EQ(recorder->last().data, "two");
  EXPECT_FALSE(harness.spin_until([&] {return recorder->size() == 3;}, 50ms));
}

TEST_F(HarnessTest, NodeUnderTestFollowsTheSimulatedClock)
{
  Harness harness;
  auto node = std::make_shared<rclcpp::Node>("under_test", Harness::sim_time_options());
  harness.add(node);
  harness.set_time(100.0);
  ASSERT_TRUE(harness.spin_until([&] {return node->now().seconds() == 100.0;}));
  int fired = 0;
  auto timer = rclcpp::create_timer(node, node->get_clock(), 1s, [&fired] {++fired;});
  harness.spin_for(100ms);
  EXPECT_EQ(fired, 0);  // wall time passing does not fire a simulated timer
  harness.advance(3.5, 0.1);
  EXPECT_NEAR(node->now().seconds(), 103.5, 1e-9);
  EXPECT_EQ(fired, 3);
}

class ActionTest : public HarnessTest
{
protected:
  using Client = rclcpp_action::Client<Fibonacci>;
  using Handle = rclcpp_action::ClientGoalHandle<Fibonacci>;

  void SetUp() override
  {
    server_ = std::make_unique<FakeActionServer<Fibonacci>>(harness_.node(), "fibonacci");
    client_ = rclcpp_action::create_client<Fibonacci>(harness_.node_ptr(), "fibonacci");
    ASSERT_TRUE(harness_.spin_until([&] {return client_->action_server_is_ready();}));
  }

  /// Send one goal; records the goal response and the result code as they arrive.
  void send(int order)
  {
    responded_ = false;
    done_ = false;
    Fibonacci::Goal goal;
    goal.order = order;
    Client::SendGoalOptions options;
    options.goal_response_callback = [this](const Handle::SharedPtr & handle) {
      responded_ = true;
      handle_ = handle;
    };
    options.result_callback = [this](const Handle::WrappedResult & result) {
      done_ = true;
      code_ = result.code;
      sequence_size_ = result.result->sequence.size();
    };
    client_->async_send_goal(goal, options);
  }

  Harness harness_;
  std::unique_ptr<FakeActionServer<Fibonacci>> server_;
  Client::SharedPtr client_;
  Handle::SharedPtr handle_;
  bool responded_{false};
  bool done_{false};
  rclcpp_action::ResultCode code_{rclcpp_action::ResultCode::UNKNOWN};
  size_t sequence_size_{0};
};

TEST_F(ActionTest, SucceedsWithTheScriptedResult)
{
  Fibonacci::Result result;
  result.sequence = {1, 1, 2};
  server_->set_result(result);
  send(3);
  ASSERT_TRUE(harness_.spin_until([&] {return done_;}));
  EXPECT_EQ(code_, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(sequence_size_, 3u);
  ASSERT_EQ(server_->goals().size(), 1u);
  EXPECT_EQ(server_->goals()[0].order, 3);
}

TEST_F(ActionTest, AbortsAndRejects)
{
  server_->set_behaviour(GoalBehaviour::ABORT);
  send(1);
  ASSERT_TRUE(harness_.spin_until([&] {return done_;}));
  EXPECT_EQ(code_, rclcpp_action::ResultCode::ABORTED);
  server_->set_behaviour(GoalBehaviour::REJECT);
  send(2);
  ASSERT_TRUE(harness_.spin_until([&] {return responded_;}));
  EXPECT_EQ(handle_, nullptr);
  EXPECT_EQ(server_->goals().size(), 2u);
  EXPECT_FALSE(server_->active());
}

TEST_F(ActionTest, WaitsForFinishAndReportsACancel)
{
  server_->set_auto_finish(false);
  send(5);
  ASSERT_TRUE(harness_.spin_until([&] {return server_->active() && responded_;}));
  EXPECT_FALSE(harness_.spin_until([&] {return done_;}, 100ms));
  ASSERT_NE(handle_, nullptr);
  client_->async_cancel_goal(handle_);
  ASSERT_TRUE(harness_.spin_until([&] {return server_->cancel_requested();}));
  EXPECT_EQ(server_->cancels(), 1);
  EXPECT_TRUE(server_->finish());
  ASSERT_TRUE(harness_.spin_until([&] {return done_;}));
  EXPECT_EQ(code_, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(ActionTest, HangingGoalNeverProducesAResult)
{
  server_->set_behaviour(GoalBehaviour::HANG);
  send(5);
  ASSERT_TRUE(harness_.spin_until([&] {return server_->active() && responded_;}));
  ASSERT_NE(handle_, nullptr);
  client_->async_cancel_goal(handle_);
  ASSERT_TRUE(harness_.spin_until([&] {return server_->cancels() == 1;}));
  EXPECT_FALSE(server_->finish());
  EXPECT_FALSE(harness_.spin_until([&] {return done_;}, 200ms));
}
