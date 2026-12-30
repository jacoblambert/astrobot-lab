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

// Covers: SUP-03, SUP-04

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "astrobot_supervisor/system_monitor.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/empty.hpp"

namespace astrobot_supervisor
{
rclcpp::Node::SharedPtr make_system_monitor(const rclcpp::NodeOptions & options);

namespace
{

// Feeds messages at `rate` from `from` to `to`, evaluating once a second.
void feed(SystemMonitor * monitor, size_t index, double rate, double from, double to)
{
  double next_check = from;
  for (double t = from; t < to; t += 1.0 / rate) {
    monitor->heard(index, t);
    if (t >= next_check) {
      monitor->evaluate(t);
      next_check += 1.0;
    }
  }
  monitor->evaluate(to);
}

TEST(SystemMonitor, RefusesWatchesItCannotCheck)
{
  EXPECT_TRUE(SystemMonitor({{"a", 5.0, 1.0}}, 5.0, 10.0).valid());
  EXPECT_FALSE(SystemMonitor({{"a", 0.0, 0.0}}, 5.0, 10.0).valid());   // nothing to check
  EXPECT_FALSE(SystemMonitor({{"", 5.0, 1.0}}, 5.0, 10.0).valid());
  EXPECT_FALSE(SystemMonitor({{"a", -1.0, 1.0}}, 5.0, 10.0).valid());
  EXPECT_FALSE(SystemMonitor({{"a", 5.0, 1.0}}, 0.0, 10.0).valid());
}

TEST(SystemMonitor, TellsOkSlowSilentAndNeverHeardApart)
{
  SystemMonitor monitor({{"sweep", 8.0, 0.5}, {"status", 0.0, 3.0}, {"other", 1.0, 0.0}},
    5.0, 10.0);
  // Start-up: nothing heard, within the grace.
  EXPECT_TRUE(monitor.evaluate(100.0) == false);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kWaiting);
  EXPECT_TRUE(monitor.healthy());

  // 10 Hz for 20 s: ok, rate measured.
  feed(&monitor, 0, 10.0, 100.0, 120.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kOk);
  EXPECT_NEAR(monitor.reports()[0].rate, 10.0, 0.5);
  // The others were never heard and the grace has run out.
  EXPECT_EQ(monitor.reports()[1].state, WatchState::kNever);
  EXPECT_EQ(monitor.reports()[2].state, WatchState::kNever);
  EXPECT_FALSE(monitor.healthy());

  // 5 Hz: no gap over 0.5 s, but under the 8 Hz floor once a full window has passed.
  feed(&monitor, 0, 5.0, 120.0, 132.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kSlow);
  EXPECT_NEAR(monitor.reports()[0].rate, 5.0, 0.5);
  // Back to 10 Hz: ok again.
  feed(&monitor, 0, 10.0, 132.0, 144.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kOk);

  // Then nothing: silent as soon as the gap passes 0.5 s, and it says for how long.
  EXPECT_FALSE(monitor.evaluate(144.3));
  EXPECT_TRUE(monitor.evaluate(145.0));
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kSilent);
  EXPECT_NEAR(monitor.reports()[0].silence, 1.0, 0.11);

  // A topic with only a silence limit: one message every 2 s is fine.
  feed(&monitor, 1, 0.5, 145.0, 160.0);
  EXPECT_EQ(monitor.reports()[1].state, WatchState::kOk);
}

TEST(SystemMonitor, AClockThatJumpsBackStartsItAgain)
{
  SystemMonitor monitor({{"sweep", 8.0, 0.5}}, 5.0, 10.0);
  feed(&monitor, 0, 10.0, 500.0, 520.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kOk);
  // The simulation restarts at 0: no fault from the old times, the grace runs again.
  monitor.evaluate(1.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kWaiting);
  EXPECT_EQ(monitor.reports()[0].count, 0u);
  monitor.evaluate(12.0);
  EXPECT_EQ(monitor.reports()[0].state, WatchState::kNever);
}

// The node on a simulation clock this test publishes: a topic at 10 Hz of that clock is ok
// however slowly the clock runs, and is reported silent when it stops while the clock goes on.
TEST(SystemMonitorNode, JudgesRatesOnTheSimulationClock)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/system_monitor_test"});
    options.parameter_overrides(
      {{"use_sim_time", true}, {"topics", std::vector<std::string>{"beat"}},
        {"min_rate_hz", std::vector<double>{8.0}}, {"max_silence_sec", std::vector<double>{0.5}},
        {"nodes", std::vector<std::string>{"rig", "nobody"}},
        {"window_sec", 2.0}, {"startup_grace_sec", 3.0}, {"period_sec", 0.5}});
    auto monitor = make_system_monitor(options);
    auto rig = std::make_shared<rclcpp::Node>("rig", "system_monitor_test");
    auto clock_pub = rig->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    auto beat_pub = rig->create_publisher<std_msgs::msg::Empty>("beat", 10);
    diagnostic_msgs::msg::DiagnosticArray last;
    auto sub = rig->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "system/health", 10,
      [&last](const diagnostic_msgs::msg::DiagnosticArray & m) {last = m;});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(monitor);
    executor.add_node(rig);

    // The clock runs at about a fifth of real time: 0.02 s of it every 100 ms of ours would
    // be slow to test, so each step is 0.05 s of simulation in a few milliseconds.
    double sim = 0.0;
    const auto run = [&](double seconds, bool beat) {
      const double end = sim + seconds;
      int step = 0;
      while (sim < end) {
        sim += 0.05;
        rosgraph_msgs::msg::Clock c;
        c.clock = rclcpp::Time(static_cast<int64_t>(sim * 1.0e9), RCL_ROS_TIME);
        clock_pub->publish(c);
        if (beat && ++step % 2 == 0) {beat_pub->publish(std_msgs::msg::Empty());}
        executor.spin_some(std::chrono::milliseconds(2));
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
      }
    };
    const auto status = [&last](const std::string & name) {
      for (const auto & s : last.status) {
        if (s.name == name) {return s.message;}
      }
      return std::string("absent");
    };

    run(12.0, true);
    EXPECT_EQ(status("/system_monitor_test/beat"), "ok");
    EXPECT_EQ(status("node /system_monitor_test/rig"), "present");
    EXPECT_EQ(status("node /system_monitor_test/nobody"), "missing");
    run(3.0, false);
    EXPECT_EQ(status("/system_monitor_test/beat"), "silent");
    run(6.0, true);
    EXPECT_EQ(status("/system_monitor_test/beat"), "ok");
  }
  rclcpp::shutdown();
}

}  // namespace
}  // namespace astrobot_supervisor
