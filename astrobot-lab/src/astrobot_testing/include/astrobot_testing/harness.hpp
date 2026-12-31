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
#ifndef ASTROBOT_TESTING__HARNESS_HPP_
#define ASTROBOT_TESTING__HARNESS_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace astrobot_testing
{

/// Collects every message received on one topic.
template<typename MessageT>
class Recorder
{
public:
  Recorder(rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos)
  {
    subscription_ = node.create_subscription<MessageT>(
      topic, qos, [this](const MessageT & message) {messages_.push_back(message);});
  }

  const std::vector<MessageT> & messages() const {return messages_;}
  size_t size() const {return messages_.size();}
  bool empty() const {return messages_.empty();}
  const MessageT & last() const {return messages_.back();}
  void clear() {messages_.clear();}

private:
  typename rclcpp::Subscription<MessageT>::SharedPtr subscription_;
  std::vector<MessageT> messages_;
};

/// Runs the nodes under test and a helper node in one single-threaded executor, so a test is
/// one thread and needs no locking. Provides a simulated clock, recorders and publishers.
///
/// A node that should follow the simulated clock is created with `sim_time_options()`.
class Harness
{
public:
  explicit Harness(const std::string & name = "test_harness")
  : node_(std::make_shared<rclcpp::Node>(name))
  {
    clock_publisher_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    executor_.add_node(node_);
  }

  /// Node options with use_sim_time set.
  static rclcpp::NodeOptions sim_time_options()
  {
    return rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  }

  rclcpp::Node & node() {return *node_;}
  rclcpp::Node::SharedPtr node_ptr() {return node_;}

  void add(const rclcpp::Node::SharedPtr & node) {executor_.add_node(node);}
  /// For nodes that are not rclcpp::Node (lifecycle nodes): pass get_node_base_interface().
  void add(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    executor_.add_node(node);
  }
  void remove(const rclcpp::Node::SharedPtr & node) {executor_.remove_node(node);}

  template<typename MessageT>
  std::shared_ptr<Recorder<MessageT>> record(
    const std::string & topic, const rclcpp::QoS & qos = rclcpp::QoS(50))
  {
    return std::make_shared<Recorder<MessageT>>(*node_, topic, qos);
  }

  template<typename MessageT>
  typename rclcpp::Publisher<MessageT>::SharedPtr publisher(
    const std::string & topic, const rclcpp::QoS & qos = rclcpp::QoS(50))
  {
    return node_->create_publisher<MessageT>(topic, qos);
  }

  /// Process callbacks for a wall-clock duration.
  void spin_for(std::chrono::nanoseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(2));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  /// Process callbacks until the condition holds; false when the wall-clock timeout passes.
  bool spin_until(
    const std::function<bool()> & condition,
    std::chrono::nanoseconds timeout = std::chrono::seconds(5))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(2));
      if (condition()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return condition();
  }

  /// Simulated time in seconds.
  double time() const {return 1e-9 * static_cast<double>(time_ns_);}

  /// Publish the simulated clock at `seconds` and let the nodes see it.
  void set_time(double seconds)
  {
    time_ns_ = static_cast<int64_t>(seconds * 1e9 + (seconds >= 0 ? 0.5 : -0.5));
    rosgraph_msgs::msg::Clock message;
    message.clock = rclcpp::Time(time_ns_, RCL_ROS_TIME);
    clock_publisher_->publish(message);
    spin_for(settle_);
  }

  /// Advance the simulated clock in steps, processing callbacks at each one, so timers on the
  /// simulated clock fire as they would in a run.
  void advance(double seconds, double step = 0.02)
  {
    const double end = time() + seconds;
    while (time() + step < end - 1e-12) {set_time(time() + step);}
    set_time(end);
  }

  /// Wall-clock time given to the nodes after each clock message (default 3 ms).
  void set_settle(std::chrono::nanoseconds settle) {settle_ = settle;}

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  int64_t time_ns_{0};
  std::chrono::nanoseconds settle_{std::chrono::milliseconds(3)};
};

}  // namespace astrobot_testing

#endif  // ASTROBOT_TESTING__HARNESS_HPP_
