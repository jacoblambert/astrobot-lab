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

// The system monitor node: hears the watched topics without reading them, checks that the
// watched nodes are in the graph, and reports on `system/health` and in the log. Nothing
// subscribes to it and nothing acts on it; its timer and its times are the node's clock.

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "astrobot_supervisor/system_monitor.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"

namespace astrobot_supervisor
{

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;

class SystemMonitorNode : public rclcpp::Node
{
public:
  explicit SystemMonitorNode(const rclcpp::NodeOptions & options)
  : Node("system_monitor", options)
  {
    const auto topics = declare_parameter("topics", std::vector<std::string>{});
    const auto rates = declare_parameter("min_rate_hz", std::vector<double>{});
    const auto silences = declare_parameter("max_silence_sec", std::vector<double>{});
    nodes_ = declare_parameter("nodes", std::vector<std::string>{});
    const double window = declare_parameter("window_sec", 5.0);
    grace_ = declare_parameter("startup_grace_sec", 60.0);
    const double period = declare_parameter("period_sec", 1.0);
    if (rates.size() != topics.size() || silences.size() != topics.size() || period <= 0.0) {
      throw std::invalid_argument(
              "system_monitor: topics, min_rate_hz and max_silence_sec must have one entry "
              "per topic, and period_sec must be positive");
    }
    std::vector<Watch> watches;
    for (size_t i = 0; i < topics.size(); ++i) {
      watches.push_back(
        {get_node_topics_interface()->resolve_topic_name(topics[i]), rates[i], silences[i]});
    }
    monitor_ = std::make_unique<SystemMonitor>(std::move(watches), window, grace_);
    if (!monitor_->valid()) {
      throw std::invalid_argument(
              "system_monitor: every topic needs a rate or a silence limit, none negative");
    }
    for (std::string & node : nodes_) {
      if (node.empty() || node.front() != '/') {
        const std::string ns = get_namespace();
        node = (ns == "/" ? "" : ns) + "/" + node;
      }
    }
    subscriptions_.resize(monitor_->size());
    node_missing_.assign(nodes_.size(), false);
    health_pub_ = create_publisher<DiagnosticArray>("system/health", 10);
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::duration<double>(period), [this] {tick();});
  }

private:
  double now_s() {return now().nanoseconds() * 1.0e-9;}

  // A topic is subscribed to once its type is known from the graph. The messages are taken
  // serialized and never read, on a best-effort depth-1 subscription.
  void subscribe()
  {
    bool missing = false;
    for (const auto & s : subscriptions_) {missing = missing || !s;}
    if (!missing) {return;}
    const auto graph = get_topic_names_and_types();
    for (size_t i = 0; i < subscriptions_.size(); ++i) {
      if (subscriptions_[i]) {continue;}
      const auto found = graph.find(monitor_->watch(i).topic);
      if (found == graph.end() || found->second.empty()) {continue;}
      subscriptions_[i] = create_generic_subscription(
        found->first, found->second.front(), rclcpp::QoS(1).best_effort(),
        [this, i](std::shared_ptr<rclcpp::SerializedMessage>) {monitor_->heard(i, now_s());});
    }
  }

  void tick()
  {
    subscribe();
    const double now = now_s();
    if (!started_) {
      started_ = true;
      start_ = now;
    }
    bool changed = monitor_->evaluate(now);
    const auto present = get_node_names();
    for (size_t i = 0; i < nodes_.size(); ++i) {
      bool found = false;
      for (const std::string & p : present) {found = found || p == nodes_[i];}
      const bool missing = !found && now - start_ > grace_;
      changed = changed || missing != node_missing_[i];
      node_missing_[i] = missing;
    }

    DiagnosticArray out;
    out.header.stamp = get_clock()->now();
    std::string late;
    for (size_t i = 0; i < monitor_->size(); ++i) {
      const WatchReport & r = monitor_->reports()[i];
      DiagnosticStatus status;
      status.name = monitor_->watch(i).topic;
      status.level = r.state == WatchState::kOk || r.state == WatchState::kWaiting ?
        DiagnosticStatus::OK : DiagnosticStatus::ERROR;
      status.message = name(r.state);
      status.values.resize(2);
      status.values[0].key = "rate_hz";
      status.values[0].value = std::to_string(r.rate);
      status.values[1].key = "silence_sec";
      status.values[1].value = std::to_string(r.silence);
      if (status.level != DiagnosticStatus::OK) {
        late += " " + status.name + " (" + status.message + ", " +
          std::to_string(r.rate).substr(0, 5) + " Hz)";
      }
      out.status.push_back(std::move(status));
    }
    for (size_t i = 0; i < nodes_.size(); ++i) {
      DiagnosticStatus status;
      status.name = "node " + nodes_[i];
      status.level = node_missing_[i] ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
      status.message = node_missing_[i] ? "missing" : "present";
      if (node_missing_[i]) {late += " " + status.name + " (missing)";}
      out.status.push_back(std::move(status));
    }
    health_pub_->publish(out);
    if (changed) {
      if (late.empty()) {
        RCLCPP_INFO(get_logger(), "system health: all watched topics and nodes ok");
      } else {
        RCLCPP_ERROR(get_logger(), "system health fault:%s", late.c_str());
      }
    }
  }

  std::unique_ptr<SystemMonitor> monitor_;
  std::vector<std::string> nodes_;
  std::vector<bool> node_missing_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double grace_{60.0};
  double start_{0.0};
  bool started_{false};
};

rclcpp::Node::SharedPtr make_system_monitor(const rclcpp::NodeOptions & options)
{
  return std::make_shared<SystemMonitorNode>(options);
}

}  // namespace astrobot_supervisor
