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

#include "astrobot_supervisor/supervisor_node.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "astrobot_interfaces/msg/lio_status.hpp"
#include "astrobot_interfaces/msg/localization_status.hpp"
#include "astrobot_lio/lio_node.hpp"
#include "astrobot_supervisor/health_supervisor.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace astrobot_supervisor
{

using astrobot_interfaces::msg::LioStatus;
using astrobot_interfaces::msg::LocalizationStatus;
using diagnostic_msgs::msg::DiagnosticStatus;
using std_srvs::srv::Trigger;

EstimatorHost::Factory lio_factory(const std::vector<rclcpp::Parameter> & parameters)
{
  return [parameters] {
           rclcpp::NodeOptions options;
           options.arguments(
             {"--ros-args", "-r", "status:=lio/status", "-r", "odom:=lio/odom", "-r",
               "registered_sweep:=lio/registered_sweep", "-r",
               "keyframe_correction:=lio/keyframe_correction"});
           options.parameter_overrides(parameters);
           return astrobot_lio::make_lio_node(options);
         };
}

namespace
{

class SupervisorNode : public rclcpp::Node, public Effects
{
public:
  SupervisorNode(const rclcpp::NodeOptions & options, EstimatorHost::Factory estimator)
  : Node("localization_supervisor", options), core_(configuration(), *this),
    host_(std::move(estimator))
  {
    status_pub_ = create_publisher<LocalizationStatus>("localization/status", 10);
    lio_sub_ = create_subscription<LioStatus>(
      "lio/status", 10, [this](const LioStatus & m) {on_estimator(m);});
    terrain_sub_ = create_subscription<DiagnosticStatus>(
      "terrain/health", 10, [this](const DiagnosticStatus & m) {
        const bool ok = m.level == DiagnosticStatus::OK || m.level == DiagnosticStatus::WARN;
        core_.terrain(ok, m.message.empty() ? std::string("fault") : m.message);
      });
    reset_srv_ = create_service<Trigger>(
      "localization/reset",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> out) {
        RCLCPP_WARN(get_logger(), "operator reset: new estimator, new map");
        core_.reset();
        out->success = true;
        out->message = "rebuilding";
      });
    // On the wall clock on purpose: the status keeps coming, and the estimator's start-up is
    // timed, while the simulation clock stands still (LOC-07); the decisions take both times.
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {tick();});
  }

  void start_estimator(uint64_t id, bool rebuild) override {host_.start(id, rebuild);}
  void log_error(const std::string & message) override
  {
    RCLCPP_ERROR(get_logger(), "%s", message.c_str());
  }

private:
  Config configuration()
  {
    Config c;
    c.status_timeout = declare_parameter("status_timeout", c.status_timeout);
    c.wait_timeout = declare_parameter("wait_timeout", c.wait_timeout);
    c.settle_time = declare_parameter("settle_time", c.settle_time);
    c.base_error = declare_parameter("base_error", c.base_error);
    c.drift_rate = declare_parameter("drift_rate", c.drift_rate);
    c.degenerate_drift = declare_parameter("degenerate_drift", c.degenerate_drift);
    c.restart_error = declare_parameter("restart_error", c.restart_error);
    c.recovery_error = declare_parameter("recovery_error", c.recovery_error);
    c.hold_error = declare_parameter("hold_error", c.hold_error);
    c.degenerate_time = declare_parameter("degenerate_time", c.degenerate_time);
    c.restart_budget = static_cast<int>(declare_parameter("restart_budget", c.restart_budget));
    c.restart_window = declare_parameter("restart_window", c.restart_window);
    c.clock_pause = declare_parameter("clock_pause", c.clock_pause);
    return c;
  }

  double now_s() {return 1e-9 * static_cast<double>(now().nanoseconds());}

  void on_estimator(const LioStatus & m)
  {
    EstimatorSample sample;
    sample.health = static_cast<EstimatorHealth>(m.state);
    sample.epoch = m.epoch;
    sample.sigma_horizontal = std::hypot(m.sigma[0], m.sigma[1]);
    sample.distance_since_anchor = m.distance_since_anchor;
    sample.closures_accepted = m.closures_accepted;
    if (m.state > LioStatus::LOST) {sample.health = EstimatorHealth::LOST;}
    if (m.state == LioStatus::TRACKING || m.state == LioStatus::DEGENERATE) {
      last_pose_stamp_ = m.header.stamp;
    }
    core_.estimator(sample, now_s());
  }

  void tick()
  {
    while (const auto result = host_.poll()) {
      core_.estimator_started(result->id, result->ok, result->reason);
    }
    const Report & report = core_.tick(
      now_s(), 1e-9 * static_cast<double>(
        steady_.now().nanoseconds()));
    LocalizationStatus msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.epoch = report.epoch;
    msg.state = static_cast<uint8_t>(report.state);
    msg.motion_permitted = report.motion_permitted;
    msg.recovery = static_cast<uint8_t>(report.recovery);
    msg.position_error = static_cast<float>(report.position_error);
    msg.last_pose_stamp = last_pose_stamp_;
    msg.reason = report.reason;
    status_pub_->publish(msg);
  }

  HealthSupervisor core_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  builtin_interfaces::msg::Time last_pose_stamp_;
  rclcpp::Publisher<LocalizationStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<LioStatus>::SharedPtr lio_sub_;
  rclcpp::Subscription<DiagnosticStatus>::SharedPtr terrain_sub_;
  rclcpp::Service<Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  // Last: the estimator's thread stops before anything above goes away.
  EstimatorHost host_;
};

}  // namespace

std::shared_ptr<rclcpp::Node> make_supervisor_node(
  const rclcpp::NodeOptions & options, EstimatorHost::Factory estimator)
{
  return std::make_shared<SupervisorNode>(options, std::move(estimator));
}

}  // namespace astrobot_supervisor
