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

#include "astrobot_control/path_tracker_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "astrobot_control/path_tracker.hpp"
#include "astrobot_interfaces/action/follow_path.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/localization_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace astrobot_control
{

using astrobot_interfaces::action::FollowPath;
using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::msg::LocalizationStatus;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;

namespace
{

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

class PathTrackerNode : public rclcpp::Node
{
public:
  explicit PathTrackerNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("path_tracker", options)
  {
    TrackerConfig config;
    config.half_length = declare_parameter("footprint_half_length", config.half_length);
    config.half_width = declare_parameter("footprint_half_width", config.half_width);
    config.v_max = declare_parameter("max_linear", config.v_max);
    config.v_reverse = declare_parameter("max_reverse", config.v_reverse);
    config.w_max = declare_parameter("max_angular", config.w_max);
    config.a_max = declare_parameter("max_linear_accel", config.a_max);
    config.alpha_max = declare_parameter("max_angular_accel", config.alpha_max);
    config.goal_tolerance = declare_parameter("goal_tolerance", config.goal_tolerance);
    config.unknown_speed = declare_parameter("unknown_speed", config.unknown_speed);
    config.costly_speed = declare_parameter("costly_speed", config.costly_speed);
    config.padding = declare_parameter("footprint_padding", config.padding);
    config.escape_speed = declare_parameter("escape_speed", config.escape_speed);
    config.escape_padding = declare_parameter("escape_padding", config.escape_padding);
    config.horizon = declare_parameter("horizon", config.horizon);
    config.speed_response = declare_parameter("speed_response", config.speed_response);
    config.turn_response = declare_parameter("turn_response", config.turn_response);
    config.align_angle = declare_parameter("align_angle", config.align_angle);
    const double rate = declare_parameter("rate_hz", 10.0);
    if (!(rate > 0.0)) {
      throw std::invalid_argument("path_tracker: rate_hz must be positive");
    }
    config.period = 1.0 / rate;
    config.step = std::max(config.step, config.period);
    pose_timeout_ = declare_parameter("pose_timeout", 0.6);
    grid_timeout_ = declare_parameter("grid_timeout", 4.0);
    stale_patience_ = declare_parameter("stale_patience", 3.0);
    blocked_patience_ = declare_parameter("blocked_patience", 3.0);
    progress_patience_ = declare_parameter("progress_patience", 20.0);
    progress_distance_ = declare_parameter("progress_distance", 0.25);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    tracker_ = std::make_unique<PathTracker>(config);   // throws on a bad configuration
    cost_.reserve(GroundGrid::MAX_CELLS);
    in_map_.reserve(config.max_points);
    in_odom_.reserve(config.max_points);

    command_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav", 10);
    // The path being followed, for displays and recordings.
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "follow_path/path", rclcpp::QoS(1).transient_local());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "lio/odom", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry & msg) {
        pose_ = {msg.pose.pose.position.x, msg.pose.pose.position.y,
          yaw_of(msg.pose.pose.orientation)};
        pose_time_ = now();
        have_pose_ = true;
      });
    grid_sub_ = create_subscription<GroundGrid>(
      "groundmap/local", rclcpp::QoS(1),
      [this](const GroundGrid & msg) {on_grid(msg);});
    correction_sub_ = create_subscription<KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable().transient_local(),
      [this](const KeyframeCorrection & msg) {
        const Pose2 next{msg.map_from_odom.position.x, msg.map_from_odom.position.y,
          yaw_of(msg.map_from_odom.orientation)};
        moved_ = moved_ || next.x != map_from_odom_.x || next.y != map_from_odom_.y ||
        next.yaw != map_from_odom_.yaw;
        map_from_odom_ = next;
      });
    status_sub_ = create_subscription<LocalizationStatus>(
      "localization/status", rclcpp::QoS(10),
      [this](const LocalizationStatus & msg) {permitted_ = msg.motion_permitted;});
    server_ = rclcpp_action::create_server<FollowPath>(
      this, "follow_path",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal> goal) {
        const bool valid = !goal->path.poses.empty() && goal->path.header.frame_id == map_frame_;
        return valid ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> handle) {on_goal(handle);});
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(config.period), [this] {tick();});
  }

private:
  void on_grid(const GroundGrid & msg)
  {
    if (msg.kind != GroundGrid::LOCAL || msg.header.frame_id != odom_frame_ ||
      msg.cost.empty() || msg.cost.size() != static_cast<size_t>(msg.width) * msg.height)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "local ground grid ignored (kind, frame or size)");
      return;
    }
    cost_.assign(msg.cost.begin(), msg.cost.end());
    grid_ = LocalCost{cost_.data(), static_cast<int>(msg.width), static_cast<int>(msg.height),
      msg.origin_x, msg.origin_y, msg.resolution};
    grid_time_ = now();
    have_grid_ = true;
  }

  void on_goal(const std::shared_ptr<GoalHandle> & handle)
  {
    // A path that replaces the one being followed (the map revealed more) is the same journey:
    // its patience clocks run on. Otherwise re-planning faster than the patience would hide a
    // rover that stands still for good (seed 411, rough world, 2026-12-29: 24 minutes).
    const bool replacing = active_ != nullptr;
    if (replacing) {
      finish(FollowPath::Result::REPLACED, false);
    }
    active_ = handle;
    path_pub_->publish(handle->get_goal()->path);
    in_map_.clear();
    for (const auto & pose : handle->get_goal()->path.poses) {
      if (in_map_.size() == in_map_.capacity()) {break;}
      in_map_.push_back(
        {pose.pose.position.x, pose.pose.position.y, yaw_of(pose.pose.orientation)});
    }
    express(true);
    const rclcpp::Time t = now();
    stale_since_ = t;
    was_stale_ = false;
    if (!replacing) {
      blocked_since_ = t;
      progress_time_ = t;
      progress_from_ = pose_;
      was_blocked_ = false;
    }
  }

  // The goal's path in the odometry frame, where the rover and its cost grid live.
  void express(bool fresh)
  {
    const double c = std::cos(map_from_odom_.yaw);
    const double s = std::sin(map_from_odom_.yaw);
    in_odom_.clear();
    for (const Pose2 & p : in_map_) {
      const double dx = p.x - map_from_odom_.x;
      const double dy = p.y - map_from_odom_.y;
      in_odom_.push_back({c * dx + s * dy, -s * dx + c * dy, p.yaw - map_from_odom_.yaw});
    }
    if (fresh) {
      tracker_->set_path(in_odom_.data(), static_cast<int>(in_odom_.size()));
    } else {
      tracker_->move_path(in_odom_.data(), static_cast<int>(in_odom_.size()));
    }
    moved_ = false;
  }

  void finish(uint8_t code, bool clear_path = true)
  {
    auto result = std::make_shared<FollowPath::Result>();
    result->code = code;
    result->remaining = static_cast<float>(tracker_->remaining());
    if (code == FollowPath::Result::BLOCKED || code == FollowPath::Result::NO_PROGRESS ||
      code == FollowPath::Result::STALE)
    {
      RCLCPP_WARN(
        get_logger(),
        "path given up (%s) at odom (%.2f, %.2f, %.2f rad): %.2f m left, %.2f m off the path, "
        "%d admissible motions, last command v=%.2f w=%.2f",
        code == FollowPath::Result::BLOCKED ? "blocked" :
        code == FollowPath::Result::NO_PROGRESS ? "no progress" : "stale",
        pose_.x, pose_.y, pose_.yaw, tracker_->remaining(), tracker_->offset(),
        tracker_->admissible(), last_command_.v, last_command_.w);
    }
    if (code == FollowPath::Result::REACHED) {
      active_->succeed(result);
    } else if (code == FollowPath::Result::CANCELED) {
      active_->canceled(result);
    } else {
      active_->abort(result);
    }
    active_.reset();
    if (clear_path) {tracker_->clear();}
  }

  void publish(const Twist2 & command)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.v;
    msg.angular.z = command.w;
    command_pub_->publish(msg);
  }

  void tick()
  {
    const rclcpp::Time t = now();
    if (active_ && active_->is_canceling()) {
      finish(FollowPath::Result::CANCELED);
    }
    const bool fresh = have_pose_ && have_grid_ &&
      (t - pose_time_).seconds() <= pose_timeout_ && (t - grid_time_).seconds() <= grid_timeout_;
    if (!fresh || !permitted_) {
      // Nothing to steer by, or motion is not permitted: stand, and start again from rest.
      tracker_->held();
      publish(Twist2{});
      if (active_ && !fresh) {
        if (!was_stale_) {stale_since_ = t;}
        was_stale_ = true;
        if ((t - stale_since_).seconds() > stale_patience_) {
          finish(FollowPath::Result::STALE);
        }
      }
      // A hold is not the rover's failure: the patience clocks start again after it.
      blocked_since_ = t;
      progress_time_ = t;
      progress_from_ = pose_;
      was_blocked_ = false;
      return;
    }
    was_stale_ = false;
    if (active_ && moved_) {
      express(false);
    }
    Twist2 command;
    const TrackState state = tracker_->step(pose_, grid_, &command);
    publish(command);
    last_command_ = command;
    if (!active_) {return;}
    auto feedback = std::make_shared<FollowPath::Feedback>();
    feedback->remaining = static_cast<float>(tracker_->remaining());
    feedback->offset = static_cast<float>(tracker_->offset());
    feedback->state = static_cast<uint8_t>(state);
    active_->publish_feedback(feedback);
    if (state == TrackState::kReached) {
      if (command.v == 0.0 && command.w == 0.0) {finish(FollowPath::Result::REACHED);}
      return;
    }
    if (state == TrackState::kBlocked) {
      if (!was_blocked_) {blocked_since_ = t;}
      was_blocked_ = true;
      if ((t - blocked_since_).seconds() > blocked_patience_) {
        finish(FollowPath::Result::BLOCKED);
        return;
      }
    } else {
      was_blocked_ = false;
    }
    // Progress is ground covered, whatever path is being followed: a turn on the spot takes
    // under half the patience, and a rover that only shuffles in place has made none.
    if (std::hypot(pose_.x - progress_from_.x, pose_.y - progress_from_.y) >= progress_distance_) {
      progress_from_ = pose_;
      progress_time_ = t;
    } else if ((t - progress_time_).seconds() > progress_patience_) {
      finish(FollowPath::Result::NO_PROGRESS);
    } else {
      // Otherwise there is nothing to do.
    }
  }

  std::unique_ptr<PathTracker> tracker_;
  std::string map_frame_;
  std::string odom_frame_;
  double pose_timeout_{0.6};
  double grid_timeout_{4.0};
  double stale_patience_{3.0};
  double blocked_patience_{3.0};
  double progress_patience_{20.0};
  double progress_distance_{0.25};
  Pose2 progress_from_;
  Twist2 last_command_;
  Pose2 pose_;
  Pose2 map_from_odom_;
  bool moved_{false};
  bool have_pose_{false};
  bool have_grid_{false};
  bool permitted_{true};
  rclcpp::Time pose_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time grid_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time blocked_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time stale_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time progress_time_{0, 0, RCL_ROS_TIME};
  bool was_blocked_{false};
  bool was_stale_{false};
  std::vector<uint8_t> cost_;
  LocalCost grid_;
  std::vector<Pose2> in_map_;
  std::vector<Pose2> in_odom_;
  std::shared_ptr<GoalHandle> active_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<GroundGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<KeyframeCorrection>::SharedPtr correction_sub_;
  rclcpp::Subscription<LocalizationStatus>::SharedPtr status_sub_;
  rclcpp_action::Server<FollowPath>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

rclcpp::Node::SharedPtr make_path_tracker_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<PathTrackerNode>(options);
}

}  // namespace astrobot_control

RCLCPP_COMPONENTS_REGISTER_NODE(astrobot_control::PathTrackerNode)
