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

#include "astrobot_planning/planner_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "astrobot_interfaces/action/follow_path.hpp"
#include "astrobot_interfaces/action/navigate_to.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/srv/compute_path.hpp"
#include "astrobot_planning/planner.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace astrobot_planning
{

using astrobot_interfaces::action::FollowPath;
using astrobot_interfaces::action::NavigateTo;
using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::srv::ComputePath;

namespace
{

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

Point point_of(const geometry_msgs::msg::Pose & pose)
{
  return Point{pose.position.x, pose.position.y, yaw_of(pose.orientation)};
}

const char * plan_name(uint8_t code)
{
  static const char * const names[] = {
    "ok", "start blocked", "goal blocked", "no path", "too far", "budget", "no map"};
  return code < 7 ? names[code] : "?";
}

const char * follow_name(uint8_t code)
{
  static const char * const names[] = {
    "reached", "blocked", "no progress", "stale", "canceled", "replaced", "invalid"};
  return code < 7 ? names[code] : "?";
}

}  // namespace

class PlannerNode : public rclcpp::Node
{
public:
  explicit PlannerNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("planner", options)
  {
    PlannerConfig config;
    config.max_tiles = static_cast<int>(declare_parameter("max_tiles", config.max_tiles));
    config.clearance = declare_parameter("clearance", config.clearance);
    config.soft_radius = declare_parameter("soft_radius", config.soft_radius);
    config.soft_weight = declare_parameter("soft_weight", config.soft_weight);
    config.cost_weight = declare_parameter("cost_weight", config.cost_weight);
    config.unknown_weight = declare_parameter("unknown_weight", config.unknown_weight);
    config.allow_unknown = declare_parameter("allow_unknown", config.allow_unknown);
    config.goal_tolerance = declare_parameter("goal_tolerance", config.goal_tolerance);
    config.margin = declare_parameter("margin", config.margin);
    config.max_window = declare_parameter("max_window", config.max_window);
    config.max_expansions =
      static_cast<int>(declare_parameter("max_expansions", config.max_expansions));
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    // Navigation (NavigateTo): when a path being followed is planned again, and when to stop.
    replan_period_ = declare_parameter("replan_period", 6.0);
    min_replan_interval_ = declare_parameter("min_replan_interval", 1.0);
    check_skip_ = declare_parameter("check_skip", 1.0);
    check_ahead_ = declare_parameter("check_ahead", 8.0);
    check_clearance_ = declare_parameter("check_clearance", config.clearance - config.resolution);
    correction_shift_ = declare_parameter("correction_shift", 0.05);
    correction_turn_ = declare_parameter("correction_turn", 0.02);
    max_failures_ = static_cast<int>(declare_parameter("max_failures", 4));
    max_give_ups_ = static_cast<int>(declare_parameter("max_give_ups", 2));
    retry_wait_ = declare_parameter("retry_wait", 2.0);
    goal_reach_ = declare_parameter("goal_reach", 0.6);
    pose_timeout_ = declare_parameter("pose_timeout", 1.0);
    pose_patience_ = declare_parameter("pose_patience", 5.0);
    accept_timeout_ = declare_parameter("accept_timeout", 5.0);
    config_ = config;
    path_.reserve(config.max_points);
    field_ = std::make_unique<CostField>(config);   // throws on a bad configuration
    planner_ = std::make_unique<Planner>(config);

    tiles_sub_ = create_subscription<GroundGrid>(
      "groundmap/tiles", rclcpp::QoS(64),
      [this](const GroundGrid & msg) {on_tile(msg);});
    service_ = create_service<ComputePath>(
      "compute_path",
      [this](
        const std::shared_ptr<ComputePath::Request> request,
        std::shared_ptr<ComputePath::Response> response) {on_request(*request, response.get());});

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "lio/odom", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry & msg) {
        in_odom_ = point_of(msg.pose.pose);
        pose_time_ = now().seconds();
        have_pose_ = true;
      });
    correction_sub_ = create_subscription<KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable().transient_local(),
      [this](const KeyframeCorrection & msg) {map_from_odom_ = point_of(msg.map_from_odom);});
    follow_client_ = rclcpp_action::create_client<FollowPath>(this, "follow_path");
    navigate_server_ = rclcpp_action::create_server<NavigateTo>(
      this, "navigate_to",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateTo::Goal> goal) {
        const std::string & frame = goal->goal.header.frame_id;
        return (frame.empty() || frame == map_frame_) ?
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<NavHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<NavHandle> handle) {on_navigate(handle);});
    navigate_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(100), [this] {navigate();});
  }

private:
  void on_tile(const GroundGrid & msg)
  {
    if (msg.kind != GroundGrid::TILE || msg.header.frame_id != map_frame_ ||
      std::abs(msg.resolution - config_.resolution) > 1.0e-6 ||
      msg.cost.empty() || msg.cost.size() != static_cast<size_t>(msg.width) * msg.height)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "ground tile ignored (kind, frame, cell size or size)");
      return;
    }
    if (msg.epoch != epoch_) {
      // A new map: nothing of the old one holds.
      field_->clear();
      epoch_ = msg.epoch;
      revision_ = 0;
    }
    field_->paste(
      msg.origin_x, msg.origin_y, static_cast<int>(msg.width), static_cast<int>(msg.height),
      &msg.cost[0]);
    revision_ = std::max(revision_, msg.revision);
    have_map_ = true;
  }

  void on_request(const ComputePath::Request & request, ComputePath::Response * response)
  {
    response->map_revision = revision_;
    response->path.header.frame_id = map_frame_;
    response->path.header.stamp = now();
    if (!have_map_) {
      response->code = ComputePath::Response::NO_MAP;
      return;
    }
    const PlanStats stats =
      planner_->plan(*field_, point_of(request.start.pose), point_of(request.goal.pose));
    response->code = static_cast<uint8_t>(stats.code);
    if (response->code != ComputePath::Response::OK) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "no path (%s) from (%.2f, %.2f) to (%.2f, %.2f): %d cells searched, %.2f m clear at start",
        plan_name(response->code), request.start.pose.position.x,
        request.start.pose.position.y, request.goal.pose.position.x,
        request.goal.pose.position.y, stats.expansions, stats.start_clearance);
    }
    response->length = static_cast<float>(stats.length);
    response->cost = static_cast<float>(stats.cost);
    response->unknown_fraction = static_cast<float>(stats.unknown_fraction);
    response->min_clearance = static_cast<float>(stats.min_clearance);
    response->max_cell_cost = static_cast<float>(stats.max_cell_cost);
    fill(planner_->path(), &response->path);
  }

  void fill(const std::vector<Point> & points, nav_msgs::msg::Path * path)
  {
    path->header.frame_id = map_frame_;
    path->header.stamp = now();
    path->poses.resize(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      auto & pose = path->poses[i];
      pose.header = path->header;
      pose.pose.position.x = points[i].x;
      pose.pose.position.y = points[i].y;
      pose.pose.orientation.z = std::sin(0.5 * points[i].yaw);
      pose.pose.orientation.w = std::cos(0.5 * points[i].yaw);
    }
  }

  // ---- NavigateTo: plan, follow, plan again -------------------------------------------------

  using NavHandle = rclcpp_action::ServerGoalHandle<NavigateTo>;
  using FollowHandle = rclcpp_action::ClientGoalHandle<FollowPath>;
  enum class Phase {kPlan, kSent, kFollow, kWait};

  void on_navigate(const std::shared_ptr<NavHandle> & handle)
  {
    if (nav_) {
      // The rover keeps the path it has until the first path to the new goal replaces it.
      finish(NavigateTo::Result::REPLACED, false);
      old_path_ = following_;
    }
    nav_ = handle;
    goal_ = point_of(handle->get_goal()->goal.pose);
    phase_ = Phase::kPlan;
    failures_ = 0;
    give_ups_ = 0;
    plans_ = 0;
    plan_code_ = 0;
    follow_code_ = 0;
    follow_done_ = false;
    pose_seen_ = now().seconds();
    RCLCPP_INFO(get_logger(), "navigate to (%.2f, %.2f)", goal_.x, goal_.y);
  }

  Point in_map() const
  {
    const double c = std::cos(map_from_odom_.yaw);
    const double s = std::sin(map_from_odom_.yaw);
    return Point{map_from_odom_.x + c * in_odom_.x - s * in_odom_.y,
      map_from_odom_.y + s * in_odom_.x + c * in_odom_.y, map_from_odom_.yaw + in_odom_.yaw};
  }

  /// Index of the path point nearest to `here`.
  int nearest(const Point & here) const
  {
    int best = 0;
    double least = 1.0e300;
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = std::hypot(path_[i].x - here.x, path_[i].y - here.y);
      if (d < least) {
        least = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }

  void stop_tracker()
  {
    ++follow_seq_;   // whatever the tracker still reports belongs to no path of ours
    if (following_ || phase_ == Phase::kSent) {follow_client_->async_cancel_all_goals();}
    following_ = false;
    old_path_ = false;
  }

  void finish(uint8_t code, bool stop)
  {
    auto result = std::make_shared<NavigateTo::Result>();
    result->code = code;
    result->plan_code = plan_code_;
    result->follow_code = follow_code_;
    result->distance = static_cast<float>(distance_);
    result->plans = static_cast<uint16_t>(std::min(plans_, 65535));
    if (code == NavigateTo::Result::REACHED) {
      RCLCPP_INFO(get_logger(), "goal reached (%d paths)", plans_);
      nav_->succeed(result);
    } else {
      RCLCPP_WARN(
        get_logger(), "navigation ended: code %u (last plan: %s, last path: %s), %.2f m to go",
        code, plan_name(plan_code_), follow_name(follow_code_), distance_);
      if (code == NavigateTo::Result::CANCELED) {
        nav_->canceled(result);
      } else {
        nav_->abort(result);
      }
    }
    nav_.reset();
    if (stop) {stop_tracker();}
  }

  /// Plan from `here` and hand the path to the tracker. A plan that fails leaves the rover on
  /// the path it follows, when that path leads to this goal.
  void plan(double t, const Point & here, const char * why)
  {
    planned_at_ = t;
    PlanStats stats;
    plan_code_ = ComputePath::Response::NO_MAP;
    if (have_map_) {
      stats = planner_->plan(*field_, here, goal_);
      plan_code_ = static_cast<uint8_t>(stats.code);
    }
    if (plan_code_ != ComputePath::Response::OK) {
      if (old_path_) {stop_tracker();}
      if (following_) {return;}
      ++failures_;
      RCLCPP_WARN(
        get_logger(),
        "no path (%s) from (%.2f, %.2f) to (%.2f, %.2f), attempt %d: %d cells searched, "
        "%.2f m clear at start",
        plan_name(plan_code_), here.x, here.y, goal_.x, goal_.y, failures_, stats.expansions,
        stats.start_clearance);
      if (failures_ > max_failures_) {
        finish(NavigateTo::Result::NO_PATH, true);
        return;
      }
      phase_ = Phase::kWait;
      wait_until_ = t + retry_wait_;
      return;
    }
    path_.assign(planner_->path().begin(), planner_->path().end());
    // A path may leave the clearance of a rock the rover stands by: the check for new cost
    // starts where the path is clear.
    clear_from_ = 0;
    for (int i = static_cast<int>(path_.size()) - 1; i >= 0; --i) {
      if (first_blocked(*field_, config_, path_, i, i + 1, check_clearance_) >= 0) {
        clear_from_ = i + 1;
        break;
      }
    }
    planned_on_ = map_from_odom_;
    FollowPath::Goal goal;
    fill(path_, &goal.path);
    const uint64_t seq = ++follow_seq_;
    rclcpp_action::Client<FollowPath>::SendGoalOptions options;
    options.goal_response_callback = [this, seq](const std::shared_ptr<FollowHandle> & handle) {
      if (seq != follow_seq_ || !nav_) {return;}
      if (!handle) {
        refused_ = true;
        return;
      }
      following_ = true;
      old_path_ = false;
      if (phase_ == Phase::kSent) {phase_ = Phase::kFollow;}
    };
    options.result_callback = [this, seq](const FollowHandle::WrappedResult & wrapped) {
      if (seq != follow_seq_ || !nav_) {return;}
      follow_done_ = true;
      follow_code_ = wrapped.result ? wrapped.result->code : FollowPath::Result::INVALID;
      remaining_ = wrapped.result ? wrapped.result->remaining : 0.0F;
    };
    options.feedback_callback =
      [this, seq](const std::shared_ptr<FollowHandle> &,
      const std::shared_ptr<const FollowPath::Feedback> feedback) {
        if (seq == follow_seq_) {remaining_ = feedback->remaining;}
      };
    follow_done_ = false;
    refused_ = false;
    follow_client_->async_send_goal(goal, options);
    ++plans_;
    sent_at_ = t;
    phase_ = following_ ? Phase::kFollow : Phase::kSent;
    RCLCPP_INFO(
      get_logger(), "path %d (%s): %.1f m, cost %.1f, %.0f %% unknown", plans_, why,
      stats.length, stats.cost, 100.0 * stats.unknown_fraction);
  }

  /// The tracker did not take a path, or gave one up: wait and plan again, a few times.
  void give_up_once(double t, const char * what)
  {
    following_ = false;
    ++give_ups_;
    RCLCPP_WARN(
      get_logger(), "tracker: %s, %.2f m from the goal, attempt %d", what, distance_, give_ups_);
    if (give_ups_ >= max_give_ups_) {
      finish(NavigateTo::Result::GAVE_UP, true);
      return;
    }
    phase_ = Phase::kWait;
    wait_until_ = t + retry_wait_;
  }

  void navigate()
  {
    if (!nav_) {return;}
    const double t = now().seconds();
    if (nav_->is_canceling()) {
      finish(NavigateTo::Result::CANCELED, true);
      return;
    }
    if (!have_pose_ || t - pose_time_ > pose_timeout_) {
      if (t - pose_seen_ > pose_patience_) {finish(NavigateTo::Result::NO_POSE, true);}
      return;
    }
    pose_seen_ = t;
    const Point here = in_map();
    distance_ = std::hypot(goal_.x - here.x, goal_.y - here.y);
    if (++ticks_ % 5 == 0) {
      auto feedback = std::make_shared<NavigateTo::Feedback>();
      feedback->distance = static_cast<float>(distance_);
      feedback->remaining = remaining_;
      feedback->plans = static_cast<uint16_t>(std::min(plans_, 65535));
      nav_->publish_feedback(feedback);
    }
    if (phase_ == Phase::kWait) {
      if (t < wait_until_) {return;}
      phase_ = Phase::kPlan;
    }
    if (phase_ == Phase::kPlan) {
      plan(t, here, "new goal or retry");
      return;
    }
    if (refused_ || (phase_ == Phase::kSent && t - sent_at_ > accept_timeout_)) {
      refused_ = false;
      ++follow_seq_;
      give_up_once(t, "did not take the path");
      return;
    }
    if (phase_ == Phase::kSent) {return;}
    if (follow_done_) {
      follow_done_ = false;
      following_ = false;
      if (follow_code_ == FollowPath::Result::REACHED) {
        if (distance_ <= goal_reach_) {
          finish(NavigateTo::Result::REACHED, false);
        } else {
          phase_ = Phase::kPlan;   // the path ended short of the goal: the rest of the way
        }
        return;
      }
      give_up_once(t, follow_name(follow_code_));
      return;
    }
    if (t - planned_at_ < min_replan_interval_) {return;}
    const bool moved = std::hypot(
      map_from_odom_.x - planned_on_.x, map_from_odom_.y - planned_on_.y) > correction_shift_ ||
      std::abs(map_from_odom_.yaw - planned_on_.yaw) > correction_turn_;
    if (t - planned_at_ >= replan_period_) {
      plan(t, here, "period");
    } else if (moved) {
      plan(t, here, "map correction");
    } else if (ticks_ % 5 == 0) {
      const int at = nearest(here);
      const double spacing = std::max(config_.spacing, 1.0e-3);
      const int from = std::max(at + static_cast<int>(check_skip_ / spacing), clear_from_);
      const int to = at + static_cast<int>(check_ahead_ / spacing);
      if (first_blocked(*field_, config_, path_, from, to, check_clearance_) >= 0) {
        plan(t, here, "new cost on the path");
      }
    }
  }

  PlannerConfig config_;
  std::string map_frame_;
  std::unique_ptr<CostField> field_;
  std::unique_ptr<Planner> planner_;
  uint64_t epoch_{0};
  uint64_t revision_{0};
  bool have_map_{false};
  rclcpp::Subscription<GroundGrid>::SharedPtr tiles_sub_;
  rclcpp::Service<ComputePath>::SharedPtr service_;

  double replan_period_{6.0}, min_replan_interval_{1.0}, check_skip_{1.0}, check_ahead_{8.0};
  double check_clearance_{0.64}, correction_shift_{0.05}, correction_turn_{0.02};
  double retry_wait_{2.0}, goal_reach_{0.6}, pose_timeout_{1.0}, pose_patience_{5.0};
  double accept_timeout_{5.0};
  int max_failures_{4}, max_give_ups_{2};
  std::shared_ptr<NavHandle> nav_;
  Phase phase_{Phase::kPlan};
  Point goal_, in_odom_, map_from_odom_, planned_on_;
  std::vector<Point> path_;
  int clear_from_{0};
  bool have_pose_{false}, following_{false}, old_path_{false};
  bool follow_done_{false}, refused_{false};
  double pose_time_{0.0}, pose_seen_{0.0}, planned_at_{0.0}, sent_at_{0.0}, wait_until_{0.0};
  double distance_{0.0};
  float remaining_{0.0F};
  int failures_{0}, give_ups_{0}, plans_{0};
  uint8_t plan_code_{0}, follow_code_{0};
  uint64_t follow_seq_{0}, ticks_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<KeyframeCorrection>::SharedPtr correction_sub_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Server<NavigateTo>::SharedPtr navigate_server_;
  rclcpp::TimerBase::SharedPtr navigate_timer_;
};

rclcpp::Node::SharedPtr make_planner_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<PlannerNode>(options);
}

}  // namespace astrobot_planning

RCLCPP_COMPONENTS_REGISTER_NODE(astrobot_planning::PlannerNode)
