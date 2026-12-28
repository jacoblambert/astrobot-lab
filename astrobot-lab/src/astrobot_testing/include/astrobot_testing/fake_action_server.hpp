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
#ifndef ASTROBOT_TESTING__FAKE_ACTION_SERVER_HPP_
#define ASTROBOT_TESTING__FAKE_ACTION_SERVER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace astrobot_testing
{

/// What a fake action server does with a goal.
enum class GoalBehaviour
{
  SUCCEED,  ///< accept, then succeed when `finish()` is called or at once (see `auto_finish`)
  ABORT,    ///< accept, then abort likewise
  REJECT,   ///< reject the goal request
  HANG      ///< accept and never produce a result, even when cancelled
};

/// An action server whose behaviour a test scripts: what happens to the next goal, when it
/// finishes, whether cancels are honoured. It records every goal and cancel request. A server
/// that never answers the goal request at all is modelled by not creating one.
template<typename ActionT>
class FakeActionServer
{
public:
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;

  FakeActionServer(rclcpp::Node & node, const std::string & name)
  {
    server_ = rclcpp_action::create_server<ActionT>(
      &node, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal> goal) {
        goals_.push_back(*goal);
        return behaviour_ == GoalBehaviour::REJECT ?
               rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle>) {
        ++cancels_;
        return accept_cancel_ ? rclcpp_action::CancelResponse::ACCEPT :
               rclcpp_action::CancelResponse::REJECT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        active_ = handle;
        active_behaviour_ = behaviour_;
        if (auto_finish_) {finish();}
      });
  }

  /// Behaviour applied to the goals that arrive from now on.
  void set_behaviour(GoalBehaviour behaviour) {behaviour_ = behaviour;}
  /// When false (default true), an accepted goal waits for `finish()`.
  void set_auto_finish(bool enabled) {auto_finish_ = enabled;}
  void set_accept_cancel(bool enabled) {accept_cancel_ = enabled;}
  void set_result(const typename ActionT::Result & result) {result_ = result;}

  /// Complete the active goal according to its behaviour. A cancelled goal is reported as
  /// cancelled. Returns false when there is nothing to finish or the goal hangs.
  bool finish()
  {
    if (!active_ || active_behaviour_ == GoalBehaviour::HANG) {return false;}
    auto result = std::make_shared<typename ActionT::Result>(result_);
    if (active_->is_canceling()) {
      active_->canceled(result);
    } else if (active_behaviour_ == GoalBehaviour::ABORT) {
      active_->abort(result);
    } else {
      active_->succeed(result);
    }
    active_.reset();
    ++finished_;
    return true;
  }

  void feedback(const typename ActionT::Feedback & feedback)
  {
    if (active_) {
      active_->publish_feedback(std::make_shared<typename ActionT::Feedback>(feedback));
    }
  }

  const std::vector<typename ActionT::Goal> & goals() const {return goals_;}
  int cancels() const {return cancels_;}
  int finished() const {return finished_;}
  bool active() const {return static_cast<bool>(active_);}
  bool cancel_requested() const {return active_ && active_->is_canceling();}

private:
  typename rclcpp_action::Server<ActionT>::SharedPtr server_;
  GoalBehaviour behaviour_{GoalBehaviour::SUCCEED};
  GoalBehaviour active_behaviour_{GoalBehaviour::SUCCEED};
  bool auto_finish_{true};
  bool accept_cancel_{true};
  typename ActionT::Result result_;
  std::shared_ptr<GoalHandle> active_;
  std::vector<typename ActionT::Goal> goals_;
  int cancels_{0};
  int finished_{0};
};

}  // namespace astrobot_testing

#endif  // ASTROBOT_TESTING__FAKE_ACTION_SERVER_HPP_
