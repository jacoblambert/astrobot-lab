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

#include "astrobot_supervisor/estimator_host.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"

namespace astrobot_supervisor
{

EstimatorHost::EstimatorHost(Factory factory)
: factory_(std::move(factory)), thread_([this] {run();}) {}

EstimatorHost::~EstimatorHost()
{
  stop_ = true;
  thread_.join();
}

void EstimatorHost::start(uint64_t id, bool rebuild)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  request_ = Request{id, rebuild || (request_ && request_->rebuild)};
}

std::optional<EstimatorHost::Result> EstimatorHost::poll()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (results_.empty()) {return std::nullopt;}
  Result result = std::move(results_.front());
  results_.pop_front();
  return result;
}

EstimatorHost::Result EstimatorHost::bring_up(const Request & request)
{
  using lifecycle_msgs::msg::State;
  Result result;
  result.id = request.id;
  try {
    if (node_ && request.rebuild) {
      executor_.remove_node(node_->get_node_base_interface());
      node_.reset();
    }
    if (!node_) {
      node_ = factory_();
      executor_.add_node(node_->get_node_base_interface());
    }
    if (node_->get_current_state().id() == State::PRIMARY_STATE_UNCONFIGURED) {
      node_->configure();
    }
    if (node_->get_current_state().id() == State::PRIMARY_STATE_INACTIVE) {
      node_->activate();
    }
    switch (node_->get_current_state().id()) {
      case State::PRIMARY_STATE_ACTIVE:
        result.ok = true;
        break;
      case State::PRIMARY_STATE_UNCONFIGURED:
        result.reason = "configuration";
        break;
      default:
        result.reason = "activation";
        break;
    }
  } catch (const std::exception & e) {
    result.reason = e.what();
  }
  return result;
}

void EstimatorHost::run()
{
  while (!stop_ && rclcpp::ok()) {
    std::optional<Request> request;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      request.swap(request_);
    }
    if (request) {
      Result result = bring_up(*request);
      const std::lock_guard<std::mutex> lock(mutex_);
      results_.push_back(std::move(result));
    }
    executor_.spin_once(std::chrono::milliseconds(10));
  }
  if (node_) {
    executor_.remove_node(node_->get_node_base_interface());
    node_.reset();
  }
}

}  // namespace astrobot_supervisor
