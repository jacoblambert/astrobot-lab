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

#ifndef ASTROBOT_SUPERVISOR__ESTIMATOR_HOST_HPP_
#define ASTROBOT_SUPERVISOR__ESTIMATOR_HOST_HPP_

#include <optional>  // NOLINT(build/include_order): cpplint 0.11 takes it for a C header

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace astrobot_supervisor
{

/// Runs the estimator's lifecycle node in this process, on a thread of its own. Bringing the
/// estimator up happens on that thread, between its callbacks, so the caller never waits and
/// the estimator's callbacks never run beside a transition. The estimator ends with the host:
/// there is no separate process to outlive it.
class EstimatorHost
{
public:
  using Factory = std::function<std::shared_ptr<rclcpp_lifecycle::LifecycleNode>()>;
  struct Result
  {
    uint64_t id{0};
    bool ok{false};
    std::string reason;
  };

  explicit EstimatorHost(Factory factory);
  ~EstimatorHost();
  EstimatorHost(const EstimatorHost &) = delete;
  EstimatorHost & operator=(const EstimatorHost &) = delete;

  /// Ask for an active estimator; with `rebuild` the present one is destroyed first. Returns
  /// at once; a newer request replaces one that has not begun.
  void start(uint64_t id, bool rebuild);
  /// The answer to a request that has finished, if any.
  std::optional<Result> poll();

private:
  struct Request
  {
    uint64_t id{0};
    bool rebuild{false};
  };
  void run();
  Result bring_up(const Request & request);

  Factory factory_;
  std::mutex mutex_;
  std::optional<Request> request_;
  std::deque<Result> results_;
  std::atomic<bool> stop_{false};
  // Used by the thread only.
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

}  // namespace astrobot_supervisor

#endif  // ASTROBOT_SUPERVISOR__ESTIMATOR_HOST_HPP_
