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

#ifndef ASTROBOT_SUPERVISOR__SUPERVISOR_NODE_HPP_
#define ASTROBOT_SUPERVISOR__SUPERVISOR_NODE_HPP_

#include <memory>
#include <vector>

#include "astrobot_supervisor/estimator_host.hpp"
#include "rclcpp/rclcpp.hpp"

namespace astrobot_supervisor
{

/// The LiDAR-inertial estimator as the supervisor hosts it: its outputs under `lio/`.
EstimatorHost::Factory lio_factory(const std::vector<rclcpp::Parameter> & parameters = {});

/// The localization supervisor. It owns the estimator made by `estimator`, reads its status on
/// `lio/status` and the terrain's on `terrain/health`, publishes `localization/status` and
/// offers `localization/reset`.
std::shared_ptr<rclcpp::Node> make_supervisor_node(
  const rclcpp::NodeOptions & options, EstimatorHost::Factory estimator);

}  // namespace astrobot_supervisor

#endif  // ASTROBOT_SUPERVISOR__SUPERVISOR_NODE_HPP_
