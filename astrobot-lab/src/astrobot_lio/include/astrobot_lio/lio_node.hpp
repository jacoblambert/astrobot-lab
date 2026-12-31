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

#ifndef ASTROBOT_LIO__LIO_NODE_HPP_
#define ASTROBOT_LIO__LIO_NODE_HPP_

#include <memory>

#include "rclcpp/node_options.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace astrobot_lio
{

/// The LiDAR-inertial estimator as a lifecycle node (name "lio").
///
/// In: `imu` (sensor_msgs/Imu, IMU frame), `points` (sensor_msgs/PointCloud2 in the LiDAR
/// frame: x y z float32 and a per-point time in seconds from the header stamp).
/// Out: `odom` (nav_msgs/Odometry), tf odom -> base and map -> odom, `registered_sweep`,
/// `keyframe_correction`, `status` (astrobot_interfaces).
/// It configures only with `gravity`, `base_from_imu` and `base_from_lidar` set.
std::shared_ptr<rclcpp_lifecycle::LifecycleNode> make_lio_node(
  const rclcpp::NodeOptions & options);

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__LIO_NODE_HPP_
