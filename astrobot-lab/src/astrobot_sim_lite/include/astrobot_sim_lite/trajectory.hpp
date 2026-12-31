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
#ifndef ASTROBOT_SIM_LITE__TRAJECTORY_HPP_
#define ASTROBOT_SIM_LITE__TRAJECTORY_HPP_

#include <Eigen/Geometry>

#include <vector>

#include "astrobot_sim_lite/world.hpp"

namespace astrobot_sim_lite
{

/// One piece of a planar path.
struct Segment
{
  enum class Kind {LINE, ARC, TURN, STOP};
  Kind kind{Kind::LINE};
  double length{0.0};    ///< LINE, ARC: distance along the path, m
  double radius{0.0};    ///< ARC: turn radius, m; positive turns left
  double angle{0.0};     ///< TURN: rotation in place, rad; positive turns left
  double duration{0.0};  ///< STOP: time standing still, s

  static Segment line(double length);
  static Segment arc(double length, double radius);
  static Segment turn(double angle);
  static Segment stop(double duration);
};

struct MotionLimits
{
  double speed{0.18};          ///< m/s
  double acceleration{0.25};   ///< m/s^2
  double yaw_rate{0.8};        ///< rad/s
  double yaw_acceleration{1.0};  ///< rad/s^2
};

/// Planar rover state sampled at a fixed period.
struct PlanarPath
{
  double dt{0.005};
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> yaw;
  std::vector<double> distance;  ///< path length travelled so far, m

  size_t size() const {return x.size();}
  double duration() const {return x.empty() ? 0.0 : dt * static_cast<double>(x.size() - 1);}
};

/// Drive the segments in order from a start pose, within the motion limits. Every LINE, ARC and
/// TURN starts and ends at rest.
PlanarPath plan_path(
  double x, double y, double yaw, const std::vector<Segment> & segments,
  const MotionLimits & limits = MotionLimits(), double dt = 0.005);

struct RoverGeometry
{
  double base_height{0.15};     ///< base_link above the ground along the ground normal, m
  double attitude_span{0.35};   ///< half distance over which the ground slope is averaged, m
};

/// The rover's 6-DoF motion: a planar path laid on the smooth ground of a world. The base
/// follows the ground height and tilts with the ground slope under its footprint.
class Trajectory
{
public:
  Trajectory(
    const World & world, const PlanarPath & path,
    const RoverGeometry & geometry = RoverGeometry());

  double dt() const {return dt_;}
  size_t size() const {return poses_.size();}
  double duration() const {return dt_ * static_cast<double>(poses_.size() - 1);}
  /// world <- base at sample i.
  const Eigen::Isometry3d & sample(size_t i) const {return poses_[i];}
  /// world <- base at time t, interpolated; clamped to the ends.
  Eigen::Isometry3d pose(double t) const;
  /// Path length travelled at time t, m.
  double distance(double t) const;

private:
  double dt_;
  std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> poses_;
  std::vector<double> distance_;
};

}  // namespace astrobot_sim_lite

#endif  // ASTROBOT_SIM_LITE__TRAJECTORY_HPP_
