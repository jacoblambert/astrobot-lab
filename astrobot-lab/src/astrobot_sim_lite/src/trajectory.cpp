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
#include "astrobot_sim_lite/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace astrobot_sim_lite
{

Segment Segment::line(double length)
{
  Segment s;
  s.kind = Kind::LINE;
  s.length = length;
  return s;
}

Segment Segment::arc(double length, double radius)
{
  Segment s;
  s.kind = Kind::ARC;
  s.length = length;
  s.radius = radius;
  return s;
}

Segment Segment::turn(double angle)
{
  Segment s;
  s.kind = Kind::TURN;
  s.angle = angle;
  return s;
}

Segment Segment::stop(double duration)
{
  Segment s;
  s.kind = Kind::STOP;
  s.duration = duration;
  return s;
}

namespace
{

/// Position along a rest-to-rest move of length `total` at time t, with a speed and an
/// acceleration limit (trapezoid, or triangle when the move is short). Returns the duration
/// through `duration`.
double profile(double total, double speed, double acceleration, double t, double * duration)
{
  const double ramp_time = speed / acceleration;
  const double ramp_distance = 0.5 * acceleration * ramp_time * ramp_time;
  double t_ramp, t_cruise, peak;
  if (2.0 * ramp_distance >= total) {
    t_ramp = std::sqrt(total / acceleration);
    t_cruise = 0.0;
    peak = acceleration * t_ramp;
  } else {
    t_ramp = ramp_time;
    t_cruise = (total - 2.0 * ramp_distance) / speed;
    peak = speed;
  }
  *duration = 2.0 * t_ramp + t_cruise;
  if (t <= 0.0) {return 0.0;}
  if (t >= *duration) {return total;}
  if (t < t_ramp) {return 0.5 * acceleration * t * t;}
  const double after_ramp = 0.5 * acceleration * t_ramp * t_ramp;
  if (t < t_ramp + t_cruise) {return after_ramp + peak * (t - t_ramp);}
  const double left = *duration - t;
  return total - 0.5 * acceleration * left * left;
}

}  // namespace

PlanarPath plan_path(
  double x, double y, double yaw, const std::vector<Segment> & segments,
  const MotionLimits & limits, double dt)
{
  if (!(dt > 0.0)) {throw std::invalid_argument("dt must be positive");}
  PlanarPath path;
  path.dt = dt;
  double travelled = 0.0;
  auto push = [&](double px, double py, double pyaw, double d) {
    path.x.push_back(px);
    path.y.push_back(py);
    path.yaw.push_back(pyaw);
    path.distance.push_back(d);
  };
  push(x, y, yaw, travelled);
  double carry = 0.0;  // time already spent in the current segment at the first new sample
  for (const auto & segment : segments) {
    double duration = 0.0;
    double speed = limits.speed, acceleration = limits.acceleration;
    double total = 0.0;
    switch (segment.kind) {
      case Segment::Kind::LINE:
        total = segment.length;
        break;
      case Segment::Kind::ARC:
        if (std::abs(segment.radius) < 1e-6) {throw std::invalid_argument("arc radius is zero");}
        total = segment.length;
        // The yaw limits bound the speed on a tight arc.
        speed = std::min(speed, limits.yaw_rate * std::abs(segment.radius));
        acceleration = std::min(acceleration, limits.yaw_acceleration * std::abs(segment.radius));
        break;
      case Segment::Kind::TURN:
        total = std::abs(segment.angle);
        speed = limits.yaw_rate;
        acceleration = limits.yaw_acceleration;
        break;
      case Segment::Kind::STOP:
        duration = segment.duration;
        break;
      default:
        break;   // every value is handled above
    }
    if (segment.kind != Segment::Kind::STOP) {
      if (total < 0.0) {throw std::invalid_argument("negative segment length");}
      profile(total, speed, acceleration, 0.0, &duration);
    }
    const double x0 = x, y0 = y, yaw0 = yaw;
    double t = dt - carry;
    // The sample times accumulate as a simulated clock does; an index would change them.
    // NOLINTNEXTLINE  clang-tidy: a floating-point loop counter
    for (; t <= duration + 1e-12; t += dt) {
      double unused;
      const double s =
        segment.kind == Segment::Kind::STOP ? 0.0 : profile(total, speed, acceleration, t, &unused);
      double moved = 0.0;
      switch (segment.kind) {
        case Segment::Kind::LINE:
          x = x0 + s * std::cos(yaw0);
          y = y0 + s * std::sin(yaw0);
          moved = s;
          break;
        case Segment::Kind::ARC: {
            const double turned = s / segment.radius;
            x = x0 + segment.radius * (std::sin(yaw0 + turned) - std::sin(yaw0));
            y = y0 - segment.radius * (std::cos(yaw0 + turned) - std::cos(yaw0));
            yaw = yaw0 + turned;
            moved = s;
            break;
          }
        case Segment::Kind::TURN:
          yaw = yaw0 + std::copysign(s, segment.angle);
          break;
        case Segment::Kind::STOP:
          break;
        default:
          break;   // every value is handled above
      }
      push(x, y, yaw, travelled + moved);
    }
    // Land exactly on the segment end, whatever the sampling phase.
    switch (segment.kind) {
      case Segment::Kind::LINE:
        x = x0 + total * std::cos(yaw0);
        y = y0 + total * std::sin(yaw0);
        travelled += total;
        break;
      case Segment::Kind::ARC: {
          const double turned = total / segment.radius;
          x = x0 + segment.radius * (std::sin(yaw0 + turned) - std::sin(yaw0));
          y = y0 - segment.radius * (std::cos(yaw0 + turned) - std::cos(yaw0));
          yaw = yaw0 + turned;
          travelled += total;
          break;
        }
      case Segment::Kind::TURN:
        yaw = yaw0 + segment.angle;
        break;
      case Segment::Kind::STOP:
        break;
      default:
        break;   // every value is handled above
    }
    carry = duration - (t - dt);
  }
  return path;
}

Trajectory::Trajectory(const World & world, const PlanarPath & path, const RoverGeometry & geometry)
: dt_(path.dt), distance_(path.distance)
{
  if (path.size() < 2) {throw std::invalid_argument("a trajectory needs at least two samples");}
  poses_.reserve(path.size());
  const double span = geometry.attitude_span;
  for (size_t i = 0; i < path.size(); ++i) {
    const double x = path.x[i], y = path.y[i], yaw = path.yaw[i];
    const Eigen::Vector2d ahead(std::cos(yaw), std::sin(yaw));
    const Eigen::Vector2d left(-ahead.y(), ahead.x());
    // Ground slope under the footprint: the mean gradient at four points around the base.
    Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
    for (const auto & offset : {ahead, Eigen::Vector2d(-ahead), left, Eigen::Vector2d(-left)}) {
      gradient += world.ground_gradient(x + span * offset.x(), y + span * offset.y());
    }
    gradient *= 0.25;
    const Eigen::Vector3d up = Eigen::Vector3d(-gradient.x(), -gradient.y(), 1.0).normalized();
    const Eigen::Vector3d heading(ahead.x(), ahead.y(), 0.0);
    const Eigen::Vector3d x_axis = (heading - heading.dot(up) * up).normalized();
    const Eigen::Vector3d y_axis = up.cross(x_axis);
    Eigen::Matrix3d rotation;
    rotation.col(0) = x_axis;
    rotation.col(1) = y_axis;
    rotation.col(2) = up;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = rotation;
    pose.translation() = Eigen::Vector3d(x, y, world.ground(x, y)) + geometry.base_height * up;
    poses_.push_back(pose);
  }
}

Eigen::Isometry3d Trajectory::pose(double t) const
{
  const double f = std::clamp(t / dt_, 0.0, static_cast<double>(poses_.size() - 1));
  const size_t i = std::min(poses_.size() - 2, static_cast<size_t>(f));
  const double u = f - static_cast<double>(i);
  const Eigen::Isometry3d & a = poses_[i];
  const Eigen::Isometry3d & b = poses_[i + 1];
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = (1.0 - u) * a.translation() + u * b.translation();
  out.linear() =
    Eigen::Quaterniond(a.linear()).slerp(u, Eigen::Quaterniond(b.linear())).toRotationMatrix();
  return out;
}

double Trajectory::distance(double t) const
{
  const double f = std::clamp(t / dt_, 0.0, static_cast<double>(distance_.size() - 1));
  const size_t i = std::min(distance_.size() - 2, static_cast<size_t>(f));
  const double u = f - static_cast<double>(i);
  return (1.0 - u) * distance_[i] + u * distance_[i + 1];
}

}  // namespace astrobot_sim_lite
