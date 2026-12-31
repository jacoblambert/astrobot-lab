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

#include "astrobot_lio/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace astrobot_lio
{

Estimator::Estimator(const EstimatorConfig & config)
: config_(config), odometry_(std::make_unique<Odometry>(config.odometry)), mapper_(config.mapper)
{
  points_.reserve(3 * 65536);
  changed_.reserve(config.mapper.max_keyframes);
  reported_.reserve(config.mapper.max_keyframes);
}

const EstimatorOutput & Estimator::add_sweep(
  double t_start, double t_end, const float * xyz, const float * offsets, size_t count)
{
  EstimatorOutput & out = output_;
  out.sweep = odometry_->add_sweep(t_start, t_end, xyz, offsets, count);
  out.restarted = false;
  out.has_pose = false;
  out.registered = false;
  out.is_keyframe = false;
  out.revised = false;
  out.correction = false;
  out.points = nullptr;
  out.changed = nullptr;
  changed_.clear();
  if (!anchor_time_set_) {
    anchor_time_ = t_end;
    anchor_time_set_ = true;
  }

  const SweepStatus status = out.sweep.status;
  if (status == SweepStatus::INITIALIZING) {
    out.health = Health::INITIALIZING;
    return out;
  }
  const bool tracked = status == SweepStatus::TRACKED || status == SweepStatus::FIRST;
  if (!tracked && !tracking_) {
    // This run of the odometry has not tracked a sweep yet: there is nothing to lose, and
    // nothing a restart would mend.
    out.health = Health::INITIALIZING;
    return out;
  }
  tracking_ = true;
  bad_sweeps_ = tracked ? 0 : bad_sweeps_ + 1;
  if (bad_sweeps_ >= config_.restart_after_sweeps) {
    // Start the odometry again from nothing (the one allocation after start-up). The map stays.
    // The accelerometer bias is the sensor's, not the run's: hand it over when it was well
    // known, so that the new run is level from the start (at lunar gravity 0.02 m/s^2 of
    // unknown bias is 0.7 degrees of tilt until the first turn).
    OdometryConfig next = config_.odometry;
    const Covariance & p = odometry_->covariance();
    const double bias_sigma = std::sqrt(
      std::max(
        0.0,
        p.block<3, 3>(kBa, kBa).diagonal().maxCoeff()));
    if (odometry_->initialized() && bias_sigma < config_.handover_bias_sigma) {
      next.init_accel_bias = odometry_->state().accel_bias;
      next.init_accel_bias_sigma = std::max(0.003, 2.0 * bias_sigma);
      next.init_tilt_sigma = next.init_accel_bias_sigma / next.gravity + 0.002;
    }
    odometry_ = std::make_unique<Odometry>(next);
    mapper_.odometry_reset();
    ++out.epoch;
    next_sweep_id_ = 1;
    bad_sweeps_ = 0;
    tracking_ = false;
    have_anchor_pose_ = false;
    out.restarted = true;
    out.health = Health::INITIALIZING;
    return out;
  }

  out.has_pose = status != SweepStatus::IMU_FAULT && status != SweepStatus::INVALID;
  if (out.has_pose) {
    out.odom_from_base = odometry_->odom_from_base();
    out.up_in_base = odometry_->up_in_base();
    const Covariance & p = odometry_->covariance();
    for (int i = 0; i < 3; ++i) {
      out.sigma[i] = std::sqrt(std::max(0.0, p(kPos + i, kPos + i)));
      out.sigma[3 + i] = std::sqrt(std::max(0.0, p(kRot + i, kRot + i)));
    }
    if (have_anchor_pose_) {
      distance_since_anchor_ += (out.odom_from_base.translation() - last_position_).norm();
    }
    last_position_ = out.odom_from_base.translation();
    have_anchor_pose_ = true;
  }

  if (tracked) {
    // The sweep's points, from the IMU frame to the base frame.
    const std::vector<float> & registered = odometry_->last_points();
    const Pose & base_from_imu = config_.odometry.base_from_imu;
    points_.resize(registered.size());
    for (size_t i = 0; i + 2 < registered.size(); i += 3) {
      const Vector3 p = base_from_imu * Vector3(
        registered[i], registered[i + 1],
        registered[i + 2]);
      points_[i] = static_cast<float>(p.x());
      points_[i + 1] = static_cast<float>(p.y());
      points_[i + 2] = static_cast<float>(p.z());
    }
    const Covariance & p = odometry_->covariance();
    const double up_sigma = std::sqrt(std::max(0.0, p(kGrav, kGrav) + p(kGrav + 1, kGrav + 1)));
    out.is_keyframe = mapper_.add_sweep(
      t_end, out.odom_from_base, out.up_in_base, up_sigma, points_.data(), points_.size() / 3);
    out.registered = true;
    out.points = &points_;
    if (config_.odometry.sweep_downsample > 0.0) {
      const std::vector<float> & sweep = odometry_->last_sweep();
      sweep_points_.resize(sweep.size());
      for (size_t i = 0; i + 2 < sweep.size(); i += 3) {
        const Vector3 q = base_from_imu * Vector3(sweep[i], sweep[i + 1], sweep[i + 2]);
        sweep_points_[i] = static_cast<float>(q.x());
        sweep_points_[i + 1] = static_cast<float>(q.y());
        sweep_points_[i + 2] = static_cast<float>(q.z());
      }
      out.points = &sweep_points_;
    }
    out.sweep_id = next_sweep_id_++;
    const int last = static_cast<int>(mapper_.keyframes()) - 1;
    out.keyframe_id = static_cast<uint64_t>(last);
    out.keyframe_from_base = mapper_.keyframe_odom_pose(last).inverse() * out.odom_from_base;
    // With the back end on its own thread, a search may be running: its closure and the
    // keyframes it moved are reported with the first sweep after it.
    if (!mapper_.busy()) {
      if (mapper_.closures_accepted() != closures_seen_) {
        closures_seen_ = mapper_.closures_accepted();
        distance_since_anchor_ = 0.0;
        anchor_time_ = t_end;
      }
      report_keyframes();
    }
  }
  out.map_from_odom = mapper_.map_from_odom();
  out.distance_since_anchor = distance_since_anchor_;
  out.time_since_anchor = t_end - anchor_time_;
  out.health = bad_sweeps_ >= config_.lost_after_sweeps ? Health::LOST :
    out.sweep.degenerate() ? Health::DEGENERATE : Health::TRACKING;
  return out;
}

void Estimator::report_keyframes()
{
  const size_t count = mapper_.keyframes();
  if (count == reported_.size() && mapper_.revision() == mapper_revision_) {return;}
  mapper_revision_ = mapper_.revision();
  for (size_t i = 0; i < count; ++i) {
    const Pose & pose = mapper_.graph().pose(static_cast<int>(i));
    if (i < reported_.size()) {
      const Vector6 moved = pose_error(reported_[i], pose);
      if (moved.tail<3>().norm() <= config_.report_translation &&
        moved.head<3>().norm() <= config_.report_rotation)
      {
        continue;
      }
      reported_[i] = pose;
    } else {
      reported_.push_back(pose);
    }
    KeyframeUpdate update;
    update.id = i;
    update.stamp = mapper_.keyframe_stamp(static_cast<int>(i));
    update.map_from_base = pose;
    changed_.push_back(update);
  }
  if (changed_.empty()) {return;}
  output_.revised = true;
  output_.revision = ++revision_;
  output_.correction = mapper_.closures_accepted() != closures_reported_;
  closures_reported_ = mapper_.closures_accepted();
  output_.changed = &changed_;
}

}  // namespace astrobot_lio
