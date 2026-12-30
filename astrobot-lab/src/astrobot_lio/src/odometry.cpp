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

#include "astrobot_lio/odometry.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace astrobot_lio
{

namespace
{

constexpr size_t kImuCapacity = 4096;
constexpr size_t kKnotCapacity = 512;
constexpr size_t kMaxPoints = 1u << 17;
constexpr size_t kCellSlots = 1u << 18;
constexpr int64_t kNoCell = INT64_MIN;
constexpr int kNeighbours = 5;

int64_t cell_key(const float * p, float inverse)
{
  const int64_t x = static_cast<int64_t>(std::floor(p[0] * inverse)) + (1 << 20);
  const int64_t y = static_cast<int64_t>(std::floor(p[1] * inverse)) + (1 << 20);
  const int64_t z = static_cast<int64_t>(std::floor(p[2] * inverse)) + (1 << 20);
  return (x << 42) | (y << 21) | z;
}

}  // namespace

Odometry::Odometry(const OdometryConfig & config)
: config_(config), map_(config.map), max_points_(kMaxPoints)
{
  if (!std::isfinite(config.gravity) || config.gravity <= 0.0) {
    throw std::invalid_argument("Odometry: gravity must be set (m/s^2)");
  }
  if (!(config.downsample > 0.0) || !(config.map_downsample > 0.0) ||
    !(config.point_sigma > 0.0) || config.max_iterations < 1 ||
    config.max_neighbour_distance > config.map.voxel_size || !(config.init_duration > 0.0) ||
    !(config.max_range > config.min_range))
  {
    throw std::invalid_argument("Odometry: invalid configuration");
  }
  const Eigen::Isometry3d imu_from_lidar = config.base_from_imu.inverse() * config.base_from_lidar;
  imu_from_lidar_rotation_ = imu_from_lidar.linear();
  imu_from_lidar_translation_ = imu_from_lidar.translation();
  covariance_.setZero();
  imu_.resize(kImuCapacity);
  knots_.resize(kKnotCapacity);
  cloud_.reserve(3 * kMaxPoints);
  matched_.reserve(3 * kMaxPoints);
  registered_.reserve(3 * kMaxPoints);
  sweep_.reserve(config.sweep_downsample > 0.0 ? 3 * kMaxPoints : 0);
  cell_keys_.assign(kCellSlots, kNoCell);
  cell_sums_.assign(4 * kCellSlots, 0.0f);
  cell_used_.reserve(kMaxPoints);
}

Eigen::Isometry3d Odometry::odom_from_base() const
{
  Eigen::Isometry3d odom_from_imu = Eigen::Isometry3d::Identity();
  odom_from_imu.linear() = state_.rotation;
  odom_from_imu.translation() = state_.position;
  return odom_from_imu * config_.base_from_imu.inverse();
}

Vector3 Odometry::up_in_base() const
{
  return config_.base_from_imu.linear() * (state_.rotation.transpose() * state_.up());
}

bool Odometry::add_imu(const ImuMeasurement & imu)
{
  if (!std::isfinite(imu.t) || !imu.gyro.allFinite() || !imu.accel.allFinite() ||
    imu.t <= last_imu_time_)
  {
    ++dropped_imu_;
    return false;
  }
  if (imu_count_ == kImuCapacity) {
    // Nobody consumed the stream: forget the oldest sample.
    imu_head_ = (imu_head_ + 1) % kImuCapacity;
    --imu_count_;
    ++dropped_imu_;
  }
  imu_[(imu_head_ + imu_count_) % kImuCapacity] = imu;
  ++imu_count_;
  last_imu_time_ = imu.t;
  if (!initialized_) {try_initialize();}
  return true;
}

bool Odometry::try_initialize()
{
  const ImuMeasurement & first = imu_[imu_head_];
  const ImuMeasurement & last = imu_[(imu_head_ + imu_count_ - 1) % kImuCapacity];
  if (imu_count_ < 10 || last.t - first.t < config_.init_duration) {return false;}
  Vector3 gyro_mean = Vector3::Zero(), accel_mean = Vector3::Zero();
  for (size_t i = 0; i < imu_count_; ++i) {
    const ImuMeasurement & m = imu_[(imu_head_ + i) % kImuCapacity];
    gyro_mean += m.gyro;
    accel_mean += m.accel;
  }
  gyro_mean /= static_cast<double>(imu_count_);
  accel_mean /= static_cast<double>(imu_count_);
  Vector3 gyro_var = Vector3::Zero(), accel_var = Vector3::Zero();
  for (size_t i = 0; i < imu_count_; ++i) {
    const ImuMeasurement & m = imu_[(imu_head_ + i) % kImuCapacity];
    gyro_var += (m.gyro - gyro_mean).cwiseAbs2();
    accel_var += (m.accel - accel_mean).cwiseAbs2();
  }
  gyro_var /= static_cast<double>(imu_count_);
  accel_var /= static_cast<double>(imu_count_);
  Matrix3 odom_from_base;
  const bool at_rest =
    std::sqrt(gyro_var.maxCoeff()) < config_.init_gyro_sigma &&
    std::sqrt(accel_var.maxCoeff()) < config_.init_accel_sigma &&
    gyro_mean.norm() < 5.0 * config_.init_gyro_sigma;
  if (!at_rest ||
    !attitude_from_gravity(
      config_.base_from_imu.linear() * (accel_mean - config_.init_accel_bias), config_.gravity,
      &odom_from_base))
  {
    // Not at rest (or gravity does not match): slide the window by one sample and wait.
    imu_head_ = (imu_head_ + 1) % kImuCapacity;
    --imu_count_;
    return false;
  }
  state_ = State();
  state_.rotation = odom_from_base * config_.base_from_imu.linear();
  state_.position = odom_from_base * config_.base_from_imu.translation();
  state_.gyro_bias = gyro_mean;
  state_.accel_bias = config_.init_accel_bias;
  covariance_.setZero();
  // The odometry frame is this attitude by definition; what is uncertain is how level it is.
  covariance_.block<3, 3>(kRot, kRot).diagonal().setConstant(1e-8);
  covariance_.block<2, 2>(kGrav, kGrav).diagonal().setConstant(
    config_.init_tilt_sigma * config_.init_tilt_sigma);
  covariance_.block<3, 3>(kPos, kPos).diagonal().setConstant(1e-8);
  covariance_.block<3, 3>(kVel, kVel).diagonal().setConstant(1e-6);
  // The gyro bias is the mean just taken: as uncertain as that mean, not more. A looser start
  // lets the first, thin scans turn the heading and call it bias.
  const double samples = static_cast<double>(imu_count_);
  for (int i = 0; i < 3; ++i) {
    covariance_(kBg + i, kBg + i) = std::max(
      config_.init_gyro_bias_floor * config_.init_gyro_bias_floor, gyro_var[i] / samples);
  }
  covariance_.block<3, 3>(kBa, kBa).diagonal().setConstant(
    config_.init_accel_bias_sigma * config_.init_accel_bias_sigma);
  time_ = last.t;
  last_used_ = last;
  have_last_used_ = true;
  imu_count_ = 0;
  imu_head_ = 0;
  initialized_ = true;
  return true;
}

void Odometry::step(const Vector3 & gyro, const Vector3 & accel, double dt)
{
  if (knot_count_ < kKnotCapacity) {
    Knot & knot = knots_[knot_count_++];
    knot.t = time_;
    knot.state = state_;
    knot.gyro = gyro;
    knot.accel = accel;
  }
  Transition transition;
  state_ = propagate(state_, gyro, accel, dt, config_.gravity, &transition);
  propagate_covariance(covariance_, transition, state_.rotation, config_.imu_noise, dt);
  time_ += dt;
}

bool Odometry::propagate_to(double t)
{
  while (imu_count_ > 0) {
    const ImuMeasurement & m = imu_[imu_head_];
    if (m.t > t) {break;}
    const double dt = m.t - time_;
    if (dt > config_.max_imu_gap) {return false;}
    if (dt > 0.0) {
      step(0.5 * (last_used_.gyro + m.gyro), 0.5 * (last_used_.accel + m.accel), dt);
      time_ = m.t;
    }
    last_used_ = m;
    imu_head_ = (imu_head_ + 1) % kImuCapacity;
    --imu_count_;
  }
  const double rest = t - time_;
  if (rest > config_.max_imu_gap) {return false;}
  if (rest > 0.0) {
    step(last_used_.gyro, last_used_.accel, rest);
    time_ = t;
  }
  return true;
}

State Odometry::state_at(double t, size_t * hint) const
{
  if (knot_count_ == 0) {return state_;}
  size_t k = std::min(*hint, knot_count_ - 1);
  while (k + 1 < knot_count_ && knots_[k + 1].t <= t) {++k;}
  while (k > 0 && knots_[k].t > t) {--k;}
  *hint = k;
  const Knot & knot = knots_[k];
  return propagate(knot.state, knot.gyro, knot.accel, t - knot.t, config_.gravity);
}

void Odometry::downsample(double cell, std::vector<float> * out, double range)
{
  out->clear();
  cell_used_.clear();
  const float inverse = static_cast<float>(1.0 / cell);
  const size_t mask = kCellSlots - 1;
  const size_t count = cloud_.size() / 3;
  const float range2 = std::isfinite(range) ? static_cast<float>(range * range) :
    std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < count; ++i) {
    const float * p = &cloud_[3 * i];
    if (p[0] * p[0] + p[1] * p[1] + p[2] * p[2] > range2) {continue;}
    const int64_t key = cell_key(p, inverse);
    uint64_t h = static_cast<uint64_t>(key) * 0x9E3779B97F4A7C15ull;
    h ^= h >> 29;
    size_t slot = static_cast<size_t>(h) & mask;
    while (cell_keys_[slot] != kNoCell && cell_keys_[slot] != key) {slot = (slot + 1) & mask;}
    float * sum = &cell_sums_[4 * slot];
    if (cell_keys_[slot] == kNoCell) {
      cell_keys_[slot] = key;
      cell_used_.push_back(static_cast<uint32_t>(slot));
      sum[0] = sum[1] = sum[2] = sum[3] = 0.0f;
    }
    sum[0] += p[0];
    sum[1] += p[1];
    sum[2] += p[2];
    sum[3] += 1.0f;
  }
  for (const uint32_t slot : cell_used_) {
    const float * sum = &cell_sums_[4 * static_cast<size_t>(slot)];
    out->push_back(sum[0] / sum[3]);
    out->push_back(sum[1] / sum[3]);
    out->push_back(sum[2] / sum[3]);
    cell_keys_[slot] = kNoCell;
  }
}

SweepResult Odometry::add_sweep(
  double t_start, double t_end, const float * xyz, const float * offsets, size_t count)
{
  const auto wall_start = std::chrono::steady_clock::now();
  SweepResult result;
  result.stamp = t_end;
  if (xyz == nullptr || count == 0 || !std::isfinite(t_start) || !std::isfinite(t_end) ||
    t_end <= t_start || t_end - t_start > 1.0)
  {
    return result;
  }
  if (!initialized_) {
    result.status = SweepStatus::INITIALIZING;
    return result;
  }
  if (t_end <= time_) {
    // Older than the state. Expected once, for the sweep that was under way at initialisation.
    if (map_.points() == 0) {result.status = SweepStatus::INITIALIZING;}
    return result;
  }

  knot_count_ = 0;
  if (t_start > time_ && !propagate_to(t_start)) {
    result.status = SweepStatus::IMU_FAULT;
    return result;
  }
  knot_count_ = 0;
  if (!propagate_to(t_end)) {
    result.status = SweepStatus::IMU_FAULT;
    return result;
  }
  const State predicted = state_;

  // Deskew: every point into the IMU frame at the end of the sweep.
  cloud_.clear();
  const double min2 = config_.min_range * config_.min_range;
  const double max2 = config_.max_range * config_.max_range;
  const Matrix3 end_rotation_inverse = predicted.rotation.transpose();
  size_t hint = 0;
  double cached_time = std::numeric_limits<double>::quiet_NaN();
  Matrix3 rotation = Matrix3::Identity();
  Vector3 translation = Vector3::Zero();
  const size_t used = std::min(count, max_points_);
  for (size_t i = 0; i < used; ++i) {
    const Vector3 p(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
    const double range2 = p.squaredNorm();
    if (!(range2 >= min2 && range2 <= max2)) {continue;}  // also drops NaN
    const double t = offsets == nullptr ? t_end : t_start + static_cast<double>(offsets[i]);
    if (!(t == cached_time)) {
      if (!std::isfinite(t) || t < t_start - 1e-3 || t > t_end + 1e-3) {continue;}
      const State at = state_at(t, &hint);
      // end-of-sweep IMU <- IMU at t <- lidar
      const Matrix3 relative = end_rotation_inverse * at.rotation;
      rotation = relative * imu_from_lidar_rotation_;
      translation = relative * imu_from_lidar_translation_ +
        end_rotation_inverse * (at.position - predicted.position);
      cached_time = t;
    }
    const Vector3 q = rotation * p + translation;
    cloud_.push_back(static_cast<float>(q.x()));
    cloud_.push_back(static_cast<float>(q.y()));
    cloud_.push_back(static_cast<float>(q.z()));
  }
  downsample(config_.downsample, &matched_);
  downsample(config_.map_downsample, &registered_);
  if (config_.sweep_downsample > 0.0) {
    downsample(config_.sweep_downsample, &sweep_, config_.sweep_range);
  }
  result.points = static_cast<int>(matched_.size() / 3);

  if (map_.points() == 0) {
    result.status = SweepStatus::FIRST;
    last_trim_ = state_.position;
  } else {
    const int matched = update(&result);
    result.status = matched < 0 ? SweepStatus::GATED :
      matched >= config_.min_matches ? SweepStatus::TRACKED : SweepStatus::DEAD_RECKONED;
    update_velocity(t_end, &result);
    const ErrorVector moved = state_.minus(predicted);
    result.correction_rotation = moved.segment<3>(kRot).norm();
    result.correction_translation = moved.segment<3>(kPos).norm();
  }

  if (result.status == SweepStatus::FIRST || result.status == SweepStatus::TRACKED) {
    const Eigen::Matrix3f r = state_.rotation.cast<float>();
    const Eigen::Vector3f t = state_.position.cast<float>();
    for (size_t i = 0; i + 2 < registered_.size(); i += 3) {
      map_.insert(r * Eigen::Vector3f(registered_[i], registered_[i + 1], registered_[i + 2]) + t);
    }
    if ((state_.position - last_trim_).norm() > config_.trim_distance) {
      map_.trim(state_.position.cast<float>());
      last_trim_ = state_.position;
    }
  }
  result.odom_from_base = odom_from_base();
  result.update_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - wall_start).count();
  return result;
}

void Odometry::add_speed(double t, double forward, double sigma)
{
  if (!std::isfinite(t) || !std::isfinite(forward) || !(sigma > 0.0) || t < speed_time_) {return;}
  speed_time_ = t;
  speed_ = forward;
  speed_sigma_ = sigma;
}

void Odometry::scalar_update(
  const Eigen::Matrix<double, 1, kStateDim> & row, double innovation, double sigma)
{
  const ErrorVector ph = covariance_ * row.transpose();
  const double s = row * ph + sigma * sigma;
  if (!(s > 0.0)) {return;}
  const ErrorVector gain = ph / s;
  state_ = state_.plus(gain * innovation);
  covariance_ -= gain * ph.transpose();
  covariance_ = 0.5 * (covariance_ + covariance_.transpose().eval());
}

void Odometry::update_velocity(double t, SweepResult * result)
{
  // Velocity of the base origin in the base frame:
  //   v_b = R_bi * (R^T v + w x t_ib),  w = gyro - bias,  t_ib = base origin in the IMU frame.
  const Matrix3 base_from_imu = config_.base_from_imu.linear();
  const Vector3 origin = -(base_from_imu.transpose() * config_.base_from_imu.translation());
  const bool hint = t - speed_time_ <= config_.speed_hint_timeout && speed_time_ <= t + 1e-3;
  result->speed_hint_used = hint;
  // Rows in turn: forward (hint or speed bound), lateral, vertical.
  for (int axis = 0; axis < 3; ++axis) {
    const Vector3 rate = last_used_.gyro - state_.gyro_bias;
    const Vector3 body = state_.rotation.transpose() * state_.velocity;
    const Vector3 v = base_from_imu * (body + rate.cross(origin));
    double target = 0.0, sigma = config_.nonholonomic_sigma;
    if (axis == 0) {
      if (hint) {
        target = speed_;
        sigma = speed_sigma_;
      } else if (config_.max_speed > 0.0 && std::abs(v.x()) > config_.max_speed) {
        target = v.x() > 0.0 ? config_.max_speed : -config_.max_speed;
        sigma = 0.02;
      } else {
        continue;
      }
    } else if (!(sigma > 0.0)) {
      continue;
    } else {
      // Otherwise there is nothing to do.
    }
    Eigen::Matrix<double, 3, kStateDim> h = Eigen::Matrix<double, 3, kStateDim>::Zero();
    h.block<3, 3>(0, kRot) = base_from_imu * hat(body);
    h.block<3, 3>(0, kVel) = base_from_imu * state_.rotation.transpose();
    h.block<3, 3>(0, kBg) = base_from_imu * hat(origin);
    scalar_update(h.row(axis), target - v[axis], sigma);
  }
  state_.rotation = normalized(state_.rotation);
  state_.level = normalized(state_.level);
}

int Odometry::update(SweepResult * result)
{
  const State prior = state_;
  Eigen::LDLT<Covariance> prior_factor(covariance_);
  const Covariance prior_information = prior_factor.solve(Covariance::Identity());
  const double weight = 1.0 / (config_.point_sigma * config_.point_sigma);
  const float reach = static_cast<float>(config_.max_neighbour_distance);
  const double thickness2 = config_.max_plane_thickness * config_.max_plane_thickness;
  const double extent2 = config_.min_plane_extent * config_.min_plane_extent;
  const size_t count = matched_.size() / 3;

  State x = prior;
  Covariance a = prior_information;
  int matched = 0;
  for (int iteration = 0; iteration < config_.max_iterations; ++iteration) {
    Eigen::Matrix<double, 6, 6> hth = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> htz = Eigen::Matrix<double, 6, 1>::Zero();
    double sum2 = 0.0;
    matched = 0;
    const Matrix3 rotation_inverse = x.rotation.transpose();
    for (size_t i = 0; i < count; ++i) {
      const Vector3 p(matched_[3 * i], matched_[3 * i + 1], matched_[3 * i + 2]);
      const Vector3 w = x.rotation * p + x.position;
      Eigen::Vector3f neighbours[kNeighbours];
      float distances[kNeighbours];
      if (map_.nearest(w.cast<float>(), kNeighbours, reach, neighbours, distances) < kNeighbours) {
        continue;
      }
      Vector3 centroid = Vector3::Zero();
      for (const auto & n : neighbours) {
        centroid += n.cast<double>();
      }
      centroid /= kNeighbours;
      Matrix3 scatter = Matrix3::Zero();
      for (const auto & n : neighbours) {
        const Vector3 d = n.cast<double>() - centroid;
        scatter += d * d.transpose();
      }
      scatter /= kNeighbours;
      Eigen::SelfAdjointEigenSolver<Matrix3> eigen;
      eigen.computeDirect(scatter);
      const Vector3 & values = eigen.eigenvalues();  // ascending
      // A plane: thin across, and wide in two directions (five points in a row are a line).
      if (values[0] > thickness2 || values[1] < extent2) {continue;}
      const Vector3 normal = eigen.eigenvectors().col(0);
      const double residual = normal.dot(w - centroid);
      if (std::abs(residual) > config_.max_residual) {continue;}
      Eigen::Matrix<double, 6, 1> j;
      j.head<3>() = p.cross(rotation_inverse * normal);
      j.tail<3>() = normal;
      hth.noalias() += j * j.transpose();
      htz.noalias() += j * residual;
      sum2 += residual * residual;
      ++matched;
    }
    result->iterations = iteration + 1;
    result->matched = matched;
    result->residual_rms = matched > 0 ? std::sqrt(sum2 / matched) : 0.0;
    result->information = hth;
    // How well does this scan constrain each direction? A direction below the threshold is
    // reported degenerate and takes nothing from the scan: on bare ground the residuals say
    // nothing about horizontal position, and what little they seem to say is noise. Those
    // directions then rest on the IMU and the motion constraints.
    {
      Eigen::SelfAdjointEigenSolver<Matrix3> rotation_part, translation_part;
      rotation_part.computeDirect(hth.block<3, 3>(0, 0));
      translation_part.computeDirect(hth.block<3, 3>(3, 3));
      result->observability.head<3>() = translation_part.eigenvalues();
      result->observability.tail<3>() = rotation_part.eigenvalues();
      result->weakest_translation = translation_part.eigenvectors().col(0);
      Eigen::Matrix<double, 6, 6> keep = Eigen::Matrix<double, 6, 6>::Identity();
      result->degenerate_translations = 0;
      result->degenerate_rotations = 0;
      for (int k = 0; k < 3; ++k) {
        if (translation_part.eigenvalues()[k] < config_.min_translation_information) {
          const Vector3 v = translation_part.eigenvectors().col(k);
          keep.block<3, 3>(3, 3) -= v * v.transpose();
          ++result->degenerate_translations;
        }
        if (rotation_part.eigenvalues()[k] < config_.min_rotation_information) {
          const Vector3 v = rotation_part.eigenvectors().col(k);
          keep.block<3, 3>(0, 0) -= v * v.transpose();
          ++result->degenerate_rotations;
        }
      }
      if (result->degenerate()) {
        hth = keep * hth * keep;
        htz = keep * htz;
      }
    }
    if (matched < config_.min_matches) {
      state_ = prior;   // IMU prediction stands; its covariance too
      return matched;
    }
    // Gauss-Newton step of the MAP problem: prior on (x - prior) plus the point residuals.
    const ErrorVector dx = x.minus(prior);
    Covariance j = Covariance::Identity();
    j.block<3, 3>(kRot, kRot) = right_jacobian_inverse(dx.segment<3>(kRot));
    a = j.transpose() * prior_information * j;
    ErrorVector b = -(j.transpose() * prior_information * dx);
    a.block<6, 6>(0, 0) += weight * hth;
    b.head<6>() -= weight * htz;
    const ErrorVector delta = a.ldlt().solve(b);
    x = x.plus(delta);
    if (delta.segment<3>(kRot).norm() < 1e-5 && delta.segment<3>(kPos).norm() < 1e-5) {break;}
  }
  x.rotation = normalized(x.rotation);
  x.level = normalized(x.level);
  // Outlier gate: how far did the scan move the prediction, against what the prediction allows?
  {
    const ErrorVector moved = x.minus(prior);
    const double sigmas2 = config_.gate_sigmas * config_.gate_sigmas;
    const double rotation_allowed = sigmas2 * covariance_.block<3, 3>(kRot, kRot).trace() +
      config_.gate_rotation * config_.gate_rotation;
    const double translation_allowed = sigmas2 * covariance_.block<3, 3>(kPos, kPos).trace() +
      config_.gate_translation * config_.gate_translation;
    if (moved.segment<3>(kRot).squaredNorm() > rotation_allowed ||
      moved.segment<3>(kPos).squaredNorm() > translation_allowed)
    {
      // Refuse it, and widen the uncertainty: if the next sweeps say the same, they pass.
      state_ = prior;
      covariance_.block<3, 3>(kRot, kRot).diagonal().array() +=
        config_.gate_rotation * config_.gate_rotation;
      covariance_.block<3, 3>(kPos, kPos).diagonal().array() +=
        config_.gate_translation * config_.gate_translation;
      covariance_.block<3, 3>(kVel, kVel).diagonal().array() += 0.01;
      ++gated_in_a_row_;
      return -1;
    }
    gated_in_a_row_ = 0;
  }
  state_ = x;
  Covariance posterior = a.ldlt().solve(Covariance::Identity());
  covariance_ = 0.5 * (posterior + posterior.transpose());
  return matched;
}

}  // namespace astrobot_lio
