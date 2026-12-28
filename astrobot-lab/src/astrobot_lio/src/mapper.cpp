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

#include "astrobot_lio/mapper.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace astrobot_lio
{

namespace
{

Matrix6 diagonal_information(double rotation_sigma, double translation_sigma)
{
  Matrix6 information = Matrix6::Zero();
  information.block<3, 3>(0, 0) = Matrix3::Identity() / (rotation_sigma * rotation_sigma);
  information.block<3, 3>(3, 3) = Matrix3::Identity() / (translation_sigma * translation_sigma);
  return information;
}

/// The rotation that takes `up` to +z by the shortest way (no change of heading).
Matrix3 levelling(const Vector3 & up)
{
  const Vector3 u = up.normalized();
  const Vector3 axis = u.cross(Vector3::UnitZ());
  const double sine = axis.norm();
  if (sine < 1e-12) {return Matrix3::Identity();}
  return exp_so3(axis / sine * std::atan2(sine, u.z()));
}

int64_t cell_of(const Vector3 & p, double resolution)
{
  const auto index = [resolution](double v) {
    return static_cast<int64_t>(std::floor(v / resolution)) + (1 << 20);
  };
  return (index(p.x()) << 42) | (index(p.y()) << 21) | index(p.z());
}

}  // namespace

Mapper::Mapper(const MapperConfig & config)
: config_(config), registration_(config.registration)
{
  keyframes_.reserve(std::min<size_t>(config.max_keyframes, 4096));
  if (config_.background) {
    worker_ = std::thread([this] {work();});
  }
}

Mapper::~Mapper()
{
  if (!worker_.joinable()) {return;}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_one();
  worker_.join();
}

void Mapper::work()
{
  for (;; ) {
    int index = -1;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] {return stop_ || job_ >= 0;});
      if (stop_) {return;}
      index = job_;
      job_ = -1;
    }
    optimise(index);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.store(kDone, std::memory_order_release);
    }
    finished_.notify_all();
  }
}

void Mapper::collect()
{
  if (state_.load(std::memory_order_acquire) != kDone) {return;}
  state_.store(kIdle, std::memory_order_release);
  refresh_correction();
}

void Mapper::wait()
{
  if (worker_.joinable()) {
    std::unique_lock<std::mutex> lock(mutex_);
    finished_.wait(lock, [this] {return state_.load() != kRunning;});
  }
  collect();
}

void Mapper::accumulate(const Pose & odom_from_body, const float * points, size_t count)
{
  if (points == nullptr) {return;}
  const double range2 = config_.cloud_range * config_.cloud_range;
  for (size_t i = 0; i < count; ++i) {
    const Vector3 p(points[3 * i], points[3 * i + 1], points[3 * i + 2]);
    if (!(p.squaredNorm() <= range2)) {continue;}
    const Vector3 w = odom_from_body * p;
    pending_cells_.push_back(cell_of(w, config_.cloud_resolution));
    pending_.push_back(static_cast<float>(w.x()));
    pending_.push_back(static_cast<float>(w.y()));
    pending_.push_back(static_cast<float>(w.z()));
  }
}

void Mapper::odometry_reset()
{
  if (keyframes_.empty() || reset_pending_) {return;}
  map_pose_at_reset_ = map_from_odom_ * last_pose_;
  reset_pending_ = true;
  have_last_pose_ = false;
  pending_.clear();
  pending_cells_.clear();
  sweeps_since_keyframe_ = 0;
}

bool Mapper::add_sweep(
  double stamp, const Pose & odom_from_body, const Vector3 & up_in_body, double up_sigma,
  const float * points_in_body, size_t count)
{
  collect();
  // While a search runs on the worker thread, this thread touches only what the worker never
  // does: the path, the points gathered for the next keyframe, the last pose.
  const bool searching = busy();
  if (have_last_pose_) {
    path_ += (odom_from_body.translation() - last_pose_.translation()).norm();
  }
  last_pose_ = odom_from_body;
  have_last_pose_ = true;
  if (!searching) {
    up_in_odom_ = odom_from_body.linear() * up_in_body;
    up_sigma_ = std::max(config_.gravity_sigma, up_sigma);
  }
  if (sweeps_since_keyframe_++ % std::max(1, config_.cloud_sweep_stride) == 0) {
    accumulate(odom_from_body, points_in_body, count);
  }

  bool wanted = keyframes_.empty() || reset_pending_;
  if (!wanted) {
    const Keyframe & last = keyframes_.back();
    const Pose step = last.odom_from_body.inverse() * odom_from_body;
    wanted = step.translation().norm() >= config_.keyframe_distance ||
      log_so3(step.linear()).norm() >= config_.keyframe_angle;
  }
  if (searching) {return false;}   // the keyframe is made when the search is over
  if (!wanted || full()) {
    refresh_correction();
    return false;
  }
  create_keyframe(stamp, odom_from_body, up_in_body, up_sigma);
  const int index = static_cast<int>(keyframes_.size()) - 1;
  if (worker_.joinable()) {
    state_.store(kRunning, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job_ = index;
    }
    wake_.notify_one();
  } else {
    optimise(index);
    refresh_correction();
  }
  return true;
}

void Mapper::create_keyframe(
  double stamp, const Pose & odom_from_body, const Vector3 & up_in_body, double up_sigma)
{
  Keyframe keyframe;
  keyframe.stamp = stamp;
  keyframe.odom_from_body = odom_from_body;
  keyframe.path = path_;
  if (reset_pending_) {
    ++segment_;
    segment_start_ = static_cast<int>(keyframes_.size());
  }
  keyframe.segment = segment_;
  // The gathered points, one per cell, in the keyframe's frame.
  {
    std::vector<size_t> order(pending_cells_.size());
    for (size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::sort(
      order.begin(), order.end(), [this](size_t a, size_t b) {
        return pending_cells_[a] < pending_cells_[b];
      });
    const Pose body_from_odom = odom_from_body.inverse();
    size_t kept = 0;
    for (size_t n = 0; n < order.size(); ++n) {
      if (n > 0 && pending_cells_[order[n]] == pending_cells_[order[n - 1]]) {continue;}
      ++kept;
    }
    const size_t stride = std::max<size_t>(
      1, (kept + config_.max_cloud_points - 1) /
      std::max<size_t>(1, config_.max_cloud_points));
    keyframe.cloud.reserve(3 * (kept / stride + 1));
    size_t unique = 0;
    for (size_t n = 0; n < order.size(); ++n) {
      if (n > 0 && pending_cells_[order[n]] == pending_cells_[order[n - 1]]) {continue;}
      if (unique++ % stride != 0) {continue;}
      const size_t i = order[n];
      const Vector3 p = body_from_odom * Vector3(
        pending_[3 * i], pending_[3 * i + 1],
        pending_[3 * i + 2]);
      keyframe.cloud.push_back(static_cast<float>(p.x()));
      keyframe.cloud.push_back(static_cast<float>(p.y()));
      keyframe.cloud.push_back(static_cast<float>(p.z()));
    }
    pending_.clear();
    pending_cells_.clear();
    sweeps_since_keyframe_ = 0;
  }
  stored_points_ += keyframe.cloud.size() / 3;
  ++stored_clouds_;
  ++keyframes_since_closure_;
  if (config_.use_landmarks) {
    keyframe.rocks = extract_rocks(
      keyframe.cloud.data(), keyframe.cloud.size() / 3, up_in_body, config_.rocks);
  }

  const int index = static_cast<int>(keyframes_.size());
  if (index == 0) {
    // The map frame: the odometry frame, levelled. Its origin and heading are held here; its
    // level comes from the gravity observations of all the keyframes.
    Pose first = odom_from_body;
    const Matrix3 level = levelling(odom_from_body.linear() * up_in_body);
    first.linear() = level * odom_from_body.linear();
    first.translation() = level * odom_from_body.translation();
    graph_.add_pose(first);
    Matrix6 hold = Matrix6::Zero();
    // Rotation is expressed in the keyframe's frame: hold the component about the map's
    // vertical firmly, the two others loosely.
    const Vector3 vertical = first.linear().transpose() * Vector3::UnitZ();
    hold.block<3, 3>(0, 0) = 1e8 * vertical * vertical.transpose() + 1e-2 * Matrix3::Identity();
    hold.block<3, 3>(3, 3) = 1e8 * Matrix3::Identity();
    graph_.add_prior(0, first, hold);
  } else if (reset_pending_) {
    // A new odometry frame: start where the map last had the rover, loosely.
    graph_.add_pose(map_pose_at_reset_);
    graph_.add_between(
      index - 1, index, graph_.pose(index - 1).inverse() * map_pose_at_reset_,
      diagonal_information(config_.reset_rotation_sigma, config_.reset_translation_sigma));
    reset_pending_ = false;
    keyframes_since_attempt_ = 1000;
  } else {
    const Keyframe & previous = keyframes_.back();
    const Pose step = previous.odom_from_body.inverse() * odom_from_body;
    graph_.add_pose(graph_.pose(index - 1) * step);
    graph_.add_between(
      index - 1, index, step,
      diagonal_information(config_.odometry_rotation_sigma, config_.odometry_translation_sigma));
  }
  keyframe.gravity =
    graph_.add_gravity(index, up_in_body, std::max(config_.gravity_sigma, up_sigma));
  keyframes_.push_back(std::move(keyframe));
}

void Mapper::optimise(int index)
{
  bool solved = false;
  // A run of the odometry that nothing ties to the older map yet looks for itself at every
  // keyframe.
  const bool lost = segment_ > 0 && tied_segment_ != segment_;
  if (++keyframes_since_attempt_ > config_.cooldown || lost) {
    const int candidate = find_candidate(index);
    bool closed = false;
    if (candidate >= 0) {
      last_attempt_ =
        verify(candidate, index, graph_.pose(candidate).inverse() * graph_.pose(index));
      closed = last_attempt_.verdict == ClosureVerdict::ACCEPTED;
      solved = closed || last_attempt_.verdict == ClosureVerdict::INCONSISTENT;
    }
    int older = -1, inliers = 0;
    Pose guess;
    if (!closed && config_.use_landmarks && find_by_landmarks(index, &older, &guess, &inliers)) {
      last_attempt_ = verify(older, index, guess);
      last_attempt_.from_landmarks = true;
      last_attempt_.landmark_inliers = inliers;
      if (last_attempt_.verdict == ClosureVerdict::ACCEPTED) {++from_landmarks_;}
      solved = solved || last_attempt_.verdict == ClosureVerdict::ACCEPTED ||
        last_attempt_.verdict == ClosureVerdict::INCONSISTENT;
    }
  }
  ++keyframes_since_solve_;
  const bool due = keyframes_since_solve_ >= config_.solve_every ||
    static_cast<int>(keyframes_.size()) <= config_.solve_always_below ||
    up_in_odom_.cross(up_in_odom_used_).norm() > config_.solve_on_tilt;
  if (!solved && due) {solve();}
  if (config_.reuse_clouds) {drop_covered_cloud(index - config_.submap_half_width - 1);}
}

void Mapper::drop_covered_cloud(int index)
{
  if (index <= 0 || keyframes_since_closure_ > config_.reuse_closure_age) {return;}
  Keyframe & keyframe = keyframes_[index];
  if (keyframe.cloud.empty()) {return;}
  const Vector3 here = graph_.pose(index).translation();
  int covering = 0;
  for (int j = 0; j < index && covering < config_.reuse_count; ++j) {
    const bool earlier_pass = keyframes_[j].segment != keyframe.segment ||
      j <= index - config_.min_separation;
    if (!earlier_pass || keyframes_[j].cloud.empty()) {continue;}
    if ((graph_.pose(j).translation() - here).norm() <= config_.reuse_radius) {++covering;}
  }
  if (covering < config_.reuse_count) {return;}
  stored_points_ -= keyframe.cloud.size() / 3;
  --stored_clouds_;
  std::vector<float>().swap(keyframe.cloud);
}

int Mapper::find_candidate(int newer) const
{
  const Vector3 here = graph_.pose(newer).translation();
  int best = -1;
  double best_distance = 0.0;
  const int segment = keyframes_[newer].segment;
  for (int j = 0; j < newer; ++j) {
    // Keyframes of an earlier run of the odometry are candidates at once: the rover has to
    // find itself in the map again.
    const bool other_run = keyframes_[j].segment != segment;
    if (!other_run && j > newer - config_.min_separation) {break;}
    if (keyframes_[j].cloud.empty()) {continue;}   // nothing to register against
    const double travelled = keyframes_[newer].path - keyframes_[j].path;
    const double radius = other_run ?
      std::max(config_.search_radius, 2.0 * config_.reset_translation_sigma) :
      std::min(
      config_.max_search_radius, config_.search_radius + config_.search_drift * travelled);
    const double distance = (graph_.pose(j).translation() - here).norm();
    if (distance <= radius && (best < 0 || distance < best_distance)) {
      best = j;
      best_distance = distance;
    }
  }
  return best;
}

bool Mapper::find_by_landmarks(int newer, int * older, Pose * guess, int * inliers) const
{
  const Vector3 here = graph_.pose(newer).translation();
  // Rocks of a set of keyframes in the map frame, one per place (the best seen), tallest first.
  const auto gather = [this](const std::vector<int> & frames, size_t limit, const Vector3 & near) {
    Rocks all;
    for (const int n : frames) {
      for (const Rock & rock : keyframes_[n].rocks) {
        Rock moved = rock;
        moved.position = graph_.pose(n) * rock.position;
        bool merged = false;
        for (Rock & kept : all) {
          if ((kept.position - moved.position).head<2>().norm() < 0.4) {
            if (moved.points > kept.points) {kept = moved;}
            merged = true;
            break;
          }
        }
        if (!merged) {all.push_back(moved);}
      }
    }
    if (all.size() > limit) {
      std::sort(
        all.begin(), all.end(), [&near](const Rock & a, const Rock & b) {
          return (a.position - near).squaredNorm() < (b.position - near).squaredNorm();
        });
      all.resize(limit);
    }
    return all;
  };
  double radius = 0.0;
  std::vector<int> old_frames;
  const int segment = keyframes_[newer].segment;
  for (int j = 0; j < newer; ++j) {
    const bool other_run = keyframes_[j].segment != segment;
    if (!other_run && j > newer - config_.min_separation) {break;}
    const double travelled = keyframes_[newer].path - keyframes_[j].path;
    const double reach = std::min(
      config_.max_landmark_radius, config_.landmark_radius + config_.landmark_drift * travelled);
    if ((graph_.pose(j).translation() - here).norm() <= reach + config_.rocks.max_range) {
      old_frames.push_back(j);
      radius = std::max(radius, reach);
    }
  }
  if (old_frames.empty()) {return false;}
  std::vector<int> new_frames;
  for (int n = std::max(0, newer - config_.submap_half_width); n <= newer; ++n) {
    if (keyframes_[n].segment == segment) {new_frames.push_back(n);}
  }
  const Rocks source = gather(new_frames, static_cast<size_t>(config_.max_source_rocks), here);
  const Rocks target = gather(old_frames, static_cast<size_t>(config_.max_target_rocks), here);
  if (static_cast<int>(source.size()) < config_.constellation.min_inliers ||
    static_cast<int>(target.size()) < config_.constellation.min_inliers)
  {
    return false;
  }
  // Both sets are in the map frame: the match is the correction of the new keyframe's pose.
  ++landmark_trials_;
  const ConstellationMatch match = match_constellations(
    source, target, Pose::Identity(), radius, config_.max_landmark_turn, config_.constellation);
  if (!match.found) {return false;}
  ++landmark_matches_;
  const Pose corrected = match.target_from_source * graph_.pose(newer);
  int best = -1;
  double best_distance = 0.0;
  for (const int j : old_frames) {
    if (keyframes_[j].cloud.empty()) {continue;}
    const double distance = (graph_.pose(j).translation() - corrected.translation()).norm();
    if (best < 0 || distance < best_distance) {
      best = j;
      best_distance = distance;
    }
  }
  // The two submaps must still overlap well.
  if (best < 0 || best_distance > 0.5 * config_.cloud_range) {return false;}
  *older = best;
  *guess = graph_.pose(best).inverse() * corrected;
  *inliers = match.inliers;
  return true;
}

void Mapper::submap(int first, int last, int reference, std::vector<float> * out) const
{
  out->clear();
  first = std::max(0, first);
  last = std::min(static_cast<int>(keyframes_.size()) - 1, last);
  const Pose reference_from_map = graph_.pose(reference).inverse();
  for (int n = first; n <= last; ++n) {
    // Only what the same run of the odometry ties together rigidly.
    if (keyframes_[n].segment != keyframes_[reference].segment) {continue;}
    const Pose transform = reference_from_map * graph_.pose(n);
    const std::vector<float> & cloud = keyframes_[n].cloud;
    for (size_t i = 0; i + 2 < cloud.size(); i += 3) {
      const Vector3 p = transform * Vector3(cloud[i], cloud[i + 1], cloud[i + 2]);
      out->push_back(static_cast<float>(p.x()));
      out->push_back(static_cast<float>(p.y()));
      out->push_back(static_cast<float>(p.z()));
    }
  }
}

ClosureAttempt Mapper::propose(int older, int newer, const Pose & guess)
{
  last_attempt_ = verify(older, newer, guess);
  refresh_correction();
  return last_attempt_;
}

ClosureAttempt Mapper::verify(int older, int newer, const Pose & guess)
{
  ClosureAttempt attempt;
  attempt.older = older;
  attempt.newer = newer;
  keyframes_since_attempt_ = 0;
  const int count = static_cast<int>(keyframes_.size());
  if (older < 0 || newer < 0 || older >= count || newer >= count || older == newer) {
    return attempt;
  }
  const int half = config_.submap_half_width;
  std::vector<float> target, source;
  // The two submaps must not share keyframes.
  const int gap = std::abs(newer - older);
  const int reach = std::min(half, std::max(0, (gap - 1) / 2));
  submap(older - half, older + reach, older, &target);
  submap(newer - reach, newer + half, newer, &source);
  registration_.set_target(target.data(), target.size() / 3);
  attempt.fit = registration_.align(source.data(), source.size() / 3, guess);
  const Vector6 moved = pose_error(guess, attempt.fit.target_from_source);
  attempt.correction = moved.tail<3>().norm();

  const RegistrationResult & fit = attempt.fit;
  const double max_rms = std::max(
    config_.max_rms, config_.max_rms_over_surface * fit.surface_rms);
  const bool poor = fit.rms > max_rms || fit.outlier_ratio > config_.max_off_surface ||
    fit.inlier_ratio < config_.min_inlier_ratio;
  const bool unconstrained =
    fit.observability[0] < config_.min_translation_observability ||
    fit.observability[3] < config_.min_rotation_observability;
  if (!fit.converged) {
    attempt.verdict = ClosureVerdict::NOT_CONVERGED;
  } else if (poor) {
    attempt.verdict = ClosureVerdict::POOR_FIT;
  } else if (unconstrained) {
    attempt.verdict = ClosureVerdict::UNCONSTRAINED;
  } else {
    // Fits. Does the graph agree? Add it under a robust kernel, solve, and look at what is
    // left on it: a true closure is absorbed, a false one keeps a large residual.
    const int constraint = graph_.add_between(
      older, newer, fit.target_from_source,
      diagonal_information(config_.closure_rotation_sigma, config_.closure_translation_sigma),
      config_.closure_huber);
    solve();
    attempt.chi2 = graph_.chi2(constraint);
    if (attempt.chi2 > config_.max_chi2) {
      graph_.set_enabled(constraint, false);
      solve();
      attempt.verdict = ClosureVerdict::INCONSISTENT;
    } else {
      attempt.verdict = ClosureVerdict::ACCEPTED;
    }
  }
  if (attempt.verdict == ClosureVerdict::ACCEPTED) {
    ++accepted_;
    keyframes_since_closure_ = 0;
    if (attempt.correction < config_.settled_correction) {
      keyframes_since_attempt_ = config_.cooldown - config_.settled_cooldown;
    }
    if (keyframes_[older].segment != keyframes_[newer].segment) {
      tied_segment_ = std::max(keyframes_[older].segment, keyframes_[newer].segment);
    }
  } else {
    ++rejected_;
  }
  return attempt;
}

void Mapper::refresh_gravity()
{
  // Only when the odometry's up has moved: it settles after the first turns.
  if (up_in_odom_.cross(up_in_odom_used_).norm() < 1e-4) {return;}
  up_in_odom_used_ = up_in_odom_;
  for (size_t i = static_cast<size_t>(segment_start_); i < keyframes_.size(); ++i) {
    graph_.set_gravity(
      keyframes_[i].gravity, keyframes_[i].odom_from_body.linear().transpose() * up_in_odom_,
      up_sigma_);
  }
}

void Mapper::solve()
{
  refresh_gravity();
  const SolveReport report = graph_.solve();
  last_solve_ms_ = report.solve_ms;
  keyframes_since_solve_ = 0;
  ++revision_;
}

void Mapper::refresh_correction()
{
  if (keyframes_.empty()) {return;}
  const int last = static_cast<int>(keyframes_.size()) - 1;
  map_from_odom_ = graph_.pose(last) * keyframes_[last].odom_from_body.inverse();
}

}  // namespace astrobot_lio
