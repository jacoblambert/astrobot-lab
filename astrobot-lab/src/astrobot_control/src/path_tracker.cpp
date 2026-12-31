// Copyright 2026 Jacob Lambert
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

#include "astrobot_control/path_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace astrobot_control
{

namespace
{

constexpr uint8_t kLethal = 100;
constexpr uint8_t kUnknown = 255;

constexpr double kPi = 3.14159265358979323846;

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double toward(double from, double to, double most)
{
  return from + std::clamp(to - from, -most, most);
}

}  // namespace

PathTracker::PathTracker(const TrackerConfig & config)
: config_(config)
{
  const TrackerConfig & c = config_;
  const bool ok = c.half_length > 0.0 && c.half_width > 0.0 && c.v_max > 0.0 &&
    c.v_reverse >= 0.0 && c.w_max > 0.0 && c.a_max > 0.0 && c.alpha_max > 0.0 &&
    c.speed_response > 0.0 && c.turn_response > 0.0 &&
    c.period > 0.0 && c.step >= c.period && c.horizon >= c.step && c.v_samples >= 1 &&
    c.w_samples >= 3 && c.w_samples % 2 == 1 && c.goal_tolerance > 0.0 &&
    c.unknown_speed > 0.0 && c.costly_speed > 0.0 && c.costly_speed <= c.v_max &&
    c.padding >= 0.0 && c.padding<c.half_width && c.padding<c.half_length &&
      c.escape_speed>0.0 && c.escape_padding >= 0.0 && c.escape_padding <= c.padding &&
      c.lookahead>0.0 && c.align_angle > 0.0 && c.back_off > 0.0 &&
    c.least_motion > 0.0 && c.least_turn > 0.0 && c.window >= c.lookahead &&
    c.trail_spacing > 0.0 && c.trail >= 1 && c.max_points >= 2;
  if (!ok) {
    throw std::invalid_argument("astrobot_control: invalid tracker configuration");
  }
  // Targets: turning on the spot and each forward speed at every turn rate, then backing
  // straight and gently turned. Standing still is not one of them: the tracker stops when it
  // has arrived or when nothing else is admissible. The order settles ties.
  for (int i = 0; i <= c.v_samples; ++i) {
    const double v = c.v_max * i / c.v_samples;
    for (int j = 0; j < c.w_samples; ++j) {
      if (i == 0 && 2 * j == c.w_samples - 1) {continue;}
      // Turn rates are closer together near straight, where small corrections are made.
      const double unit = 2.0 * j / (c.w_samples - 1) - 1.0;
      targets_.push_back({v, c.w_max * unit * std::abs(unit)});
    }
  }
  if (c.v_reverse > 0.0) {
    for (const double w : {0.0, -0.3 * c.w_max, 0.3 * c.w_max}) {
      targets_.push_back({-c.v_reverse, w});
    }
  }
  // Footprint points every 0.1 m or closer, edges included.
  const int nx = static_cast<int>(std::ceil(2.0 * c.half_length / 0.1));
  const int ny = static_cast<int>(std::ceil(2.0 * c.half_width / 0.1));
  for (int i = 0; i <= nx; ++i) {
    for (int j = 0; j <= ny; ++j) {
      shape_.push_back(
        {-c.half_length + 2.0 * c.half_length * i / nx,
          -c.half_width + 2.0 * c.half_width * j / ny, 0.0});
    }
  }
  const double body_length = c.half_length - c.padding + c.escape_padding;
  const double body_width = c.half_width - c.padding + c.escape_padding;
  const int bx = static_cast<int>(std::ceil(2.0 * body_length / 0.1));
  const int by = static_cast<int>(std::ceil(2.0 * body_width / 0.1));
  for (int i = 0; i <= bx; ++i) {
    for (int j = 0; j <= by; ++j) {
      body_.push_back(
        {-body_length + 2.0 * body_length * i / bx, -body_width + 2.0 * body_width * j / by,
          0.0});
    }
  }
  path_.reserve(c.max_points);
  along_.reserve(c.max_points);
  trail_.resize(c.trail);
}

void PathTracker::move_path(const Pose2 * points, int count)
{
  count = std::min(count, config_.max_points);
  path_.assign(points, points + count);
  along_.resize(count);
  for (int i = 0; i < count; ++i) {
    along_[i] = i == 0 ? 0.0 :
      along_[i - 1] + std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
  }
  progress_ = std::clamp(progress_, 0, std::max(0, count - 1));
}

void PathTracker::set_path(const Pose2 * points, int count)
{
  progress_ = 0;
  move_path(points, count);
}

void PathTracker::clear()
{
  path_.clear();
  along_.clear();
  progress_ = 0;
}

// Ground the body covered at a remembered pose is ground it drove on: known free.
bool PathTracker::covered(double x, double y) const
{
  const auto inside = [this, x, y](const Pose2 & pose) {
    const double dx = x - pose.x;
    const double dy = y - pose.y;
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    return std::abs(c * dx + s * dy) <= config_.half_length + 0.02 &&
           std::abs(-s * dx + c * dy) <= config_.half_width + 0.02;
  };
  // Where the rover stands now counts, whether or not that pose was remembered.
  if (inside(here_)) {return true;}
  for (int i = 0; i < trail_count_; ++i) {
    if (inside(trail_[i])) {return true;}
  }
  return false;
}

void PathTracker::remember(const Pose2 & pose)
{
  if (trail_count_ > 0) {
    const Pose2 & last = trail_[(trail_next_ + config_.trail - 1) % config_.trail];
    if (std::hypot(pose.x - last.x, pose.y - last.y) < config_.trail_spacing) {return;}
  }
  trail_[trail_next_] = pose;
  trail_next_ = (trail_next_ + 1) % config_.trail;
  trail_count_ = std::min(trail_count_ + 1, config_.trail);
}

PathTracker::Under PathTracker::under(
  const Pose2 & pose, const LocalCost & grid, bool want_unseen,
  const std::vector<Pose2> & shape) const
{
  Under out;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  int known = 0;
  for (const Pose2 & p : shape) {
    const double x = pose.x + c * p.x - s * p.y;
    const double y = pose.y + s * p.x + c * p.y;
    const int ix = static_cast<int>(std::floor((x - grid.x0) / grid.resolution));
    const int iy = static_cast<int>(std::floor((y - grid.y0) / grid.resolution));
    uint8_t value = kUnknown;
    if (ix >= 0 && iy >= 0 && ix < grid.width && iy < grid.height) {
      value = grid.cost[static_cast<size_t>(iy) * grid.width + ix];
    }
    if (value == kUnknown) {
      if (want_unseen && !out.unseen && !covered(x, y)) {out.unseen = true;}
    } else if (value >= kLethal) {
      ++out.lethal;
    } else {
      out.cost += value / 100.0;
      out.worst = std::max(out.worst, std::min(value / 90.0, 1.0));
      ++known;
    }
  }
  if (known > 0) {out.cost /= known;}
  return out;
}

// The path point nearest to (x, y) among those from the progress to `window` ahead of it.
int PathTracker::project(double x, double y, double * distance) const
{
  int best = progress_;
  double best_d = std::numeric_limits<double>::max();
  const int count = static_cast<int>(path_.size());
  for (int i = progress_; i < count; ++i) {
    if (along_[i] - along_[progress_] > config_.window) {break;}
    const double d = std::hypot(path_[i].x - x, path_[i].y - y);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  *distance = best_d;
  return best;
}

TrackState PathTracker::step(const Pose2 & pose, const LocalCost & grid, Twist2 * command)
{
  const TrackerConfig & c = config_;
  const auto ramp_to = [this, &c](const Twist2 & target, double dt) {
    return Twist2{toward(last_.v, target.v, c.a_max * dt),
    toward(last_.w, target.w, c.alpha_max * dt)};
  };
  remember(pose);
  here_ = pose;
  if (path_.empty()) {
    last_ = ramp_to(Twist2{}, c.period);
    *command = last_;
    return TrackState::kIdle;
  }
  progress_ = project(pose.x, pose.y, &offset_);
  remaining_ = along_.back() - along_[progress_];
  const Pose2 & end = path_.back();
  if (remaining_ <= c.window && std::hypot(end.x - pose.x, end.y - pose.y) <= c.goal_tolerance) {
    last_ = ramp_to(Twist2{}, c.period);
    *command = last_;
    return TrackState::kReached;
  }

  const Under now = under(pose, grid, false);
  // Far off the direction of the path (a new path often starts that way), the rover turns on
  // the spot before it drives: an arc would carry it wide of the path.
  int toward_point = progress_;
  while (toward_point + 1 < static_cast<int>(path_.size()) &&
    along_[toward_point] - along_[progress_] < c.lookahead)
  {
    ++toward_point;
  }
  const double bearing = std::atan2(
    path_[toward_point].y - pose.y, path_[toward_point].x - pose.x);
  const bool far_point = std::hypot(
    path_[toward_point].x - pose.x, path_[toward_point].y - pose.y) > 0.2;
  const double off_heading = far_point ? wrap(bearing - pose.yaw) : 0.0;
  const bool align = std::abs(off_heading) > c.align_angle;
  // The whole turn must be possible where the rover stands. If it is not (a rock by a corner),
  // the rover turns the long way round when that is clear, and otherwise backs off to make
  // room. Without this the least motion scores best and the rover stands for good (seed 411,
  // rough world, 2026-12-29).
  const auto turn_is_clear = [&](double angle) {
    const int steps = static_cast<int>(std::ceil(std::abs(angle) / 0.1)) - 1;
    for (int i = 1; i <= steps; ++i) {
      const Pose2 turned{pose.x, pose.y, pose.yaw + std::copysign(0.1 * i, angle)};
      if (under(turned, grid, false).lethal > now.lethal) {return false;}
    }
    return true;
  };
  // The manoeuvre is kept from one step to the next: a turn that is only just clear would
  // otherwise be taken and dropped in turn, and the two ways round would cancel each other.
  const bool backing = first_ == First::kBack &&
    std::hypot(pose.x - back_from_.x, pose.y - back_from_.y) < c.back_off;
  if (backing) {
    // Backing off goes on for its distance, whatever the heading has become.
  } else if (!align) {
    first_ = First::kAny;
  } else {
    const double long_way = off_heading - std::copysign(2.0 * kPi, off_heading);
    const auto choose = [&]() {
      if (turn_is_clear(off_heading)) {
        first_ = First::kTurn;
        turn_sign_ = off_heading;
      } else if (turn_is_clear(long_way)) {
        first_ = First::kTurn;
        turn_sign_ = long_way;
      } else {
        first_ = First::kBack;
        back_from_ = pose;
      }
    };
    if (first_ == First::kTurn) {
      // The turn under way goes on while the next part of it is clear; else make room first.
      const double left = turn_sign_ * off_heading > 0.0 ? off_heading : long_way;
      if (!turn_is_clear(std::copysign(std::min(std::abs(left), 0.45), turn_sign_))) {
        first_ = First::kBack;
        back_from_ = pose;
      }
    } else {
      choose();
    }
  }
  const First first = first_;
  const double turn_sign = turn_sign_;
  const int steps = static_cast<int>(std::lround(c.horizon / c.step));
  const int count = static_cast<int>(path_.size());
  double best = -std::numeric_limits<double>::max();
  int chosen = -1;
  admissible_ = 0;
  // Second pass, only when the first was restricted and admitted nothing: every target.
  // The search runs on the padded footprint. When that footprint is on lethal cells and no
  // motion keeps it off more of them, the rover stands in a place just wide enough for it (a
  // gap between two rocks, a rock that grew in the map as it came near): the search runs again
  // with less of the padding, at a creep, and the rover goes back the way it came, to the last
  // place it remembers where the whole padded footprint is clear; else it would stand there
  // for good (seed 42, rough world, 2026-12-29). The creep goes on until the padded footprint
  // is clear: its first step would otherwise admit a motion back in, and the rover would stand
  // there twitching.
  const bool can_creep = c.padding > c.escape_padding && now.lethal > 0;
  const Pose2 * anchor = nullptr;
  for (int k = 1; can_creep && k <= trail_count_ && anchor == nullptr; ++k) {
    const Pose2 & was = trail_[(trail_next_ + 2 * c.trail - k) % c.trail];
    if (under(was, grid, false).lethal == 0) {anchor = &was;}
  }
  const bool creeping = escaping_ && can_creep;
  escaping_ = false;
  for (int pass = creeping ? 2 : 0; pass < 3 && chosen < 0; ++pass) {
    if (pass == 1 && first == First::kAny) {continue;}
    if (pass == 2 && !can_creep) {break;}
    const bool creep = pass == 2;
    const std::vector<Pose2> & shape = creep ? body_ : shape_;
    const int lethal_now = creep ? under(pose, grid, false, body_).lethal : now.lethal;
    for (size_t t = 0; t < targets_.size(); ++t) {
      const Twist2 & target = targets_[t];
      if (creep && std::abs(target.v) > c.escape_speed + 1.0e-9) {continue;}
      // First pass when aligning: only turns on the spot the chosen way, or only backing.
      if (pass == 0 && first == First::kTurn && (target.v != 0.0 || target.w * turn_sign <= 0.0)) {
        continue;
      }
      if (pass == 0 && first == First::kBack && target.v >= 0.0) {continue;}
      Pose2 p = pose;
      Twist2 u = last_;
      int lethal = lethal_now;
      bool ok = true;
      double cost = 0.0;
      double backed = 0.0;
      for (int k = 0; k < steps && ok; ++k) {
        u.v = toward(u.v, target.v, c.a_max * c.step);
        u.w = toward(u.w, target.w, c.alpha_max * c.step);
        // The motion expected of the rover, which is not exactly the motion commanded.
        const double v = u.v * c.speed_response;
        const double w = u.w * c.turn_response;
        p.x += v * c.step * std::cos(p.yaw + 0.5 * w * c.step);
        p.y += v * c.step * std::sin(p.yaw + 0.5 * w * c.step);
        p.yaw += w * c.step;
        if (u.v == 0.0 && u.w == 0.0) {continue;}
        // Unseen ground matters when backing onto it, or when driving onto it fast.
        const bool fast = target.v > c.unknown_speed + 1.0e-9;
        const Under here = under(p, grid, target.v < 0.0 || fast, shape);
        // Clear of lethal cells; or, when the rover already stands on some, on no more of them.
        // No faster over costly ground (low rocks, slopes) than its worst cell allows; a rover
        // already faster than that, because the cost has just appeared, may slow down to it.
        const double cap = c.v_max - (c.v_max - c.costly_speed) * here.worst + 1.0e-9;
        ok = here.lethal <= lethal && !here.unseen && std::min(u.v, target.v) <= cap;
        lethal = here.lethal;
        cost += here.cost / steps;
        backed += u.v < 0.0 ? -u.v * c.step : 0.0;
      }
      if (!ok) {continue;}
      if (creep && anchor != nullptr) {
        // Back toward the clear place: nearer to it is better, and standing still is no use.
        const double turned = std::abs(wrap(p.yaw - pose.yaw));
        if (std::hypot(p.x - pose.x, p.y - pose.y) < c.least_motion && turned < c.least_turn) {
          continue;
        }
        ++admissible_;
        const double score = -std::hypot(p.x - anchor->x, p.y - anchor->y) -
          0.3 * std::abs(wrap(p.yaw - anchor->yaw));
        if (score > best) {
          best = score;
          chosen = static_cast<int>(t);
          escaping_ = true;
        }
        continue;
      }
      double off = 0.0;
      const int at = project(p.x, p.y, &off);
      int ahead = at;
      while (ahead + 1 < count && along_[ahead] - along_[at] < c.lookahead) {++ahead;}
      double heading = 0.0;
      if (std::hypot(path_[ahead].x - p.x, path_[ahead].y - p.y) > 0.05) {
        heading = std::abs(
          wrap(std::atan2(path_[ahead].y - p.y, path_[ahead].x - p.x) - p.yaw));
      }
      // A motion must be of some use: ground covered, or the rover turned toward its path.
      // The slightest turn on the spot is neither, yet it would score best wherever the way
      // forward is closed, and the rover would stand there for good.
      if (std::hypot(p.x - pose.x, p.y - pose.y) < c.least_motion &&
        heading > std::abs(off_heading) - c.least_turn)
      {
        continue;
      }
      ++admissible_;
      const double score = c.weight_progress * (along_[at] - along_[progress_]) -
        c.weight_offset * off - c.weight_heading * heading - c.weight_cost * cost -
        c.weight_reverse * backed - c.weight_turn * std::abs(target.w - last_.w);
      if (score > best) {
        best = score;
        chosen = static_cast<int>(t);
        escaping_ = creep;
      }
    }
  }
  if (chosen >= 0 && first_ != First::kBack && targets_[chosen].v < 0.0) {
    // Backing was the best there was: keep at it for a stretch, or the rover would edge
    // forward again into what closed its way.
    first_ = First::kBack;
    back_from_ = pose;
  }
  if (chosen < 0) {
    first_ = First::kAny;
    last_ = ramp_to(Twist2{}, c.period);
    *command = last_;
    return TrackState::kBlocked;
  }
  last_ = ramp_to(targets_[chosen], c.period);
  *command = last_;
  return TrackState::kTracking;
}

}  // namespace astrobot_control
