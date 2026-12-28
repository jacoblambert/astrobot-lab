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

#include "astrobot_supervisor/health_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace astrobot_supervisor
{

HealthSupervisor::HealthSupervisor(const Config & config, Effects & effects)
: config_(config), effects_(effects) {}

void HealthSupervisor::fault(const std::string & reason)
{
  if (report_.state == State::FAULTED) {return;}
  report_.state = State::FAULTED;
  report_.motion_permitted = false;
  report_.recovery = Recovery::STOP;
  report_.reason = reason;
  start_pending_.reset();
  effects_.log_error("localization held for good: " + reason);
}

void HealthSupervisor::reset()
{
  report_.state = State::REBUILDING;
  report_.motion_permitted = false;
  report_.recovery = Recovery::STOP;
  report_.position_error = 0.0;
  report_.reason = "starting_estimator";
  phase_ = Phase::REBUILD;
  started_ = false;
  rebuild_ = true;
  start_pending_.reset();
  sample_.reset();
  tracking_since_.reset();
  degenerate_since_.reset();
  degenerate_distance_ = 0.0;
  untied_ = false;
  restarts_.clear();
  wait_.clear();
}

void HealthSupervisor::estimator_started(uint64_t id, bool ok, const std::string & reason)
{
  if (!start_pending_ || *start_pending_ != id) {return;}   // an answer to an abandoned request
  start_pending_.reset();
  if (!ok) {
    fault("estimator_rejected:" + reason);
    return;
  }
  started_ = true;
  ++report_.epoch;
}

void HealthSupervisor::terrain(bool ok, const std::string & reason)
{
  terrain_ok_ = ok;
  terrain_reason_ = ok ? std::string() : reason;
}

void HealthSupervisor::estimator(const EstimatorSample & sample, double now)
{
  // Reports of an estimator that is being replaced are not about the one to come.
  if (!started_ || report_.state == State::FAULTED) {return;}
  if (!std::isfinite(sample.sigma_horizontal) || !std::isfinite(sample.distance_since_anchor)) {
    fault("estimator_status_not_finite");
    return;
  }
  if (sample_) {
    const double driven = sample.distance_since_anchor - sample_->distance_since_anchor;
    if (sample.epoch != sample_->epoch) {
      // The odometry restarted: its new run is not tied to the map until a closure says so.
      ++report_.epoch;
      phase_ = Phase::RESTART;
      untied_ = true;
      tracking_since_.reset();
      restarts_.push_back(now);
      while (!restarts_.empty() && now - restarts_.front() > config_.restart_window) {
        restarts_.pop_front();
      }
      if (static_cast<int>(restarts_.size()) > config_.restart_budget) {
        fault("restart_budget_exhausted");
        return;
      }
    } else if (sample.closures_accepted > sample_->closures_accepted || driven < -1e-6) {
      untied_ = false;
      degenerate_distance_ = 0.0;
    } else if (sample.health == EstimatorHealth::DEGENERATE) {
      degenerate_distance_ += std::max(0.0, driven);
    }
  }
  if (sample.health == EstimatorHealth::DEGENERATE) {
    if (!degenerate_since_) {degenerate_since_ = now;}
  } else {
    degenerate_since_.reset();
  }
  sample_ = sample;
  sample_time_ = now;
}

double HealthSupervisor::waited(const char * what, double now)
{
  if (wait_ != what) {
    wait_ = what;
    wait_since_ = now;
    wait_reported_ = false;
  }
  // A wait that began before the clock had a value counts from the clock's first value: the
  // simulator may have run for any time before this node saw /clock.
  if (wait_since_ <= 0.0) {wait_since_ = now;}
  return now - wait_since_;
}

State HealthSupervisor::waiting_state() const
{
  switch (phase_) {
    case Phase::START: return State::STARTING;
    case Phase::LOST: return State::STOPPING;
    case Phase::RESTART: return State::REINITIALIZING;
    case Phase::REBUILD: return State::REBUILDING;
  }
  return State::STARTING;
}

void HealthSupervisor::hold(
  State state, const char * reason, const char * late_reason, double now)
{
  const bool late = waited(reason, now) > config_.wait_timeout;
  report_.state = state;
  report_.motion_permitted = false;
  report_.recovery = Recovery::STOP;
  report_.position_error = 0.0;
  report_.reason = late ? late_reason : reason;
  if (late && !wait_reported_) {
    wait_reported_ = true;
    effects_.log_error(std::string("localization still waiting: ") + late_reason);
  }
}

double HealthSupervisor::error() const
{
  return config_.base_error + sample_->sigma_horizontal +
         config_.drift_rate * sample_->distance_since_anchor +
         config_.degenerate_drift * degenerate_distance_ +
         (untied_ ? config_.restart_error : 0.0);
}

const Report & HealthSupervisor::tick(double now, double wall)
{
  if (!wall_started_) {
    wall_started_ = true;
    clock_wall_ = wall;
  }
  if (now < last_sim_) {fault("clock_reversed");}
  if (now > last_sim_) {clock_wall_ = wall;}
  last_sim_ = now;
  if (report_.state == State::FAULTED) {return report_;}

  // The estimator is started whatever the clock does; every wait is on the simulation clock.
  if (!started_) {
    if (!start_pending_) {
      start_pending_ = next_request_++;
      wait_.clear();
      effects_.start_estimator(*start_pending_, rebuild_);
      if (report_.state == State::FAULTED || started_) {return tick(now, wall);}
    }
    hold(waiting_state(), "starting_estimator", "estimator_start_timeout", now);
    if (wait_reported_) {fault("estimator_start_timeout");}
    return report_;
  }
  if (wall - clock_wall_ > config_.clock_pause || now <= 0.0) {
    report_.motion_permitted = false;
    report_.reason = "clock_paused";
    return report_;
  }

  if (!sample_ || now - sample_time_ > config_.status_timeout) {
    tracking_since_.reset();
    hold(waiting_state(), "waiting_for_sensor_data", "no_sensor_data", now);
    return report_;
  }
  switch (sample_->health) {
    case EstimatorHealth::LOST:
      tracking_since_.reset();
      hold(waiting_state(), "estimator_lost", "estimator_lost", now);
      return report_;
    case EstimatorHealth::INITIALIZING:
      tracking_since_.reset();
      hold(waiting_state(), "waiting_for_standstill", "rover_not_still", now);
      return report_;
    case EstimatorHealth::TRACKING:
    case EstimatorHealth::DEGENERATE:
      break;
  }
  if (!tracking_since_) {tracking_since_ = now;}
  if (now - *tracking_since_ < config_.settle_time) {
    hold(waiting_state(), "settling", "settling", now);
    return report_;
  }

  // Tracking: the error budget decides.
  wait_.clear();
  phase_ = Phase::LOST;   // whatever interrupts tracking from here is a loss
  const double estimate = error();
  report_.position_error = estimate;
  report_.state = State::DEGRADED;
  report_.motion_permitted = true;
  report_.recovery = Recovery::NONE;
  if (!terrain_ok_) {
    report_.motion_permitted = false;
    report_.recovery = Recovery::STOP;
    report_.reason = "terrain:" + terrain_reason_;
  } else if (estimate >= config_.hold_error) {
    report_.motion_permitted = false;
    report_.recovery = Recovery::STOP;
    report_.reason = "error_budget_exceeded";
  } else if (untied_) {
    report_.recovery = Recovery::LOOK_AROUND;
    report_.reason = "relocalising";
  } else if (sample_->health == EstimatorHealth::DEGENERATE) {
    const bool lasting = degenerate_since_ &&
      now - *degenerate_since_ >= config_.degenerate_time;
    report_.recovery = lasting ? Recovery::LOOK_AROUND : Recovery::NONE;
    report_.reason = "degenerate";
  } else if (estimate >= config_.recovery_error) {
    report_.recovery = Recovery::RETURN_TO_ANCHOR;
    report_.reason = "error_budget";
  } else {
    report_.state = State::HEALTHY;
    report_.reason = "validated";
  }
  return report_;
}

}  // namespace astrobot_supervisor
