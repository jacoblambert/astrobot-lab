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

#include "astrobot_supervisor/system_monitor.hpp"

#include <utility>
#include <vector>

namespace astrobot_supervisor
{

const char * name(WatchState state)
{
  switch (state) {
    case WatchState::kOk: return "ok";
    case WatchState::kWaiting: return "waiting";
    case WatchState::kSlow: return "slow";
    case WatchState::kSilent: return "silent";
    case WatchState::kNever: return "never heard";
    default:
      break;   // every value is handled above
  }
  return "unknown";
}

SystemMonitor::SystemMonitor(std::vector<Watch> watches, double window, double grace)
: watches_(std::move(watches)), window_(window), grace_(grace),
  counts_(watches_.size()), reports_(watches_.size())
{
  valid_ = window_ > 0.0 && grace_ >= 0.0;
  for (const Watch & w : watches_) {
    valid_ = valid_ && !w.topic.empty() && w.min_rate >= 0.0 && w.max_silence >= 0.0 &&
      (w.min_rate > 0.0 || w.max_silence > 0.0);
  }
}

void SystemMonitor::restart(double now)
{
  started_ = true;
  start_ = latest_ = now;
  for (size_t i = 0; i < counts_.size(); ++i) {
    counts_[i] = Count{};
    counts_[i].window_start = now;
    reports_[i] = WatchReport{};
  }
}

void SystemMonitor::heard(size_t index, double now)
{
  if (index >= counts_.size()) {return;}
  if (!started_ || now < latest_ - window_) {restart(now);}
  Count & c = counts_[index];
  c.last = now;
  ++c.in_window;
  ++reports_[index].count;
  if (now > latest_) {latest_ = now;}
}

bool SystemMonitor::evaluate(double now)
{
  if (!started_ || now < latest_ - window_) {restart(now);}
  if (now > latest_) {latest_ = now;}
  bool changed = false;
  for (size_t i = 0; i < watches_.size(); ++i) {
    const Watch & w = watches_[i];
    Count & c = counts_[i];
    WatchReport & r = reports_[i];
    if (now - c.window_start >= window_) {
      r.rate = static_cast<double>(c.in_window) / (now - c.window_start);
      c.window_start = now;
      c.in_window = 0;
      c.rated = true;
    }
    WatchState state = WatchState::kOk;
    if (r.count == 0) {
      r.silence = now - start_;
      state = r.silence > grace_ ? WatchState::kNever : WatchState::kWaiting;
    } else {
      r.silence = now - c.last;
      if (w.max_silence > 0.0 && r.silence > w.max_silence) {
        state = WatchState::kSilent;
      } else if (w.min_rate > 0.0 && c.rated && r.rate < w.min_rate) {
        state = WatchState::kSlow;
      } else {
        // Otherwise there is nothing to do.
      }
    }
    changed = changed || state != r.state;
    r.state = state;
  }
  return changed;
}

bool SystemMonitor::healthy() const
{
  for (const WatchReport & r : reports_) {
    if (r.state != WatchState::kOk && r.state != WatchState::kWaiting) {return false;}
  }
  return true;
}

}  // namespace astrobot_supervisor
