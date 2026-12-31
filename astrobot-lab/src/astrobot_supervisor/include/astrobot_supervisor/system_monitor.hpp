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

#ifndef ASTROBOT_SUPERVISOR__SYSTEM_MONITOR_HPP_
#define ASTROBOT_SUPERVISOR__SYSTEM_MONITOR_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace astrobot_supervisor
{

/// One topic to watch. Times are seconds on the node's clock (the simulation clock in
/// simulation), so a slow simulator does not look like a slow node.
struct Watch
{
  std::string topic;
  double min_rate{0.0};      ///< Hz over the window; 0 = not checked
  double max_silence{0.0};   ///< longest gap between two messages, s; 0 = not checked
};

enum class WatchState : uint8_t
{
  kOk = 0,
  kWaiting = 1,   ///< nothing heard yet, still within the start-up grace
  kSlow = 2,      ///< under min_rate over the last full window
  kSilent = 3,    ///< heard before, nothing for longer than max_silence
  kNever = 4,     ///< nothing heard since the start-up grace ran out
};

const char * name(WatchState state);

struct WatchReport
{
  WatchState state{WatchState::kWaiting};
  double rate{0.0};      ///< Hz over the last full window
  double silence{0.0};   ///< s since the last message (since the start when none)
  uint64_t count{0};
};

/// Decides, from the times at which messages were heard, which watched topics are late.
/// An observer only: it reports, nothing in the system acts on it. No ROS.
class SystemMonitor
{
public:
  SystemMonitor(std::vector<Watch> watches, double window, double grace);

  bool valid() const {return valid_;}
  size_t size() const {return watches_.size();}
  const Watch & watch(size_t index) const {return watches_[index];}

  /// A message of watch `index` was heard at `now`.
  void heard(size_t index, double now);
  /// Brings every report up to `now`; true when a state changed. A clock that jumps back
  /// (a restarted simulation) starts the monitor again.
  bool evaluate(double now);

  const std::vector<WatchReport> & reports() const {return reports_;}
  bool healthy() const;

private:
  struct Count
  {
    double last{0.0};
    double window_start{0.0};
    uint64_t in_window{0};
    bool rated{false};
  };

  void restart(double now);

  std::vector<Watch> watches_;
  double window_;
  double grace_;
  bool valid_{false};
  bool started_{false};
  double start_{0.0};
  double latest_{0.0};
  std::vector<Count> counts_;
  std::vector<WatchReport> reports_;
};

}  // namespace astrobot_supervisor

#endif  // ASTROBOT_SUPERVISOR__SYSTEM_MONITOR_HPP_
