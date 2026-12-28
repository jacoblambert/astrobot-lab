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

#ifndef ASTROBOT_SUPERVISOR__HEALTH_SUPERVISOR_HPP_
#define ASTROBOT_SUPERVISOR__HEALTH_SUPERVISOR_HPP_

#include <optional>  // NOLINT(build/include_order): cpplint 0.11 takes it for a C header

#include <cstdint>
#include <deque>
#include <string>

namespace astrobot_supervisor
{

/// States of astrobot_interfaces/msg/LocalizationStatus.
enum class State : uint8_t
{
  STARTING = 0,        ///< the estimator has not tracked yet
  HEALTHY = 1,
  DEGRADED = 2,        ///< tracking, with a stated weakness; see the reason and the recovery
  STOPPING = 3,        ///< the estimator is lost or silent: motion held until it tracks again
  REINITIALIZING = 4,  ///< the odometry restarted and looks for its attitude, map kept
  REBUILDING = 5,      ///< the operator asked for a new estimator and a new map
  FAULTED = 6          ///< held for good; only an operator reset leaves this state
};

/// What the supervisor asks of the mission (LocalizationStatus.recovery).
enum class Recovery : uint8_t
{
  NONE = 0,
  STOP = 1,              ///< motion is held
  LOOK_AROUND = 2,       ///< turn in place so that known ground comes into view
  RETURN_TO_ANCHOR = 3   ///< drive back toward ground that is already in the map
};

/// astrobot_interfaces/msg/LioStatus states.
enum class EstimatorHealth : uint8_t
{
  INITIALIZING = 0,
  TRACKING = 1,
  DEGENERATE = 2,
  LOST = 3
};

/// What the supervisor reads from one LioStatus.
struct EstimatorSample
{
  EstimatorHealth health{EstimatorHealth::INITIALIZING};
  uint64_t epoch{0};
  double sigma_horizontal{0.0};       ///< m, 1 sigma of the filter, horizontal
  double distance_since_anchor{0.0};  ///< m driven since the last accepted closure
  uint32_t closures_accepted{0};
};

struct Config
{
  /// The estimator reports once a sweep; silent for this long, motion is held, s.
  double status_timeout{1.0};
  /// After this long in one wait the reason says what is missing, and a start that has not
  /// answered is a fault, s (simulation clock, as every time here).
  double wait_timeout{30.0};
  /// Tracking for this long before motion is permitted after a start, a loss or a restart, s.
  double settle_time{2.0};
  // The error budget: an estimate of the horizontal position error in the map, m.
  double base_error{0.05};
  double drift_rate{0.005};          ///< per metre since the last closure
  double degenerate_drift{0.2};      ///< per metre driven while degenerate, since then
  double restart_error{1.0};         ///< after a restart, until a closure ties the new run
  double recovery_error{1.0};        ///< from here the mission is asked to return to known ground
  double hold_error{5.0};            ///< from here motion is held
  /// Degenerate for this long, the mission is asked to look around, s.
  double degenerate_time{3.0};
  /// More restarts of the odometry than this within the window is a fault.
  int restart_budget{3};
  double restart_window{600.0};      ///< s
  /// The simulation clock standing still for this long of wall time is a pause, s.
  double clock_pause{0.5};
};

struct Report
{
  State state{State::STARTING};
  /// Counts the runs of the odometry and the rebuilds; never repeats within one supervisor.
  uint64_t epoch{0};
  bool motion_permitted{false};
  Recovery recovery{Recovery::NONE};
  double position_error{0.0};   ///< m, the error budget's estimate; 0 while not tracking
  std::string reason{"starting_estimator"};
};

/// What the supervisor does to the outside world (the node, or a fake in tests).
struct Effects
{
  virtual ~Effects() = default;
  /// Bring the estimator up, from nothing when `rebuild`. Must not block; the answer comes
  /// back through HealthSupervisor::estimator_started with the same id.
  virtual void start_estimator(uint64_t id, bool rebuild) = 0;
  virtual void log_error(const std::string & message) = 0;
};

/// Decides whether the rover may move, from the estimator's own account of its health. No
/// absolute fix is involved. Conditions that are not localization faults (no sensor data, a
/// terrain fault, a paused clock) hold motion and say why, and never count as restarts.
class HealthSupervisor
{
public:
  HealthSupervisor(const Config & config, Effects & effects);

  /// One estimator status, at its time of arrival (simulation seconds).
  void estimator(const EstimatorSample & sample, double now);
  void estimator_started(uint64_t id, bool ok, const std::string & reason);
  /// The terrain's health; a fault holds motion while it stands.
  void terrain(bool ok, const std::string & reason);
  /// The operator's reset: a new estimator and a new map, from any state.
  void reset();
  /// One supervision step: `now` in simulation seconds, `wall` in monotonic seconds.
  const Report & tick(double now, double wall);

  const Report & report() const {return report_;}

private:
  enum class Phase : uint8_t {START, LOST, RESTART, REBUILD};
  void fault(const std::string & reason);
  /// Seconds spent in the wait named `what`; a new name starts a new wait.
  double waited(const char * what, double now);
  void hold(State state, const char * reason, const char * late_reason, double now);
  State waiting_state() const;
  double error() const;

  Config config_;
  Effects & effects_;
  Report report_;
  Phase phase_{Phase::START};
  bool started_{false};
  bool rebuild_{false};
  uint64_t next_request_{1};
  std::optional<uint64_t> start_pending_;
  std::optional<EstimatorSample> sample_;
  double sample_time_{0.0};
  std::optional<double> tracking_since_;
  std::optional<double> degenerate_since_;
  double degenerate_distance_{0.0};
  bool untied_{false};
  std::deque<double> restarts_;
  bool terrain_ok_{true};
  std::string terrain_reason_;
  std::string wait_;
  double wait_since_{0.0};
  bool wait_reported_{false};
  double now_{0.0};
  double last_sim_{0.0};
  double clock_wall_{0.0};
  bool wall_started_{false};
};

}  // namespace astrobot_supervisor

#endif  // ASTROBOT_SUPERVISOR__HEALTH_SUPERVISOR_HPP_
