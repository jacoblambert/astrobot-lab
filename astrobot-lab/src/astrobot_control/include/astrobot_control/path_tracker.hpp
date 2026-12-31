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

#ifndef ASTROBOT_CONTROL__PATH_TRACKER_HPP_
#define ASTROBOT_CONTROL__PATH_TRACKER_HPP_

#include <cstdint>
#include <vector>

namespace astrobot_control
{

struct TrackerConfig
{
  double half_length{0.595};     ///< padded footprint, m (config/robot.yaml)
  double half_width{0.435};
  double padding{0.10};          ///< part of both half extents that is margin, not body, m
  double v_max{0.18};            ///< m/s
  double v_reverse{0.08};        ///< backing speed, m/s
  double w_max{0.8};             ///< rad/s
  double a_max{0.25};            ///< m/s^2
  double alpha_max{1.0};         ///< rad/s^2
  double speed_response{1.0};    ///< speed the rover reaches per unit commanded
  double turn_response{1.0};     ///< turn rate the rover reaches per unit commanded (skid steer)
  double period{0.1};            ///< time between two commands, s
  double horizon{3.0};           ///< length of a rollout, s
  double step{0.2};              ///< time between two poses of a rollout, s
  int v_samples{4};              ///< forward speeds tried, besides standing and backing
  int w_samples{13};             ///< turn rates tried (odd: includes straight)
  double goal_tolerance{0.15};   ///< reached within this distance of the path's end, m
  double unknown_speed{0.10};    ///< fastest speed onto ground never observed, m/s
  /// Fastest speed with a cell of the highest crossable cost (90) under the footprint, m/s. The
  /// cap falls from v_max on free ground to this, in proportion to the worst cell.
  double costly_speed{0.09};
  /// A rover whose padded footprint leaves it no motion creeps back the way it came, no faster
  /// than escape_speed (m/s, either way) and judged on its body with escape_padding (m) of the
  /// padding kept.
  double escape_speed{0.08};
  double escape_padding{0.02};
  double lookahead{0.6};         ///< the rover heads for the path point this far ahead, m
  double align_angle{0.8};       ///< farther off the path's direction: turn on the spot first, rad
  double back_off{0.2};          ///< backed at a time to make room for a turn that is closed, m
  double least_motion{0.05};     ///< a rollout covers this much ground, m, or
  double least_turn{0.05};       ///< turns this much nearer to the path's direction, rad
  double window{3.0};            ///< the path is searched this far ahead of the progress, m
  double trail_spacing{0.2};     ///< a pose is remembered every so far, m
  int trail{64};                 ///< poses remembered (ground the body covered is known free)
  int max_points{4096};          ///< capacity of a path
  double weight_progress{1.0};   ///< per metre gained along the path
  double weight_offset{0.6};     ///< per metre from the path at the end of a rollout
  double weight_heading{0.25};   ///< per radian off the lookahead point at the end of a rollout
  double weight_cost{0.4};       ///< per unit of mean cell cost (0..1) under the rover
  double weight_reverse{0.5};    ///< per metre backed
  double weight_turn{0.02};      ///< per rad/s of change of turn rate
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Twist2
{
  double v{0.0};
  double w{0.0};
};

/// A cost grid in the frame of the poses (GroundGrid values: 0..99, 100 lethal, 255 unknown).
struct LocalCost
{
  const uint8_t * cost{nullptr};
  int width{0};
  int height{0};
  double x0{0.0};                ///< lower-left corner
  double y0{0.0};
  double resolution{0.1};
};

enum class TrackState : uint8_t
{
  kIdle = 0,       ///< no path
  kTracking = 1,
  kReached = 2,    ///< within the tolerance of the path's end; the command is zero
  kBlocked = 3     ///< no motion is admissible; the command ramps to zero
};

/// Follows a path by trying a fixed lattice of (speed, turn rate) targets, rolling each out
/// under the acceleration limits with the whole padded footprint checked on the cost grid.
/// The same inputs give the same command; nothing is allocated after construction.
class PathTracker
{
public:
  explicit PathTracker(const TrackerConfig & config);

  /// A new path (in the frame of the poses): progress starts at its beginning.
  void set_path(const Pose2 * points, int count);
  /// The same path expressed again (the frame moved under it): progress is kept.
  void move_path(const Pose2 * points, int count);
  void clear();
  /// One control period: the command for it, ramped from the last one.
  TrackState step(const Pose2 & pose, const LocalCost & grid, Twist2 * command);
  /// The last command was not executed (a hold): the next one ramps up from standstill.
  void held()
  {
    last_ = Twist2{};
    first_ = First::kAny;
  }

  double remaining() const {return remaining_;}   ///< path left ahead of the rover, m
  double offset() const {return offset_;}         ///< distance from the path, m
  bool escaping() const {return escaping_;}       ///< the last command was an escape creep
  int admissible() const {return admissible_;}    ///< targets that passed the checks last step
  int lattice() const {return static_cast<int>(targets_.size());}
  const TrackerConfig & config() const {return config_;}

private:
  struct Under
  {
    int lethal{0};
    bool unseen{false};          ///< some of it is unknown ground the body never covered
    double cost{0.0};            ///< mean known cost under it, 0..1
    double worst{0.0};           ///< highest crossable cost under it, 0..1 (1 = cost 90)
  };
  Under under(
    const Pose2 & pose, const LocalCost & grid, bool want_unseen,
    const std::vector<Pose2> & shape) const;
  Under under(const Pose2 & pose, const LocalCost & grid, bool want_unseen) const
  {
    return under(pose, grid, want_unseen, shape_);
  }
  bool covered(double x, double y) const;
  int project(double x, double y, double * distance) const;
  void remember(const Pose2 & pose);

  TrackerConfig config_;
  std::vector<Twist2> targets_;
  std::vector<Pose2> shape_;     ///< footprint sample points in the body frame
  std::vector<Pose2> body_;      ///< the same with only the escape padding
  std::vector<Pose2> path_;
  std::vector<double> along_;    ///< arc length of each path point
  std::vector<Pose2> trail_;
  int trail_next_{0};
  int trail_count_{0};
  int progress_{0};
  Twist2 last_;
  Pose2 here_;
  double remaining_{0.0};
  double offset_{0.0};
  int admissible_{0};
  bool escaping_{false};
  enum class First {kAny, kTurn, kBack};
  First first_{First::kAny};   ///< manoeuvre under way before the path is followed
  double turn_sign_{0.0};
  Pose2 back_from_;
};

}  // namespace astrobot_control

#endif  // ASTROBOT_CONTROL__PATH_TRACKER_HPP_
