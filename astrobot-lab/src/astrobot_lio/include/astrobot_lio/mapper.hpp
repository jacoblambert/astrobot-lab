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

#ifndef ASTROBOT_LIO__MAPPER_HPP_
#define ASTROBOT_LIO__MAPPER_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#include "astrobot_lio/landmarks.hpp"
#include "astrobot_lio/pose_graph.hpp"
#include "astrobot_lio/registration.hpp"

namespace astrobot_lio
{

struct MapperConfig
{
  double keyframe_distance{1.0};     ///< m travelled between keyframes
  double keyframe_angle{0.6};        ///< rad turned between keyframes
  size_t max_keyframes{4096};        ///< no keyframe is added beyond this (reported)

  /// Each keyframe keeps a cloud for loop closure: the sweeps since the previous keyframe (one
  /// in `cloud_sweep_stride`), within `cloud_range`, one point per `cloud_resolution` cell.
  double cloud_range{12.0};          ///< m
  double cloud_resolution{0.20};     ///< m
  int cloud_sweep_stride{5};
  size_t max_cloud_points{8000};

  /// Uncertainty of the odometry between two consecutive keyframes.
  /// Measured on the 1,000 m loop: 0.2 to 0.4 degrees of heading over 1,000 keyframes, 0.6 to
  /// 1.6 m of position. A looser rotation lets a closure bend the headings and leaves the
  /// trajectory worse than the odometry was.
  /// Translation: on the OmniLRS recordings (noiseless LiDAR, odometry right to 0.03 %) 0.004 m
  /// would keep the map at odometry level (worst error 0.054 against 0.068 m), but it stops
  /// closures from correcting an odometry that does drift (test_mapper: a small loop ends 0.23 m
  /// off). A constant cannot serve both: the weight should follow the odometry's own uncertainty.
  double odometry_rotation_sigma{0.0004};    ///< rad
  double odometry_translation_sigma{0.015};  ///< m
  /// Smallest sigma given to a keyframe's gravity observation, rad.
  double gravity_sigma{0.003};

  /// A keyframe is compared with an older one when at least `min_separation` keyframes lie
  /// between them and they are closer than `search_radius` plus `search_drift` times the
  /// distance travelled between them (capped at `max_search_radius`).
  int min_separation{25};
  double search_radius{2.0};         ///< m
  double search_drift{0.02};
  double max_search_radius{6.0};     ///< m
  int submap_half_width{4};          ///< keyframes on each side that make a submap
  int cooldown{3};                   ///< keyframes to wait after an attempt
  /// ... and after a closure that was accepted and moved the estimate by less than
  /// `settled_correction`: the map is tied here, more closures only cost solve time.
  int settled_cooldown{8};
  double settled_correction{0.05};   ///< m

  /// A closure is accepted when the fit is tight, constrains every direction, and agrees with
  /// the rest of the graph.
  /// Tight follows the sensor: the fit error may reach `max_rms`, or `max_rms_over_surface`
  /// times the thickness of the target's own surfaces when that is larger. Both grow with
  /// range noise (measured on Isaac Sim 6.2, noise 0 / 10 / 30 mm: thickness 5 / 7 / 10 mm,
  /// error of true closures 9-23 / 23-24 / 34-42 mm, ratio 1.8 to 4.2 at every level).
  double max_rms{0.02};              ///< m
  double max_rms_over_surface{4.5};
  double max_off_surface{0.01};
  double min_inlier_ratio{0.25};
  /// Measured: bare rolling ground 2e-4 and 5e-3; rock fields 2e-3 to 5.5e-3 and 0.045 to 0.23.
  double min_translation_observability{8e-4};
  double min_rotation_observability{2e-2};
  double max_chi2{40.0};             ///< of the closure constraint after the solve (6 dof)
  double closure_rotation_sigma{0.004};      ///< rad
  double closure_translation_sigma{0.03};    ///< m
  double closure_huber{3.0};
  /// The graph is also solved every this many keyframes (levelling), closure or not.
  int solve_every{10};
  /// ... and at every keyframe while there are no more than this many (it costs nothing then),
  /// or when the odometry's knowledge of up has moved by more than `solve_on_tilt` (rad).
  int solve_always_below{64};
  double solve_on_tilt{0.001};

  /// Natural landmarks: when no closure is found from the graph's own estimate, the rocks
  /// around the new keyframe are matched as a constellation against the rocks seen from older
  /// keyframes within `landmark_radius` plus `landmark_drift` times the distance travelled
  /// since (capped at `max_landmark_radius`); a match proposes a closure with its own first
  /// guess, verified like any other.
  bool use_landmarks{true};
  double landmark_radius{3.0};        ///< m
  double landmark_drift{0.03};
  double max_landmark_radius{25.0};   ///< m
  double max_landmark_turn{0.5};      ///< rad
  int max_source_rocks{14};
  int max_target_rocks{160};
  RockConfig rocks;
  ConstellationConfig constellation;

  /// Memory follows the area mapped, not the time driven: once a keyframe is no longer part of
  /// the newest submap, its cloud is dropped if at least `reuse_count` keyframes of an earlier
  /// pass, clouds kept, lie within `reuse_radius` and a closure was accepted in the last
  /// `reuse_closure_age` keyframes (so that "within" can be trusted).
  bool reuse_clouds{true};
  double reuse_radius{1.2};      ///< m
  int reuse_count{2};
  int reuse_closure_age{30};

  /// After a restart of the odometry the rover is taken to be where the map last had it, to
  /// within these; the first closure with the older map then places it.
  double reset_translation_sigma{1.0};   ///< m
  double reset_rotation_sigma{0.3};      ///< rad
  RegistrationConfig registration;

  /// Search for closures and solve the graph on a thread of the mapper's own, so that a sweep
  /// never waits for them (measured on OmniLRS sweeps: 0.2 to 0.4 s per attempt). The results
  /// are the same; they show a few sweeps later, and no keyframe is made while a search runs.
  /// Off, everything happens inside `add_sweep`: what the tests and the replay tools use.
  bool background{false};
};

enum class ClosureVerdict : uint8_t
{
  ACCEPTED,
  NOT_CONVERGED,    ///< too few matches
  POOR_FIT,         ///< residual, off-surface points or inliers out of bounds
  UNCONSTRAINED,    ///< the fit says nothing about some direction (bare ground)
  INCONSISTENT      ///< fits, but contradicts the rest of the graph
};

struct ClosureAttempt
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int older{-1};
  int newer{-1};
  ClosureVerdict verdict{ClosureVerdict::NOT_CONVERGED};
  RegistrationResult fit;
  double chi2{0.0};
  double correction{0.0};   ///< m; how far the fit moved the first guess
  bool from_landmarks{false};   ///< the first guess came from a rock constellation
  int landmark_inliers{0};
};

/// The back end: keyframes, their pose graph, loop closure. It takes the front end's odometry
/// and gives the correction map <- odom.
///
/// "Body" is whatever frame the caller's poses and points are in (the IMU frame of the front
/// end). The map frame has its origin at the odometry origin and z along true up.
class Mapper
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit Mapper(const MapperConfig & config = MapperConfig());
  ~Mapper();
  Mapper(const Mapper &) = delete;
  Mapper & operator=(const Mapper &) = delete;

  /// One tracked sweep: its pose, the up direction seen from the body with its uncertainty
  /// (rad), and its points in the body frame. Returns true when it became a keyframe.
  bool add_sweep(
    double stamp, const Pose & odom_from_body, const Vector3 & up_in_body, double up_sigma,
    const float * points_in_body, size_t count);

  /// The odometry has restarted: the poses of the next sweeps are in a new odometry frame,
  /// unrelated to the previous one. The map and its frame are kept.
  void odometry_reset();

  /// Propose a closure between two keyframes from outside (a landmark match, a test): verified
  /// and checked like any other. `guess` is older <- newer. Not while `busy()`.
  ClosureAttempt propose(int older, int newer, const Pose & guess);

  /// With `background`: a search or a solve is running. The graph, the last attempt and the
  /// rocks must not be read until it is over; the counters, the keyframe poses in the odometry
  /// frame and `map_from_odom` (as of the last finished search) can be read at any time from
  /// the thread that calls `add_sweep`.
  bool busy() const {return state_.load(std::memory_order_acquire) != kIdle;}
  /// Block until the running search is over and take its result.
  void wait();

  Pose map_from_odom() const {return map_from_odom_;}
  size_t keyframes() const {return keyframes_.size();}
  const PoseGraph & graph() const {return graph_;}
  const Pose & keyframe_odom_pose(int index) const {return keyframes_[index].odom_from_body;}
  double keyframe_stamp(int index) const {return keyframes_[index].stamp;}
  int closures_accepted() const {return accepted_.load();}
  int closures_rejected() const {return rejected_.load();}
  int closures_from_landmarks() const {return from_landmarks_.load();}
  int segments() const {return segment_ + 1;}
  int landmark_trials() const {return landmark_trials_;}
  int landmark_matches() const {return landmark_matches_;}
  const Rocks & keyframe_rocks(int index) const {return keyframes_[index].rocks;}
  const ClosureAttempt & last_attempt() const {return last_attempt_;}
  /// Counts every change of the keyframe poses (a solve that moved them).
  uint64_t revision() const {return revision_.load();}
  bool full() const {return keyframes_.size() >= config_.max_keyframes;}
  size_t stored_points() const {return stored_points_.load();}
  int stored_clouds() const {return stored_clouds_.load();}
  double last_solve_ms() const {return last_solve_ms_.load();}

private:
  struct Keyframe
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double stamp{0.0};
    Pose odom_from_body{Pose::Identity()};
    double path{0.0};               ///< distance travelled up to this keyframe, m
    int segment{0};                 ///< which run of the odometry it belongs to
    int gravity{-1};                ///< its gravity constraint in the graph
    std::vector<float> cloud;       ///< body frame
    Rocks rocks;                    ///< body frame
  };

  enum : int {kIdle = 0, kRunning = 1, kDone = 2};

  void accumulate(const Pose & odom_from_body, const float * points, size_t count);
  void create_keyframe(
    double stamp, const Pose & odom_from_body, const Vector3 & up_in_body, double up_sigma);
  /// What follows a new keyframe: look for a closure, solve when due, drop a covered cloud.
  /// This is the part that runs on the worker thread.
  void optimise(int index);
  ClosureAttempt verify(int older, int newer, const Pose & guess);
  void work();
  /// Take the result of a finished search (the calling thread owns `map_from_odom_`).
  void collect();
  int find_candidate(int newer) const;
  /// Match the rocks around keyframe `newer` against older ones; on success fills the older
  /// keyframe to close on and the first guess (older <- newer).
  bool find_by_landmarks(int newer, int * older, Pose * guess, int * inliers) const;
  /// Clouds of keyframes [first, last] in the frame of keyframe `reference`.
  void submap(int first, int last, int reference, std::vector<float> * out) const;
  void solve();
  void refresh_correction();
  void drop_covered_cloud(int index);
  /// Give every keyframe of the current run the odometry's latest knowledge of up.
  void refresh_gravity();

  MapperConfig config_;
  PoseGraph graph_;
  Registration registration_;
  std::vector<Keyframe, Eigen::aligned_allocator<Keyframe>> keyframes_;
  Pose map_from_odom_{Pose::Identity()};
  Pose last_pose_{Pose::Identity()};
  bool have_last_pose_{false};
  double path_{0.0};
  int sweeps_since_keyframe_{0};
  int keyframes_since_attempt_{1000};
  int keyframes_since_solve_{0};
  std::vector<float> pending_;        ///< points gathered for the next keyframe, odom frame
  std::vector<int64_t> pending_cells_;
  ClosureAttempt last_attempt_;
  std::atomic<int> accepted_{0};
  std::atomic<int> rejected_{0};
  std::atomic<int> from_landmarks_{0};
  int segment_{0};
  int segment_start_{0};              ///< first keyframe of the current run
  Vector3 up_in_odom_{Vector3::UnitZ()};       ///< latest, from the odometry
  Vector3 up_in_odom_used_{Vector3::UnitZ()};  ///< what the gravity constraints hold
  double up_sigma_{0.003};
  int tied_segment_{0};   ///< the latest run that a closure has tied to an older one
  bool reset_pending_{false};
  Pose map_pose_at_reset_{Pose::Identity()};   ///< where the map had the rover when it restarted
  mutable int landmark_trials_{0};
  mutable int landmark_matches_{0};
  std::atomic<uint64_t> revision_{0};
  std::atomic<size_t> stored_points_{0};
  std::atomic<int> stored_clouds_{0};
  int keyframes_since_closure_{1 << 20};
  std::atomic<double> last_solve_ms_{0.0};

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::condition_variable finished_;
  int job_{-1};           ///< keyframe to optimise, under `mutex_`
  bool stop_{false};      ///< under `mutex_`
  std::atomic<int> state_{kIdle};
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__MAPPER_HPP_
