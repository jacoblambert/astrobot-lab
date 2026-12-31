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

#ifndef ASTROBOT_LIO__ESTIMATOR_HPP_
#define ASTROBOT_LIO__ESTIMATOR_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "astrobot_lio/imu.hpp"
#include "astrobot_lio/mapper.hpp"
#include "astrobot_lio/odometry.hpp"
#include "astrobot_lio/pose_graph.hpp"

namespace astrobot_lio
{

struct EstimatorConfig
{
  OdometryConfig odometry;
  MapperConfig mapper;
  /// Sweeps in a row that the odometry could not use before the estimator is reported lost,
  /// and before the odometry is restarted (it then needs the rover standing still).
  int lost_after_sweeps{5};
  int restart_after_sweeps{20};
  /// A restart starts from the previous accelerometer bias when it was known this well, m/s^2.
  double handover_bias_sigma{0.01};
  /// A keyframe is reported again when its pose in the map moved by more than these.
  double report_translation{0.002};   ///< m
  double report_rotation{0.0005};     ///< rad
};

enum class Health : uint8_t
{
  INITIALIZING = 0,
  TRACKING = 1,
  DEGENERATE = 2,
  LOST = 3
};

struct KeyframeUpdate
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  uint64_t id{0};
  double stamp{0.0};
  Pose map_from_base{Pose::Identity()};
};

/// What one sweep produced: everything the node publishes.
struct EstimatorOutput
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  SweepResult sweep;
  Health health{Health::INITIALIZING};
  /// Counts the runs of the odometry: the odometry frame of one epoch is unrelated to that of
  /// another. The map, its frame and the keyframe ids go on across epochs.
  uint64_t epoch{1};
  bool restarted{false};       ///< this sweep made the odometry restart (no pose with it)
  bool has_pose{false};        ///< the fields below are set
  bool registered{false};      ///< the sweep was matched: points and keyframe fields are set
  uint64_t sweep_id{0};        ///< strictly increasing within an epoch, registered sweeps only
  uint64_t keyframe_id{0};
  bool is_keyframe{false};
  Pose odom_from_base{Pose::Identity()};
  Pose keyframe_from_base{Pose::Identity()};
  Vector3 up_in_base{Vector3::UnitZ()};
  const std::vector<float> * points{nullptr};   ///< base frame at the end of the sweep
  Pose map_from_odom{Pose::Identity()};
  /// Keyframes that are new or moved since the last report. `revision` counts the reports
  /// that had any; `correction` is set when a loop closure caused this one.
  uint64_t revision{0};
  bool revised{false};
  bool correction{false};
  const std::vector<KeyframeUpdate, Eigen::aligned_allocator<KeyframeUpdate>> * changed{nullptr};
  double distance_since_anchor{0.0};   ///< m since the last accepted closure (or the start)
  double time_since_anchor{0.0};       ///< s
  Eigen::Matrix<double, 6, 1> sigma{Eigen::Matrix<double, 6, 1>::Zero()};  ///< x y z, r p y
};

/// The whole estimator: LiDAR-inertial odometry, the back end, and the rules between them
/// (health, restart, what to report). No ROS.
class Estimator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit Estimator(const EstimatorConfig & config);

  bool add_imu(const ImuMeasurement & imu) {return odometry_->add_imu(imu);}
  void add_speed(double t, double forward, double sigma) {odometry_->add_speed(t, forward, sigma);}
  /// Points in the LiDAR frame with their time offsets from `t_start`, as for the odometry.
  const EstimatorOutput & add_sweep(
    double t_start, double t_end, const float * xyz, const float * offsets, size_t count);

  const Odometry & odometry() const {return *odometry_;}
  const Mapper & mapper() const {return mapper_;}
  uint64_t epoch() const {return output_.epoch;}
  /// With the back end on its own thread: block until it has nothing left to do.
  void wait_for_back_end() {mapper_.wait();}

private:
  void report_keyframes();

  EstimatorConfig config_;
  std::unique_ptr<Odometry> odometry_;
  Mapper mapper_;
  EstimatorOutput output_;
  std::vector<float> points_;
  std::vector<float> sweep_points_;   ///< the terrain's sweep, base frame
  std::vector<KeyframeUpdate, Eigen::aligned_allocator<KeyframeUpdate>> changed_;
  std::vector<Pose, Eigen::aligned_allocator<Pose>> reported_;
  uint64_t next_sweep_id_{1};
  uint64_t revision_{0};
  uint64_t mapper_revision_{0};
  int closures_reported_{0};
  int closures_seen_{0};
  int bad_sweeps_{0};
  bool tracking_{false};   ///< this run of the odometry has tracked a sweep
  bool have_anchor_pose_{false};
  Vector3 last_position_{Vector3::Zero()};
  double anchor_time_{0.0};
  bool anchor_time_set_{false};
  double distance_since_anchor_{0.0};
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__ESTIMATOR_HPP_
