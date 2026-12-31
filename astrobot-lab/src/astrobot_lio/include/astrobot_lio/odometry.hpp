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

#ifndef ASTROBOT_LIO__ODOMETRY_HPP_
#define ASTROBOT_LIO__ODOMETRY_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "astrobot_lio/imu.hpp"
#include "astrobot_lio/state.hpp"
#include "astrobot_lio/voxel_map.hpp"

namespace astrobot_lio
{

struct OdometryConfig
{
  /// Magnitude of gravity, m/s^2. No default: it must be set (1.62 on the Moon).
  double gravity{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Isometry3d base_from_imu{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_from_lidar{Eigen::Isometry3d::Identity()};
  ImuNoise imu_noise;

  /// Initialisation needs this long at rest, s.
  double init_duration{1.0};
  /// At rest means: gyro and accelerometer scatter below these (1 sigma per axis).
  double init_gyro_sigma{0.02};    ///< rad/s
  double init_accel_sigma{0.2};    ///< m/s^2
  /// Prior on the accelerometer bias, and on how far from level it leaves the first attitude.
  double init_accel_bias_sigma{0.05};  ///< m/s^2
  /// Smallest uncertainty given to the gyro bias measured at rest, rad/s.
  double init_gyro_bias_floor{5e-5};
  /// The accelerometer bias to start from (a restart hands over what was learnt before).
  Vector3 init_accel_bias{Vector3::Zero()};
  double init_tilt_sigma{0.03};        ///< rad

  double min_range{0.8};           ///< m; nearer returns are dropped (rover body)
  double max_range{60.0};          ///< m
  double downsample{0.25};         ///< m; one point per cell of this size is matched
  double map_downsample{0.10};     ///< m; one point per cell of this size is added to the map
  /// m; the sweep handed to the terrain: one point per cell of this size, within sweep_range
  /// of the sensor. 0: the map's points (map_downsample, every range).
  double sweep_downsample{0.0};
  double sweep_range{10.0};        ///< m
  int max_iterations{5};
  double point_sigma{0.03};        ///< m; standard deviation given to a point-to-plane residual
  double max_neighbour_distance{0.5};   ///< m; not above the map voxel size
  double max_plane_thickness{0.03};     ///< m; RMS of the neighbours off their plane
  double min_plane_extent{0.04};        ///< m; RMS spread along the plane's second axis
  double max_residual{0.25};       ///< m; larger point-to-plane distances are not matched
  int min_matches{50};             ///< fewer matches: the sweep does not update the state
  double max_imu_gap{0.05};        ///< s; a larger gap in the IMU stream is a fault

  /// The rover does not slide sideways nor leave the ground: the lateral and vertical velocity
  /// of the base origin, in the base frame, are held near zero with this standard deviation,
  /// m/s. Zero or less turns the constraint off.
  double nonholonomic_sigma{0.03};
  /// Forward speed the rover cannot exceed, m/s; the estimate is held inside it. Zero: no bound.
  double max_speed{0.0};
  /// A speed hint (`add_speed`) older than this at the end of a sweep is not used, s.
  double speed_hint_timeout{0.3};

  /// A direction of the scan match is degenerate when its information (the sum over the
  /// matched points of the squared projection of their normals; with lever arms in m^2 for
  /// rotations) is below these: it is reported, and takes nothing from the scan. Measured on
  /// synthetic ground: a bare plane gives 0.1 to 0.3 and 0.5 to 2; gently rolling bare ground
  /// 0.4 to 1.5 and 70 to 230; a rock field 15 to 50 and 500 and more.
  double min_translation_information{3.0};
  double min_rotation_information{30.0};

  /// Outlier gate: a scan match that moves the IMU prediction by more than `gate_sigmas` times
  /// its uncertainty plus these margins is refused, once; the uncertainty is then widened so
  /// that a disagreement which persists is accepted.
  double gate_sigmas{5.0};
  double gate_translation{0.05};   ///< m
  double gate_rotation{0.02};      ///< rad
  VoxelMapConfig map;
  /// The map is trimmed each time the rover has moved this far, m.
  double trim_distance{5.0};
};

enum class SweepStatus : uint8_t
{
  INITIALIZING,   ///< not enough stationary IMU data yet
  FIRST,          ///< first sweep: it only seeds the map
  TRACKED,        ///< state updated from the sweep
  DEAD_RECKONED,  ///< too few matches: IMU prediction only
  GATED,          ///< scan match refused as an outlier: IMU prediction only
  IMU_FAULT,      ///< IMU data missing over the sweep: sweep dropped
  INVALID         ///< bad input: sweep dropped
};

struct SweepResult
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  SweepStatus status{SweepStatus::INVALID};
  double stamp{0.0};                 ///< end of the sweep, s
  Eigen::Isometry3d odom_from_base{Eigen::Isometry3d::Identity()};
  int points{0};                     ///< after range filter and downsampling
  int matched{0};
  int iterations{0};
  double residual_rms{0.0};          ///< m, of the matched points after the update
  double correction_translation{0.0};  ///< m; how far the update moved the IMU prediction
  double correction_rotation{0.0};     ///< rad
  /// Information of the scan match on the pose (rotation, position), normalised by the
  /// measurement variance: sum of J^T J over the matched points.
  Eigen::Matrix<double, 6, 6> information{Eigen::Matrix<double, 6, 6>::Zero()};
  /// Eigenvalues of the translation block of `information`, ascending, then of the rotation
  /// block, ascending.
  Eigen::Matrix<double, 6, 1> observability{Eigen::Matrix<double, 6, 1>::Zero()};
  int degenerate_translations{0};    ///< directions of translation the scan does not constrain
  int degenerate_rotations{0};
  /// The least constrained direction of translation, unit vector in the odometry frame.
  Vector3 weakest_translation{Vector3::Zero()};
  bool degenerate() const {return degenerate_translations + degenerate_rotations > 0;}
  bool speed_hint_used{false};
  double update_ms{0.0};
};

/// LiDAR-inertial odometry: an iterated error-state Kalman filter on IMU propagation and
/// point-to-plane residuals against a local voxel map (the FAST-LIO2 formulation).
///
/// The odometry frame is fixed at initialisation: z up along gravity, origin and zero yaw at the
/// base. All memory is allocated in the constructor.
class Odometry
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit Odometry(const OdometryConfig & config);

  /// IMU measurements, in time order. Out-of-order or repeated stamps are dropped (false).
  bool add_imu(const ImuMeasurement & imu);

  /// One LiDAR sweep: `count` points in the sensor frame, `xyz` = x0 y0 z0 x1 ..., and for each
  /// the time of its measurement in seconds after `t_start` (`offsets` may be null: no
  /// deskewing). The IMU stream should already cover the sweep.
  SweepResult add_sweep(
    double t_start, double t_end, const float * xyz, const float * offsets, size_t count);

  /// A hint of the base's forward speed, m/s, with its standard deviation: wheel odometry, or
  /// the commanded speed with a generous sigma. Optional; the latest one is used.
  void add_speed(double t, double forward, double sigma);

  bool initialized() const {return initialized_;}
  const State & state() const {return state_;}
  const Covariance & covariance() const {return covariance_;}
  double time() const {return time_;}
  Eigen::Isometry3d odom_from_base() const;
  /// Unit vector pointing up (against gravity) in the base frame.
  Vector3 up_in_base() const;
  const VoxelMap & map() const {return map_;}
  /// The points of the last sweep, deskewed, in the IMU frame at the end of the sweep
  /// (x0 y0 z0 ...), at the map downsampling resolution.
  const std::vector<float> & last_points() const {return registered_;}
  /// The same sweep for the terrain: denser and near the rover (sweep_downsample, sweep_range).
  const std::vector<float> & last_sweep() const
  {
    return config_.sweep_downsample > 0.0 ? sweep_ : registered_;
  }
  size_t dropped_imu() const {return dropped_imu_;}

private:
  struct Knot
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double t{0.0};
    State state;
    Vector3 gyro{Vector3::Zero()};   ///< measurement used from this knot on
    Vector3 accel{Vector3::Zero()};
  };

  bool try_initialize();
  /// Propagate state and covariance to `t`, recording knots for deskewing. False on an IMU gap.
  bool propagate_to(double t);
  void step(const Vector3 & gyro, const Vector3 & accel, double dt);
  State state_at(double t, size_t * hint) const;
  /// Voxel-grid downsample of `cloud_` into `out` (centroid per cell).
  /// Points farther than `range` from the IMU are left out.
  void downsample(
    double cell, std::vector<float> * out,
    double range = std::numeric_limits<double>::infinity());
  int update(SweepResult * result);
  /// Kalman update with one scalar measurement: `row` * error = `innovation`.
  void scalar_update(
    const Eigen::Matrix<double, 1, kStateDim> & row, double innovation,
    double sigma);
  void update_velocity(double t, SweepResult * result);

  OdometryConfig config_;
  Matrix3 imu_from_lidar_rotation_;
  Vector3 imu_from_lidar_translation_;
  bool initialized_{false};
  State state_;
  Covariance covariance_;
  double time_{0.0};
  Vector3 last_trim_{Vector3::Zero()};
  VoxelMap map_;

  // IMU ring buffer.
  std::vector<ImuMeasurement, Eigen::aligned_allocator<ImuMeasurement>> imu_;
  size_t imu_head_{0};
  size_t imu_count_{0};
  double last_imu_time_{-std::numeric_limits<double>::infinity()};
  ImuMeasurement last_used_;
  double speed_time_{-std::numeric_limits<double>::infinity()};
  double speed_{0.0};
  double speed_sigma_{0.0};
  int gated_in_a_row_{0};
  bool have_last_used_{false};
  size_t dropped_imu_{0};

  std::vector<Knot, Eigen::aligned_allocator<Knot>> knots_;
  size_t knot_count_{0};

  // Scratch, sized once.
  std::vector<float> cloud_;        ///< deskewed sweep in the end-of-sweep IMU frame
  std::vector<float> matched_;      ///< downsampled for matching
  std::vector<float> registered_;   ///< downsampled for the map
  std::vector<float> sweep_;        ///< downsampled for the terrain
  std::vector<int64_t> cell_keys_;
  std::vector<float> cell_sums_;
  std::vector<uint32_t> cell_used_;
  size_t max_points_;
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__ODOMETRY_HPP_
