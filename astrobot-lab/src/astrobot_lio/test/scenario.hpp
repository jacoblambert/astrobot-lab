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

#ifndef SCENARIO_HPP_
#define SCENARIO_HPP_

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "astrobot_lio/mapper.hpp"
#include "astrobot_lio/odometry.hpp"
#include "astrobot_sim_lite/rng.hpp"
#include "astrobot_sim_lite/sensors.hpp"

namespace scenario
{

/// The simulated rover's sensor mounting (config/robot.yaml of the 0.1 stack).
inline Eigen::Isometry3d base_from_imu()
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation() = Eigen::Vector3d(0.264, 0.0173, 0.2625);
  return t;
}

struct Scenario
{
  std::string name;
  astrobot_sim_lite::WorldConfig world;
  double x{30.0};
  double y{30.0};
  double yaw{0.0};
  std::vector<astrobot_sim_lite::Segment> segments;
  astrobot_sim_lite::MotionLimits limits;
  astrobot_sim_lite::ImuConfig imu;
  astrobot_sim_lite::LidarConfig lidar;
  astrobot_lio::OdometryConfig odometry;
  /// Between these times the sensor loses the left half of its field of view.
  double blind_from{-1.0};
  double blind_to{-1.0};
  /// Forward speed hint given to the estimator: none by default. The hint is the true speed
  /// times (1 + slip) plus noise, with `speed_sigma` declared.
  bool speed_hint{false};
  double speed_slip{0.03};
  double speed_noise{0.005};
  double speed_sigma{0.02};
  /// Hand the estimator every point with the time of the sweep's end, as a driver without
  /// per-point times would: the sweep is then not motion-compensated.
  bool drop_point_times{false};
  /// At this sweep index the cloud is shifted by `corrupt_shift` (one bad sweep).
  int corrupt_sweep{-1};
  /// Run the back end too (keyframes, pose graph, loop closure) and score the map frame.
  bool mapping{false};
  astrobot_lio::MapperConfig mapper;
  /// Called once at the end with the mapper and the truth (odom frame, levelled) of a base
  /// pose at a time, for tests that probe the back end.
  std::function<void(astrobot_lio::Mapper &,
    const std::function<Eigen::Isometry3d(double)> &)> at_end;
  Eigen::Vector3d corrupt_shift{0.0, 0.0, 0.2};

  Scenario()
  {
    imu.base_from_imu = base_from_imu();
    imu.gyro_noise = 1e-3;
    imu.accel_noise = 1e-2;
    imu.gyro_bias = Eigen::Vector3d(2e-3, -1e-3, 1.5e-3);
    imu.accel_bias = Eigen::Vector3d(0.02, -0.01, 0.015);
    imu.gyro_bias_walk = 1e-5;
    imu.accel_bias_walk = 1e-4;
    lidar.range_noise = 0.01;
    lidar.column_stride = 4;
    odometry.gravity = astrobot_sim_lite::kLunarGravity;
    odometry.base_from_imu = imu.base_from_imu;
    odometry.base_from_lidar = lidar.base_from_lidar;
    odometry.max_speed = 0.25;   // the rover's limit is 0.18 m/s
  }
};

struct Outcome
{
  double distance{0.0};
  double final_error{0.0};       ///< m, position, in the levelled frame
  double final_raw_error{0.0};   ///< m, position, in the odometry frame as initialised
  double max_error{0.0};         ///< m, position, over the run
  /// m, horizontal position, over the run. The vertical error has a transient of its own: until
  /// the first turn the frame is only as level as the accelerometer bias allows.
  double max_horizontal_error{0.0};
  double rms_error{0.0};         ///< m, position
  double final_yaw_error{0.0};   ///< rad
  double max_tilt_error{0.0};    ///< rad, error of the up direction, after the first metre
  double final_tilt_error{0.0};  ///< rad
  double max_tilt_error_all{0.0};  ///< rad, over the whole run (first metre included)
  double final_height_error{0.0};  ///< m
  int sweeps{0};
  int tracked{0};
  int dead_reckoned{0};
  int gated{0};
  int degenerate{0};             ///< sweeps reported degenerate
  int faults{0};
  double mean_ms{0.0};
  double max_ms{0.0};
  double mean_matched{0.0};
  size_t map_voxels{0};
  size_t map_refused{0};
  // Back end (when `mapping`): errors of the base position in the map frame.
  int keyframes{0};
  int closures_accepted{0};
  int closures_rejected{0};
  int closures_from_landmarks{0};
  double map_final_error{0.0};   ///< m, live estimate at the end of the run
  double map_max_error{0.0};     ///< m, live estimate, over the run
  double ate_rms{0.0};           ///< m, keyframes after the last solve
  double ate_max{0.0};
  double solve_ms{0.0};
  size_t stored_points{0};
  size_t most_stored_points{0};
  int stored_clouds{0};
  double max_solve_ms{0.0};

  void print_map(const std::string & name) const
  {
    std::printf(
      "[map] %-28s keyframes %d  closures %d accepted (%d by landmarks) %d rejected  "
      "live error: final %.3f m max %.3f m  keyframe ATE rms %.3f max %.3f  solve %.1f ms  "
      "stored points %zu (most %zu) in %d clouds\n",
      name.c_str(), keyframes, closures_accepted, closures_from_landmarks, closures_rejected,
      map_final_error, map_max_error, ate_rms, ate_max, max_solve_ms, stored_points,
      most_stored_points, stored_clouds);
  }

  double drift_percent() const {return distance > 0.0 ? 100.0 * final_error / distance : 0.0;}
  void print(const std::string & name) const
  {
    std::printf(
      "[scenario] %-28s dist %6.1f m  final %.3f m (%.2f %%, raw %.3f)  max %.3f (xy %.3f)"
      "  rms %.3f  yaw %.2f deg"
      "  tilt %.2f/%.2f deg  dz %.3f  sweeps %d tracked %d dr %d gated %d degen %d"
      "  matched %.0f  ms %.1f/%.1f  voxels %zu\n",
      name.c_str(), distance, final_error, drift_percent(), final_raw_error, max_error,
      max_horizontal_error, rms_error,
      final_yaw_error * 180.0 / M_PI, final_tilt_error * 180.0 / M_PI,
      max_tilt_error * 180.0 / M_PI, final_height_error, sweeps,
      tracked, dead_reckoned, gated, degenerate, mean_matched, mean_ms, max_ms, map_voxels);
  }
};

/// Called after every sweep; may be empty.
using Observer = void (*)(
  const astrobot_lio::Odometry &, const astrobot_lio::SweepResult &,
  const Eigen::Isometry3d & truth_odom_from_base, void * context);

inline Outcome run(const Scenario & s, Observer observer = nullptr, void * context = nullptr)
{
  using astrobot_sim_lite::Lidar;
  const astrobot_sim_lite::World world(s.world);
  const astrobot_sim_lite::Trajectory trajectory(
    world, astrobot_sim_lite::plan_path(s.x, s.y, s.yaw, s.segments, s.limits));
  const auto imu = astrobot_sim_lite::simulate_imu(trajectory, s.imu);
  const Lidar lidar(s.lidar);
  // Development knobs: override estimator parameters from the environment to explore tuning.
  astrobot_lio::OdometryConfig config = s.odometry;
  const auto knob = [](const char * name, double * value) {
    if (const char * text = std::getenv(name)) {*value = std::atof(text);}
  };
  knob("LIO_POINT_SIGMA", &config.point_sigma);
  knob("LIO_GYRO_NOISE", &config.imu_noise.gyro);
  knob("LIO_ACCEL_NOISE", &config.imu_noise.accel);
  knob("LIO_GYRO_BIAS_WALK", &config.imu_noise.gyro_bias);
  knob("LIO_ACCEL_BIAS_WALK", &config.imu_noise.accel_bias);
  knob("LIO_MAX_RESIDUAL", &config.max_residual);
  knob("LIO_PLANE_THICKNESS", &config.max_plane_thickness);
  knob("LIO_PLANE_EXTENT", &config.min_plane_extent);
  knob("LIO_DOWNSAMPLE", &config.downsample);
  knob("LIO_MAP_DOWNSAMPLE", &config.map_downsample);
  knob("LIO_NEIGHBOUR", &config.max_neighbour_distance);
  knob("LIO_MAX_RANGE", &config.max_range);
  astrobot_lio::Odometry odometry(config);
  astrobot_lio::Mapper mapper(s.mapper);

  // Truth in the odometry frame: origin at the first base pose, z up, zero yaw.
  const Eigen::Isometry3d start = trajectory.sample(0);
  Eigen::Matrix3d tilt;
  astrobot_lio::attitude_from_gravity(
    start.linear().transpose() * Eigen::Vector3d::UnitZ(), 1.0, &tilt);
  Eigen::Isometry3d odom_from_world = Eigen::Isometry3d::Identity();
  odom_from_world.linear() = tilt * start.linear().transpose();
  odom_from_world.translation() = -(odom_from_world.linear() * start.translation());

  Outcome out;
  astrobot_sim_lite::Rng hint_rng(s.imu.seed + 77);
  const bool trace = std::getenv("SCENARIO_TRACE") != nullptr;
  size_t next_imu = 0;
  double sum2 = 0.0, sum_ms = 0.0, sum_matched = 0.0;
  int scored = 0;
  const int sweeps = lidar.sweeps(trajectory);
  for (int k = 0; k < sweeps; ++k) {
    astrobot_sim_lite::Sweep sweep = lidar.sweep(world, trajectory, k);
    if (sweep.t_start >= s.blind_from && sweep.t_start < s.blind_to) {
      size_t kept = 0;
      for (size_t i = 0; i < sweep.size(); ++i) {
        if (sweep.xyz[3 * i + 1] > 0.0f) {continue;}
        for (int c = 0; c < 3; ++c) {
          sweep.xyz[3 * kept + c] = sweep.xyz[3 * i + c];
        }
        sweep.offset[kept] = sweep.offset[i];
        sweep.ring[kept] = sweep.ring[i];
        ++kept;
      }
      sweep.xyz.resize(3 * kept);
      sweep.offset.resize(kept);
      sweep.ring.resize(kept);
    }
    while (next_imu < imu.size() && imu[next_imu].t <= sweep.t_end + 1e-9) {
      astrobot_lio::ImuMeasurement m;
      m.t = imu[next_imu].t;
      m.gyro = imu[next_imu].gyro;
      m.accel = imu[next_imu].accel;
      odometry.add_imu(m);
      ++next_imu;
    }
    if (s.drop_point_times) {
      std::fill(
        sweep.offset.begin(), sweep.offset.end(), static_cast<float>(sweep.t_end - sweep.t_start));
    }
    if (k == s.corrupt_sweep) {
      for (size_t i = 0; i < sweep.size(); ++i) {
        for (int c = 0; c < 3; ++c) {
          sweep.xyz[3 * i + c] += static_cast<float>(s.corrupt_shift[c]);
        }
      }
    }
    if (s.speed_hint) {
      const double h = 0.02;
      const double speed = (trajectory.distance(sweep.t_end) -
        trajectory.distance(std::max(0.0, sweep.t_end - h))) / h;
      odometry.add_speed(
        sweep.t_end, speed * (1.0 + s.speed_slip) + s.speed_noise * hint_rng.normal(),
        s.speed_sigma);
    }
    const astrobot_lio::SweepResult result = odometry.add_sweep(
      sweep.t_start, sweep.t_end, sweep.xyz.data(), sweep.offset.data(), sweep.size());
    ++out.sweeps;
    using astrobot_lio::SweepStatus;
    if (result.status == SweepStatus::INITIALIZING) {continue;}
    if (result.status == SweepStatus::IMU_FAULT || result.status == SweepStatus::INVALID) {
      ++out.faults;
      continue;
    }
    out.tracked += result.status == SweepStatus::TRACKED ? 1 : 0;
    out.dead_reckoned += result.status == SweepStatus::DEAD_RECKONED ? 1 : 0;
    out.gated += result.status == SweepStatus::GATED ? 1 : 0;
    out.degenerate += result.degenerate() ? 1 : 0;
    const Eigen::Isometry3d truth = odom_from_world * trajectory.pose(sweep.t_end);
    // The odometry frame is only as level as the first accelerometer reading; the estimator
    // knows by how much (its gravity state), and the map frame is levelled with it downstream.
    // Score in the levelled frame, and keep the raw error for reference.
    Eigen::Isometry3d estimate = result.odom_from_base;
    out.final_raw_error = (estimate.translation() - truth.translation()).norm();
    const Eigen::Matrix3d level_from_odom = odometry.state().level.transpose();
    estimate = Eigen::Isometry3d(level_from_odom) * estimate;
    const Eigen::Isometry3d error = truth.inverse() * estimate;
    const double position = (estimate.translation() - truth.translation()).norm();
    out.final_error = position;
    out.max_error = std::max(out.max_error, position);
    out.max_horizontal_error = std::max(
      out.max_horizontal_error, (estimate.translation() - truth.translation()).head<2>().norm());
    out.final_height_error = estimate.translation().z() - truth.translation().z();
    sum2 += position * position;
    ++scored;
    const Eigen::Matrix3d r = error.linear();
    out.final_yaw_error = std::atan2(r(1, 0), r(0, 0));
    // Tilt error: angle between the estimated and the true up direction in the base frame.
    const Eigen::Vector3d up_est = odometry.up_in_base();
    const Eigen::Vector3d up_true = truth.linear().transpose().col(2);
    out.final_tilt_error = std::acos(std::min(1.0, up_est.dot(up_true)));
    if (trajectory.distance(sweep.t_end) > 1.0) {
      out.max_tilt_error = std::max(out.max_tilt_error, out.final_tilt_error);
    }
    out.max_tilt_error_all = std::max(out.max_tilt_error_all, out.final_tilt_error);
    if (trace && scored % 50 == 0) {
      const Eigen::Vector3d ba = odometry.state().accel_bias - s.imu.accel_bias;
      const Eigen::Vector3d bg = odometry.state().gyro_bias - s.imu.gyro_bias;
      const Eigen::Vector3d tilt = odometry.state().level.col(2);
      std::printf(
        "[trace] t %6.1f d %5.1f  err %.3f raw %.3f  yaw %+.3f deg  up-err %.2f deg  "
        "level (%+.4f %+.4f)  ba-err (%+.3f %+.3f %+.3f)  bg-err %.1e  match %d rms %.3f "
        "corr %.4f\n",
        sweep.t_end, trajectory.distance(sweep.t_end), position, out.final_raw_error,
        out.final_yaw_error * 180.0 / M_PI,
        std::acos(std::min(1.0, up_est.dot(up_true))) * 180.0 / M_PI, tilt.x(), tilt.y(),
        ba.x(), ba.y(), ba.z(), bg.norm(), result.matched, result.residual_rms,
        result.correction_translation);
    }
    if (trace && scored % 50 == 0) {
      const auto & o = result.observability;
      std::printf(
        "[obs] t %6.1f  translation %8.1f %8.1f %8.1f  rotation %8.1f %8.1f %8.1f  weakest "
        "(%+.2f %+.2f %+.2f)\n", sweep.t_end, o[0], o[1], o[2], o[3], o[4], o[5],
        result.weakest_translation.x(), result.weakest_translation.y(),
        result.weakest_translation.z());
    }
    if (s.mapping && (result.status == SweepStatus::TRACKED ||
      result.status == SweepStatus::FIRST))
    {
      astrobot_lio::Pose odom_from_imu = astrobot_lio::Pose::Identity();
      odom_from_imu.linear() = odometry.state().rotation;
      odom_from_imu.translation() = odometry.state().position;
      const auto & p = odometry.covariance();
      const double up_sigma = std::sqrt(
        p(astrobot_lio::kGrav, astrobot_lio::kGrav) +
        p(astrobot_lio::kGrav + 1, astrobot_lio::kGrav + 1));
      const std::vector<float> & points = odometry.last_points();
      mapper.add_sweep(
        sweep.t_end, odom_from_imu, odometry.state().rotation.transpose() * odometry.state().up(),
        up_sigma, points.data(), points.size() / 3);
      const Eigen::Isometry3d map_from_base =
        mapper.map_from_odom() * odom_from_imu * s.odometry.base_from_imu.inverse();
      out.map_final_error = (map_from_base.translation() - truth.translation()).norm();
      out.map_max_error = std::max(out.map_max_error, out.map_final_error);
      out.most_stored_points = std::max(out.most_stored_points, mapper.stored_points());
      out.max_solve_ms = std::max(out.max_solve_ms, mapper.last_solve_ms());
    }
    sum_ms += result.update_ms;
    out.max_ms = std::max(out.max_ms, result.update_ms);
    sum_matched += result.matched;
    if (observer != nullptr) {observer(odometry, result, truth, context);}
  }
  out.distance = trajectory.distance(trajectory.duration());
  out.rms_error = scored > 0 ? std::sqrt(sum2 / scored) : 0.0;
  out.mean_ms = scored > 0 ? sum_ms / scored : 0.0;
  out.mean_matched = scored > 0 ? sum_matched / scored : 0.0;
  out.map_voxels = odometry.map().voxels();
  out.map_refused = odometry.map().refused_full();
  if (s.mapping) {
    const std::function<Eigen::Isometry3d(double)> truth_at = [&](double t) {
      return Eigen::Isometry3d(odom_from_world * trajectory.pose(t));
    };
    if (s.at_end) {s.at_end(mapper, truth_at);}
    out.keyframes = static_cast<int>(mapper.keyframes());
    out.closures_accepted = mapper.closures_accepted();
    out.closures_rejected = mapper.closures_rejected();
    out.closures_from_landmarks = mapper.closures_from_landmarks();
    out.solve_ms = mapper.last_solve_ms();
    out.stored_points = mapper.stored_points();
    out.stored_clouds = mapper.stored_clouds();
    double sum = 0.0;
    for (int i = 0; i < out.keyframes; ++i) {
      const Eigen::Isometry3d estimate =
        mapper.graph().pose(i) * s.odometry.base_from_imu.inverse();
      const double error =
        (estimate.translation() - truth_at(mapper.keyframe_stamp(i)).translation()).norm();
      sum += error * error;
      out.ate_max = std::max(out.ate_max, error);
    }
    out.ate_rms = out.keyframes > 0 ? std::sqrt(sum / out.keyframes) : 0.0;
  }
  return out;
}

/// Gently rolling ground with a rock field, clear around the start.
inline astrobot_sim_lite::WorldConfig rock_field(uint64_t seed, int rocks, double relief = 0.05)
{
  astrobot_sim_lite::WorldConfig world;
  world.size_x = 60.0;
  world.size_y = 60.0;
  world.waves.push_back({relief, 0.40, 0.13, 0.3});
  world.waves.push_back({0.6 * relief, -0.17, 0.45, 1.1});
  astrobot_sim_lite::RockFieldConfig field;
  field.seed = seed;
  field.count = rocks;
  field.keep_out.push_back(Eigen::Vector3d(30.0, 30.0, 1.5));
  world.rocks = astrobot_sim_lite::make_rock_field(world, field);
  return world;
}

/// About 10 m with every kind of motion: line, arc, turn in place, stop.
inline std::vector<astrobot_sim_lite::Segment> short_path()
{
  using astrobot_sim_lite::Segment;
  return {Segment::stop(2.0), Segment::line(2.5), Segment::arc(3.0, 2.5), Segment::turn(-1.4),
    Segment::line(2.5), Segment::stop(1.0), Segment::arc(2.0, -3.0), Segment::stop(1.0)};
}

/// About 20 m: out, around and back toward the start.
inline std::vector<astrobot_sim_lite::Segment> loop_path()
{
  using astrobot_sim_lite::Segment;
  return {Segment::stop(2.0), Segment::line(4.0), Segment::arc(5.0, 3.0), Segment::line(3.0),
    Segment::turn(1.6), Segment::line(4.0), Segment::arc(4.0, -4.0), Segment::stop(1.0)};
}

/// A closed loop: a square with rounded corners of the given side, driven anticlockwise back
/// to the start pose. Its length is about 4 * side - 1.7 * corner.
inline std::vector<astrobot_sim_lite::Segment> square_loop(
  double side, double corner = 2.0, int laps = 1, bool look_around = false)
{
  using astrobot_sim_lite::Segment;
  std::vector<Segment> segments{Segment::stop(2.0)};
  // A mission starts with a turn in place: it shows the rover its surroundings in every
  // direction and lets the odometry tell accelerometer bias from tilt.
  if (look_around) {segments.push_back(Segment::turn(2.0 * M_PI));}
  const double straight = side - 2.0 * corner;
  // Start in the middle of the first side so that home is approached along a straight.
  segments.push_back(Segment::line(0.5 * straight));
  for (int k = 0; k < 4 * laps; ++k) {
    segments.push_back(Segment::arc(0.5 * M_PI * corner, corner));
    segments.push_back(Segment::line(k < 4 * laps - 1 ? straight : 0.5 * straight));
  }
  segments.push_back(Segment::stop(2.0));
  return segments;
}

/// Remove every sensor error from a scenario.
inline void make_perfect(Scenario * s)
{
  s->imu.gyro_noise = s->imu.accel_noise = 0.0;
  s->imu.gyro_bias_walk = s->imu.accel_bias_walk = 0.0;
  s->imu.gyro_bias.setZero();
  s->imu.accel_bias.setZero();
  s->lidar.range_noise = 0.0;
  s->lidar.dropout = 0.0;
}

}  // namespace scenario

#endif  // SCENARIO_HPP_
