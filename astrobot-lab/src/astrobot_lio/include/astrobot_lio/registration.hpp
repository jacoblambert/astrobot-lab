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

#ifndef ASTROBOT_LIO__REGISTRATION_HPP_
#define ASTROBOT_LIO__REGISTRATION_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <vector>

#include "astrobot_lio/pose_graph.hpp"
#include "astrobot_lio/voxel_map.hpp"

namespace astrobot_lio
{

struct RegistrationConfig
{
  double voxel_size{1.0};            ///< m; also the widest matching distance
  int points_per_voxel{40};
  double min_spacing{0.05};
  size_t capacity{1u << 14};         ///< voxels of the target
  /// Matching distance at the first and at the last stage, m. It shrinks geometrically
  /// between them, so a coarse first guess is pulled in before the fit is refined.
  double first_distance{1.0};
  double last_distance{0.25};
  int stages{4};
  int iterations_per_stage{8};
  double max_plane_thickness{0.04};  ///< m
  double min_plane_extent{0.05};     ///< m
  int min_matches{200};
  /// At most this many source points are used (every n-th): the cost of a fit is bounded.
  int max_source_points{6000};
};

struct RegistrationResult
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool converged{false};
  Pose target_from_source{Pose::Identity()};
  int source_points{0};               ///< used, after thinning
  int matched{0};                    ///< at the last stage
  double inlier_ratio{0.0};          ///< matched / source points
  /// Of the source points that land on a surface of the target, the fraction that sit off it
  /// (beyond the last matching distance): rocks of one cloud hanging over ground of the other.
  /// Ground fits ground anywhere, so the inlier ratio alone cannot tell two places apart.
  double outlier_ratio{0.0};
  double rms{0.0};                   ///< m, point-to-plane, of the matched points
  /// m, thickness of the target's own surfaces under the matched points (RMS of the smallest
  /// spread of each neighbourhood): the noise and roughness the target carries, which the fit
  /// cannot beat. It grows with the sensor's noise, like `rms` does.
  double surface_rms{0.0};
  /// Information of the fit on the pose, in the convention of `pose_error` (rotation, then
  /// translation in the source frame), normalised by the measurement variance.
  Matrix6 information{Matrix6::Zero()};
  /// Eigenvalues of its translation block, ascending, then of its rotation block, each divided
  /// by the number of matched points: the mean squared projection of the surface normals (and
  /// lever arms, m^2). Measured: rocks in view give 5e-3 and 0.2 in the weakest direction;
  /// bare ground 3e-4 and 1e-3.
  Vector6 observability{Vector6::Zero()};
};

/// Point-to-plane alignment of a source cloud on a target cloud, coarse to fine. Used to verify
/// loop closures: the target is a submap, the source the current keyframes.
class Registration
{
public:
  explicit Registration(const RegistrationConfig & config = RegistrationConfig());

  /// Replace the target: `count` points, x0 y0 z0 x1 ...
  void set_target(const float * xyz, size_t count);
  size_t target_points() const {return target_.points();}

  RegistrationResult align(const float * source, size_t count, const Pose & initial) const;

private:
  RegistrationConfig config_;
  VoxelMap target_;
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__REGISTRATION_HPP_
