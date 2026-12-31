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

#ifndef ASTROBOT_LIO__POSE_GRAPH_HPP_
#define ASTROBOT_LIO__POSE_GRAPH_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <vector>

#include "astrobot_lio/so3.hpp"

namespace astrobot_lio
{

using Pose = Eigen::Isometry3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

/// Error of a pose `actual` against `expected`, in the tangent of `expected`:
/// (log(Re^T Ra), Re^T (ta - te)). Rotation first.
Vector6 pose_error(const Pose & expected, const Pose & actual);

/// A pose moved by a tangent vector (rotation, translation), both in its own frame.
Pose pose_plus(const Pose & pose, const Vector6 & delta);

struct SolveOptions
{
  int max_iterations{30};
  double relative_tolerance{1e-7};   ///< stop when the cost falls by less than this fraction
  double step_tolerance{1e-8};       ///< stop when the largest update is below this
  double initial_damping{1e-5};
};

struct SolveReport
{
  bool ok{false};            ///< the linear solves succeeded and the cost did not rise
  int iterations{0};
  double initial_cost{0.0};  ///< sum of robustified squared whitened residuals
  double final_cost{0.0};
  double solve_ms{0.0};
  size_t variables{0};       ///< scalar unknowns
};

/// A graph of keyframe poses and point landmarks, and the constraints between them, solved by
/// Levenberg-Marquardt on a sparse Cholesky factorisation.
///
/// Poses are map <- keyframe. Constraints: relative pose between two keyframes (odometry, loop
/// closure), absolute pose (the home anchor), direction of gravity seen from a keyframe (levels
/// the map), and a landmark position seen from a keyframe.
class PoseGraph
{
public:
  /// Add a keyframe; returns its index. A fixed keyframe is not moved by `solve`.
  int add_pose(const Pose & initial, bool fixed = false);
  int add_landmark(const Vector3 & initial);

  /// keyframe_a^-1 * keyframe_b measured as `measurement`. `huber` > 0 makes the constraint
  /// robust: beyond that many sigmas its pull grows linearly, not quadratically. Returns the
  /// constraint's index.
  int add_between(
    int a, int b, const Pose & measurement, const Matrix6 & information, double huber = 0.0);
  int add_prior(int pose, const Pose & measurement, const Matrix6 & information);
  /// The up direction (against gravity) measured in the keyframe's frame: map z seen from it.
  int add_gravity(int pose, const Vector3 & up_in_keyframe, double sigma);
  /// Replace the measurement of a gravity constraint (the odometry's knowledge of up improves
  /// with time, for all the keyframes of its run at once).
  void set_gravity(int constraint, const Vector3 & up_in_keyframe, double sigma);
  /// A landmark's position measured in the keyframe's frame.
  int add_observation(
    int pose, int landmark, const Vector3 & position_in_keyframe, const Matrix3 & information,
    double huber = 0.0);

  /// A disabled constraint is ignored by `solve` (a loop-closure candidate that was refused).
  void set_enabled(int constraint, bool enabled);
  bool enabled(int constraint) const {return factors_[constraint].enabled;}

  SolveReport solve(const SolveOptions & options = SolveOptions());

  size_t poses() const {return poses_.size();}
  size_t landmarks() const {return landmarks_.size();}
  size_t constraints() const {return factors_.size();}
  const Pose & pose(int index) const {return poses_[index];}
  void set_pose(int index, const Pose & pose) {poses_[index] = pose;}
  const Vector3 & landmark(int index) const {return landmarks_[index];}
  bool fixed(int index) const {return fixed_[index];}

  /// Squared whitened residual of one constraint at the current estimate (chi-square with as
  /// many degrees of freedom as `dimension`), without its robust kernel.
  double chi2(int constraint) const;
  int dimension(int constraint) const;
  /// Sum over the enabled constraints, with their robust kernels.
  double cost() const;

private:
  enum class Kind {BETWEEN, PRIOR, GRAVITY, OBSERVATION};
  struct Factor
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Kind kind{Kind::BETWEEN};
    int a{-1};
    int b{-1};
    Pose pose{Pose::Identity()};
    Vector3 vector{Vector3::Zero()};
    Matrix6 sqrt_information{Matrix6::Identity()};   ///< upper factor: info = U^T U
    double huber{0.0};
    bool enabled{true};
  };

  /// Whitened residual of a factor and its Jacobians with respect to its one or two variables.
  /// Returns the residual dimension.
  int linearize(
    const Factor & factor, Vector6 * residual, Eigen::Matrix<double, 6, 6> * ja,
    Eigen::Matrix<double, 6, 6> * jb) const;
  static double robust_cost(double chi2, double huber);

  std::vector<Pose, Eigen::aligned_allocator<Pose>> poses_;
  std::vector<bool> fixed_;
  std::vector<Vector3, Eigen::aligned_allocator<Vector3>> landmarks_;
  std::vector<Factor, Eigen::aligned_allocator<Factor>> factors_;
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__POSE_GRAPH_HPP_
