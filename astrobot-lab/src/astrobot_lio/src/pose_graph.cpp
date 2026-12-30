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

#include "astrobot_lio/pose_graph.hpp"

#include <Eigen/Cholesky>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace astrobot_lio
{

Vector6 pose_error(const Pose & expected, const Pose & actual)
{
  Vector6 error;
  const Matrix3 inverse = expected.linear().transpose();
  error.head<3>() = log_so3(inverse * actual.linear());
  error.tail<3>() = inverse * (actual.translation() - expected.translation());
  return error;
}

Pose pose_plus(const Pose & pose, const Vector6 & delta)
{
  Pose out = pose;
  out.linear() = pose.linear() * exp_so3(delta.head<3>());
  out.translation() = pose.translation() + pose.linear() * delta.tail<3>();
  return out;
}

namespace
{

Matrix6 upper_factor(const Matrix6 & information)
{
  Eigen::LLT<Matrix6> llt(0.5 * (information + information.transpose()));
  if (llt.info() != Eigen::Success) {
    throw std::invalid_argument("PoseGraph: information matrix is not positive definite");
  }
  return llt.matrixU();
}

}  // namespace

int PoseGraph::add_pose(const Pose & initial, bool fixed)
{
  poses_.push_back(initial);
  fixed_.push_back(fixed);
  return static_cast<int>(poses_.size()) - 1;
}

int PoseGraph::add_landmark(const Vector3 & initial)
{
  landmarks_.push_back(initial);
  return static_cast<int>(landmarks_.size()) - 1;
}

int PoseGraph::add_between(
  int a, int b, const Pose & measurement, const Matrix6 & information, double huber)
{
  if (a < 0 || b < 0 || a == b || static_cast<size_t>(std::max(a, b)) >= poses_.size()) {
    throw std::out_of_range("PoseGraph::add_between: no such keyframe");
  }
  Factor f;
  f.kind = Kind::BETWEEN;
  f.a = a;
  f.b = b;
  f.pose = measurement;
  f.sqrt_information = upper_factor(information);
  f.huber = huber;
  factors_.push_back(f);
  return static_cast<int>(factors_.size()) - 1;
}

int PoseGraph::add_prior(int pose, const Pose & measurement, const Matrix6 & information)
{
  if (pose < 0 || static_cast<size_t>(pose) >= poses_.size()) {
    throw std::out_of_range("PoseGraph::add_prior: no such keyframe");
  }
  Factor f;
  f.kind = Kind::PRIOR;
  f.a = pose;
  f.pose = measurement;
  f.sqrt_information = upper_factor(information);
  factors_.push_back(f);
  return static_cast<int>(factors_.size()) - 1;
}

int PoseGraph::add_gravity(int pose, const Vector3 & up_in_keyframe, double sigma)
{
  if (pose < 0 || static_cast<size_t>(pose) >= poses_.size() || !(sigma > 0.0) ||
    !(up_in_keyframe.norm() > 0.5))
  {
    throw std::invalid_argument("PoseGraph::add_gravity: bad arguments");
  }
  Factor f;
  f.kind = Kind::GRAVITY;
  f.a = pose;
  f.vector = up_in_keyframe.normalized();
  f.sqrt_information = Matrix6::Identity() / sigma;
  factors_.push_back(f);
  return static_cast<int>(factors_.size()) - 1;
}

void PoseGraph::set_gravity(int constraint, const Vector3 & up_in_keyframe, double sigma)
{
  Factor & f = factors_.at(static_cast<size_t>(constraint));
  if (f.kind != Kind::GRAVITY || !(sigma > 0.0) || !(up_in_keyframe.norm() > 0.5)) {
    throw std::invalid_argument("PoseGraph::set_gravity: bad arguments");
  }
  f.vector = up_in_keyframe.normalized();
  f.sqrt_information = Matrix6::Identity() / sigma;
}

int PoseGraph::add_observation(
  int pose, int landmark, const Vector3 & position_in_keyframe, const Matrix3 & information,
  double huber)
{
  if (pose < 0 || landmark < 0 || static_cast<size_t>(pose) >= poses_.size() ||
    static_cast<size_t>(landmark) >= landmarks_.size())
  {
    throw std::out_of_range("PoseGraph::add_observation: no such keyframe or landmark");
  }
  Matrix6 padded = Matrix6::Identity();
  padded.block<3, 3>(0, 0) = information;
  Factor f;
  f.kind = Kind::OBSERVATION;
  f.a = pose;
  f.b = landmark;
  f.vector = position_in_keyframe;
  f.sqrt_information = upper_factor(padded);
  f.huber = huber;
  factors_.push_back(f);
  return static_cast<int>(factors_.size()) - 1;
}

void PoseGraph::set_enabled(int constraint, bool enabled)
{
  factors_.at(static_cast<size_t>(constraint)).enabled = enabled;
}

int PoseGraph::dimension(int constraint) const
{
  return factors_.at(static_cast<size_t>(constraint)).kind == Kind::BETWEEN ||
         factors_[constraint].kind == Kind::PRIOR ? 6 : 3;
}

int PoseGraph::linearize(
  const Factor & f, Vector6 * residual, Eigen::Matrix<double, 6, 6> * ja,
  Eigen::Matrix<double, 6, 6> * jb) const
{
  Vector6 r = Vector6::Zero();
  Matrix6 a = Matrix6::Zero(), b = Matrix6::Zero();
  int dimension = 6;
  switch (f.kind) {
    case Kind::BETWEEN: {
        const Pose & ta = poses_[f.a];
        const Pose & tb = poses_[f.b];
        const Matrix3 rz_t = f.pose.linear().transpose();
        const Matrix3 ra_t = ta.linear().transpose();
        const Vector3 relative = ra_t * (tb.translation() - ta.translation());
        const Matrix3 re = rz_t * ra_t * tb.linear();
        r.head<3>() = log_so3(re);
        r.tail<3>() = rz_t * (relative - f.pose.translation());
        const Matrix3 jr_inverse = right_jacobian_inverse(r.head<3>());
        a.block<3, 3>(0, 0) = -jr_inverse * re.transpose() * rz_t;
        a.block<3, 3>(3, 0) = rz_t * hat(relative);
        a.block<3, 3>(3, 3) = -rz_t;
        b.block<3, 3>(0, 0) = jr_inverse;
        b.block<3, 3>(3, 3) = re;
        break;
      }
    case Kind::PRIOR: {
        r = pose_error(f.pose, poses_[f.a]);
        a.block<3, 3>(0, 0) = right_jacobian_inverse(r.head<3>());
        a.block<3, 3>(3, 3) = f.pose.linear().transpose() * poses_[f.a].linear();
        break;
      }
    case Kind::GRAVITY: {
        // The keyframe's measured up direction, taken to the map, must be the map's z.
        dimension = 3;
        const Matrix3 & rotation = poses_[f.a].linear();
        r.head<3>() = rotation * f.vector - Vector3::UnitZ();
        a.block<3, 3>(0, 0) = -rotation * hat(f.vector);
        break;
      }
    case Kind::OBSERVATION: {
        dimension = 3;
        const Pose & t = poses_[f.a];
        const Matrix3 r_t = t.linear().transpose();
        const Vector3 local = r_t * (landmarks_[f.b] - t.translation());
        r.head<3>() = local - f.vector;
        a.block<3, 3>(0, 0) = hat(local);
        a.block<3, 3>(0, 3) = -Matrix3::Identity();
        b.block<3, 3>(0, 0) = r_t;
        break;
      }
    default:
      break;   // every value is handled above
  }
  *residual = f.sqrt_information * r;
  if (ja != nullptr) {*ja = f.sqrt_information * a;}
  if (jb != nullptr) {*jb = f.sqrt_information * b;}
  return dimension;
}

double PoseGraph::robust_cost(double chi2, double huber)
{
  if (!(huber > 0.0)) {return chi2;}
  const double e = std::sqrt(chi2);
  return e <= huber ? chi2 : 2.0 * huber * e - huber * huber;
}

double PoseGraph::chi2(int constraint) const
{
  Vector6 r = Vector6::Zero();
  const int n =
    std::min(6, linearize(factors_.at(static_cast<size_t>(constraint)), &r, nullptr, nullptr));
  return r.head(n).squaredNorm();
}

double PoseGraph::cost() const
{
  double total = 0.0;
  Vector6 r = Vector6::Zero();
  for (const auto & f : factors_) {
    if (!f.enabled) {continue;}
    const int n = std::min(6, linearize(f, &r, nullptr, nullptr));
    total += robust_cost(r.head(n).squaredNorm(), f.huber);
  }
  return total;
}

SolveReport PoseGraph::solve(const SolveOptions & options)
{
  const auto start = std::chrono::steady_clock::now();
  SolveReport report;

  // Column of each variable in the linear system; -1 for a fixed keyframe.
  std::vector<int> pose_column(poses_.size(), -1);
  int columns = 0;
  for (size_t i = 0; i < poses_.size(); ++i) {
    if (!fixed_[i]) {
      pose_column[i] = columns;
      columns += 6;
    }
  }
  const int landmark_base = columns;
  columns += 3 * static_cast<int>(landmarks_.size());
  report.variables = static_cast<size_t>(columns);
  report.initial_cost = report.final_cost = cost();
  if (columns == 0) {
    report.ok = true;
    return report;
  }

  using Sparse = Eigen::SparseMatrix<double>;
  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(factors_.size() * 72 + static_cast<size_t>(columns));
  Eigen::VectorXd gradient(columns), diagonal(columns), step(columns);
  Eigen::SimplicialLDLT<Sparse> solver;
  bool analysed = false;
  double damping = options.initial_damping;
  double current = report.initial_cost;
  report.ok = true;

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    report.iterations = iteration + 1;
    triplets.clear();
    gradient.setZero();
    diagonal.setZero();
    Vector6 r = Vector6::Zero();
    Matrix6 ja, jb;
    for (const auto & f : factors_) {
      if (!f.enabled) {continue;}
      const int n = std::min(6, linearize(f, &r, &ja, &jb));
      // Huber: scale the residual and its Jacobians by sqrt(weight).
      const double e = std::sqrt(r.head(n).squaredNorm());
      const double weight = f.huber > 0.0 && e > f.huber ? f.huber / e : 1.0;
      const bool second_is_landmark = f.kind == Kind::OBSERVATION;
      const int column_a = pose_column[f.a];
      const int column_b = f.b < 0 ? -1 :
        second_is_landmark ? landmark_base + 3 * f.b : pose_column[f.b];
      const int size_b = second_is_landmark ? 3 : 6;
      const auto block_a = ja.topRows(n);
      const auto block_b = jb.topLeftCorner(n, size_b);
      if (column_a >= 0) {
        const Matrix6 h = weight * block_a.transpose() * block_a;
        const Vector6 g = weight * block_a.transpose() * r.head(n);
        for (int i = 0; i < 6; ++i) {
          gradient[column_a + i] += g[i];
          diagonal[column_a + i] += h(i, i);
          for (int j = 0; j < 6; ++j) {
            triplets.emplace_back(column_a + i, column_a + j, h(i, j));
          }
        }
      }
      if (column_b >= 0) {
        const Eigen::MatrixXd h = weight * block_b.transpose() * block_b;
        const Eigen::VectorXd g = weight * block_b.transpose() * r.head(n);
        for (int i = 0; i < size_b; ++i) {
          gradient[column_b + i] += g[i];
          diagonal[column_b + i] += h(i, i);
          for (int j = 0; j < size_b; ++j) {
            triplets.emplace_back(column_b + i, column_b + j, h(i, j));
          }
        }
      }
      if (column_a >= 0 && column_b >= 0) {
        const Eigen::MatrixXd h = weight * block_a.transpose() * block_b;
        for (int i = 0; i < 6; ++i) {
          for (int j = 0; j < size_b; ++j) {
            triplets.emplace_back(column_a + i, column_b + j, h(i, j));
            triplets.emplace_back(column_b + j, column_a + i, h(i, j));
          }
        }
      }
    }
    const size_t undamped = triplets.size();

    // Levenberg-Marquardt: raise the damping until the step lowers the cost.
    bool accepted = false;
    double largest = 0.0;
    for (int attempt = 0; attempt < 8 && !accepted; ++attempt) {
      triplets.resize(undamped);
      for (int i = 0; i < columns; ++i) {
        triplets.emplace_back(i, i, damping * std::max(diagonal[i], 1e-9));
      }
      Sparse h(columns, columns);
      h.setFromTriplets(triplets.begin(), triplets.end());
      if (!analysed) {
        solver.analyzePattern(h);
        analysed = true;
      }
      solver.factorize(h);
      if (solver.info() != Eigen::Success) {
        damping *= 10.0;
        continue;
      }
      step = solver.solve(-gradient);
      if (solver.info() != Eigen::Success || !step.allFinite()) {
        damping *= 10.0;
        continue;
      }
      // Try the step.
      const auto saved_poses = poses_;
      const auto saved_landmarks = landmarks_;
      for (size_t i = 0; i < poses_.size(); ++i) {
        if (pose_column[i] >= 0) {
          poses_[i] = pose_plus(poses_[i], step.segment<6>(pose_column[i]));
        }
      }
      for (size_t i = 0; i < landmarks_.size(); ++i) {
        landmarks_[i] += step.segment<3>(landmark_base + 3 * static_cast<int>(i));
      }
      const double candidate = cost();
      if (candidate <= current) {
        accepted = true;
        largest = step.cwiseAbs().maxCoeff();
        const double decrease = current - candidate;
        current = candidate;
        damping = std::max(damping / 3.0, 1e-12);
        if (decrease <= options.relative_tolerance * std::max(candidate, 1e-12)) {
          largest = 0.0;  // converged on cost
        }
      } else {
        poses_ = saved_poses;
        landmarks_ = saved_landmarks;
        damping *= 5.0;
      }
    }
    if (!accepted) {
      // No step lowers the cost: at a minimum to within the damping range.
      break;
    }
    if (largest < options.step_tolerance) {break;}
  }
  for (auto & pose : poses_) {
    pose.linear() = normalized(pose.linear());
  }
  report.final_cost = cost();
  report.ok = std::isfinite(report.final_cost) &&
    report.final_cost <= report.initial_cost * (1.0 + 1e-9) + 1e-12;
  report.solve_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();
  return report;
}

}  // namespace astrobot_lio
