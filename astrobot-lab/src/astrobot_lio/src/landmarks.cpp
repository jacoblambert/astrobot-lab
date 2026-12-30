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

#include "astrobot_lio/landmarks.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>
#include <vector>

namespace astrobot_lio
{

namespace
{

Matrix3 levelling(const Vector3 & up)
{
  const Vector3 u = up.normalized();
  const Vector3 axis = u.cross(Vector3::UnitZ());
  const double sine = axis.norm();
  if (sine < 1e-12) {return Matrix3::Identity();}
  return exp_so3(axis / sine * std::atan2(sine, u.z()));
}

int64_t cell_key(double x, double y, double size)
{
  const int64_t ix = static_cast<int64_t>(std::floor(x / size)) + (1 << 20);
  const int64_t iy = static_cast<int64_t>(std::floor(y / size)) + (1 << 20);
  return (ix << 32) | iy;
}

}  // namespace

Rocks extract_rocks(
  const float * xyz, size_t count, const Vector3 & up, const RockConfig & config)
{
  Rocks rocks;
  if (xyz == nullptr || count == 0) {return rocks;}
  const Matrix3 level = levelling(up);
  const double range2 = config.max_range * config.max_range;

  // Level the cloud and find the lowest point of every ground cell.
  std::vector<Vector3, Eigen::aligned_allocator<Vector3>> points;
  points.reserve(count);
  std::unordered_map<int64_t, int> lowest;
  for (size_t i = 0; i < count; ++i) {
    const Vector3 raw(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
    if (!(raw.squaredNorm() <= range2)) {continue;}
    const Vector3 p = level * raw;
    points.push_back(p);
    const int index = static_cast<int>(points.size()) - 1;
    const int64_t key = cell_key(p.x(), p.y(), config.ground_cell);
    const auto found = lowest.find(key);
    if (found == lowest.end()) {
      lowest.emplace(key, index);
    } else if (p.z() < points[found->second].z()) {
      found->second = index;
    } else {
      // Otherwise there is nothing to do.
    }
  }
  // Ground under a point: the plane through the lowest points of the cells around it, fitted
  // twice, the second time without the two that stand highest above the first fit. So a rock
  // that fills its own cell does not lift the ground, and a slope is followed.
  const auto ground = [&](double x, double y, double * z) {
    Vector3 low[9];
    int n = 0;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto found = lowest.find(
          cell_key(
            x + dx * config.ground_cell, y + dy * config.ground_cell,
            config.ground_cell));
        if (found != lowest.end()) {low[n++] = points[found->second];}
      }
    }
    if (n < 6) {return false;}
    bool used[9] = {true, true, true, true, true, true, true, true, true};
    Vector3 plane = Vector3::Zero();     // z = plane[0] * (px - x) + plane[1] * (py - y) + plane[2]
    for (int pass = 0; pass < 2; ++pass) {
      Matrix3 a = Matrix3::Zero();
      Vector3 b = Vector3::Zero();
      for (int k = 0; k < n; ++k) {
        if (!used[k]) {continue;}
        const Vector3 row(low[k].x() - x, low[k].y() - y, 1.0);
        a += row * row.transpose();
        b += row * low[k].z();
      }
      a.diagonal().array() += 1e-9;
      plane = a.ldlt().solve(b);
      if (pass == 0) {
        for (int drop = 0; drop < 2; ++drop) {
          int worst = -1;
          double most = 0.0;
          for (int k = 0; k < n; ++k) {
            const double residual = low[k].z() -
              (plane[0] * (low[k].x() - x) + plane[1] * (low[k].y() - y) + plane[2]);
            if (used[k] && residual > most) {
              most = residual;
              worst = k;
            }
          }
          if (worst >= 0) {used[worst] = false;}
        }
      }
    }
    *z = plane[2];
    return std::isfinite(*z);
  };

  // Points standing above the ground, gathered by cluster cell.
  struct Cell
  {
    std::vector<int> members;
    int cluster{-1};
  };
  std::unordered_map<int64_t, Cell> cells;
  std::vector<double> above(points.size(), 0.0);
  for (size_t i = 0; i < points.size(); ++i) {
    double z = 0.0;
    if (!ground(points[i].x(), points[i].y(), &z)) {continue;}
    above[i] = points[i].z() - z;
    if (above[i] < config.min_height) {continue;}
    cells[cell_key(points[i].x(), points[i].y(), config.cluster_cell)].members.push_back(
      static_cast<int>(i));
  }
  // Flood fill over touching cells.
  const Matrix3 unlevel = level.transpose();
  std::vector<int64_t> stack;
  int clusters = 0;
  for (auto & entry : cells) {
    if (entry.second.cluster >= 0) {continue;}
    entry.second.cluster = clusters;
    stack.assign(1, entry.first);
    Vector3 sum = Vector3::Zero();
    double top = 0.0, min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9, base = 0.0;
    int members = 0;
    while (!stack.empty()) {
      const int64_t key = stack.back();
      stack.pop_back();
      for (const int i : cells[key].members) {
        const Vector3 & p = points[i];
        sum += p;
        base += p.z() - above[i];
        top = std::max(top, above[i]);
        min_x = std::min(min_x, p.x());
        max_x = std::max(max_x, p.x());
        min_y = std::min(min_y, p.y());
        max_y = std::max(max_y, p.y());
        ++members;
      }
      const int64_t ix = key >> 32, iy = key & 0xffffffff;
      for (int64_t dx = -1; dx <= 1; ++dx) {
        for (int64_t dy = -1; dy <= 1; ++dy) {
          const auto next = cells.find(((ix + dx) << 32) | (iy + dy));
          if (next != cells.end() && next->second.cluster < 0) {
            next->second.cluster = clusters;
            stack.push_back(next->first);
          }
        }
      }
    }
    ++clusters;
    const double radius = 0.5 * std::max(max_x - min_x, max_y - min_y);
    if (members < config.min_points || radius > config.max_radius) {continue;}
    Rock rock;
    const Vector3 centre(sum.x() / members, sum.y() / members, base / members);
    rock.position = unlevel * centre;
    rock.height = top;
    rock.radius = radius;
    rock.points = members;
    rocks.push_back(rock);
  }
  // Deterministic order whatever the hash map did.
  std::sort(
    rocks.begin(), rocks.end(), [](const Rock & a, const Rock & b) {
      return a.position.x() != b.position.x() ? a.position.x() < b.position.x() :
             a.position.y() < b.position.y();
    });
  return rocks;
}

ConstellationMatch match_constellations(
  const Rocks & source, const Rocks & target, const Pose & guess, double max_shift,
  double max_turn, const ConstellationConfig & config)
{
  ConstellationMatch best;
  best.target_from_source = guess;
  const size_t ns = source.size(), nt = target.size();
  if (ns < 2 || nt < 2) {return best;}
  // Work in the target frame, with the source laid down by the guess: the search is then for
  // a small planar motion on top of it.
  std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>> s(ns), t(nt);
  for (size_t i = 0; i < ns; ++i) {
    s[i] = (guess * source[i].position).head<2>();
  }
  for (size_t i = 0; i < nt; ++i) {
    t[i] = target[i].position.head<2>();
  }
  const auto alike = [&](const Rock & a, const Rock & b) {
    const double ha = std::max(a.height, 0.05), hb = std::max(b.height, 0.05);
    return ha < config.max_height_ratio * hb && hb < config.max_height_ratio * ha;
  };
  const double tolerance2 = config.tolerance * config.tolerance;
  double best_turn = 0.0;
  Eigen::Vector2d best_shift = Eigen::Vector2d::Zero();
  for (size_t a = 0; a < ns; ++a) {
    for (size_t b = a + 1; b < ns; ++b) {
      const Eigen::Vector2d ds = s[b] - s[a];
      const double length = ds.norm();
      if (length < config.min_pair_length) {continue;}
      for (size_t c = 0; c < nt; ++c) {
        if (!alike(source[a], target[c]) || (t[c] - s[a]).norm() > max_shift + length) {continue;}
        for (size_t d = 0; d < nt; ++d) {
          if (d == c || !alike(source[b], target[d])) {continue;}
          const Eigen::Vector2d dt = t[d] - t[c];
          if (std::abs(dt.norm() - length) > config.pair_tolerance) {continue;}
          const double turn = std::atan2(ds.x() * dt.y() - ds.y() * dt.x(), ds.dot(dt));
          if (std::abs(turn) > max_turn) {continue;}
          const Eigen::Rotation2Dd rotation(turn);
          const Eigen::Vector2d shift =
            0.5 * ((t[c] - rotation * s[a]) + (t[d] - rotation * s[b]));
          // The motion of the source's origin must stay within the allowed shift.
          const Eigen::Vector2d origin = guess.translation().head<2>();
          if ((rotation * origin + shift - origin).norm() > max_shift) {continue;}
          int inliers = 0;
          for (size_t i = 0; i < ns; ++i) {
            const Eigen::Vector2d moved = rotation * s[i] + shift;
            for (size_t j = 0; j < nt; ++j) {
              if ((moved - t[j]).squaredNorm() <= tolerance2 && alike(source[i], target[j])) {
                ++inliers;
                break;
              }
            }
          }
          if (inliers > best.inliers) {
            best.inliers = inliers;
            best_turn = turn;
            best_shift = shift;
          }
        }
      }
    }
  }
  if (best.inliers < 2) {return best;}
  // Refine on the inliers (least squares in the plane), and count what could have matched:
  // the moved source rocks that fall inside the target's area.
  const Eigen::Rotation2Dd rotation(best_turn);
  Eigen::Vector2d ms = Eigen::Vector2d::Zero(), mt = Eigen::Vector2d::Zero();
  std::vector<std::pair<size_t, size_t>> pairs;
  for (size_t i = 0; i < ns; ++i) {
    const Eigen::Vector2d moved = rotation * s[i] + best_shift;
    double nearest = tolerance2;
    int match = -1;
    for (size_t j = 0; j < nt; ++j) {
      const double d2 = (moved - t[j]).squaredNorm();
      if (d2 <= nearest && alike(source[i], target[j])) {
        nearest = d2;
        match = static_cast<int>(j);
      }
    }
    if (match >= 0) {
      pairs.emplace_back(i, static_cast<size_t>(match));
      ms += s[i];
      mt += t[match];
    }
  }
  ms /= static_cast<double>(pairs.size());
  mt /= static_cast<double>(pairs.size());
  double sine = 0.0, cosine = 0.0;
  for (const auto & pair : pairs) {
    const Eigen::Vector2d a = s[pair.first] - ms, b = t[pair.second] - mt;
    cosine += a.dot(b);
    sine += a.x() * b.y() - a.y() * b.x();
  }
  const double turn = std::atan2(sine, cosine);
  const Eigen::Rotation2Dd refined(turn);
  const Eigen::Vector2d shift = mt - refined * ms;
  // Area of the target: its bounding box, grown by the tolerance.
  Eigen::Vector2d low = t[0], high = t[0];
  for (const auto & p : t) {
    low = low.cwiseMin(p);
    high = high.cwiseMax(p);
  }
  int candidates = 0;
  for (size_t i = 0; i < ns; ++i) {
    const Eigen::Vector2d moved = refined * s[i] + shift;
    if ((moved.array() >= low.array() - config.tolerance).all() &&
      (moved.array() <= high.array() + config.tolerance).all())
    {
      ++candidates;
    }
  }
  best.inliers = static_cast<int>(pairs.size());
  best.candidates = candidates;
  Pose planar = Pose::Identity();
  planar.linear() = Eigen::AngleAxisd(turn, Vector3::UnitZ()).toRotationMatrix();
  planar.translation() = Vector3(shift.x(), shift.y(), 0.0);
  best.target_from_source = planar * guess;
  best.found = best.inliers >= config.min_inliers &&
    best.inliers >= config.min_inlier_ratio * std::max(
    1, std::min(
      candidates,
      static_cast<int>(nt)));
  return best;
}

}  // namespace astrobot_lio
