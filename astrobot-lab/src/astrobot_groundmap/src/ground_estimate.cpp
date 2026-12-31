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

#include "astrobot_groundmap/ground_estimate.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace astrobot_groundmap
{

namespace
{

/// Sums kept per cell: w, wx, wy, wxx, wxy, wyy, wz, wxz, wyz, wzz (x, y in cells).
constexpr int kSums = 10;

}  // namespace

GroundEstimator::GroundEstimator(const GroundConfig & config)
: config_(config)
{
  if (!(config_.radius > 0.0) || !(config_.fine_radius > 0.0) ||
    config_.fine_radius > config_.radius || config_.iterations < 2 || !(config_.above > 0.0) ||
    !(config_.thin > 0.0) || !(config_.weight_cap > 0.0) || !(config_.min_support > 0.0))
  {
    throw std::invalid_argument("ground estimate: invalid configuration");
  }
}

void GroundEstimator::estimate(
  const Composed * cells, int width, int height, double resolution, Ground * out)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const size_t count = static_cast<size_t>(width) * height;
  const int wide = std::max(1, static_cast<int>(std::lround(config_.radius / resolution)));
  const int fine = std::max(1, static_cast<int>(std::lround(config_.fine_radius / resolution)));
  const int stride = width + 1;
  sums_.assign(static_cast<size_t>(kSums) * stride * (height + 1), 0.0);
  weights_.resize(count);
  // What a cell is worth before anything is known of the ground.
  for (size_t i = 0; i < count; ++i) {
    const Composed & cell = cells[i];
    if (std::isnan(cell.height) || !(cell.weight > 0.0f)) {
      weights_[i] = 0.0f;
      out[i] = Ground{nan, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
      continue;
    }
    double weight = std::min<double>(cell.weight, config_.weight_cap) / config_.weight_cap;
    if (cell.spread > config_.thin) {
      weight *= (config_.thin / cell.spread) * (config_.thin / cell.spread);
    }
    weights_[i] = static_cast<float>(weight);
    out[i] = Ground{cell.height, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  }
  for (int iteration = 0; iteration < config_.iterations; ++iteration) {
    // Tables of the weighted sums, with the weights of this round.
    for (int row = 0; row < height; ++row) {
      double line[kSums] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      for (int column = 0; column < width; ++column) {
        const size_t i = static_cast<size_t>(row) * width + column;
        double w = weights_[i];
        if (w > 0.0 && iteration > 0 && !std::isnan(out[i].ground)) {
          const double above = cells[i].height - out[i].ground;
          if (above > 0.0) {
            // Falls smoothly to nothing at three times `above` (Tukey's biweight).
            const double u = above / (3.0 * config_.above);
            w *= u < 1.0 ? (1.0 - u * u) * (1.0 - u * u) : 0.0;
          }
        }
        if (w > 0.0) {
          const double x = column, y = row, z = cells[i].height;
          line[0] += w;
          line[1] += w * x;
          line[2] += w * y;
          line[3] += w * x * x;
          line[4] += w * x * y;
          line[5] += w * y * y;
          line[6] += w * z;
          line[7] += w * x * z;
          line[8] += w * y * z;
          line[9] += w * z * z;
        }
        double * here = &sums_[(static_cast<size_t>(row + 1) * stride + column + 1) * kSums];
        const double * up = &sums_[(static_cast<size_t>(row) * stride + column + 1) * kSums];
        for (int k = 0; k < kSums; ++k) {
          here[k] = up[k] + line[k];
        }
      }
    }
    const bool last = iteration == config_.iterations - 1;
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        const size_t i = static_cast<size_t>(row) * width + column;
        double s[kSums];
        int reach = last ? fine : wide;
        for (int attempt = 0; attempt < 2; ++attempt) {
          const int r0 = std::max(0, row - reach), r1 = std::min(height, row + reach + 1);
          const int c0 = std::max(0, column - reach), c1 = std::min(width, column + reach + 1);
          const double * a = &sums_[(static_cast<size_t>(r0) * stride + c0) * kSums];
          const double * b = &sums_[(static_cast<size_t>(r0) * stride + c1) * kSums];
          const double * c = &sums_[(static_cast<size_t>(r1) * stride + c0) * kSums];
          const double * d = &sums_[(static_cast<size_t>(r1) * stride + c1) * kSums];
          for (int k = 0; k < kSums; ++k) {
            s[k] = d[k] - b[k] - c[k] + a[k];
          }
          // Too little ground this near, or all of it to one side (under a rock, behind one):
          // look as far as the first rounds did rather than carry a small plane sideways.
          if (reach == wide) {break;}
          const double ox = s[1] - column * s[0], oy = s[2] - row * s[0];
          if (s[0] >= config_.min_support &&
            ox * ox + oy * oy <= 0.0625 * reach * reach * s[0] * s[0])
          {
            break;
          }
          reach = wide;
        }
        Ground & ground = out[i];
        if (s[0] < config_.min_support) {
          ground = Ground{nan, 0.0f, 0.0f, 0.0f, 0.0f, static_cast<float>(s[0])};
          continue;
        }
        // About the cell itself: the plane's height there is its first coefficient.
        const double x = column, y = row;
        const double sx = s[1] - x * s[0], sy = s[2] - y * s[0];
        const double sxx = s[3] - 2.0 * x * s[1] + x * x * s[0];
        const double sxy = s[4] - x * s[2] - y * s[1] + x * y * s[0];
        const double syy = s[5] - 2.0 * y * s[2] + y * y * s[0];
        const double sz = s[6], sxz = s[7] - x * s[6], syz = s[8] - y * s[6];
        // The cells must surround the centre well enough to carry a plane to it: spread, about
        // their centroid, of a fifth of the window in their narrowest direction, and the centre
        // no farther from the centroid than half the window.
        const double cxx = sxx / s[0] - (sx / s[0]) * (sx / s[0]);
        const double cyy = syy / s[0] - (sy / s[0]) * (sy / s[0]);
        const double cxy = sxy / s[0] - (sx / s[0]) * (sy / s[0]);
        const double narrow = 0.5 * (cxx + cyy) -
          std::sqrt(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy);
        const double offset2 = (sx * sx + sy * sy) / (s[0] * s[0]);
        if (narrow < 0.04 * reach * reach || offset2 > 0.25 * reach * reach) {
          ground = Ground{nan, 0.0f, 0.0f, 0.0f, 0.0f, static_cast<float>(s[0])};
          continue;
        }
        // Normal equations of z = p + q x + r y, by Cramer's rule.
        const double det = s[0] * (sxx * syy - sxy * sxy) - sx * (sx * syy - sxy * sy) +
          sy * (sx * sxy - sxx * sy);
        double p = sz / s[0], q = 0.0, r = 0.0;
        if (det > 0.0) {
          p = (sz * (sxx * syy - sxy * sxy) - sx * (sxz * syy - sxy * syz) +
            sy * (sxz * sxy - sxx * syz)) / det;
          q = (s[0] * (sxz * syy - syz * sxy) - sz * (sx * syy - sxy * sy) +
            sy * (sx * syz - sxz * sy)) / det;
          r = (s[0] * (sxx * syz - sxy * sxz) - sx * (sx * syz - sxz * sy) +
            sz * (sx * sxy - sxx * sy)) / det;
        }
        const double residual = s[9] - p * sz - q * sxz - r * syz;
        ground.ground = static_cast<float>(p);
        ground.slope_x = static_cast<float>(q / resolution);
        ground.slope_y = static_cast<float>(r / resolution);
        ground.roughness = static_cast<float>(std::sqrt(std::max(0.0, residual / s[0])));
        ground.support = static_cast<float>(s[0]);
      }
    }
  }
  for (size_t i = 0; i < count; ++i) {
    if (std::isnan(out[i].ground) || std::isnan(cells[i].height)) {
      continue;
    }
    const float plane = out[i].ground;
    // A thin cell on the plane is ground itself: its own height is better than the plane's.
    if (cells[i].spread <= config_.thin &&
      std::abs(cells[i].height - out[i].ground) <= config_.above)
    {
      out[i].ground = cells[i].height;
    }
    // What stands above the ground in this cell. Not its single highest return: under sensor
    // noise that one rises with every sweep added. The mean of its returns plus twice their
    // spread stays put, and is capped by the highest return.
    const float top = std::min(cells[i].high, cells[i].height + 2.0f * cells[i].spread);
    out[i].relief = std::max(0.0f, top - (config_.relief_from_plane ? plane : out[i].ground));
  }
}

}  // namespace astrobot_groundmap
