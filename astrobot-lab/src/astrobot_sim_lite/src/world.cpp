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

#include "astrobot_sim_lite/world.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "astrobot_sim_lite/rng.hpp"

namespace astrobot_sim_lite
{

namespace
{

/// Crater profile at distance d from its centre, relative to the surrounding ground: a bowl
/// inside the rim radius and a rim that decays outside it. The slope is continuous everywhere
/// (zero at the centre and on the rim crest): a rover's pose must not jump as it drives over.
double crater_profile(const Crater & c, double d)
{
  const double u = d / c.radius;
  if (u < 1.0) {
    // -depth at the centre, +rim_height at the rim, level at both.
    return -c.depth + (c.depth + c.rim_height) * u * u * (3.0 - 2.0 * u);
  }
  // Outside: decay over half a radius, matching height and slope at the rim.
  const double v = (u - 1.0) / 0.5;
  return c.rim_height * std::exp(-v * v * 3.0);
}

double crater_slope(const Crater & c, double d)
{
  const double u = d / c.radius;
  if (u < 1.0) {
    return 6.0 * (c.depth + c.rim_height) * u * (1.0 - u) / c.radius;
  }
  const double v = (u - 1.0) / 0.5;
  return c.rim_height * std::exp(-v * v * 3.0) * (-6.0 * v) / (0.5 * c.radius);
}

}  // namespace

std::vector<Rock> make_rock_field(const WorldConfig & world, const RockFieldConfig & config)
{
  Rng rng(config.seed);
  std::vector<Rock> rocks;
  const int max_tries = config.count * 200;
  for (int tries = 0; static_cast<int>(rocks.size()) < config.count && tries < max_tries;
    ++tries)
  {
    Rock rock;
    rock.x = rng.uniform(1.0, world.size_x - 1.0);
    rock.y = rng.uniform(1.0, world.size_y - 1.0);
    rock.height = rng.uniform(config.min_height, config.max_height);
    rock.radius_xy = rock.height * rng.uniform(0.8, 1.6);
    bool free = true;
    for (const auto & zone : config.keep_out) {
      free = free && std::hypot(rock.x - zone.x(), rock.y - zone.y()) > zone.z() + rock.radius_xy;
    }
    for (const auto & other : rocks) {
      free = free && std::hypot(rock.x - other.x, rock.y - other.y) > config.min_spacing;
    }
    if (free) {
      rock.id = static_cast<uint32_t>(rocks.size() + 1);
      rocks.push_back(rock);
    }
  }
  return rocks;
}

World::World(const WorldConfig & config)
: config_(config)
{
  if (!(config.resolution > 0.0) || !(config.size_x > 0.0) || !(config.size_y > 0.0)) {
    throw std::invalid_argument("world size and resolution must be positive");
  }
  const double r = config.resolution;
  nx_ = static_cast<int>(std::lround(config.size_x / r)) + 1;
  ny_ = static_cast<int>(std::lround(config.size_y / r)) + 1;
  grid_.resize(static_cast<size_t>(nx_) * ny_);
  for (int iy = 0; iy < ny_; ++iy) {
    for (int ix = 0; ix < nx_; ++ix) {
      grid_[static_cast<size_t>(iy) * nx_ + ix] = static_cast<float>(ground(ix * r, iy * r));
    }
  }
  auto raise = [&](int ix, int iy, double z) {
    if (ix < 0 || iy < 0 || ix >= nx_ || iy >= ny_) {return;}
    float & cell = grid_[static_cast<size_t>(iy) * nx_ + ix];
    cell = std::max(cell, static_cast<float>(z));
  };
  for (const auto & rock : config.rocks) {
    // Ellipsoid with its centre on the ground: the upper half stands out.
    const double base = ground(rock.x, rock.y);
    const int span = static_cast<int>(std::ceil(rock.radius_xy / r));
    const int cx = static_cast<int>(std::lround(rock.x / r));
    const int cy = static_cast<int>(std::lround(rock.y / r));
    for (int iy = cy - span; iy <= cy + span; ++iy) {
      for (int ix = cx - span; ix <= cx + span; ++ix) {
        const double d = std::hypot(ix * r - rock.x, iy * r - rock.y) / rock.radius_xy;
        if (d < 1.0) {raise(ix, iy, base + rock.height * std::sqrt(1.0 - d * d));}
      }
    }
  }
  for (const auto & box : config.boxes) {
    const double top = ground(box.x, box.y) + box.height;
    const int x0 = static_cast<int>(std::ceil((box.x - box.half_x) / r));
    const int x1 = static_cast<int>(std::floor((box.x + box.half_x) / r));
    const int y0 = static_cast<int>(std::ceil((box.y - box.half_y) / r));
    const int y1 = static_cast<int>(std::floor((box.y + box.half_y) / r));
    for (int iy = y0; iy <= y1; ++iy) {
      for (int ix = x0; ix <= x1; ++ix) {
        raise(ix, iy, top);
      }
    }
  }
  // Coarse blocks: block (bx, by) covers cells [bx * block_, (bx + 1) * block_), whose nodes
  // run one past the last cell.
  bx_ = (nx_ - 1 + block_ - 1) / block_;
  by_ = (ny_ - 1 + block_ - 1) / block_;
  block_max_.assign(static_cast<size_t>(bx_) * by_, -std::numeric_limits<float>::infinity());
  for (int by = 0; by < by_; ++by) {
    for (int bx = 0; bx < bx_; ++bx) {
      double highest = -std::numeric_limits<double>::infinity();
      const int y1 = std::min(ny_ - 1, (by + 1) * block_);
      const int x1 = std::min(nx_ - 1, (bx + 1) * block_);
      for (int iy = by * block_; iy <= y1; ++iy) {
        for (int ix = bx * block_; ix <= x1; ++ix) {
          highest = std::max(highest, node(ix, iy));
        }
      }
      block_max_[static_cast<size_t>(by) * bx_ + bx] = static_cast<float>(highest);
    }
  }
}

double World::ground(double x, double y) const
{
  double z = config_.slope_x * x + config_.slope_y * y;
  for (const auto & w : config_.waves) {
    z += w.amplitude * std::sin(w.kx * x + w.ky * y + w.phase);
  }
  for (const auto & c : config_.craters) {
    const double d = std::hypot(x - c.x, y - c.y);
    if (d < 2.5 * c.radius) {z += crater_profile(c, d);}
  }
  return z;
}

Eigen::Vector2d World::ground_gradient(double x, double y) const
{
  Eigen::Vector2d g(config_.slope_x, config_.slope_y);
  for (const auto & w : config_.waves) {
    const double c = w.amplitude * std::cos(w.kx * x + w.ky * y + w.phase);
    g += Eigen::Vector2d(c * w.kx, c * w.ky);
  }
  for (const auto & c : config_.craters) {
    const double dx = x - c.x, dy = y - c.y;
    const double d = std::hypot(dx, dy);
    if (d < 2.5 * c.radius && d > 1e-9) {
      g += crater_slope(c, d) * Eigen::Vector2d(dx / d, dy / d);
    }
  }
  return g;
}

bool World::inside(double x, double y) const
{
  return x >= 0.0 && y >= 0.0 && x <= config_.size_x && y <= config_.size_y;
}

double World::surface(double x, double y) const
{
  if (!inside(x, y)) {return ground(x, y);}
  const double fx = x / config_.resolution, fy = y / config_.resolution;
  const int ix = std::min(nx_ - 2, static_cast<int>(fx));
  const int iy = std::min(ny_ - 2, static_cast<int>(fy));
  const double tx = fx - ix, ty = fy - iy;
  const double low = node(ix, iy) * (1.0 - tx) + node(ix + 1, iy) * tx;
  const double high = node(ix, iy + 1) * (1.0 - tx) + node(ix + 1, iy + 1) * tx;
  return low * (1.0 - ty) + high * ty;
}

std::optional<RayHit> World::cast(
  const Eigen::Vector3d & origin, const Eigen::Vector3d & direction,
  double min_range, double max_range) const
{
  const double r = config_.resolution;
  const double horizontal = std::hypot(direction.x(), direction.y());
  // March so that no cell is skipped horizontally; a vertical ray takes range-sized steps.
  const double fine = horizontal > 1e-6 ? 0.5 * r / horizontal : 0.5 * r;
  const double block_size = block_ * r;
  double s = min_range;
  Eigen::Vector3d p = origin + s * direction;
  if (inside(p.x(), p.y()) && below(p) <= 0.0) {
    return std::nullopt;  // the ray starts under the surface
  }
  while (s < max_range) {
    p = origin + s * direction;
    if (!inside(p.x(), p.y())) {
      // Outside: nothing to hit unless the ray re-enters, which a sensor inside never does.
      const bool leaving =
        (p.x() < 0.0 && direction.x() <= 0.0) || (p.x() > config_.size_x && direction.x() >= 0.0) ||
        (p.y() < 0.0 && direction.y() <= 0.0) || (p.y() > config_.size_y && direction.y() >= 0.0);
      if (leaving) {return std::nullopt;}
      s += fine;
      continue;
    }
    // Coarse skip: if the ray stays above the highest node of this block until it leaves the
    // block, jump to the exit.
    if (horizontal > 1e-6) {
      const int bx = std::min(bx_ - 1, static_cast<int>(p.x() / block_size));
      const int by = std::min(by_ - 1, static_cast<int>(p.y() / block_size));
      double exit = std::numeric_limits<double>::infinity();
      if (direction.x() > 1e-12) {
        exit = std::min(exit, ((bx + 1) * block_size - p.x()) / direction.x());
      } else if (direction.x() < -1e-12) {
        exit = std::min(exit, (bx * block_size - p.x()) / direction.x());
      } else {
        // Otherwise there is nothing to do.
      }
      if (direction.y() > 1e-12) {
        exit = std::min(exit, ((by + 1) * block_size - p.y()) / direction.y());
      } else if (direction.y() < -1e-12) {
        exit = std::min(exit, (by * block_size - p.y()) / direction.y());
      } else {
        // Otherwise there is nothing to do.
      }
      const double top = block_max_[static_cast<size_t>(by) * bx_ + bx];
      const double z_exit = p.z() + exit * direction.z();
      if (std::isfinite(exit) && std::min(p.z(), z_exit) > top) {
        s += exit + 1e-6;
        continue;
      }
    }
    const double next = std::min(s + fine, max_range);
    const Eigen::Vector3d q = origin + next * direction;
    if (inside(q.x(), q.y()) && below(q) <= 0.0) {
      // Crossing between s and next: bisect.
      double a = s, b = next;
      for (int i = 0; i < 24; ++i) {
        const double m = 0.5 * (a + b);
        if (below(origin + m * direction) <= 0.0) {b = m;} else {a = m;}
      }
      RayHit hit;
      hit.range = 0.5 * (a + b);
      hit.point = origin + hit.range * direction;
      return hit;
    }
    if (next >= max_range) {break;}
    s = next;
  }
  return std::nullopt;
}

}  // namespace astrobot_sim_lite
