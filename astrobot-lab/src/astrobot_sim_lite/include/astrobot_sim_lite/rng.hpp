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

#ifndef ASTROBOT_SIM_LITE__RNG_HPP_
#define ASTROBOT_SIM_LITE__RNG_HPP_

#include <cmath>
#include <cstdint>

namespace astrobot_sim_lite
{

/// Deterministic random numbers: the same seed gives the same sequence on every platform and
/// standard library (std:: distributions are implementation-defined).
class Rng
{
public:
  explicit Rng(uint64_t seed)
  : state_(seed + 0x9E3779B97F4A7C15ULL) {}

  /// splitmix64.
  uint64_t next()
  {
    uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  /// Uniform in [0, 1).
  double uniform()
  {
    return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0);
  }

  double uniform(double low, double high)
  {
    return low + (high - low) * uniform();
  }

  /// Standard normal (Box-Muller, one value per call).
  double normal()
  {
    const double u1 = 1.0 - uniform();  // (0, 1]
    const double u2 = uniform();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
  }

  double normal(double mean, double sigma)
  {
    return mean + sigma * normal();
  }

private:
  uint64_t state_;
};

}  // namespace astrobot_sim_lite

#endif  // ASTROBOT_SIM_LITE__RNG_HPP_
