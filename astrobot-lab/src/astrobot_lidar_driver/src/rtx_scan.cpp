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

#include "astrobot_lidar_driver/rtx_scan.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace astrobot_lidar_driver
{

namespace
{

constexpr uint8_t kFloat32 = 7;
constexpr uint8_t kUint32 = 6;

const RawField * find(const RawScan & raw, const char * name, uint8_t datatype, uint32_t count)
{
  for (const RawField & field : raw.fields) {
    if (field.name == name) {
      const bool fits = field.datatype == datatype && field.count == count &&
        field.offset + 4u * count <= raw.point_step;
      return fits ? &field : nullptr;
    }
  }
  return nullptr;
}

template<typename T>
T read(const uint8_t * at)
{
  T value;
  std::memcpy(&value, at, sizeof(T));
  return value;
}

template<typename T>
void write(uint8_t * at, T value)
{
  std::memcpy(at, &value, sizeof(T));
}

}  // namespace

RtxScan::RtxScan(const Config & config)
: config_(config) {}

bool RtxScan::convert(const RawScan & raw, Sweep * sweep, std::string * reason)
{
  sweep->points.clear();
  sweep->dropped = 0;
  const RawField * x = find(raw, "x", kFloat32, 1);
  const RawField * y = find(raw, "y", kFloat32, 1);
  const RawField * z = find(raw, "z", kFloat32, 1);
  const RawField * intensity = find(raw, "intensity", kFloat32, 1);
  const RawField * timestamp = find(raw, "timestamp", kUint32, 2);
  const RawField * channel = find(raw, "channel_id", kUint32, 1);
  if (!x || !y || !z || !intensity || !timestamp || !channel) {
    *reason = "raw scan layout: x y z intensity float32, timestamp 2 x uint32, channel_id uint32";
    return false;
  }
  if (raw.big_endian || raw.point_step == 0 ||
    raw.size != raw.width * static_cast<size_t>(raw.point_step) ||
    (raw.width > 0 && raw.data == nullptr))
  {
    *reason = "raw scan buffer does not match its width and point step";
    return false;
  }
  if (raw.width == 0) {return true;}

  const double min2 = config_.min_range * config_.min_range;
  const double max2 = config_.max_range * config_.max_range;
  int64_t first = std::numeric_limits<int64_t>::max();
  int64_t last = std::numeric_limits<int64_t>::min();
  std::vector<int64_t> times;
  times.reserve(raw.width);
  sweep->points.reserve(raw.width);
  for (size_t i = 0; i < raw.width; ++i) {
    const uint8_t * row = raw.data + i * raw.point_step;
    const int64_t t = static_cast<int64_t>(read<uint64_t>(row + timestamp->offset));
    first = std::min(first, t);
    last = std::max(last, t);
    Point p;
    p.x = read<float>(row + x->offset);
    p.y = read<float>(row + y->offset);
    p.z = read<float>(row + z->offset);
    p.intensity = read<float>(row + intensity->offset);
    p.ring = static_cast<uint16_t>(read<uint32_t>(row + channel->offset));
    p.time = 0.0;
    const double range2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
      static_cast<double>(p.z) * p.z;
    bool keep = std::isfinite(range2) && std::isfinite(p.intensity) && range2 >= min2 &&
      range2 <= max2;
    if (keep) {
      const double base[3] = {p.x + config_.base_from_lidar[0], p.y + config_.base_from_lidar[1],
        p.z + config_.base_from_lidar[2]};
      bool inside = true;
      for (int axis = 0; axis < 3; ++axis) {
        inside = inside && base[axis] >= config_.crop_min[axis] &&
          base[axis] <= config_.crop_max[axis];
      }
      keep = !inside;
    }
    if (keep) {
      sweep->points.push_back(p);
      times.push_back(t);
    } else {
      ++sweep->dropped;
    }
  }
  // The header is stamped when the scan is complete, so it is never before the last point.
  const int64_t offset = raw.header_ns - last;
  if (!have_offset_ || offset < offset_ns_) {
    have_offset_ = true;
    offset_ns_ = offset;
  }
  sweep->stamp_ns = first + offset_ns_;
  for (size_t i = 0; i < times.size(); ++i) {
    sweep->points[i].time = 1e-9 * static_cast<double>(times[i] - first);
  }
  const auto earlier = [](const Point & a, const Point & b) {return a.time < b.time;};
  if (!std::is_sorted(sweep->points.begin(), sweep->points.end(), earlier)) {
    std::stable_sort(sweep->points.begin(), sweep->points.end(), earlier);
  }
  return true;
}

std::vector<Chunk> RtxScan::chunks(const Sweep & sweep)
{
  std::vector<Chunk> out;
  const int n = std::max(1, config_.chunks_per_scan);
  const double slice = config_.scan_period / n;
  size_t at = 0;
  for (int k = 0; k < n && at < sweep.points.size(); ++k) {
    // The last slice takes whatever is left (a point exactly at the scan period).
    const double end = k + 1 == n ? std::numeric_limits<double>::infinity() : slice * (k + 1);
    size_t stop = at;
    while (stop < sweep.points.size() && sweep.points[stop].time < end) {++stop;}
    if (stop > at) {
      Chunk chunk;
      chunk.stamp_ns = sweep.stamp_ns + static_cast<int64_t>(std::llround(1e9 * slice * (k + 0.5)));
      chunk.sequence = next_sequence_++;
      chunk.first = at;
      chunk.count = stop - at;
      out.push_back(chunk);
    }
    at = stop;
  }
  return out;
}

std::vector<uint8_t> encode_sweep(const Sweep & sweep)
{
  std::vector<uint8_t> data(sweep.points.size() * kSweepPointStep, 0);
  for (size_t i = 0; i < sweep.points.size(); ++i) {
    const Point & p = sweep.points[i];
    uint8_t * row = data.data() + i * kSweepPointStep;
    write(row, p.x);
    write(row + 4, p.y);
    write(row + 8, p.z);
    write(row + 12, p.intensity);
    write(row + 16, p.time);
    write(row + 24, p.ring);
    write(row + 28, static_cast<uint32_t>(p.ring));
  }
  return data;
}

std::vector<uint8_t> encode_chunk(
  const Sweep & sweep, const Chunk & chunk, const std::array<uint8_t, 16> & capture,
  double intensity_scale)
{
  std::vector<uint8_t> data(chunk.count * kChunkPointStep, 0);
  for (size_t i = 0; i < chunk.count; ++i) {
    const Point & p = sweep.points[chunk.first + i];
    uint8_t * row = data.data() + i * kChunkPointStep;
    write(row, p.x);
    write(row + 4, p.y);
    write(row + 8, p.z);
    write(row + 12, std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z));
    const double scaled = std::round(static_cast<double>(p.intensity) * intensity_scale);
    row[16] = static_cast<uint8_t>(std::min(255.0, std::max(1.0, scaled)));
    write(row + 20, chunk.sequence);
    std::memcpy(row + 24, capture.data(), 16);
  }
  return data;
}

}  // namespace astrobot_lidar_driver
