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


#include "astrobot_groundmap/ground_map_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "astrobot_groundmap/cost.hpp"
#include "astrobot_interfaces/msg/ground_grid.hpp"
#include "astrobot_interfaces/msg/ground_map_status.hpp"
#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/lio_status.hpp"
#include "astrobot_interfaces/msg/registered_sweep.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "astrobot_groundmap/ground_estimate.hpp"
#include "astrobot_groundmap/ground_map.hpp"

namespace astrobot_groundmap
{

namespace
{

using astrobot_interfaces::msg::GroundGrid;
using astrobot_interfaces::msg::GroundMapStatus;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::msg::KeyframePose;
using astrobot_interfaces::msg::LioStatus;
using astrobot_interfaces::msg::RegisteredSweep;

Pose to_pose(const geometry_msgs::msg::Pose & msg)
{
  Pose pose = Pose::Identity();
  pose.translation() = Vector3(msg.position.x, msg.position.y, msg.position.z);
  const Eigen::Quaterniond q(
    msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
  if (q.norm() > 1e-9) {pose.linear() = q.normalized().toRotationMatrix();}
  return pose;
}

double ms_since(const std::chrono::steady_clock::time_point & began)
{
  return 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
}

}  // namespace

class GroundMapNode : public rclcpp::Node
{
public:
  explicit GroundMapNode(const rclcpp::NodeOptions & options)
  : Node("groundmap", options)
  {
    Config config;
    config.resolution = declare_parameter("resolution", config.resolution);
    config.patch_spacing = declare_parameter("patch_spacing", config.patch_spacing);
    config.reattach_distance = declare_parameter("reattach_distance", config.reattach_distance);
    config.max_range = declare_parameter("max_range", config.max_range);
    // The memory ceiling: 4 KiB a block at the default sizes.
    config.max_blocks = static_cast<size_t>(
      declare_parameter("max_blocks", static_cast<int64_t>(config.max_blocks)));
    // Sensor noise model: range (m) and angle (rad) standard deviations, and a floor (m).
    config.range_sigma = declare_parameter("range_sigma", config.range_sigma);
    config.angle_sigma = declare_parameter("angle_sigma", config.angle_sigma);
    config.floor_sigma = declare_parameter("floor_sigma", config.floor_sigma);
    const std::vector<double> sensor = declare_parameter(
      "sensor_in_base", std::vector<double>{config.sensor_in_base.x(), config.sensor_in_base.y(),
        config.sensor_in_base.z()});
    if (sensor.size() != 3) {throw std::invalid_argument("sensor_in_base needs three values");}
    config.sensor_in_base = Vector3(sensor[0], sensor[1], sensor[2]);
    GroundConfig ground;
    ground.radius = declare_parameter("ground_radius", ground.radius);
    ground.fine_radius = declare_parameter("ground_fine_radius", ground.fine_radius);
    ground.above = declare_parameter("ground_above", ground.above);
    CostConfig cost;
    cost.step_free = declare_parameter("cost_step_free", cost.step_free);
    cost.step_lethal = declare_parameter("cost_step_lethal", cost.step_lethal);
    cost.slope_free = declare_parameter("cost_slope_free", cost.slope_free);
    cost.slope_lethal = declare_parameter("cost_slope_lethal", cost.slope_lethal);
    cost.roughness_free = declare_parameter("cost_roughness_free", cost.roughness_free);
    cost.roughness_full = declare_parameter("cost_roughness_full", cost.roughness_full);
    cost.drop_lethal = declare_parameter("cost_drop_lethal", cost.drop_lethal);
    cost.drop_reach = declare_parameter("cost_drop_reach", cost.drop_reach);
    cost.flank = declare_parameter("cost_flank", cost.flank);

    // The window around the rover (odometry frame) and the tiles of the map (map frame).
    const double local_size = declare_parameter("local_size", 20.0);
    local_period_ = 1.0 / declare_parameter("local_rate", 2.0);
    tile_cells_ = static_cast<int>(declare_parameter("tile_cells", 64));
    tile_period_ = 1.0 / declare_parameter("tile_rate", 1.0);
    // The budget of one tick: tiles nearest to the rover first, the rest wait.
    tiles_per_tick_ = static_cast<int>(declare_parameter("tiles_per_tick", 8));
    resolution_ = config.resolution;
    max_range_ = config.max_range;
    local_cells_ = static_cast<int>(std::lround(local_size / resolution_));
    // What the ground estimate needs to see around a tile.
    margin_ = static_cast<int>(std::ceil(ground.radius / resolution_)) + 2;
    if (std::max(cost.drop_reach, cost.flank) > margin_ * resolution_) {
      throw std::invalid_argument("cost_drop_reach and cost_flank must fit in the ground radius");
    }
    const size_t max_cells = GroundGrid::MAX_CELLS;
    if (local_cells_ < 1 || static_cast<size_t>(local_cells_) * local_cells_ > max_cells ||
      tile_cells_ < 1 || static_cast<size_t>(tile_cells_) * tile_cells_ > max_cells ||
      tiles_per_tick_ < 1 || !(local_period_ > 0.0) || !(tile_period_ > 0.0))
    {
      throw std::invalid_argument("local window, tile size or rates out of range");
    }
    map_ = std::make_unique<GroundMap>(config);
    estimator_ = std::make_unique<GroundEstimator>(ground);
    cost_estimator_ = std::make_unique<CostEstimator>(cost);
    const size_t side = static_cast<size_t>(std::max(local_cells_, tile_cells_ + 2 * margin_));
    cells_.resize(side * side);
    ground_.resize(side * side);
    cost_.resize(side * side);
    reason_.resize(side * side);
    grid_.cost.reserve(max_cells);
    grid_.reason.reserve(max_cells);
    for (auto * layer : {&grid_.ground, &grid_.relief, &grid_.slope_x, &grid_.slope_y,
        &grid_.roughness, &grid_.spread})
    {
      layer->reserve(max_cells);
    }

    local_pub_ = create_publisher<GroundGrid>("groundmap/local", rclcpp::QoS(1));
    tile_pub_ = create_publisher<GroundGrid>("groundmap/tiles", rclcpp::QoS(64));
    status_pub_ = create_publisher<GroundMapStatus>("groundmap/status", rclcpp::QoS(10));
    sweep_sub_ = create_subscription<RegisteredSweep>(
      "lio/registered_sweep", rclcpp::QoS(10),
      [this](RegisteredSweep::ConstSharedPtr msg) {on_sweep(*msg);});
    correction_sub_ = create_subscription<KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable(),
      [this](KeyframeCorrection::ConstSharedPtr msg) {on_correction(*msg);});
    status_sub_ = create_subscription<LioStatus>(
      "lio/status", rclcpp::QoS(10),
      [this](LioStatus::ConstSharedPtr msg) {tie_distance_ = msg->distance_since_anchor;});
  }

private:
  using Tile = std::pair<int32_t, int32_t>;

  void on_sweep(const RegisteredSweep & msg)
  {
    if (has_epoch_ && msg.epoch != epoch_) {
      // The odometry restarted: its frame is new. The map and its keyframes go on.
      map_->restart();
    }
    epoch_ = msg.epoch;
    has_epoch_ = true;
    const Pose odom_from_base = to_pose(msg.odom_from_body);
    Vector3 up(-msg.gravity_in_body.x, -msg.gravity_in_body.y, -msg.gravity_in_body.z);
    if (!(up.norm() > 0.5)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "sweep without a gravity direction: not used");
      return;
    }
    up.normalize();
    const auto began = std::chrono::steady_clock::now();
    map_->add_sweep(
      msg.keyframe_id, msg.is_keyframe, odom_from_base, map_from_odom_, up, tie_distance_,
      msg.points.empty() ? nullptr : &msg.points[0], msg.points.size() / 3);
    add_ms_ += ms_since(began);
    ++adds_;
    const Vector3 rover = map_from_odom_ * odom_from_base.translation();
    mark(
      rover.x() - max_range_, rover.y() - max_range_, rover.x() + max_range_,
      rover.y() + max_range_);

    const double t = rclcpp::Time(msg.header.stamp).seconds();
    if (t < last_local_ || t - last_local_ >= local_period_ - 1e-6) {
      last_local_ = t;
      publish_local(msg, odom_from_base.translation());
    }
    if (t < last_tiles_ || t - last_tiles_ >= tile_period_ - 1e-6) {
      last_tiles_ = t;
      publish_tiles(msg, rover);
      publish_status(msg);
    }
  }

  void on_correction(const KeyframeCorrection & msg)
  {
    if (msg.revision != pending_revision_) {
      if (!pending_.empty() || parts_seen_ > 0) {++revisions_missed_;}
      pending_.clear();
      pending_revision_ = msg.revision;
      parts_seen_ = 0;
    }
    pending_.insert(pending_.end(), msg.keyframes.begin(), msg.keyframes.end());
    ++parts_seen_;
    if (parts_seen_ < msg.parts) {return;}
    // Complete: the revision is applied as one.
    if (applied_revision_ != 0 && msg.parent_revision != applied_revision_) {
      ++revisions_missed_;
    }
    bool moved = false;
    for (const KeyframePose & keyframe : pending_) {
      moved = map_->correct(keyframe.keyframe_id, to_pose(keyframe.map_from_body)) || moved;
    }
    map_from_odom_ = to_pose(msg.map_from_odom);
    applied_revision_ = msg.revision;
    pending_.clear();
    parts_seen_ = 0;
    pending_revision_ = 0;
    double min_x, min_y, max_x, max_y;
    if (msg.correction && moved && map_->bounds(&min_x, &min_y, &max_x, &max_y)) {
      // Patches moved: every tile is recomposed, within the budget, nearest first.
      mark(min_x, min_y, max_x, max_y);
    }
  }

  void mark(double min_x, double min_y, double max_x, double max_y)
  {
    const double size = tile_cells_ * resolution_;
    for (int32_t ty = static_cast<int32_t>(std::floor(min_y / size));
      ty <= static_cast<int32_t>(std::floor(max_y / size)); ++ty)
    {
      for (int32_t tx = static_cast<int32_t>(std::floor(min_x / size));
        tx <= static_cast<int32_t>(std::floor(max_x / size)); ++tx)
      {
        dirty_.insert({tx, ty});
      }
    }
  }

  /// Fill the layers of `grid_` from the centre `width` x `height` of the working buffers,
  /// which are `side` wide and start `offset` cells before it.
  bool fill(int side, int offset, int width, int height)
  {
    const size_t count = static_cast<size_t>(width) * height;
    grid_.width = static_cast<uint32_t>(width);
    grid_.height = static_cast<uint32_t>(height);
    grid_.resolution = static_cast<float>(resolution_);
    for (auto * layer : {&grid_.ground, &grid_.relief, &grid_.slope_x, &grid_.slope_y,
        &grid_.roughness, &grid_.spread})
    {
      layer->resize(count);
    }
    grid_.cost.resize(count);
    grid_.reason.resize(count);
    // Costed on the whole working buffer: a drop or a flank reaches across the edge of a tile.
    cost_estimator_->estimate(
      ground_.data(), side, static_cast<int>(height + 2 * offset), resolution_, cost_.data(),
      reason_.data());
    bool any = false;
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        const size_t from = static_cast<size_t>(row + offset) * side + column + offset;
        const size_t to = static_cast<size_t>(row) * width + column;
        const Ground & g = ground_[from];
        grid_.ground[to] = g.ground;
        grid_.relief[to] = g.relief;
        grid_.slope_x[to] = g.slope_x;
        grid_.slope_y[to] = g.slope_y;
        grid_.roughness[to] = g.roughness;
        grid_.spread[to] = cells_[from].spread;
        grid_.cost[to] = cost_[from];
        grid_.reason[to] = reason_[from];
        any = any || !std::isnan(g.ground);
      }
    }
    return any;
  }

  void publish_local(const RegisteredSweep & sweep, const Vector3 & rover_odom)
  {
    const auto began = std::chrono::steady_clock::now();
    const int n = local_cells_;
    // On the cell lattice of the odometry frame, so that cells do not shimmer as the rover moves.
    const double half = 0.5 * n * resolution_;
    const double ox = std::floor((rover_odom.x() - half) / resolution_) * resolution_;
    const double oy = std::floor((rover_odom.y() - half) / resolution_) * resolution_;
    map_->compose(ox, oy, n, n, cells_.data(), &map_from_odom_);
    estimator_->estimate(cells_.data(), n, n, resolution_, ground_.data());
    grid_.header = sweep.header;
    grid_.kind = GroundGrid::LOCAL;
    grid_.epoch = epoch_;
    grid_.revision = applied_revision_;
    grid_.tile_x = 0;
    grid_.tile_y = 0;
    grid_.origin_x = ox;
    grid_.origin_y = oy;
    fill(n, 0, n, n);
    local_pub_->publish(grid_);
    local_ms_ = ms_since(began);
  }

  void publish_tiles(const RegisteredSweep & sweep, const Vector3 & rover_map)
  {
    const auto began = std::chrono::steady_clock::now();
    const double size = tile_cells_ * resolution_;
    // The nearest tiles first; what does not fit the budget of this tick waits.
    order_.clear();
    for (const Tile & tile : dirty_) {
      const double dx = (tile.first + 0.5) * size - rover_map.x();
      const double dy = (tile.second + 0.5) * size - rover_map.y();
      order_.push_back({dx * dx + dy * dy, tile});
    }
    const size_t count = std::min(order_.size(), static_cast<size_t>(tiles_per_tick_));
    std::partial_sort(order_.begin(), order_.begin() + count, order_.end());
    const int side = tile_cells_ + 2 * margin_;
    for (size_t i = 0; i < count; ++i) {
      const Tile tile = order_[i].second;
      dirty_.erase(tile);
      const double ox = tile.first * size, oy = tile.second * size;
      map_->compose(
        ox - margin_ * resolution_, oy - margin_ * resolution_, side, side, cells_.data());
      estimator_->estimate(cells_.data(), side, side, resolution_, ground_.data());
      grid_.header.stamp = sweep.header.stamp;
      grid_.header.frame_id = map_frame_;
      grid_.kind = GroundGrid::TILE;
      grid_.epoch = epoch_;
      grid_.revision = applied_revision_;
      grid_.tile_x = tile.first;
      grid_.tile_y = tile.second;
      grid_.origin_x = ox;
      grid_.origin_y = oy;
      // A tile with nothing in it is sent only to clear one that was sent with something.
      const bool any = fill(side, margin_, tile_cells_, tile_cells_);
      if (any) {
        sent_.insert(tile);
      } else if (sent_.erase(tile) == 0) {
        continue;
      } else {
        // Otherwise there is nothing to do.
      }
      tile_pub_->publish(grid_);
    }
    tiles_ms_ = ms_since(began);
  }

  void publish_status(const RegisteredSweep & sweep)
  {
    const Stats & stats = map_->stats();
    GroundMapStatus status;
    status.header.stamp = sweep.header.stamp;
    status.header.frame_id = map_frame_;
    status.epoch = epoch_;
    status.revision = applied_revision_;
    status.revisions_missed = revisions_missed_;
    status.patches = static_cast<uint32_t>(stats.patches);
    status.bytes = stats.bytes;
    status.returns_used = stats.returns_used;
    status.returns_dropped = stats.returns_dropped;
    status.patches_dropped = stats.patches_dropped;
    status.tiles_pending = static_cast<uint32_t>(dirty_.size());
    status.add_ms = static_cast<float>(adds_ > 0 ? add_ms_ / adds_ : 0.0);
    status.local_ms = static_cast<float>(local_ms_);
    status.tiles_ms = static_cast<float>(tiles_ms_);
    status_pub_->publish(status);
    add_ms_ = 0.0;
    adds_ = 0;
  }

  std::unique_ptr<GroundMap> map_;
  std::unique_ptr<GroundEstimator> estimator_;
  std::vector<Composed> cells_;
  std::vector<Ground> ground_;
  std::unique_ptr<CostEstimator> cost_estimator_;
  std::vector<uint8_t> cost_, reason_;
  GroundGrid grid_;
  std::string map_frame_{"map"};
  double resolution_{0.1};
  double max_range_{8.0};
  int local_cells_{200};
  int tile_cells_{64};
  int margin_{12};
  int tiles_per_tick_{8};
  double local_period_{0.5};
  double tile_period_{1.0};
  double last_local_{-std::numeric_limits<double>::infinity()};
  double last_tiles_{-std::numeric_limits<double>::infinity()};

  Pose map_from_odom_{Pose::Identity()};
  double tie_distance_{0.0};
  bool has_epoch_{false};
  uint64_t epoch_{0};
  uint64_t applied_revision_{0};
  uint64_t pending_revision_{0};
  uint32_t parts_seen_{0};
  uint32_t revisions_missed_{0};
  std::vector<KeyframePose> pending_;
  std::set<Tile> dirty_;
  std::set<Tile> sent_;
  std::vector<std::pair<double, Tile>> order_;
  double add_ms_{0.0};
  int adds_{0};
  double local_ms_{0.0};
  double tiles_ms_{0.0};

  rclcpp::Publisher<GroundGrid>::SharedPtr local_pub_;
  rclcpp::Publisher<GroundGrid>::SharedPtr tile_pub_;
  rclcpp::Publisher<GroundMapStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<RegisteredSweep>::SharedPtr sweep_sub_;
  rclcpp::Subscription<KeyframeCorrection>::SharedPtr correction_sub_;
  rclcpp::Subscription<LioStatus>::SharedPtr status_sub_;
};

rclcpp::Node::SharedPtr make_ground_map_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<GroundMapNode>(options);
}

}  // namespace astrobot_groundmap

RCLCPP_COMPONENTS_REGISTER_NODE(astrobot_groundmap::GroundMapNode)
