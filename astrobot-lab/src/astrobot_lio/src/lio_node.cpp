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

#include "astrobot_lio/lio_node.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/lio_status.hpp"
#include "astrobot_interfaces/msg/registered_sweep.hpp"
#include "astrobot_lio/estimator.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace astrobot_lio
{

namespace
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using astrobot_interfaces::msg::KeyframeCorrection;
using astrobot_interfaces::msg::LioStatus;
using astrobot_interfaces::msg::RegisteredSweep;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

double seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

builtin_interfaces::msg::Time to_stamp(double t)
{
  builtin_interfaces::msg::Time stamp;
  const double whole = std::floor(t);
  stamp.sec = static_cast<int32_t>(whole);
  stamp.nanosec = static_cast<uint32_t>(std::min(999999999.0, std::round((t - whole) * 1e9)));
  return stamp;
}

/// x y z roll pitch yaw (m, rad; yaw then pitch then roll) to a pose.
bool pose_from_parameter(const std::vector<double> & v, Pose * out)
{
  if (v.size() != 6) {return false;}
  for (const double x : v) {
    if (!std::isfinite(x)) {return false;}
  }
  *out = Pose::Identity();
  out->linear() = (Eigen::AngleAxisd(v[5], Vector3::UnitZ()) *
    Eigen::AngleAxisd(v[4], Vector3::UnitY()) *
    Eigen::AngleAxisd(v[3], Vector3::UnitX())).toRotationMatrix();
  out->translation() = Vector3(v[0], v[1], v[2]);
  return true;
}

geometry_msgs::msg::Pose to_msg(const Pose & pose)
{
  geometry_msgs::msg::Pose msg;
  const Eigen::Quaterniond q(pose.linear());
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  return msg;
}

geometry_msgs::msg::Transform to_transform(const Pose & pose)
{
  geometry_msgs::msg::Transform msg;
  const Eigen::Quaterniond q(pose.linear());
  msg.translation.x = pose.translation().x();
  msg.translation.y = pose.translation().y();
  msg.translation.z = pose.translation().z();
  msg.rotation.x = q.x();
  msg.rotation.y = q.y();
  msg.rotation.z = q.z();
  msg.rotation.w = q.w();
  return msg;
}

const PointField * find_field(const PointCloud2 & cloud, const std::string & name)
{
  for (const PointField & field : cloud.fields) {
    if (field.name == name) {return &field;}
  }
  return nullptr;
}

class LioNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LioNode(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("lio", options)
  {
    declare_parameter("gravity", std::numeric_limits<double>::quiet_NaN());
    declare_parameter("base_from_imu", std::vector<double>{});
    declare_parameter("base_from_lidar", std::vector<double>{});
    declare_parameter("map_frame", "map");
    declare_parameter("odom_frame", "odom");
    declare_parameter("base_frame", "base_link");
    declare_parameter("time_field", "time");
    declare_parameter("max_speed", 0.0);
    declare_parameter("publish_tf", true);
    declare_parameter("imu_wait", 0.01);
    declare_parameter("background_back_end", true);
    declare_parameter("accel_noise", 0.0);
    declare_parameter("gyro_noise", 0.0);
    declare_parameter("sweep_downsample", 0.0);
    declare_parameter("sweep_range", 10.0);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    EstimatorConfig config;
    config.odometry.gravity = get_parameter("gravity").as_double();
    if (!(config.odometry.gravity > 0.0)) {
      RCLCPP_ERROR(get_logger(), "parameter 'gravity' must be set (m/s^2, 1.62 on the Moon)");
      return CallbackReturn::FAILURE;
    }
    if (!pose_from_parameter(
        get_parameter("base_from_imu").as_double_array(), &config.odometry.base_from_imu) ||
      !pose_from_parameter(
        get_parameter("base_from_lidar").as_double_array(), &config.odometry.base_from_lidar))
    {
      RCLCPP_ERROR(
        get_logger(), "'base_from_imu' and 'base_from_lidar' must be set: x y z roll pitch yaw");
      return CallbackReturn::FAILURE;
    }
    config.odometry.max_speed = get_parameter("max_speed").as_double();
    config.mapper.background = get_parameter("background_back_end").as_bool();
    // White noise densities of the IMU (per sqrt(Hz)); 0 keeps the estimator's defaults.
    if (get_parameter("accel_noise").as_double() > 0.0) {
      config.odometry.imu_noise.accel = get_parameter("accel_noise").as_double();
    }
    if (get_parameter("gyro_noise").as_double() > 0.0) {
      config.odometry.imu_noise.gyro = get_parameter("gyro_noise").as_double();
    }
    config.odometry.sweep_downsample = get_parameter("sweep_downsample").as_double();
    config.odometry.sweep_range = get_parameter("sweep_range").as_double();
    map_frame_ = get_parameter("map_frame").as_string();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    time_field_ = get_parameter("time_field").as_string();
    publish_tf_ = get_parameter("publish_tf").as_bool();
    imu_wait_ = get_parameter("imu_wait").as_double();
    translation_threshold_ = config.odometry.min_translation_information;
    rotation_threshold_ = config.odometry.min_rotation_information;
    try {
      estimator_ = std::make_unique<Estimator>(config);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "estimator configuration refused: %s", error.what());
      return CallbackReturn::FAILURE;
    }
    for (Pending & pending : pending_) {
      pending.xyz.reserve(3 * RegisteredSweep::MAX_POINTS);
      pending.offsets.reserve(RegisteredSweep::MAX_POINTS);
      pending.used = false;
    }
    sweep_msg_.points.reserve(3 * RegisteredSweep::MAX_POINTS);
    correction_msg_.keyframes.reserve(KeyframeCorrection::MAX_KEYFRAMES);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
    sweep_pub_ = create_publisher<RegisteredSweep>("registered_sweep", rclcpp::QoS(10));
    // Kept for late joiners (transient local): a node that starts after the estimator still
    // learns map <- odom, which only a new revision would otherwise tell it.
    correction_pub_ = create_publisher<KeyframeCorrection>(
      "keyframe_correction", rclcpp::QoS(200).reliable().transient_local());
    status_pub_ = create_publisher<LioStatus>("status", rclcpp::QoS(10));
    if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);}
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::QoS(rclcpp::KeepLast(400)).best_effort(),
      [this](const sensor_msgs::msg::Imu & msg) {on_imu(msg);});
    points_sub_ = create_subscription<PointCloud2>(
      "points", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      [this](const PointCloud2 & msg) {on_points(msg);});
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    active_ = true;
    return rclcpp_lifecycle::LifecycleNode::on_activate(state);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    active_ = false;
    return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    release();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    release();
    return CallbackReturn::SUCCESS;
  }

private:
  struct Pending
  {
    bool used{false};
    double t_start{0.0};
    double t_end{0.0};
    std::vector<float> xyz;
    std::vector<float> offsets;
  };

  void release()
  {
    active_ = false;
    imu_sub_.reset();
    points_sub_.reset();
    odom_pub_.reset();
    sweep_pub_.reset();
    correction_pub_.reset();
    status_pub_.reset();
    tf_.reset();
    estimator_.reset();
  }

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    if (!active_ || !estimator_) {return;}
    ImuMeasurement m;
    m.t = seconds(msg.header.stamp);
    m.gyro = Vector3(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
    m.accel = Vector3(
      msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
    if (!m.gyro.allFinite() || !m.accel.allFinite() || !std::isfinite(m.t)) {
      ++rejected_imu_;
      return;
    }
    if (!estimator_->add_imu(m)) {++rejected_imu_;}
    last_imu_time_ = std::max(last_imu_time_, m.t);
    process_ready(false);
  }

  void on_points(const PointCloud2 & cloud)
  {
    if (!active_ || !estimator_) {return;}
    // Take the free slot; with both taken the IMU is not keeping up: go on without waiting.
    if (pending_[0].used && pending_[1].used) {process_ready(true);}
    Pending & slot = pending_[0].used ? pending_[1] : pending_[0];
    if (!parse(cloud, &slot)) {
      ++rejected_clouds_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "point cloud refused: %s", refusal_);
      return;
    }
    slot.used = true;
    process_ready(false);
  }

  /// Read x y z and the per-point time out of a cloud. Nothing is assumed about its layout
  /// beyond what its own fields say; anything inconsistent refuses the whole cloud.
  bool parse(const PointCloud2 & cloud, Pending * out)
  {
    const PointField * fx = find_field(cloud, "x");
    const PointField * fy = find_field(cloud, "y");
    const PointField * fz = find_field(cloud, "z");
    const PointField * ft = find_field(cloud, time_field_);
    if (fx == nullptr || fy == nullptr || fz == nullptr || ft == nullptr) {
      refusal_ = "a field is missing (x, y, z or the time field)";
      return false;
    }
    if (fx->datatype != PointField::FLOAT32 || fy->datatype != PointField::FLOAT32 ||
      fz->datatype != PointField::FLOAT32)
    {
      refusal_ = "x, y, z are not float32";
      return false;
    }
    const bool time_is_double = ft->datatype == PointField::FLOAT64;
    if (!time_is_double && ft->datatype != PointField::FLOAT32) {
      refusal_ = "the time field is neither float32 nor float64";
      return false;
    }
    const size_t step = cloud.point_step;
    const size_t count = static_cast<size_t>(cloud.width) * cloud.height;
    const size_t time_size = time_is_double ? 8 : 4;
    if (cloud.is_bigendian || step == 0 || fx->offset + 4 > step || fy->offset + 4 > step ||
      fz->offset + 4 > step || ft->offset + time_size > step)
    {
      refusal_ = "the fields do not fit the point step";
      return false;
    }
    if (count > RegisteredSweep::MAX_POINTS || cloud.data.size() < count * step) {
      refusal_ = "the data is shorter than its header says, or the cloud is too large";
      return false;
    }
    const double start = seconds(cloud.header.stamp);
    const Pending & other = out == &pending_[1] ? pending_[0] : pending_[1];
    if (!std::isfinite(start) || start <= last_start_ || (other.used && start <= other.t_start)) {
      refusal_ = "the stamp does not advance";
      return false;
    }
    out->xyz.clear();
    out->offsets.clear();
    double last = 0.0;
    const uint8_t * data = cloud.data.data();
    for (size_t i = 0; i < count; ++i, data += step) {
      float p[3];
      std::memcpy(&p[0], data + fx->offset, 4);
      std::memcpy(&p[1], data + fy->offset, 4);
      std::memcpy(&p[2], data + fz->offset, 4);
      double offset = 0.0;
      if (time_is_double) {
        std::memcpy(&offset, data + ft->offset, 8);
      } else {
        float narrow = 0.0f;
        std::memcpy(&narrow, data + ft->offset, 4);
        offset = narrow;
      }
      if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) {continue;}
      if (!(offset >= 0.0 && offset < 1.0)) {
        refusal_ = "a point time is outside [0, 1) s from the stamp";
        return false;
      }
      out->xyz.push_back(p[0]);
      out->xyz.push_back(p[1]);
      out->xyz.push_back(p[2]);
      out->offsets.push_back(static_cast<float>(offset));
      last = std::max(last, offset);
    }
    out->t_start = start;
    out->t_end = start + last;
    last_start_ = start;
    return true;
  }

  /// Run the sweeps whose IMU has arrived, oldest first; `force` runs the oldest regardless.
  void process_ready(bool force)
  {
    for (int pass = 0; pass < 2; ++pass) {
      Pending * oldest = nullptr;
      for (Pending & pending : pending_) {
        if (pending.used && (oldest == nullptr || pending.t_start < oldest->t_start)) {
          oldest = &pending;
        }
      }
      if (oldest == nullptr) {return;}
      if (!force && last_imu_time_ < oldest->t_end - imu_wait_) {return;}
      force = false;
      process(*oldest);
      oldest->used = false;
    }
  }

  void process(const Pending & sweep)
  {
    const EstimatorOutput & out = estimator_->add_sweep(
      sweep.t_start, sweep.t_end, sweep.xyz.data(), sweep.offsets.data(),
      sweep.offsets.size());
    const builtin_interfaces::msg::Time stamp = to_stamp(sweep.t_end);

    status_msg_.header.stamp = stamp;
    status_msg_.header.frame_id = map_frame_;
    status_msg_.epoch = out.epoch;
    status_msg_.state = static_cast<uint8_t>(out.health);
    status_msg_.degenerate_directions = static_cast<uint8_t>(
      out.sweep.degenerate_translations + out.sweep.degenerate_rotations);
    for (int i = 0; i < 6; ++i) {
      const double threshold = 10.0 * (i < 3 ? translation_threshold_ : rotation_threshold_);
      status_msg_.observability[i] =
        static_cast<float>(std::min(1.0, out.sweep.observability[i] / threshold));
      status_msg_.sigma[i] = static_cast<float>(out.sigma[i]);
    }
    status_msg_.residual_rms = static_cast<float>(out.sweep.residual_rms);
    status_msg_.matched_points = static_cast<uint32_t>(std::max(0, out.sweep.matched));
    status_msg_.distance_since_anchor = static_cast<float>(out.distance_since_anchor);
    status_msg_.time_since_anchor = static_cast<float>(out.time_since_anchor);
    status_msg_.keyframes = static_cast<uint32_t>(estimator_->mapper().keyframes());
    status_msg_.landmarks = 0;
    status_msg_.closures_accepted =
      static_cast<uint32_t>(estimator_->mapper().closures_accepted());
    status_msg_.closures_rejected =
      static_cast<uint32_t>(estimator_->mapper().closures_rejected());
    status_msg_.update_ms = static_cast<float>(out.sweep.update_ms);
    status_msg_.reason = reason(out);
    status_pub_->publish(status_msg_);

    if (out.has_pose) {
      odom_msg_.header.stamp = stamp;
      odom_msg_.header.frame_id = odom_frame_;
      odom_msg_.child_frame_id = base_frame_;
      odom_msg_.pose.pose = to_msg(out.odom_from_base);
      for (int i = 0; i < 6; ++i) {
        odom_msg_.pose.covariance[7 * i] = out.sigma[i] * out.sigma[i];
      }
      odom_pub_->publish(odom_msg_);
      if (tf_) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = odom_frame_;
        transform.child_frame_id = base_frame_;
        transform.transform = to_transform(out.odom_from_base);
        tf_->sendTransform(transform);
        transform.header.frame_id = map_frame_;
        transform.child_frame_id = odom_frame_;
        transform.transform = to_transform(out.map_from_odom);
        tf_->sendTransform(transform);
      }
    }
    if (out.registered) {
      sweep_msg_.header.stamp = stamp;
      sweep_msg_.header.frame_id = odom_frame_;
      sweep_msg_.epoch = out.epoch;
      sweep_msg_.sweep_id = out.sweep_id;
      sweep_msg_.keyframe_id = out.keyframe_id;
      sweep_msg_.is_keyframe = out.is_keyframe;
      sweep_msg_.odom_from_body = to_msg(out.odom_from_base);
      sweep_msg_.keyframe_from_body = to_msg(out.keyframe_from_base);
      sweep_msg_.gravity_in_body.x = -out.up_in_base.x();
      sweep_msg_.gravity_in_body.y = -out.up_in_base.y();
      sweep_msg_.gravity_in_body.z = -out.up_in_base.z();
      sweep_msg_.points.assign(out.points->begin(), out.points->end());
      sweep_pub_->publish(sweep_msg_);
    }
    if (out.revised) {
      const size_t total = out.changed->size();
      const size_t per_part = KeyframeCorrection::MAX_KEYFRAMES;
      const size_t parts = (total + per_part - 1) / per_part;
      correction_msg_.header.stamp = stamp;
      correction_msg_.header.frame_id = map_frame_;
      correction_msg_.epoch = out.epoch;
      correction_msg_.revision = out.revision;
      correction_msg_.parent_revision = out.revision - 1;
      correction_msg_.parts = static_cast<uint16_t>(parts);
      correction_msg_.correction = out.correction;
      correction_msg_.map_from_odom = to_msg(out.map_from_odom);
      for (size_t part = 0; part < parts; ++part) {
        correction_msg_.part = static_cast<uint16_t>(part);
        correction_msg_.keyframes.clear();
        for (size_t i = part * per_part; i < std::min(total, (part + 1) * per_part); ++i) {
          const KeyframeUpdate & update = (*out.changed)[i];
          astrobot_interfaces::msg::KeyframePose pose;
          pose.keyframe_id = update.id;
          pose.stamp = to_stamp(update.stamp);
          pose.map_from_body = to_msg(update.map_from_base);
          correction_msg_.keyframes.push_back(pose);
        }
        correction_pub_->publish(correction_msg_);
      }
    }
  }

  static const char * reason(const EstimatorOutput & out)
  {
    if (out.restarted) {return "odometry restarted";}
    switch (out.sweep.status) {
      case SweepStatus::INITIALIZING: return "waiting for the rover to stand still";
      case SweepStatus::DEAD_RECKONED: return "too few points matched";
      case SweepStatus::GATED: return "scan disagrees with the inertial prediction";
      case SweepStatus::IMU_FAULT: return "inertial data missing";
      case SweepStatus::INVALID: return "sweep unusable";
      default: return out.sweep.degenerate() ? "terrain does not constrain every direction" : "";
    }
  }

  std::unique_ptr<Estimator> estimator_;
  bool active_{false};
  std::string map_frame_, odom_frame_, base_frame_, time_field_;
  bool publish_tf_{true};
  double imu_wait_{0.01};
  double translation_threshold_{3.0};
  double rotation_threshold_{30.0};
  double last_imu_time_{-1.0};
  double last_start_{-1.0};
  Pending pending_[2];
  const char * refusal_{""};
  uint64_t rejected_clouds_{0};
  uint64_t rejected_imu_{0};
  nav_msgs::msg::Odometry odom_msg_;
  RegisteredSweep sweep_msg_;
  KeyframeCorrection correction_msg_;
  LioStatus status_msg_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<RegisteredSweep>::SharedPtr sweep_pub_;
  rclcpp_lifecycle::LifecyclePublisher<KeyframeCorrection>::SharedPtr correction_pub_;
  rclcpp_lifecycle::LifecyclePublisher<LioStatus>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr points_sub_;
};

}  // namespace

std::shared_ptr<rclcpp_lifecycle::LifecycleNode> make_lio_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<LioNode>(options);
}

}  // namespace astrobot_lio
