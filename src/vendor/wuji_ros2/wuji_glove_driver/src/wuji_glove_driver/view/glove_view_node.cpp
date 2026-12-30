// Copyright 2026 Wuji Technology
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "wuji_glove_driver/view/glove_view_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "wuji_glove_driver/conversion/joint_angles_conversion.hpp"
#include "wuji_glove_driver/conversion/pose_conversion.hpp"
#include "wuji_glove_driver/conversion/point_cloud_conversion.hpp"
#include "wuji_glove_driver/conversion/tactile_conversion.hpp"
#include "wuji_glove_driver/sdk/glove_session.hpp"
#include "wuji_glove_driver/view/view_conversion.hpp"

namespace wuji_glove_driver::view {
namespace {
using SteadyClock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::Pose;
using TrackedPoses = wuji_msgs::msg::TrackedPoseArray;
using Marker = visualization_msgs::msg::Marker;

std::string checked_string(const char (&value)[32]) {
  const auto end = std::find(std::begin(value), std::end(value), '\0');
  if (end == std::end(value)) {
    throw std::invalid_argument("unterminated SDK frame ID");
  }
  return std::string(std::begin(value), end);
}

geometry_msgs::msg::TransformStamped transform_message(const std::string& parent,
                                                       const std::string& child, const Pose& pose,
                                                       const builtin_interfaces::msg::Time& stamp) {
  geometry_msgs::msg::TransformStamped output;
  output.header.frame_id = parent;
  output.header.stamp = stamp;
  output.child_frame_id = child;
  output.transform.translation.x = pose.position.x;
  output.transform.translation.y = pose.position.y;
  output.transform.translation.z = pose.position.z;
  output.transform.rotation = pose.orientation;
  return output;
}

bool valid_frame(const std::string& value) {
  return !value.empty() && value.front() != '/' &&
         value.find_first_of(" \t\r\n") == std::string::npos;
}
}  // namespace

class GloveViewNode::Impl {
 public:
  Impl(GloveViewNode& node, ViewSdkApi api)
      : node_(node),
        api_(std::move(api)),
        session_(api_.glove,
                 sdk::GloveSessionHooks{{}, {}, [&node]() {
                                          return !rclcpp::ok(
                                              node.get_node_base_interface()->get_context());
                                        }}) {
    node_.declare_parameter<std::string>("serial_number", "");
    node_.declare_parameter<std::string>("endpoint", "");
    side_ = node_.declare_parameter<std::string>("hand_side", "right");
    node_.declare_parameter<double>("connect_timeout", 10.0);
    source_ = node_.declare_parameter<std::string>("pose_source", "sdk");
    world_ = node_.declare_parameter<std::string>("world_frame", "world");
    rate_ = node_.declare_parameter<double>("publish_rate", 30.0);
    data_timeout_ = node_.declare_parameter<double>("data_timeout", 2.0);
    first_timeout_ = node_.declare_parameter<double>("first_frame_timeout", 10.0);
    publish_skeleton_ = node_.declare_parameter<bool>("publish_skeleton", false);
    publish_tactile_ = node_.declare_parameter<bool>("publish_tactile", true);
    publish_tactile_points_ = node_.declare_parameter<bool>("publish_tactile_points", true);
    min_pressure_ = node_.declare_parameter<double>("tactile_min_pressure", 0.02);
    if (!std::isfinite(min_pressure_) || min_pressure_ < 0. || min_pressure_ > 1.) {
      throw std::invalid_argument("tactile_min_pressure must be finite and within 0..1");
    }
    const auto xyz =
        node_.declare_parameter<std::vector<double>>("world_translation", {0., 0., 0.});
    const auto rpy = node_.declare_parameter<std::vector<double>>("world_rpy", {0., 0., 0.});
    if (side_ != "left" && side_ != "right") {
      throw std::invalid_argument("hand_side must be left or right");
    }
    if (source_ != "sdk" && source_ != "external" && source_ != "fixed") {
      throw std::invalid_argument("pose_source must be sdk, external, or fixed");
    }
    if (!valid_frame(world_) || world_ == "waist" || world_ == "l_wrist" || world_ == "r_wrist") {
      throw std::invalid_argument("world_frame must be a distinct, nonempty TF frame");
    }
    if (!std::isfinite(rate_) || rate_ < 1.0 || rate_ > 120.0 || !std::isfinite(data_timeout_) ||
        data_timeout_ <= 0.0 || !std::isfinite(first_timeout_) || first_timeout_ <= 0.0) {
      throw std::invalid_argument(
          "publish_rate must be 1..120; timeouts must be finite and positive");
    }
    if (xyz.size() != 3 || rpy.size() != 3 ||
        !std::all_of(xyz.begin(), xyz.end(), [](double x) { return std::isfinite(x); }) ||
        !std::all_of(rpy.begin(), rpy.end(), [](double x) { return std::isfinite(x); })) {
      throw std::invalid_argument(
          "world_translation and world_rpy must contain three finite values");
    }
    prefix_ = side_ == "left" ? "l_" : "r_";
    wrist_ = prefix_ + "wrist";
    anchor_.position.x = xyz[0];
    anchor_.position.y = xyz[1];
    anchor_.position.z = xyz[2];
    tf2::Quaternion rotation;
    rotation.setRPY(rpy[0], rpy[1], rpy[2]);
    anchor_.orientation.x = rotation.x();
    anchor_.orientation.y = rotation.y();
    anchor_.orientation.z = rotation.z();
    anchor_.orientation.w = rotation.w();
    joint_pub_ = node_.create_publisher<sensor_msgs::msg::JointState>("joint_states", 5);
    raw_joint_pub_ = node_.create_publisher<wuji_msgs::msg::HandJointAngles>(
        "joint_angles", rclcpp::SensorDataQoS().keep_last(1));
    if (publish_skeleton_) {
      skeleton_pub_ = node_.create_publisher<TrackedPoses>("hand_skeleton",
                                                           rclcpp::SensorDataQoS().keep_last(1));
    }
    tips_pub_ = node_.create_publisher<TrackedPoses>("tip_poses", rclcpp::SensorDataQoS());
    world_tips_pub_ =
        node_.create_publisher<TrackedPoses>("tip_poses/world", rclcpp::SensorDataQoS());
    wrist_pub_ = node_.create_publisher<geometry_msgs::msg::PoseStamped>("wrist_pose/world", 5);
    marker_pub_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>("glove/markers", 5);
    status_pub_ = node_.create_publisher<std_msgs::msg::String>("localization_status",
                                                                rclcpp::QoS(1).transient_local());
    if (publish_tactile_) {
      tactile_pub_ =
          node_.create_publisher<wuji_msgs::msg::TactileGrid>("tactile", rclcpp::SensorDataQoS());
    }
    if (publish_tactile_points_) {
      cloud_pub_ = node_.create_publisher<sensor_msgs::msg::PointCloud2>("tactile/points",
                                                                         rclcpp::SensorDataQoS());
    }
    tactile_status_pub_ = node_.create_publisher<std_msgs::msg::String>(
        "tactile_status", rclcpp::QoS(1).transient_local());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_);
    if (source_ == "external") {
      external_sub_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
          "wrist_pose_input", rclcpp::SensorDataQoS(),
          [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
            if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000U) {
              RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                                   "Dropping invalid external wrist timestamp");
              return;
            }
            auto pose = message->pose;
            const auto age = (node_.now() - rclcpp::Time(message->header.stamp)).seconds();
            if (message->header.frame_id != world_ || !normalize_pose(pose) ||
                (rclcpp::Time(message->header.stamp).nanoseconds() != 0 &&
                 (age > data_timeout_ || age < -0.25))) {
              RCLCPP_WARN_THROTTLE(
                  node_.get_logger(), *node_.get_clock(), 5000,
                  "Dropping external wrist pose: expected fresh valid PoseStamped in '%s'",
                  world_.c_str());
              return;
            }
            const std::lock_guard<std::mutex> lock(mutex_);
            wrist_pose_ = pose;
            wrist_received_ = SteadyClock::now();
          });
    }
  }

  ~Impl() noexcept {
    stop();
  }

  sdk::Status start() {
    if (started_) {
      return sdk::Status::failure("view node cannot be restarted");
    }
    started_ = true;
    subscriptions_.reserve(8);
    auto status = session_.connect(
        sdk::GloveConnectConfig{node_.get_parameter("endpoint").as_string(),
                                node_.get_parameter("serial_number").as_string(), side_,
                                node_.get_parameter("connect_timeout").as_double()});
    if (!status) {
      stop();
      return status;
    }
    accepting_.store(true);
    status = subscribe("joint_angles", [this](WujiSub** out) {
      return api_.glove.subscribe_joint_angles(session_.device(), &joint_callback, this, out);
    });
    if (status && publish_skeleton_) {
      status = subscribe("hand_skeleton", [this](WujiSub** out) {
        return api_.glove.subscribe_hand_skeleton(session_.device(), &skeleton_callback, this, out);
      });
    }
    if (status) {
      status = subscribe("tip_poses", [this](WujiSub** out) {
        return api_.glove.subscribe_tip_poses(session_.device(), &tip_callback, this, out);
      });
    }
    if (status && source_ == "sdk") {
      status = subscribe("tf", [this](WujiSub** out) {
        return api_.subscribe_tf(&dynamic_tf_callback, this, out);
      });
    }
    if (!status) {
      stop();
      return status;
    }
    const auto emf_status = subscribe("emf_poses", [this](WujiSub** out) {
      return api_.glove.subscribe_emf_poses(session_.device(), &emf_callback, this, out);
    });
    const auto static_status = subscribe("tf_static", [this](WujiSub** out) {
      return api_.subscribe_tf_static(&static_tf_callback, this, out);
    });
    if (!emf_status || !static_status) {
      RCLCPP_WARN(node_.get_logger(), "EMF overlay unavailable: %s %s", emf_status.message.c_str(),
                  static_status.message.c_str());
    }
    if (publish_tactile_) {
      const auto tactile_status = subscribe("tactile", [this](WujiSub** out) {
        return api_.glove.subscribe_tactile(session_.device(), &tactile_callback, this, out);
      });
      if (!tactile_status) {
        {
          const std::lock_guard<std::mutex> lock(mutex_);
          tactile_ended_ = true;
        }
        RCLCPP_WARN(node_.get_logger(), "Tactile matrix unavailable: %s",
                    tactile_status.message.c_str());
      }
    }
    if (publish_tactile_points_) {
      const auto cloud_status = subscribe("tactile_point_cloud", [this](WujiSub** out) {
        return api_.glove.subscribe_tactile_point_cloud(session_.device(), &cloud_callback, this,
                                                        out);
      });
      if (!cloud_status) {
        {
          const std::lock_guard<std::mutex> lock(mutex_);
          cloud_ended_ = true;
        }
        RCLCPP_WARN(node_.get_logger(), "Tactile point cloud unavailable: %s",
                    cloud_status.message.c_str());
      }
    }
    start_time_ = SteadyClock::now();
    timer_ = node_.create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::duration<double>(1.0 / rate_)),
                                     [this]() { tick(); });
    RCLCPP_INFO(node_.get_logger(), "Glove view connected: %s, pose_source=%s",
                session_.serial_number().c_str(), source_.c_str());
    if (source_ == "sdk") {
      RCLCPP_WARN(node_.get_logger(),
                  "SDK wrist pose uses IMU orientation; translation is NOT externally tracked. "
                  "world_translation/world_rpy define a manual world-to-waist anchor. "
                  "Use pose_source:=external for a tracker/vision world pose.");
    }
    return sdk::Status::success();
  }

  void stop() noexcept {
    accepting_.store(false);
    timer_.reset();
    for (auto it = subscriptions_.rbegin(); it != subscriptions_.rend(); ++it) {
      api_.glove.sub_close(*it);
    }
    subscriptions_.clear();
    session_.disconnect();
  }

  int exit_code() const noexcept {
    return fatal_.load() ? EXIT_FAILURE : EXIT_SUCCESS;
  }

 private:
  template <typename Subscribe>
  sdk::Status subscribe(const char* name, Subscribe&& action) {
    WujiSub* handle = nullptr;
    const auto code = action(&handle);
    const auto status = sdk::sdk_status(api_.glove, name, code);
    if (!status || handle == nullptr) {
      if (handle != nullptr) {
        api_.glove.sub_close(handle);
      }
      return status ? sdk::Status::failure(std::string(name) + " returned a null subscription")
                    : status;
    }
    subscriptions_.push_back(handle);
    return status;
  }

  void fail(const char* reason) noexcept {
    fatal_.store(true);
    RCLCPP_ERROR(node_.get_logger(), "%s", reason);
  }

  template <typename Frame, typename Action>
  void dispatch(WujiFrameKind kind, const Frame* frame, bool required, const char* label,
                Action&& action) noexcept {
    if (!accepting_.load()) {
      return;
    }
    try {
      if (kind == WUJI_FRAME_KIND_OK && frame != nullptr) {
        action(*frame);
      } else if (kind == WUJI_FRAME_KIND_END || kind == WUJI_FRAME_KIND_ERROR) {
        if (required) {
          fail(label);
        } else {
          RCLCPP_WARN(node_.get_logger(), "Optional stream ended: %s", label);
        }
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR(node_.get_logger(), "Callback %s: %s", label, error.what());
      if (required) {
        fatal_.store(true);
      }
    } catch (...) {
      if (required) {
        fail("SDK callback threw an unknown exception");
      }
    }
  }

  static void skeleton_callback(WujiFrameKind kind, const WujiHandSkeleton* frame,
                                void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, true, "hand_skeleton", [self](const auto& input) {
      TrackedPoses message;
      const auto status = conversion::to_hand_skeleton(input, message);
      if (!status) {
        RCLCPP_WARN(self->node_.get_logger(), "Dropping invalid skeleton: %s",
                    status.message.c_str());
        return;
      }
      // SDK arrival only: no cached replay and no replacement of the source timestamp.
      self->skeleton_pub_->publish(message);
    });
  }

  static void joint_callback(WujiFrameKind kind, const WujiHandJointAngles* frame,
                             void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, true, "joint_angles", [self](const auto& input) {
      wuji_msgs::msg::HandJointAngles angles;
      sensor_msgs::msg::JointState joints;
      if (!conversion::to_hand_joint_angles(input, angles) ||
          !to_joint_state(angles, self->prefix_, joints)) {
        RCLCPP_WARN_THROTTLE(self->node_.get_logger(), *self->node_.get_clock(), 5000,
                             "Dropping malformed joint angles");
        return;
      }
      // Control consumers need actual SDK arrivals, source time and confidence, not display time.
      self->raw_joint_pub_->publish(angles);
      const std::lock_guard<std::mutex> lock(self->mutex_);
      self->joints_ = std::move(joints);
      self->joints_received_ = SteadyClock::now();
    });
  }

  static void tip_callback(WujiFrameKind kind, const WujiFingertipPoses* frame,
                           void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, true, "tip_poses", [self](const auto& input) {
      TrackedPoses tips;
      if (!conversion::to_tip_poses(input, tips) || tips.header.frame_id != self->wrist_) {
        return;
      }
      for (auto& tip : tips.poses) {
        if (!normalize_pose(tip.pose) || !std::isfinite(tip.confidence)) {
          return;
        }
      }
      self->tips_pub_->publish(tips);
      const std::lock_guard<std::mutex> lock(self->mutex_);
      self->tips_ = std::move(tips);
      self->tips_received_ = SteadyClock::now();
    });
  }

  static void emf_callback(WujiFrameKind kind, const WujiEmfPoseArray* frame, void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, false, "emf_poses", [self](const auto& input) {
      TrackedPoses emf;
      if (!conversion::to_emf_poses(input, emf) ||
          emf.header.frame_id != self->prefix_ + "hand_emf_tx") {
        return;
      }
      for (auto& pose : emf.poses) {
        if (!normalize_pose(pose.pose) || !std::isfinite(pose.confidence)) {
          return;
        }
      }
      const std::lock_guard<std::mutex> lock(self->mutex_);
      self->emf_ = std::move(emf);
      self->emf_received_ = SteadyClock::now();
    });
  }

  static void tactile_callback(WujiFrameKind kind, const WujiTactileFrame* frame,
                               void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    if (!self->accepting_.load()) {
      return;
    }
    if (kind == WUJI_FRAME_KIND_END || kind == WUJI_FRAME_KIND_ERROR) {
      const std::lock_guard<std::mutex> lock(self->mutex_);
      self->tactile_ended_ = true;
      self->tactile_seen_ = false;
    }
    self->dispatch(kind, frame, false, "tactile", [self](const auto& input) {
      wuji_msgs::msg::TactileGrid grid;
      if (!conversion::to_tactile_grid(input, grid) ||
          !std::all_of(grid.data.begin(), grid.data.end(), [](float v) {
            return std::isfinite(v) && (v == -1.F || (v >= 0.F && v <= 1.F));
          })) {
        RCLCPP_WARN_THROTTLE(self->node_.get_logger(), *self->node_.get_clock(), 5000,
                             "Dropping malformed tactile matrix");
        return;
      }
      const std::lock_guard<std::mutex> lock(self->mutex_);
      if (self->tactile_ended_) {
        return;
      }
      self->tactile_pub_->publish(grid);  // Preserve the SDK timestamp and full matrix.
      self->tactile_seen_ = true;
      self->tactile_received_ = SteadyClock::now();
    });
  }

  static void cloud_callback(WujiFrameKind kind, const WujiPointCloud* frame, void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    if (!self->accepting_.load()) {
      return;
    }
    if (kind == WUJI_FRAME_KIND_END || kind == WUJI_FRAME_KIND_ERROR) {
      const std::lock_guard<std::mutex> lock(self->mutex_);
      self->cloud_ended_ = true;
      self->cloud_.reset();
    }
    self->dispatch(kind, frame, false, "tactile_point_cloud", [self](const auto& input) {
      sensor_msgs::msg::PointCloud2 raw, filtered;
      if (!conversion::to_point_cloud2(input, raw) || raw.header.frame_id != self->wrist_ ||
          !filter_tactile_cloud(raw, self->min_pressure_, filtered)) {
        RCLCPP_WARN_THROTTLE(self->node_.get_logger(), *self->node_.get_clock(), 5000,
                             "Dropping malformed tactile cloud or mismatched wrist frame");
        return;
      }
      const std::lock_guard<std::mutex> lock(self->mutex_);
      if (self->cloud_ended_) {
        return;
      }
      self->cloud_ = std::move(filtered);
      self->cloud_received_ = SteadyClock::now();
    });
  }

  static void dynamic_tf_callback(WujiFrameKind kind, const WujiFrameTransforms* frame,
                                  void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, true, "SDK tf",
                   [self](const auto& input) { self->receive_tf(input, false); });
  }

  static void static_tf_callback(WujiFrameKind kind, const WujiFrameTransforms* frame,
                                 void* user) noexcept {
    auto* self = static_cast<Impl*>(user);
    self->dispatch(kind, frame, false, "SDK tf_static",
                   [self](const auto& input) { self->receive_tf(input, true); });
  }

  void receive_tf(const WujiFrameTransforms& input, bool is_static) {
    if (input.transforms_len != 0 && input.transforms == nullptr) {
      return;
    }
    for (std::size_t i = 0; i < input.transforms_len; ++i) {
      const auto& received = input.transforms[i];
      const auto parent = checked_string(received.parent_frame_id);
      const auto child = checked_string(received.child_frame_id);
      Pose pose;
      pose.position.x = received.translation[0];
      pose.position.y = received.translation[1];
      pose.position.z = received.translation[2];
      pose.orientation.x = received.rotation.x;
      pose.orientation.y = received.rotation.y;
      pose.orientation.z = received.rotation.z;
      pose.orientation.w = received.rotation.w;
      if (!normalize_pose(pose)) {
        continue;
      }
      if (!is_static && child == wrist_ && (parent == "waist" || parent == world_)) {
        const std::lock_guard<std::mutex> lock(mutex_);
        wrist_pose_ = parent == "waist" ? compose(anchor_, pose) : pose;
        wrist_received_ = SteadyClock::now();
      } else if (is_static && parent == wrist_ &&
                 (child == prefix_ + "hand_emf_tx" || child == prefix_ + "palm_imu_link")) {
        const auto transform = transform_message(parent, child, pose, node_.now());
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto existing =
            std::find_if(static_transforms_.begin(), static_transforms_.end(),
                         [&child](const auto& entry) { return entry.child_frame_id == child; });
        if (existing == static_transforms_.end()) {
          static_transforms_.push_back(transform);
        } else {
          *existing = transform;
        }
        static_dirty_ = true;
      }
    }
  }

  bool fresh(SteadyClock::time_point received, SteadyClock::time_point now) const {
    return std::chrono::duration<double>(now - received).count() < data_timeout_;
  }

  void append_points(visualization_msgs::msg::MarkerArray& markers, const TrackedPoses& poses,
                     const char* ns, bool labels, const builtin_interfaces::msg::Time& stamp) {
    int id = 0;
    for (const auto& tracked : poses.poses) {
      Marker point;
      point.header.frame_id = poses.header.frame_id;
      point.header.stamp = stamp;
      point.ns = ns;
      point.id = id++;
      point.type = Marker::SPHERE;
      point.action = Marker::ADD;
      point.pose = tracked.pose;
      point.scale.x = point.scale.y = point.scale.z = labels ? 0.009 : 0.006;
      point.color.r = labels ? 0.1F : 1.0F;
      point.color.g = labels ? 0.9F : 0.55F;
      point.color.b = labels ? 1.0F : 0.1F;
      point.color.a = 1.0F;
      point.lifetime = rclcpp::Duration::from_seconds(2.5 / rate_);
      markers.markers.push_back(point);
      if (labels) {
        point.id = id++;
        point.type = Marker::TEXT_VIEW_FACING;
        point.pose.position.z += 0.016;
        point.scale.z = 0.011;
        point.text = tracked.name;
        markers.markers.push_back(point);
        for (int axis = 0; axis < 3; ++axis) {
          auto arrow = point;
          arrow.id = id++;
          arrow.type = Marker::ARROW;
          arrow.text.clear();
          arrow.pose = tracked.pose;
          arrow.scale.x = 0.025;
          arrow.scale.y = 0.002;
          arrow.scale.z = 0.003;
          arrow.color.r = axis == 0 ? 1.F : 0.F;
          arrow.color.g = axis == 1 ? 1.F : 0.F;
          arrow.color.b = axis == 2 ? 1.F : 0.F;
          Pose axis_pose;
          tf2::Quaternion q;
          q.setRPY(0, axis == 2 ? -1.5707963267948966 : 0, axis == 1 ? 1.5707963267948966 : 0);
          axis_pose.orientation.x = q.x();
          axis_pose.orientation.y = q.y();
          axis_pose.orientation.z = q.z();
          axis_pose.orientation.w = q.w();
          arrow.pose = compose(tracked.pose, axis_pose);
          markers.markers.push_back(arrow);
        }
      }
    }
  }

  void tick() {
    if (fatal_.load()) {
      rclcpp::shutdown(node_.get_node_base_interface()->get_context());
      return;
    }
    if (api_.glove.device_is_connected(session_.device()) == 0) {
      fail("Glove disconnected; automatic reconnection is disabled");
      return;
    }
    const auto now = SteadyClock::now();
    const auto stamp = node_.now();
    std::optional<sensor_msgs::msg::JointState> joints;
    std::optional<TrackedPoses> tips, emf;
    std::optional<Pose> wrist_pose;
    std::optional<sensor_msgs::msg::PointCloud2> cloud;
    std::string tactile_status;
    std::vector<geometry_msgs::msg::TransformStamped> static_transforms;
    bool static_dirty = false;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (joints_ && fresh(joints_received_, now)) {
        joints = joints_;
      }
      if (tips_ && fresh(tips_received_, now)) {
        tips = tips_;
      }
      if (emf_ && fresh(emf_received_, now)) {
        emf = emf_;
      }
      if (wrist_pose_ && fresh(wrist_received_, now)) {
        wrist_pose = wrist_pose_;
      }
      if (cloud_ && fresh(cloud_received_, now)) {
        cloud = cloud_;
      }
      tactile_status =
          "TACTILE matrix=" + std::string(!publish_tactile_ ? "DISABLED"
                                          : tactile_ended_  ? "UNAVAILABLE"
                                          : tactile_seen_ && fresh(tactile_received_, now)
                                              ? "LIVE"
                                              : "WAITING/STALE");
      tactile_status += " points=" + std::string(!publish_tactile_points_ ? "DISABLED"
                                                 : cloud_ended_           ? "UNAVAILABLE"
                                                 : cloud                  ? "LIVE"
                                                                          : "WAITING/STALE");
      static_transforms = static_transforms_;
      static_dirty = std::exchange(static_dirty_, false);
    }
    if (joints && tips) {
      hand_data_seen_ = true;
    } else {
      if (hand_data_seen_ ||
          std::chrono::duration<double>(now - start_time_).count() > first_timeout_) {
        fail(
            "No fresh joint_angles/tip_poses; check device data and hand-side/frame configuration");
        return;
      }
    }
    if (source_ == "fixed") {
      wrist_pose = anchor_;
    }
    if (joints) {
      // Display time is deliberately shared by JointState, TF and markers. Raw tip_poses retains
      // SDK time.
      joints->header.stamp = stamp;
      joint_pub_->publish(*joints);
    }
    if (static_dirty && !static_transforms.empty()) {
      static_tf_->sendTransform(static_transforms);
    }
    visualization_msgs::msg::MarkerArray markers;
    std::string status;
    if (source_ == "sdk") {
      status = "SDK IMU orientation | TRANSLATION NOT EXTERNALLY TRACKED";
    } else if (source_ == "external") {
      status = "EXTERNAL WORLD WRIST POSE";
    } else {
      status = "FIXED WRIST | DEMONSTRATION, NOT TRACKING";
    }
    if (!wrist_pose) {
      status = "WAITING FOR FRESH " + source_ + " WRIST POSE | NO WORLD LOCALIZATION";
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", status.c_str());
    } else {
      geometry_msgs::msg::PoseStamped world_wrist;
      world_wrist.header.frame_id = world_;
      world_wrist.header.stamp = stamp;
      world_wrist.pose = *wrist_pose;
      wrist_pub_->publish(world_wrist);
      std::vector<geometry_msgs::msg::TransformStamped> transforms;
      transforms.push_back(transform_message(world_, wrist_, *wrist_pose, stamp));
      if (tips) {
        TrackedPoses world_tips;
        if (transform_poses(*wrist_pose, *tips, world_tips)) {
          world_tips.header.frame_id = world_;
          world_tips.header.stamp = stamp;
          world_tips_pub_->publish(world_tips);
          for (const auto& tip : tips->poses) {
            transforms.push_back(transform_message(wrist_, prefix_ + "tracked_" + tip.name + "_tip",
                                                   tip.pose, stamp));
          }
          append_points(markers, world_tips, "fingertips", true, stamp);
        }
      }
      if (emf &&
          std::any_of(static_transforms.begin(), static_transforms.end(), [this](const auto& tf) {
            return tf.child_frame_id == prefix_ + "hand_emf_tx";
          })) {
        append_points(markers, *emf, "emf_receivers", false, stamp);
      }
      tf_->sendTransform(transforms);
    }
    if (cloud_pub_) {
      if (cloud && wrist_pose) {
        cloud->header.stamp = stamp;
        cloud_pub_->publish(*cloud);
        cloud_visible_ = cloud->width != 0U;
      } else {
        if (cloud && !wrist_pose) {
          tactile_status += " | WAITING FOR WORLD WRIST POSE";
        }
        if (cloud_visible_) {
          sensor_msgs::msg::PointCloud2 empty;
          // Clear in world so the default RViz can clear even when wrist TF is unavailable.
          empty.header.frame_id = world_;
          empty.header.stamp = stamp;
          empty.height = 1U;
          empty.point_step = 16U;
          for (const auto* name : {"x", "y", "z", "pressure"}) {
            sensor_msgs::msg::PointField field;
            field.name = name;
            field.offset = static_cast<std::uint32_t>(empty.fields.size() * 4U);
            field.datatype = sensor_msgs::msg::PointField::FLOAT32;
            field.count = 1U;
            empty.fields.push_back(field);
          }
          cloud_pub_->publish(empty);
          cloud_visible_ = false;
        }
      }
    }
    if (tactile_status != last_tactile_status_) {
      std_msgs::msg::String message;
      message.data = tactile_status;
      tactile_status_pub_->publish(message);
      last_tactile_status_ = tactile_status;
    }
    Marker text;
    text.header.frame_id = world_;
    text.header.stamp = stamp;
    text.ns = "localization";
    text.id = 0;
    text.type = Marker::TEXT_VIEW_FACING;
    text.action = Marker::ADD;
    text.pose = wrist_pose.value_or(anchor_);
    text.pose.position.z += 0.18;
    text.scale.z = 0.018;
    text.color.r = source_ == "external" && wrist_pose ? 0.2F : 1.F;
    text.color.g = 0.8F;
    text.color.b = 0.2F;
    text.color.a = 1.F;
    text.text = status + "\n" + tactile_status;
    if (cloud && wrist_pose) {
      float maximum = 0.F;
      for (std::size_t i = 0; i < cloud->width; ++i) {
        float value;
        std::memcpy(&value, cloud->data.data() + i * cloud->point_step + 12U, sizeof(value));
        maximum = std::max(maximum, value);
      }
      std::ostringstream summary;
      summary.precision(3);
      summary << std::fixed << " | shown=" << cloud->width << ", max p=" << maximum;
      text.text += summary.str();
    }
    if (wrist_pose) {
      std::ostringstream xyz;
      xyz.precision(3);
      xyz << std::fixed << "\nworld wrist [m]: " << wrist_pose->position.x << ", "
          << wrist_pose->position.y << ", " << wrist_pose->position.z;
      text.text += xyz.str();
    }
    text.lifetime = rclcpp::Duration::from_seconds(2.5 / rate_);
    markers.markers.push_back(std::move(text));
    marker_pub_->publish(markers);
    if (status != last_status_) {
      std_msgs::msg::String message;
      message.data = status;
      status_pub_->publish(message);
      last_status_ = status;
    }
  }

  GloveViewNode& node_;
  ViewSdkApi api_;
  sdk::GloveSession session_;
  std::string side_, source_, world_, prefix_, wrist_, last_status_;
  double rate_, data_timeout_, first_timeout_, min_pressure_;
  bool publish_tactile_, publish_tactile_points_, publish_skeleton_;
  bool tactile_seen_{false}, tactile_ended_{false}, cloud_ended_{false}, cloud_visible_{false};
  std::string last_tactile_status_;
  std::optional<sensor_msgs::msg::PointCloud2> cloud_;
  SteadyClock::time_point tactile_received_, cloud_received_;
  rclcpp::Publisher<wuji_msgs::msg::TactileGrid>::SharedPtr tactile_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tactile_status_pub_;
  Pose anchor_;
  bool started_{false};
  bool hand_data_seen_{false};
  bool static_dirty_{false};
  std::atomic<bool> accepting_{false}, fatal_{false};
  std::vector<WujiSub*> subscriptions_;
  std::mutex mutex_;
  std::optional<sensor_msgs::msg::JointState> joints_;
  std::optional<TrackedPoses> tips_, emf_;
  std::optional<Pose> wrist_pose_;
  SteadyClock::time_point joints_received_, tips_received_, emf_received_, wrist_received_,
      start_time_;
  std::vector<geometry_msgs::msg::TransformStamped> static_transforms_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<wuji_msgs::msg::HandJointAngles>::SharedPtr raw_joint_pub_;
  rclcpp::Publisher<TrackedPoses>::SharedPtr skeleton_pub_;
  rclcpp::Publisher<TrackedPoses>::SharedPtr tips_pub_, world_tips_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr wrist_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr external_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

GloveViewNode::GloveViewNode(const rclcpp::NodeOptions& options)
    : GloveViewNode(ViewSdkApi{}, options) {}
GloveViewNode::GloveViewNode(ViewSdkApi api, const rclcpp::NodeOptions& options)
    : rclcpp::Node("wuji_glove_view", options),
      impl_(std::make_unique<Impl>(*this, std::move(api))) {}
GloveViewNode::~GloveViewNode() noexcept {
  stop();
}
sdk::Status GloveViewNode::start() {
  return impl_->start();
}
void GloveViewNode::stop() noexcept {
  if (impl_) {
    impl_->stop();
  }
}
int GloveViewNode::exit_code() const noexcept {
  return impl_->exit_code();
}
}  // namespace wuji_glove_driver::view
