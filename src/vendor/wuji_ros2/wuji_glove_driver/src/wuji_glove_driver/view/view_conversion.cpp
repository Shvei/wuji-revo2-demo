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

#include "wuji_glove_driver/view/view_conversion.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <sensor_msgs/msg/point_field.hpp>
#include <utility>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

namespace wuji_glove_driver::view {
namespace {
constexpr std::array<const char*, 5> kFingerNames{"thumb", "index", "middle", "ring", "pinky"};
constexpr std::array<std::size_t, 5> kCounts{5, 4, 4, 4, 4};

tf2::Transform to_transform(const geometry_msgs::msg::Pose& pose) {
  return tf2::Transform(tf2::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                        pose.orientation.w),
                        tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
}
}  // namespace

sdk::Status to_joint_state(const wuji_msgs::msg::HandJointAngles& input, const std::string& prefix,
                           sensor_msgs::msg::JointState& output) {
  sensor_msgs::msg::JointState converted;
  converted.header = input.header;
  converted.header.frame_id.clear();
  std::size_t joint = 0;
  for (std::size_t finger = 0; finger < kCounts.size(); ++finger) {
    if (input.fingers[finger].name != kFingerNames[finger] ||
        input.fingers[finger].angles.size() != kCounts[finger]) {
      return sdk::Status::failure("joint angles do not match the Glove 21-DoF model");
    }
    for (const double angle : input.fingers[finger].angles) {
      if (!std::isfinite(angle)) {
        return sdk::Status::failure("non-finite joint angle");
      }
      converted.name.push_back(prefix + kJointNames[joint++]);
      converted.position.push_back(angle);
    }
  }
  output = std::move(converted);
  return sdk::Status::success();
}

sdk::Status filter_tactile_cloud(const sensor_msgs::msg::PointCloud2& input, double min_pressure,
                                 sensor_msgs::msg::PointCloud2& output) {
  using Field = sensor_msgs::msg::PointField;
  if (!std::isfinite(min_pressure) || min_pressure < 0. || min_pressure > 1. ||
      input.height != 1U || input.point_step < 16U ||
      static_cast<std::uint64_t>(input.width) * input.point_step != input.data.size() ||
      input.row_step != input.data.size()) {
    return sdk::Status::failure("invalid tactile cloud dimensions or pressure threshold");
  }
  static constexpr std::array<const char*, 4> names{"x", "y", "z", "pressure"};
  std::array<std::uint32_t, 4> offsets{};
  sensor_msgs::msg::PointCloud2 converted;
  converted.header = input.header;
  converted.height = 1U;
  converted.point_step = 16U;
  converted.is_dense = true;
  for (std::size_t i = 0; i < names.size(); ++i) {
    const auto found = std::find_if(input.fields.begin(), input.fields.end(),
                                    [i](const auto& field) { return field.name == names[i]; });
    if (found == input.fields.end() || found->datatype != Field::FLOAT32 || found->count != 1U ||
        found->offset > input.point_step - 4U ||
        std::count_if(input.fields.begin(), input.fields.end(),
                      [i](const auto& field) { return field.name == names[i]; }) != 1) {
      return sdk::Status::failure(
          "tactile cloud needs unique in-bounds FLOAT32 x/y/z/pressure fields");
    }
    offsets[i] = found->offset;
    for (std::size_t j = 0; j < i; ++j) {
      if (std::abs(static_cast<std::int64_t>(offsets[i]) - offsets[j]) < 4) {
        return sdk::Status::failure("overlapping tactile point fields");
      }
    }
    Field field;
    field.name = names[i];
    field.offset = static_cast<std::uint32_t>(i * 4);
    field.datatype = Field::FLOAT32;
    field.count = 1U;
    converted.fields.push_back(field);
  }
  converted.data.reserve(static_cast<std::size_t>(input.width) * 16U);
  for (std::size_t point = 0; point < input.width; ++point) {
    std::array<float, 4> values{};
    for (std::size_t i = 0; i < values.size(); ++i) {
      const auto* bytes = input.data.data() + point * input.point_step + offsets[i];
      std::uint32_t bits = 0U;
      for (std::size_t byte = 0; byte < 4; ++byte) {
        bits |= static_cast<std::uint32_t>(bytes[byte])
                << (8 * (input.is_bigendian ? 3 - byte : byte));
      }
      static_assert(sizeof(float) == sizeof(bits));
      std::memcpy(&values[i], &bits, sizeof(bits));
    }
    if (!std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); }) ||
        values[3] < static_cast<float>(min_pressure) || values[3] < 0.F || values[3] > 1.F) {
      continue;
    }
    for (float value : values) {
      std::uint32_t bits;
      std::memcpy(&bits, &value, sizeof(bits));
      for (std::size_t byte = 0; byte < 4; ++byte) {
        converted.data.push_back(static_cast<std::uint8_t>(bits >> (8 * byte)));
      }
    }
    ++converted.width;
  }
  converted.row_step = static_cast<std::uint32_t>(converted.data.size());
  output = std::move(converted);
  return sdk::Status::success();
}

bool normalize_pose(geometry_msgs::msg::Pose& pose) {
  const auto& p = pose.position;
  auto& q = pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(q.x) ||
      !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
    return false;
  }
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-9) {
    return false;
  }
  q.x /= norm;
  q.y /= norm;
  q.z /= norm;
  q.w /= norm;
  return true;
}

geometry_msgs::msg::Pose compose(const geometry_msgs::msg::Pose& parent,
                                 const geometry_msgs::msg::Pose& child) {
  const auto transform = to_transform(parent) * to_transform(child);
  geometry_msgs::msg::Pose output;
  output.position.x = transform.getOrigin().x();
  output.position.y = transform.getOrigin().y();
  output.position.z = transform.getOrigin().z();
  output.orientation.x = transform.getRotation().x();
  output.orientation.y = transform.getRotation().y();
  output.orientation.z = transform.getRotation().z();
  output.orientation.w = transform.getRotation().w();
  return output;
}

sdk::Status transform_poses(const geometry_msgs::msg::Pose& world_from_wrist,
                            const wuji_msgs::msg::TrackedPoseArray& input,
                            wuji_msgs::msg::TrackedPoseArray& output) {
  auto parent = world_from_wrist;
  if (!normalize_pose(parent)) {
    return sdk::Status::failure("invalid wrist pose");
  }
  auto converted = input;
  for (auto& tracked : converted.poses) {
    if (!normalize_pose(tracked.pose) || !std::isfinite(tracked.confidence)) {
      return sdk::Status::failure("invalid tracked pose");
    }
    tracked.pose = compose(parent, tracked.pose);
  }
  output = std::move(converted);
  return sdk::Status::success();
}
}  // namespace wuji_glove_driver::view
