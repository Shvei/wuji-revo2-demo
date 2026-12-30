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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "wuji_glove_driver/stream/wrist_transform_stream.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <utility>

#include <rclcpp/qos.hpp>

#include "wuji_glove_driver/conversion/ros_header_conversion.hpp"
#include "wuji_glove_driver/sdk/sdk_status.hpp"

namespace wuji_glove_driver::stream {

using Status = wuji_driver_common::stream::Status;
using StreamPolicy = wuji_driver_common::stream::StreamPolicy;

WristTransformStream::WristTransformStream(wuji_driver_common::stream::StreamKey key,
                                           WujiDevice* device, sdk::GloveSdkApi& sdk,
                                           rclcpp::Node& node, std::string wrist)
    : StreamController(key, device, StreamPolicy::Optional),
      wrist_(std::move(wrist)), sdk_(sdk), node_(node) {}

Status WristTransformStream::prepare_impl() {
  publisher_ = node_.create_publisher<geometry_msgs::msg::TransformStamped>(
      "wrist_transform", rclcpp::SensorDataQoS().keep_last(5).best_effort().durability_volatile());
  return Status::success();
}

Status WristTransformStream::subscribe_impl(WujiSub** output) {
  if (!sdk_.subscribe_tf) {
    return Status::failure("SDK global tf subscription unavailable");
  }
  const WujiStatus status = sdk_.subscribe_tf(&WristTransformStream::sdk_callback, this, output);
  return sdk::sdk_status(sdk_, "wuji_subscribe_tf", status);
}

void WristTransformStream::unsubscribe_impl(WujiSub* subscription) noexcept {
  sdk_.sub_close(subscription);
}

void WristTransformStream::cleanup_impl() noexcept {
  publisher_.reset();
}

void WristTransformStream::sdk_callback(WujiFrameKind kind, const WujiFrameTransforms* frame,
                                       void* user_data) noexcept {
  if (user_data == nullptr) {
    return;
  }
  auto* const self = static_cast<WristTransformStream*>(user_data);
  self->dispatch(kind, frame,
                 [self](const WujiFrameTransforms& received) { self->publish_frame(received); });
}

void WristTransformStream::publish_frame(const WujiFrameTransforms& frame) {
  if (!frame.transforms || !publisher_->get_subscription_count()) {
    return;
  }
  // The merged SDK TF stream can be much faster than RViz. Do not replay
  // cached transforms or replace the timestamp when downsampling for display.
  const auto now = std::chrono::steady_clock::now();
  if (now - last_sent_ < std::chrono::milliseconds(16)) {
    return;
  }
  for (std::size_t i = 0; i < frame.transforms_len; ++i) {
    const auto& t = frame.transforms[i];
    if (std::strncmp(t.child_frame_id, wrist_.c_str(), sizeof(t.child_frame_id)) != 0 ||
        (std::strncmp(t.parent_frame_id, "waist", sizeof(t.parent_frame_id)) != 0 &&
         std::strncmp(t.parent_frame_id, "world", sizeof(t.parent_frame_id)) != 0)) {
      continue;
    }
    WujiFrameHeader header{};
    header.timestamp_us = t.timestamp_us;
    std::copy(std::begin(t.parent_frame_id), std::end(t.parent_frame_id), std::begin(header.frame_id));
    geometry_msgs::msg::TransformStamped msg;
    const auto& q = t.rotation;
    const double norm = std::hypot(std::hypot(double(q.x), double(q.y)),
                                   std::hypot(double(q.z), double(q.w)));
    if (!t.timestamp_us || !conversion::to_ros_header(header, msg.header) ||
        !std::all_of(std::begin(t.translation), std::end(t.translation),
                     [](float v) { return std::isfinite(v); }) || !std::isfinite(norm) || norm < 1e-9) {
      continue;
    }
    msg.child_frame_id = wrist_;
    auto& out = msg.transform;
    out.translation.x = t.translation[0];
    out.translation.y = t.translation[1];
    out.translation.z = t.translation[2];
    out.rotation.x = q.x / norm;
    out.rotation.y = q.y / norm;
    out.rotation.z = q.z / norm;
    out.rotation.w = q.w / norm;
    publisher_->publish(msg);
    last_sent_ = now;
    return;
  }
}

}  // namespace wuji_glove_driver::stream
