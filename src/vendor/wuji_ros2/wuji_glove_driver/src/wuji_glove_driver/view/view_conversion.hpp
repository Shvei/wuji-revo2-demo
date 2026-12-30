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

#ifndef WUJI_GLOVE_DRIVER__VIEW__VIEW_CONVERSION_HPP_
#define WUJI_GLOVE_DRIVER__VIEW__VIEW_CONVERSION_HPP_

#include <array>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <wuji_msgs/msg/hand_joint_angles.hpp>
#include <wuji_msgs/msg/tracked_pose_array.hpp>

#include "wuji_glove_driver/sdk/sdk_status.hpp"

namespace wuji_glove_driver::view {

inline constexpr std::array<const char*, 21> kJointNames{
    "thumb_cmc_rot",     "thumb_cmc_flex",         "thumb_cmc_abd",         "thumb_mcp",
    "thumb_ip",          "index_finger_mcp_flex",  "index_finger_mcp_abd",  "index_finger_pip",
    "index_finger_dip",  "middle_finger_mcp_flex", "middle_finger_mcp_abd", "middle_finger_pip",
    "middle_finger_dip", "ring_finger_mcp_flex",   "ring_finger_mcp_abd",   "ring_finger_pip",
    "ring_finger_dip",   "pinky_mcp_flex",         "pinky_mcp_abd",         "pinky_pip",
    "pinky_dip"};

sdk::Status to_joint_state(const wuji_msgs::msg::HandJointAngles& input, const std::string& prefix,
                           sensor_msgs::msg::JointState& output);
sdk::Status filter_tactile_cloud(const sensor_msgs::msg::PointCloud2& input, double min_pressure,
                                 sensor_msgs::msg::PointCloud2& output);
bool normalize_pose(geometry_msgs::msg::Pose& pose);
sdk::Status transform_poses(const geometry_msgs::msg::Pose& world_from_wrist,
                            const wuji_msgs::msg::TrackedPoseArray& input,
                            wuji_msgs::msg::TrackedPoseArray& output);
geometry_msgs::msg::Pose compose(const geometry_msgs::msg::Pose& parent,
                                 const geometry_msgs::msg::Pose& child);

}  // namespace wuji_glove_driver::view
#endif
