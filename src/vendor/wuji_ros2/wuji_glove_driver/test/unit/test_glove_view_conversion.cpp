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

#include <cmath>
#include <cstring>
#include <algorithm>
#include <sensor_msgs/msg/point_field.hpp>
#include <limits>
#include <gtest/gtest.h>
#include "wuji_glove_driver/view/view_conversion.hpp"

namespace wuji_glove_driver::view {
namespace {
wuji_msgs::msg::HandJointAngles angles() {
  wuji_msgs::msg::HandJointAngles output;
  const char* names[] = {"thumb", "index", "middle", "ring", "pinky"};
  for (std::size_t i = 0; i < 5; ++i) {
    output.fingers[i].name = names[i];
    output.fingers[i].angles.assign(i == 0 ? 5 : 4, 0.25 + i);
  }
  return output;
}

TEST(GloveViewConversion, MapsTwentyOneAnglesToSidePrefixedModelNames) {
  sensor_msgs::msg::JointState output;
  auto input = angles();
  input.header.frame_id = "r_hand_emf_tx";
  input.header.stamp.sec = 42;
  ASSERT_TRUE(to_joint_state(input, "r_", output));
  ASSERT_EQ(output.name.size(), 21U);
  EXPECT_EQ(output.name.front(), "r_thumb_cmc_rot");
  EXPECT_EQ(output.name[5], "r_index_finger_mcp_flex");
  EXPECT_EQ(output.name.back(), "r_pinky_dip");
  EXPECT_EQ(output.position[5], 1.25);
  EXPECT_EQ(output.header.stamp.sec, 42);
  EXPECT_TRUE(output.header.frame_id.empty());
}

TEST(GloveViewConversion, RejectsWrongFingerOrderCountsAndNonfiniteAnglesAtomically) {
  sensor_msgs::msg::JointState output;
  output.name = {"sentinel"};
  auto input = angles();
  input.fingers[0].name = "index";
  EXPECT_FALSE(to_joint_state(input, "l_", output));
  input = angles();
  input.fingers[1].angles.push_back(0.);
  EXPECT_FALSE(to_joint_state(input, "l_", output));
  input = angles();
  input.fingers[0].angles[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(to_joint_state(input, "l_", output));
  EXPECT_EQ(output.name, std::vector<std::string>{"sentinel"});
}

TEST(GloveViewConversion, AppliesWorldRotationAndTranslationToFingertips) {
  geometry_msgs::msg::Pose wrist;
  wrist.position.x = 1.;
  wrist.position.y = 2.;
  wrist.position.z = 3.;
  wrist.orientation.z = std::sqrt(0.5);
  wrist.orientation.w = std::sqrt(0.5);
  wuji_msgs::msg::TrackedPoseArray input, output;
  input.poses.resize(1);
  input.poses[0].name = "thumb";
  input.poses[0].pose.position.x = 0.1;
  input.poses[0].pose.orientation.w = 2.;
  input.poses[0].confidence = 0.9F;
  ASSERT_TRUE(transform_poses(wrist, input, output));
  EXPECT_NEAR(output.poses[0].pose.position.x, 1., 1e-6);
  EXPECT_NEAR(output.poses[0].pose.position.y, 2.1, 1e-6);
  EXPECT_NEAR(output.poses[0].pose.position.z, 3., 1e-6);
  EXPECT_NEAR(output.poses[0].pose.orientation.z, std::sqrt(0.5), 1e-6);
  EXPECT_EQ(output.poses[0].confidence, input.poses[0].confidence);
}

TEST(GloveViewConversion, RejectsZeroQuaternionAndNonfinitePositions) {
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 0.;
  EXPECT_FALSE(normalize_pose(pose));
  pose.orientation.w = 2.;
  ASSERT_TRUE(normalize_pose(pose));
  EXPECT_DOUBLE_EQ(pose.orientation.w, 1.);
  pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(normalize_pose(pose));
}

TEST(GloveViewConversion, InvalidPoseDoesNotModifyWorldOutput) {
  geometry_msgs::msg::Pose wrist;
  wrist.orientation.w = 1.;
  wuji_msgs::msg::TrackedPoseArray input, output;
  input.poses.resize(1);
  input.poses[0].pose.orientation.w = 0.;
  output.header.frame_id = "sentinel";
  EXPECT_FALSE(transform_poses(wrist, input, output));
  EXPECT_EQ(output.header.frame_id, "sentinel");
}
sensor_msgs::msg::PointCloud2 cloud_sample(std::vector<std::array<float, 4>> points,
                                           bool big_endian = false) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "r_wrist";
  cloud.header.stamp.sec = 42;
  cloud.height = 1U;
  cloud.width = points.size();
  cloud.point_step = 20U;  // Include padding and reordered fields, not packed x/y/z/p.
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = big_endian;
  const std::array<std::string, 4> names{"x", "y", "z", "pressure"};
  const std::array<std::uint32_t, 4> offsets{12, 4, 16, 0};
  for (std::size_t i = 0; i < names.size(); ++i) {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = offsets[i];
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1U;
    cloud.fields.push_back(field);
  }
  cloud.data.resize(cloud.row_step);
  for (std::size_t p = 0; p < points.size(); ++p) {
    for (std::size_t i = 0; i < 4; ++i) {
      std::uint32_t bits;
      std::memcpy(&bits, &points[p][i], sizeof(bits));
      for (std::size_t byte = 0; byte < 4; ++byte) {
        cloud.data[p * cloud.point_step + offsets[i] + byte] =
            bits >> (8 * (big_endian ? 3 - byte : byte));
      }
    }
  }
  return cloud;
}

float cloud_value(const sensor_msgs::msg::PointCloud2& cloud, std::size_t point,
                  std::size_t field) {
  float value;
  std::memcpy(&value, cloud.data.data() + point * cloud.point_step + field * 4, sizeof(value));
  return value;
}

TEST(GloveViewConversion, TactileCloudUsesNamedFieldsFiltersInvalidPointsAndPreservesPressure) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto input = cloud_sample({{1, 2, 3, 0.7F},
                             {4, 5, 6, 0},
                             {1, 2, 3, -1},
                             {1, 2, 3, 1.1F},
                             {nan, 2, 3, 0.9F},
                             {1, 2, 3, nan}});
  std::reverse(input.fields.begin(), input.fields.end());
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(filter_tactile_cloud(input, 0.02, output));
  ASSERT_EQ(output.width, 1U);
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.point_step, 16U);
  EXPECT_EQ(output.row_step, 16U);
  EXPECT_TRUE(output.is_dense);
  EXPECT_EQ(output.fields[3].name, "pressure");
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 0), 1.F);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 1), 2.F);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 2), 3.F);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 3), 0.7F);
}

TEST(GloveViewConversion, ZeroThresholdShowsUnloadedTaxelsAndEmptyCloudRetainsSchema) {
  auto input = cloud_sample({{1, 2, 3, 0}, {4, 5, 6, 0.5F}});
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(filter_tactile_cloud(input, 0., output));
  EXPECT_EQ(output.width, 2U);
  ASSERT_TRUE(filter_tactile_cloud(input, 0.8, output));
  EXPECT_EQ(output.width, 0U);
  EXPECT_TRUE(output.data.empty());
  EXPECT_EQ(output.fields.size(), 4U);
  EXPECT_EQ(output.row_step, 0U);
}

TEST(GloveViewConversion, BigEndianCloudIsDecodedAndPublishedInLittleEndian) {
  auto input = cloud_sample({{1.25F, -2.F, 3.F, 0.75F}}, true);
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(filter_tactile_cloud(input, 0.02, output));
  EXPECT_FALSE(output.is_bigendian);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 0), 1.25F);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 1), -2.F);
  EXPECT_FLOAT_EQ(cloud_value(output, 0, 3), 0.75F);
}

TEST(GloveViewConversion, InvalidCloudMetadataDoesNotModifyOutput) {
  const auto valid = cloud_sample({{1, 2, 3, 0.7F}});
  sensor_msgs::msg::PointCloud2 output;
  output.header.frame_id = "sentinel";
  auto input = valid;
  input.fields.pop_back();
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.fields[0].offset = input.point_step;
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.fields[0].offset = input.fields[1].offset;
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.fields.push_back(input.fields.front());
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.data.pop_back();
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  input = valid;
  input.row_step++;
  EXPECT_FALSE(filter_tactile_cloud(input, 0.02, output));
  EXPECT_FALSE(filter_tactile_cloud(valid, -0.1, output));
  EXPECT_FALSE(filter_tactile_cloud(valid, 1.1, output));
  EXPECT_FALSE(filter_tactile_cloud(valid, std::numeric_limits<double>::quiet_NaN(), output));
  EXPECT_EQ(output.header.frame_id, "sentinel");
}

}  // namespace
}  // namespace wuji_glove_driver::view
