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

#include <array>
#include <chrono>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>
#include <gtest/gtest.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <wuji_msgs/msg/hand_joint_angles.hpp>
#include <wuji_msgs/msg/tracked_pose_array.hpp>
#include <wuji_msgs/msg/tactile_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include "fake_sdk/fake_glove_sdk.hpp"
#include "wuji_glove_driver/view/glove_view_node.hpp"

namespace wuji_glove_driver::view {
namespace {
using namespace std::chrono_literals;
using test::FakeGloveSdk;
using Stream = FakeGloveSdk::TypedStream;

class ViewNodeTest : public testing::Test {
 protected:
  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }
  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }
  void SetUp() override {
    current_ = this;
    fake_.set_hand_side("right");
    api_.glove = fake_.api();
    api_.glove.subscribe_joint_angles = &subscribe_joints;
    api_.glove.subscribe_tip_poses = &subscribe_tips;
    api_.glove.subscribe_hand_skeleton = &subscribe_skeleton;
    api_.glove.sub_close = &close;
    api_.glove.subscribe_tactile = &subscribe_tactile;
    api_.glove.subscribe_tactile_point_cloud = &subscribe_cloud;
    api_.subscribe_tf = &subscribe_tf;
    api_.subscribe_tf_static = &subscribe_static;
  }
  void TearDown() override {
    node_.reset();
    current_ = nullptr;
  }

  std::shared_ptr<GloveViewNode> make_node(std::string source = "sdk",
                                           std::vector<rclcpp::Parameter> extras = {}) {
    std::vector<rclcpp::Parameter> params{{"serial_number", "WG1KA06260812544"},
                                          {"hand_side", "right"},
                                          {"pose_source", source},
                                          {"publish_rate", 60.0}};
    params.insert(params.end(), extras.begin(), extras.end());
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    node_ = std::make_shared<GloveViewNode>(api_, options);
    return node_;
  }

  static WujiStatus subscribe_joints(WujiDevice* dev, WujiHandJointAnglesSubCallback cb, void* user,
                                     WujiSub** out) {
    current_->joints_cb_ = cb;
    current_->user_ = user;
    return current_->fake_.api().subscribe_joint_angles(dev, cb, user, out);
  }
  static WujiStatus subscribe_tips(WujiDevice* dev, WujiFingertipPosesSubCallback cb, void* user,
                                   WujiSub** out) {
    current_->tips_cb_ = cb;
    return current_->fake_.api().subscribe_tip_poses(dev, cb, user, out);
  }
  static WujiStatus subscribe_skeleton(WujiDevice* dev, WujiHandSkeletonSubCallback cb, void* user,
                                       WujiSub** out) {
    current_->skeleton_cb_ = cb;
    return current_->fake_.api().subscribe_hand_skeleton(dev, cb, user, out);
  }
  static WujiStatus subscribe_tactile(WujiDevice* dev, WujiTactileFrameSubCallback cb, void* user,
                                      WujiSub** out) {
    current_->tactile_cb_ = cb;
    return current_->fake_.api().subscribe_tactile(dev, cb, user, out);
  }
  static WujiStatus subscribe_cloud(WujiDevice* dev, WujiPointCloudSubCallback cb, void* user,
                                    WujiSub** out) {
    current_->cloud_cb_ = cb;
    return current_->fake_.api().subscribe_tactile_point_cloud(dev, cb, user, out);
  }
  static WujiSub* tf_handle() {
    return reinterpret_cast<WujiSub*>(&current_->tf_token_);
  }
  static WujiSub* static_handle() {
    return reinterpret_cast<WujiSub*>(&current_->static_token_);
  }
  static WujiStatus subscribe_tf(WujiFrameTransformsSubCallback cb, void*, WujiSub** out) {
    current_->tf_cb_ = cb;
    *out = tf_handle();
    return WUJI_STATUS_OK;
  }
  static WujiStatus subscribe_static(WujiFrameTransformsSubCallback cb, void*, WujiSub** out) {
    current_->static_cb_ = cb;
    *out = static_handle();
    return WUJI_STATUS_OK;
  }
  static void close(WujiSub* handle) {
    if (handle == tf_handle() || handle == static_handle()) {
      current_->global_closes_++;
    } else {
      current_->fake_.api().sub_close(handle);
    }
  }

  void emit_data(std::uint64_t timestamp_us = 42000000) {
    std::array<WujiFingerJointAngles, 5> fingers{};
    WujiHandJointAngles joints{};
    joints.header.timestamp_us = timestamp_us;
    std::strcpy(joints.header.frame_id, "r_hand_emf_tx");
    joints.fingers = fingers.data();
    joints.fingers_len = fingers.size();
    joints_cb_(WUJI_FRAME_KIND_OK, &joints, user_);
    std::array<WujiFingertipPose, 5> poses{};
    for (auto& pose : poses) {
      pose.pose.orientation.w = 1.;
      pose.pose.position[0] = 0.1F;
    }
    WujiFingertipPoses tips{};
    std::strcpy(tips.header.frame_id, "r_wrist");
    tips.poses = poses.data();
    tips.poses_len = poses.size();
    tips_cb_(WUJI_FRAME_KIND_OK, &tips, user_);
  }

  void emit_tactile() {
    std::array<float, 744> values{};
    values[0] = -1.F;
    values[1] = 0.75F;
    WujiTactileFrame frame{};
    frame.header.timestamp_us = 42000000;
    frame.data = values.data();
    frame.data_len = values.size();
    tactile_cb_(WUJI_FRAME_KIND_OK, &frame, user_);
  }

  void emit_cloud(const char* wrist = "r_wrist") {
    std::array<float, 12> values{0.1F, 0.2F, 0.3F, 0.75F, 0.4F, 0.5F,
                                 0.6F, 0.F,  0.7F, 0.8F,  0.9F, -1.F};
    std::array<WujiPointField, 4> fields{};
    const std::array<const char*, 4> names{"x", "y", "z", "pressure"};
    for (std::size_t i = 0; i < fields.size(); ++i) {
      std::strcpy(fields[i].name, names[i]);
      fields[i].offset = i * sizeof(float);
      fields[i].type_ = 7;
    }
    WujiPointCloud frame{};
    std::strcpy(frame.frame_id, wrist);
    frame.header.timestamp_us = 42000000;
    frame.fields = fields.data();
    frame.fields_len = fields.size();
    frame.point_stride = 16;
    frame.data = reinterpret_cast<std::uint8_t*>(values.data());
    frame.data_len = sizeof(values);
    cloud_cb_(WUJI_FRAME_KIND_OK, &frame, user_);
  }

  void emit_tf(const char* child = "r_wrist") {
    WujiFrameTransform transform{};
    std::strcpy(transform.parent_frame_id, "waist");
    std::strcpy(transform.child_frame_id, child);
    transform.translation[0] = 1.F;
    transform.translation[1] = 2.F;
    transform.rotation.w = 1.F;
    WujiFrameTransforms frame{&transform, 1};
    tf_cb_(WUJI_FRAME_KIND_OK, &frame, user_);
  }

  void spin(rclcpp::Node::SharedPtr observer, std::chrono::milliseconds duration = 350ms) {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_);
    executor.add_node(observer);
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      emit_data();  // Simulate continuously arriving hand data independently of the wrist pose.
      executor.spin_some();
      std::this_thread::sleep_for(5ms);
    }
  }

  inline static ViewNodeTest* current_{nullptr};
  FakeGloveSdk fake_;
  ViewSdkApi api_;
  std::shared_ptr<GloveViewNode> node_;
  WujiHandJointAnglesSubCallback joints_cb_{nullptr};
  WujiFingertipPosesSubCallback tips_cb_{nullptr};
  WujiHandSkeletonSubCallback skeleton_cb_{nullptr};
  WujiTactileFrameSubCallback tactile_cb_{nullptr};
  WujiPointCloudSubCallback cloud_cb_{nullptr};
  WujiFrameTransformsSubCallback tf_cb_{nullptr}, static_cb_{nullptr};
  void* user_{nullptr};
  int tf_token_{0}, static_token_{0}, global_closes_{0};
};

TEST_F(ViewNodeTest, PublishesSdkWorldWristAndTransformedFingertips) {
  auto node = make_node();
  auto observer = std::make_shared<rclcpp::Node>("view_observer");
  std::shared_ptr<wuji_msgs::msg::TrackedPoseArray> world_tips;
  auto sub = observer->create_subscription<wuji_msgs::msg::TrackedPoseArray>(
      "tip_poses/world", rclcpp::SensorDataQoS(),
      [&world_tips](wuji_msgs::msg::TrackedPoseArray::SharedPtr message) { world_tips = message; });
  ASSERT_TRUE(node->start());
  emit_data();
  emit_tf();
  spin(observer);
  ASSERT_NE(world_tips, nullptr);
  EXPECT_EQ(world_tips->header.frame_id, "world");
  EXPECT_NEAR(world_tips->poses[0].pose.position.x, 1.1, 1e-6);
  EXPECT_NEAR(world_tips->poses[0].pose.position.y, 2., 1e-6);
  node->stop();
  node->stop();
  EXPECT_EQ(global_closes_, 2);
  EXPECT_EQ(fake_.count("disconnect"), 1U);
  EXPECT_EQ(fake_.closed_streams(),
            (std::vector<Stream>{Stream::TactilePointCloud, Stream::Tactile, Stream::EmfPoses,
                                 Stream::TipPoses, Stream::JointAngles}));
}

TEST_F(ViewNodeTest, WrongHandTransformDoesNotFabricateWorldPosition) {
  auto node = make_node();
  auto observer = std::make_shared<rclcpp::Node>("view_no_world");
  int received = 0;
  auto sub = observer->create_subscription<geometry_msgs::msg::PoseStamped>(
      "wrist_pose/world", 5,
      [&received](geometry_msgs::msg::PoseStamped::SharedPtr) { ++received; });
  ASSERT_TRUE(node->start());
  emit_data();
  emit_tf("l_wrist");
  spin(observer);
  EXPECT_EQ(received, 0);
}

TEST_F(ViewNodeTest, ExternalPoseDrivesWorldAndRejectsWrongFrame) {
  auto node = make_node("external");
  auto observer = std::make_shared<rclcpp::Node>("view_external");
  auto publisher =
      observer->create_publisher<geometry_msgs::msg::PoseStamped>("wrist_pose_input", 5);
  std::shared_ptr<geometry_msgs::msg::PoseStamped> world;
  auto sub = observer->create_subscription<geometry_msgs::msg::PoseStamped>(
      "wrist_pose/world", 5,
      [&world](geometry_msgs::msg::PoseStamped::SharedPtr message) { world = message; });
  ASSERT_TRUE(node->start());
  EXPECT_EQ(tf_cb_, nullptr);
  emit_data();
  spin(observer, 100ms);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.orientation.w = 1.;
  publisher->publish(pose);
  spin(observer, 100ms);
  EXPECT_EQ(world, nullptr);
  pose.header.frame_id = "world";
  pose.pose.position.x = 3.;
  publisher->publish(pose);
  spin(observer);
  ASSERT_NE(world, nullptr);
  EXPECT_DOUBLE_EQ(world->pose.position.x, 3.);
}

TEST_F(ViewNodeTest, StaleExternalPoseStopsWorldPublicationWithoutIdentityFallback) {
  auto node = make_node("external", {{"data_timeout", 0.15}});
  auto observer = std::make_shared<rclcpp::Node>("view_external_stale");
  auto publisher =
      observer->create_publisher<geometry_msgs::msg::PoseStamped>("wrist_pose_input", 5);
  int received = 0;
  auto sub = observer->create_subscription<geometry_msgs::msg::PoseStamped>(
      "wrist_pose/world", 5,
      [&received](geometry_msgs::msg::PoseStamped::SharedPtr) { ++received; });
  ASSERT_TRUE(node->start());
  emit_data();
  spin(observer, 100ms);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.position.x = 5.;
  pose.pose.orientation.w = 1.;
  publisher->publish(pose);
  spin(observer, 350ms);
  ASSERT_GT(received, 0);
  const int before = received;
  spin(observer, 150ms);
  EXPECT_EQ(received, before);
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, RequiredStreamFaultIsLatchedAndCloseHappensOutsideCallback) {
  auto node = make_node();
  ASSERT_TRUE(node->start());
  fake_.emit(Stream::JointAngles, WUJI_FRAME_KIND_ERROR);
  EXPECT_NE(node->exit_code(), 0);
  EXPECT_TRUE(fake_.closed_streams().empty());
  node->stop();
  EXPECT_EQ(fake_.closed_streams().size(), 5U);
}

TEST_F(ViewNodeTest, FailedRequiredSubscribeRollsBackBeforeDeviceDisconnect) {
  fake_.set_subscribe_failure(Stream::TipPoses, WUJI_STATUS_ERR_INVALID_ARG, "test failure", true);
  auto node = make_node();
  EXPECT_FALSE(node->start());
  EXPECT_EQ(fake_.count("disconnect"), 1U);
  EXPECT_EQ(fake_.closed_streams().size(), 2U);
}

TEST_F(ViewNodeTest, RejectsInvalidParameterBeforeConnecting) {
  EXPECT_THROW(make_node("sdk", {{"publish_rate", 0.0}}), std::invalid_argument);
  EXPECT_EQ(fake_.count("connect"), 0U);
}
TEST_F(ViewNodeTest, PublishesFullTactileMatrixAndFilteredCloudWithDisplayTime) {
  auto node = make_node("fixed");
  auto observer = std::make_shared<rclcpp::Node>("view_tactile");
  std::shared_ptr<wuji_msgs::msg::TactileGrid> matrix;
  std::shared_ptr<sensor_msgs::msg::PointCloud2> cloud;
  auto grid_sub = observer->create_subscription<wuji_msgs::msg::TactileGrid>(
      "tactile", rclcpp::SensorDataQoS(),
      [&matrix](wuji_msgs::msg::TactileGrid::SharedPtr msg) { matrix = msg; });
  auto cloud_sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "tactile/points", rclcpp::SensorDataQoS(),
      [&cloud](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud = msg; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_tactile();
  emit_cloud();
  spin(observer);
  ASSERT_NE(matrix, nullptr);
  EXPECT_EQ(matrix->rows, 24U);
  EXPECT_EQ(matrix->columns, 31U);
  EXPECT_EQ(matrix->data.size(), 744U);
  EXPECT_FLOAT_EQ(matrix->data[0], -1.F);
  EXPECT_FLOAT_EQ(matrix->data[1], 0.75F);
  EXPECT_EQ(matrix->header.stamp.sec, 42);
  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->width, 1U);
  EXPECT_EQ(cloud->header.frame_id, "r_wrist");
  EXPECT_NE(cloud->header.stamp.sec, 42);
  float pressure;
  std::memcpy(&pressure, cloud->data.data() + 12, sizeof(pressure));
  EXPECT_FLOAT_EQ(pressure, 0.75F);
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, StaleTactileCloudClearsDisplayWithoutStoppingHandData) {
  auto node = make_node("fixed", {{"data_timeout", 0.15}});
  auto observer = std::make_shared<rclcpp::Node>("view_tactile_stale");
  std::shared_ptr<sensor_msgs::msg::PointCloud2> cloud;
  std::string status;
  auto sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "tactile/points", rclcpp::SensorDataQoS(),
      [&cloud](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud = msg; });
  auto status_sub = observer->create_subscription<std_msgs::msg::String>(
      "tactile_status", rclcpp::QoS(1).transient_local(),
      [&status](std_msgs::msg::String::SharedPtr msg) { status = msg->data; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_cloud();
  spin(observer, 75ms);
  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->width, 1U);
  spin(observer, 250ms);
  EXPECT_EQ(cloud->width, 0U);
  EXPECT_EQ(cloud->fields.size(), 4U);  // RViz needs x/y/z even on a clearing cloud.
  EXPECT_EQ(cloud->header.frame_id, "world");
  EXPECT_NE(status.find("WAITING/STALE"), std::string::npos);
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, OptionalCloudFaultClearsDisplayAndClosesOnlyDuringShutdown) {
  auto node = make_node("fixed");
  auto observer = std::make_shared<rclcpp::Node>("view_tactile_fault");
  std::shared_ptr<sensor_msgs::msg::PointCloud2> cloud;
  auto sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "tactile/points", rclcpp::SensorDataQoS(),
      [&cloud](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud = msg; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_cloud();
  spin(observer, 100ms);
  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->width, 1U);
  fake_.emit(Stream::TactilePointCloud, WUJI_FRAME_KIND_ERROR);
  EXPECT_TRUE(fake_.closed_streams().empty());
  emit_cloud();  // An ended optional stream cannot revive itself.
  spin(observer);
  EXPECT_EQ(cloud->width, 0U);
  EXPECT_EQ(node->exit_code(), 0);
  node->stop();
  EXPECT_EQ(fake_.closed_streams().size(), 5U);
}

TEST_F(ViewNodeTest, TactileCanBeDisabledWithoutAnyTactileSubscriptions) {
  auto node = make_node("fixed", {{"publish_tactile", false}, {"publish_tactile_points", false}});
  ASSERT_TRUE(node->start());
  EXPECT_EQ(tactile_cb_, nullptr);
  EXPECT_EQ(cloud_cb_, nullptr);
  EXPECT_EQ(node->count_publishers("tactile"), 0U);
  EXPECT_EQ(node->count_publishers("tactile/points"), 0U);
}

TEST_F(ViewNodeTest, OptionalTactileSubscribeFailureDoesNotFailStartup) {
  fake_.set_subscribe_failure(Stream::TactilePointCloud, WUJI_STATUS_ERR_INVALID_ARG,
                              "cloud unavailable", true);
  auto node = make_node("fixed");
  ASSERT_TRUE(node->start());
  EXPECT_EQ(node->exit_code(), 0);
  EXPECT_EQ(fake_.closed_streams(), std::vector<Stream>{Stream::TactilePointCloud});
}

TEST_F(ViewNodeTest, WrongSideCloudAndMissingWorldPoseAreNotDisplayed) {
  auto node = make_node();
  auto observer = std::make_shared<rclcpp::Node>("view_tactile_wrong_frame");
  int received = 0;
  auto sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "tactile/points", rclcpp::SensorDataQoS(),
      [&received](sensor_msgs::msg::PointCloud2::SharedPtr) { ++received; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_cloud();  // Valid cloud but no world wrist localization.
  spin(observer, 100ms);
  EXPECT_EQ(received, 0);
  emit_cloud("l_wrist");
  emit_tf();
  // The previous valid cloud remains usable: wrong-side input must not replace it.
  spin(observer, 100ms);
  EXPECT_GT(received, 0);
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, MissingWorldPoseClearsPreviouslyDisplayedFreshTactileCloud) {
  auto node = make_node("sdk", {{"data_timeout", 0.15}});
  auto observer = std::make_shared<rclcpp::Node>("view_tactile_world_stale");
  std::shared_ptr<sensor_msgs::msg::PointCloud2> cloud;
  std::string status;
  auto sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "tactile/points", rclcpp::SensorDataQoS(),
      [&cloud](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud = msg; });
  auto status_sub = observer->create_subscription<std_msgs::msg::String>(
      "tactile_status", rclcpp::QoS(1).transient_local(),
      [&status](std_msgs::msg::String::SharedPtr msg) { status = msg->data; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_tf();
  emit_cloud();
  spin(observer, 75ms);
  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->width, 1U);
  for (int i = 0; i < 4; ++i) {
    emit_cloud();  // Tactile remains fresh while wrist localization becomes stale.
    spin(observer, 50ms);
  }
  EXPECT_EQ(cloud->width, 0U);
  EXPECT_NE(status.find("points=LIVE"), std::string::npos);
  EXPECT_NE(status.find("WAITING FOR WORLD WRIST POSE"), std::string::npos);
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, MatrixEndDoesNotStopCloudOrAllowMatrixToRevive) {
  auto node = make_node("fixed");
  auto observer = std::make_shared<rclcpp::Node>("view_tactile_matrix_end");
  int matrices = 0;
  std::string status;
  auto sub = observer->create_subscription<wuji_msgs::msg::TactileGrid>(
      "tactile", rclcpp::SensorDataQoS(),
      [&matrices](wuji_msgs::msg::TactileGrid::SharedPtr) { ++matrices; });
  auto status_sub = observer->create_subscription<std_msgs::msg::String>(
      "tactile_status", rclcpp::QoS(1).transient_local(),
      [&status](std_msgs::msg::String::SharedPtr msg) { status = msg->data; });
  ASSERT_TRUE(node->start());
  spin(observer, 100ms);
  emit_tactile();
  emit_cloud();
  spin(observer, 100ms);
  ASSERT_GT(matrices, 0);
  const int before = matrices;
  fake_.emit(Stream::Tactile, WUJI_FRAME_KIND_END);
  emit_tactile();
  emit_cloud();
  spin(observer, 100ms);
  EXPECT_EQ(matrices, before);
  EXPECT_NE(status.find("matrix=UNAVAILABLE points=LIVE"), std::string::npos);
  EXPECT_TRUE(fake_.closed_streams().empty());
  EXPECT_EQ(node->exit_code(), 0);
}

TEST_F(ViewNodeTest, InvalidTactileThresholdFailsBeforeConnecting) {
  EXPECT_THROW(make_node("fixed", {{"tactile_min_pressure", -0.01}}), std::invalid_argument);
  EXPECT_THROW(make_node("fixed", {{"tactile_min_pressure", 1.01}}), std::invalid_argument);
  EXPECT_EQ(fake_.count("connect"), 0U);
}

TEST_F(ViewNodeTest, RawJointAnglesPublishOnlySdkArrivalsWithOriginalTimestamp) {
  auto node = make_node();
  auto observer = std::make_shared<rclcpp::Node>("raw_joint_observer");
  int raw_count = 0, display_count = 0;
  std::shared_ptr<wuji_msgs::msg::HandJointAngles> raw;
  auto raw_sub = observer->create_subscription<wuji_msgs::msg::HandJointAngles>(
      "joint_angles", rclcpp::SensorDataQoS(),
      [&raw_count, &raw](wuji_msgs::msg::HandJointAngles::SharedPtr message) {
        ++raw_count;
        raw = message;
      });
  auto display_sub = observer->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 5,
      [&display_count](sensor_msgs::msg::JointState::SharedPtr) { ++display_count; });
  ASSERT_TRUE(node->start());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  const auto discovery_deadline = std::chrono::steady_clock::now() + 100ms;
  while (std::chrono::steady_clock::now() < discovery_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  emit_data(42123456);
  const auto deadline = std::chrono::steady_clock::now() + 250ms;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();  // Intentionally no additional SDK frames.
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_NE(raw, nullptr);
  EXPECT_EQ(raw_count, 1);
  EXPECT_GT(display_count, 1);
  EXPECT_EQ(raw->header.stamp.sec, 42);
  EXPECT_EQ(raw->header.stamp.nanosec, 123456000U);
  EXPECT_EQ(raw->header.frame_id, "r_hand_emf_tx");
  EXPECT_EQ(raw->fingers[0].angles.size(), 5U);
  EXPECT_EQ(raw->fingers[1].angles.size(), 4U);
  node->stop();
}

TEST_F(ViewNodeTest, RawSkeletonPreservesNamesTimestampAndOnlyPublishesSdkArrivals) {
  auto node = make_node("fixed", {{"publish_skeleton", true}});
  auto observer = std::make_shared<rclcpp::Node>("raw_skeleton_observer");
  int count = 0;
  std::shared_ptr<wuji_msgs::msg::TrackedPoseArray> received;
  auto sub = observer->create_subscription<wuji_msgs::msg::TrackedPoseArray>(
      "hand_skeleton", rclcpp::SensorDataQoS(),
      [&count, &received](wuji_msgs::msg::TrackedPoseArray::SharedPtr message) {
        ++count;
        received = message;
      });
  ASSERT_TRUE(node->start());
  ASSERT_NE(skeleton_cb_, nullptr);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  const auto discovery_deadline = std::chrono::steady_clock::now() + 100ms;
  while (std::chrono::steady_clock::now() < discovery_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  std::array<WujiSkeletonJoint, 21> joints{};
  std::strcpy(joints[0].name, "wrist");
  std::strcpy(joints[8].name, "index_finger_tip");
  joints[8].pose.position[0] = 0.12F;
  joints[8].confidence = 0.8F;
  WujiHandSkeleton frame{};
  frame.header.timestamp_us = 42123456;
  std::strcpy(frame.header.frame_id, "r_wrist");
  frame.joints = joints.data();
  frame.joints_len = joints.size();
  skeleton_cb_(WUJI_FRAME_KIND_OK, &frame, user_);
  const auto deadline = std::chrono::steady_clock::now() + 250ms;
  while (std::chrono::steady_clock::now() < deadline) {
    emit_data();
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(count, 1);
  EXPECT_EQ(received->poses.size(), 21U);
  EXPECT_EQ(received->poses[8].name, "index_finger_tip");
  EXPECT_NEAR(received->poses[8].pose.position.x, 0.12, 1e-6);
  EXPECT_EQ(received->header.frame_id, "r_wrist");
  EXPECT_EQ(received->header.stamp.sec, 42);
  EXPECT_EQ(received->header.stamp.nanosec, 123456000U);
  skeleton_cb_(WUJI_FRAME_KIND_END, nullptr, user_);
  EXPECT_NE(node->exit_code(), 0);
  node->stop();
}

TEST_F(ViewNodeTest, RequestedSkeletonSubscribeFailureReleasesSession) {
  fake_.set_subscribe_failure(Stream::HandSkeleton, WUJI_STATUS_ERR_INVALID_ARG,
                              "skeleton unavailable", true);
  auto node = make_node("fixed", {{"publish_skeleton", true}});
  EXPECT_FALSE(node->start());
  EXPECT_EQ(fake_.count("disconnect"), 1U);
  EXPECT_EQ(fake_.count("release"), 1U);
}

}  // namespace
}  // namespace wuji_glove_driver::view
