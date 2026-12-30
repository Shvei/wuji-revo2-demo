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

#ifndef WUJI_GLOVE_DRIVER__VIEW__GLOVE_VIEW_NODE_HPP_
#define WUJI_GLOVE_DRIVER__VIEW__GLOVE_VIEW_NODE_HPP_

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "wuji_glove_driver/sdk/glove_sdk_api.hpp"
#include "wuji_glove_driver/sdk/sdk_status.hpp"

namespace wuji_glove_driver::view {
struct ViewSdkApi {
  sdk::GloveSdkApi glove{sdk::GloveSdkApi::production()};
  decltype(&wuji_subscribe_tf) subscribe_tf{&wuji_subscribe_tf};
  decltype(&wuji_subscribe_tf_static) subscribe_tf_static{&wuji_subscribe_tf_static};
};

class GloveViewNode final : public rclcpp::Node {
 public:
  explicit GloveViewNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions{});
  GloveViewNode(ViewSdkApi api, const rclcpp::NodeOptions& options);
  ~GloveViewNode() noexcept override;
  sdk::Status start();
  void stop() noexcept;
  int exit_code() const noexcept;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace wuji_glove_driver::view
#endif
