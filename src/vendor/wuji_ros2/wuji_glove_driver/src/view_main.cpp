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

#include <cstdlib>
#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "wuji_glove_driver/view/glove_view_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = EXIT_FAILURE;
  try {
    auto node = std::make_shared<wuji_glove_driver::view::GloveViewNode>();
    const auto status = node->start();
    if (status) {
      rclcpp::spin(node);
      result = node->exit_code();
    } else {
      RCLCPP_ERROR(node->get_logger(), "%s", status.message.c_str());
      if (!rclcpp::ok()) {
        result = EXIT_SUCCESS;
      }
    }
    node->stop();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("wuji_glove_view"), "%s", error.what());
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
