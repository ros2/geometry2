/*
 * Copyright (c) 2019, Open Source Robotics Foundation
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "node_wrapper.hpp"

class CustomNode : public rclcpp::Node
{
public:
  CustomNode()
  : rclcpp::Node("tf2_ros_test_transform_listener_node")
  {}

  void init_tf_listener()
  {
    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    tf2_ros::Buffer buffer(clock);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(buffer, shared_from_this(), false);
  }

private:
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

TEST(tf2_test_transform_listener, transform_listener_rclcpp_node)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  tf2_ros::TransformListener tfl(buffer, node, false);
}

TEST(tf2_test_transform_listener, transform_listener_custom_rclcpp_node)
{
  auto node = std::make_shared<NodeWrapper>("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  tf2_ros::TransformListener tfl(buffer, node, false);
}

TEST(tf2_test_transform_listener, transform_listener_as_member)
{
  auto custom_node = std::make_shared<CustomNode>();
  custom_node->init_tf_listener();
}

// Re-initializes the default context on scope exit, even if an assertion fails in between.
struct DefaultContextRestorer
{
  ~DefaultContextRestorer()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
};

std::shared_ptr<rclcpp::Node> make_node_in_new_context()
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  return std::make_shared<rclcpp::Node>(
    "tf2_ros_custom_context", rclcpp::NodeOptions().context(context));
}

TEST(tf2_test_transform_listener, destroy_before_dedicated_thread_spins)
{
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  for (int i = 0; i < 100; ++i) {
    tf2_ros::TransformListener tfl(buffer);
  }
}

TEST(tf2_test_transform_listener, destroy_after_shutdown)
{
  auto node = make_node_in_new_context();
  tf2_ros::Buffer buffer(node->get_clock());
  {
    tf2_ros::TransformListener tfl(buffer, node, true);
    node->get_node_base_interface()->get_context()->shutdown("test");
    // Let spin() return so the destructor sees an idle executor.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

TEST(tf2_test_transform_listener, destroy_immediately_after_shutdown)
{
  for (int i = 0; i < 100; ++i) {
    auto node = make_node_in_new_context();
    tf2_ros::Buffer buffer(node->get_clock());
    tf2_ros::TransformListener tfl(buffer, node, true);
    node->get_node_base_interface()->get_context()->shutdown("test");
  }
}

TEST(tf2_test_transform_listener, destroy_before_spinning_in_custom_context)
{
  // Leave the default context shut down, so only the node's context is valid.
  DefaultContextRestorer restorer;
  rclcpp::shutdown();
  {
    auto node = make_node_in_new_context();
    tf2_ros::Buffer buffer(node->get_clock());
    for (int i = 0; i < 100; ++i) {
      tf2_ros::TransformListener tfl(buffer, node, true);
    }
    node->get_node_base_interface()->get_context()->shutdown("test");
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  return RUN_ALL_TESTS();
}
