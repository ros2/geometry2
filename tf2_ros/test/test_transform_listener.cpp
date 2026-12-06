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
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>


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
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(buffer, *this, false);
  }

  void init_static_tf_listener()
  {
    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    tf2_ros::Buffer buffer(clock);
    tf_listener_ =
      std::make_shared<tf2_ros::StaticTransformListener>(buffer, *this, false);
  }

private:
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

class CustomComposableNode : public rclcpp::Node
{
public:
  explicit CustomComposableNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("tf2_ros_test_transform_listener_composable_node", options)
  {}

  void init_tf_listener()
  {
    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    tf2_ros::Buffer buffer(clock);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(buffer, *this, false);
  }

  void init_static_tf_listener()
  {
    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    tf2_ros::Buffer buffer(clock);
    tf_listener_ =
      std::make_shared<tf2_ros::StaticTransformListener>(buffer, *this, false);
  }

private:
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

TEST(tf2_test_transform_listener, transform_listener_rclcpp_node_deprecated)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);

  #ifdef _MSC_VER
  #pragma warning(push)
  #pragma warning(disable : 4996)
  #else
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  #endif

  tf2_ros::TransformListener tfl(buffer, node, false);

  #ifdef _MSC_VER
  #pragma warning(pop)
  #else
  #pragma GCC diagnostic pop
  #endif
}

TEST(tf2_test_transform_listener, transform_listener_rclcpp_node)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  tf2_ros::TransformListener tfl(buffer, *node, false);
}

TEST(tf2_test_transform_listener, transform_listener_custom_rclcpp_node_deprecated)
{
  auto node = std::make_shared<NodeWrapper>("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);

  #ifdef _MSC_VER
  #pragma warning(push)
  #pragma warning(disable : 4996)
  #else
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  #endif

  tf2_ros::TransformListener tfl(buffer, node, false);

  #ifdef _MSC_VER
  #pragma warning(pop)
  #else
  #pragma GCC diagnostic pop
  #endif
}

TEST(tf2_test_transform_listener, transform_listener_custom_rclcpp_node)
{
  auto node = std::make_shared<NodeWrapper>("tf2_ros_message_filter");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  tf2_ros::TransformListener tfl(buffer, *node, false);
}

TEST(tf2_test_transform_listener, transform_listener_as_member)
{
  auto custom_node = std::make_shared<CustomNode>();
  custom_node->init_tf_listener();
}

TEST(tf2_test_transform_listener, transform_listener_with_intraprocess)
{
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options = options.use_intra_process_comms(true);
  auto custom_node = std::make_shared<CustomComposableNode>(options);
  custom_node->init_tf_listener();
}

TEST(tf2_test_static_transform_listener, static_transform_listener_rclcpp_node)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_static_transform_listener");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
}

TEST(tf2_test_static_transform_listener, static_transform_listener_custom_rclcpp_node_deprecated)
{
  auto node = std::make_shared<NodeWrapper>("tf2_ros_static_transform_listener");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);

  #ifdef _MSC_VER
  #pragma warning(push)
  #pragma warning(disable : 4996)
  #else
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  #endif

  tf2_ros::StaticTransformListener tfl(buffer, node, false);

  #ifdef _MSC_VER
  #pragma warning(pop)
  #else
  #pragma GCC diagnostic pop
  #endif
}

TEST(tf2_test_static_transform_listener, static_transform_listener_custom_rclcpp_node)
{
  auto node = std::make_shared<NodeWrapper>("tf2_ros_static_transform_listener");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  tf2_ros::StaticTransformListener tfl(buffer, *node, false);
}

TEST(tf2_test_static_transform_listener, static_transform_listener_as_member)
{
  auto custom_node = std::make_shared<CustomNode>();
  custom_node->init_static_tf_listener();
}

TEST(tf2_test_static_transform_listener, static_transform_listener_with_intraprocess)
{
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options = options.use_intra_process_comms(true);
  auto custom_node = std::make_shared<CustomComposableNode>(options);
  custom_node->init_static_tf_listener();
}

TEST(tf2_test_listeners, static_vs_dynamic_deprecated)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_static_transform_listener");
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

  #ifdef _MSC_VER
  #pragma warning(push)
  #pragma warning(disable : 4996)
  #else
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  #endif

  tf2_ros::Buffer dynamic_buffer(clock);
  tf2_ros::Buffer static_buffer(clock);
  tf2_ros::TransformListener tfl(dynamic_buffer, node, true);
  tf2_ros::StaticTransformListener stfl(static_buffer, node, true);
  tf2_ros::TransformBroadcaster broadcaster(node);
  tf2_ros::StaticTransformBroadcaster static_broadcaster(node);

  #ifdef _MSC_VER
  #pragma warning(pop)
  #else
  #pragma GCC diagnostic pop
  #endif

  geometry_msgs::msg::TransformStamped static_trans;
  static_trans.header.stamp = clock->now();
  static_trans.header.frame_id = "parent_static";
  static_trans.child_frame_id = "child_static";
  static_trans.transform.rotation.w = 1.0;
  static_broadcaster.sendTransform(static_trans);

  geometry_msgs::msg::TransformStamped dynamic_trans;
  dynamic_trans.header.frame_id = "parent_dynamic";
  dynamic_trans.child_frame_id = "child_dynamic";
  dynamic_trans.transform.rotation.w = 1.0;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  for (int i = 0; i < 10; ++i) {
    dynamic_trans.header.stamp = clock->now();
    broadcaster.sendTransform(dynamic_trans);

    executor.spin_some();
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  // Dynamic buffer should have both dynamic and static transforms available
  EXPECT_NO_THROW(
    dynamic_buffer.lookupTransform("parent_dynamic", "child_dynamic", tf2::TimePointZero));
  EXPECT_NO_THROW(dynamic_buffer.lookupTransform("parent_static", "child_static", clock->now()));

  // Static buffer should have only static transforms available
  EXPECT_THROW(
    static_buffer.lookupTransform("parent_dynamic", "child_dynamic", tf2::TimePointZero),
    tf2::LookupException);
  EXPECT_NO_THROW(static_buffer.lookupTransform("parent_static", "child_static", clock->now()));
}

TEST(tf2_test_listeners, static_vs_dynamic)
{
  auto node = rclcpp::Node::make_shared("tf2_ros_static_transform_listener");

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer dynamic_buffer(clock);
  tf2_ros::Buffer static_buffer(clock);
  tf2_ros::TransformListener tfl(dynamic_buffer, *node, true);
  tf2_ros::StaticTransformListener stfl(static_buffer, *node, true);
  tf2_ros::TransformBroadcaster broadcaster(*node);
  tf2_ros::StaticTransformBroadcaster static_broadcaster(*node);

  geometry_msgs::msg::TransformStamped static_trans;
  static_trans.header.stamp = clock->now();
  static_trans.header.frame_id = "parent_static";
  static_trans.child_frame_id = "child_static";
  static_trans.transform.rotation.w = 1.0;
  static_broadcaster.sendTransform(static_trans);

  geometry_msgs::msg::TransformStamped dynamic_trans;
  dynamic_trans.header.frame_id = "parent_dynamic";
  dynamic_trans.child_frame_id = "child_dynamic";
  dynamic_trans.transform.rotation.w = 1.0;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  for (int i = 0; i < 10; ++i) {
    dynamic_trans.header.stamp = clock->now();
    broadcaster.sendTransform(dynamic_trans);

    executor.spin_some();
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  // Dynamic buffer should have both dynamic and static transforms available
  EXPECT_NO_THROW(
    dynamic_buffer.lookupTransform("parent_dynamic", "child_dynamic", tf2::TimePointZero));
  EXPECT_NO_THROW(dynamic_buffer.lookupTransform("parent_static", "child_static", clock->now()));

  // Static buffer should have only static transforms available
  EXPECT_THROW(
    static_buffer.lookupTransform("parent_dynamic", "child_dynamic", tf2::TimePointZero),
    tf2::LookupException);
  EXPECT_NO_THROW(static_buffer.lookupTransform("parent_static", "child_static", clock->now()));
}

TEST(tf2_test_transform_listener, destroy_before_dedicated_thread_spins)
{
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock);
  for (int i = 0; i < 100; ++i) {
    tf2_ros::TransformListener tfl(buffer);
  }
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

TEST(tf2_test_transform_listener, destroy_after_shutdown)
{
  auto node = make_node_in_new_context();
  auto context = node->get_node_base_interface()->get_context();
  tf2_ros::Buffer buffer(node->get_clock());
  {
    tf2_ros::TransformListener tfl(buffer, *node, true);
    context->shutdown("test");
    // Let spin() return so the destructor sees an idle executor.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

TEST(tf2_test_transform_listener, destroy_immediately_after_shutdown)
{
  for (int i = 0; i < 100; ++i) {
    auto node = make_node_in_new_context();
    tf2_ros::Buffer buffer(node->get_clock());
    tf2_ros::TransformListener tfl(buffer, *node, true);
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
      tf2_ros::TransformListener tfl(buffer, *node, true);
    }
    node->get_node_base_interface()->get_context()->shutdown("test");
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
