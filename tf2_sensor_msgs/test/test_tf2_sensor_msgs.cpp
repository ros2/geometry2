// Copyright 2008 Willow Garage, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage, Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <cmath>
#include <memory>
#include <stdexcept>

#include "gtest/gtest.h"

#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

std::unique_ptr<tf2_ros::Buffer> tf_buffer = nullptr;
static const double EPS = 1e-3;


TEST(Tf2Sensor, PointCloud2)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  modifier.resize(1);

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  *iter_x = 1;
  *iter_y = 2;
  *iter_z = 3;

  cloud.header.stamp = rclcpp::Time(2, 0);
  cloud.header.frame_id = "A";

  // simple api
  sensor_msgs::msg::PointCloud2 cloud_simple = tf_buffer->transform(
    cloud, "B", tf2::durationFromSec(2.0));
  sensor_msgs::PointCloud2Iterator<float> iter_x_after(cloud_simple, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_after(cloud_simple, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_after(cloud_simple, "z");
  EXPECT_NEAR(*iter_x_after, -9, EPS);
  EXPECT_NEAR(*iter_y_after, 18, EPS);
  EXPECT_NEAR(*iter_z_after, 27, EPS);

  // advanced api
  sensor_msgs::msg::PointCloud2 cloud_advanced = tf_buffer->transform(
    cloud, "B", tf2::timeFromSec(2.0), "A", tf2::durationFromSec(3.0));
  sensor_msgs::PointCloud2Iterator<float> iter_x_advanced(cloud_advanced, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_advanced(cloud_advanced, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_advanced(cloud_advanced, "z");
  EXPECT_NEAR(*iter_x_advanced, -9, EPS);
  EXPECT_NEAR(*iter_y_advanced, 18, EPS);
  EXPECT_NEAR(*iter_z_advanced, 27, EPS);
}

// 90 degrees around z and 1 m along x: (x, y, z) -> (1 - y, x, z).
geometry_msgs::msg::TransformStamped yaw90()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = "B";
  t.transform.translation.x = 1;
  t.transform.rotation.z = std::sqrt(0.5);
  t.transform.rotation.w = std::sqrt(0.5);
  return t;
}

TEST(Tf2Sensor, PointCloud2Float64)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    3,
    "x", 1, sensor_msgs::msg::PointField::FLOAT64,
    "y", 1, sensor_msgs::msg::PointField::FLOAT64,
    "z", 1, sensor_msgs::msg::PointField::FLOAT64);
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<double> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  *x = 1;
  *y = 2;
  *z = 3;

  sensor_msgs::msg::PointCloud2 out;
  tf2::doTransform(cloud, out, yaw90());
  sensor_msgs::PointCloud2ConstIterator<double> x_out(out, "x"), y_out(out, "y"), z_out(out, "z");
  EXPECT_NEAR(*x_out, -1, 1e-9);
  EXPECT_NEAR(*y_out, 1, 1e-9);
  EXPECT_NEAR(*z_out, 3, 1e-9);
}

TEST(Tf2Sensor, PointCloud2UnsupportedDatatype)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    3,
    "x", 1, sensor_msgs::msg::PointField::INT16,
    "y", 1, sensor_msgs::msg::PointField::INT16,
    "z", 1, sensor_msgs::msg::PointField::INT16);
  modifier.resize(1);
  sensor_msgs::msg::PointCloud2 out;
  EXPECT_THROW(tf2::doTransform(cloud, out, yaw90()), std::runtime_error);

  modifier.setPointCloud2Fields(
    3,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT64,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1);
  EXPECT_THROW(tf2::doTransform(cloud, out, yaw90()), std::runtime_error);
}

TEST(Tf2Sensor, PointCloud2Normals)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    6,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32,
    "normal_x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "normal_y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "normal_z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> nx(cloud, "normal_x");
  *nx = 1;

  sensor_msgs::msg::PointCloud2 out;
  tf2::doTransform(cloud, out, yaw90());
  sensor_msgs::PointCloud2ConstIterator<float> x_out(out, "x");
  sensor_msgs::PointCloud2ConstIterator<float> nx_out(out, "normal_x"), ny_out(out, "normal_y");
  // The point gets the translation, the normal only the rotation.
  EXPECT_NEAR(*x_out, 1, EPS);
  EXPECT_NEAR(*nx_out, 0, EPS);
  EXPECT_NEAR(*ny_out, 1, EPS);
}

TEST(Tf2Sensor, PointCloud2IncompleteNormal)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    4,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32,
    "normal_x", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), nx(cloud, "normal_x");
  *x = 1;
  *nx = 5;

  sensor_msgs::msg::PointCloud2 out;
  ASSERT_NO_THROW(tf2::doTransform(cloud, out, yaw90()));
  sensor_msgs::PointCloud2ConstIterator<float> x_out(out, "x"), y_out(out, "y");
  sensor_msgs::PointCloud2ConstIterator<float> nx_out(out, "normal_x");
  EXPECT_NEAR(*x_out, 1, EPS);
  EXPECT_NEAR(*y_out, 1, EPS);
  // A normal without its other two components is copied as it is.
  EXPECT_NEAR(*nx_out, 5, EPS);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf_buffer = std::make_unique<tf2_ros::Buffer>(clock);

  // populate buffer
  geometry_msgs::msg::TransformStamped t;
  t.transform.translation.x = 10;
  t.transform.translation.y = 20;
  t.transform.translation.z = 30;
  t.transform.rotation.x = 1;
  t.transform.rotation.y = 0;
  t.transform.rotation.z = 0;
  t.transform.rotation.w = 0;
  t.header.stamp = rclcpp::Time(2, 0);
  t.header.frame_id = "A";
  t.child_frame_id = "B";
  tf_buffer->setTransform(t, "test");

  int ret = RUN_ALL_TESTS();
  return ret;
}
