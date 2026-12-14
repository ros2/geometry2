// Copyright 2014 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/utilities.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Scalar.hpp>
#include <tf2/utils.hpp>
#include <tf2_kdl/tf2_kdl.hpp>

double epsilon = 1e-9;

template<typename T>
void yprTest(const T & t, double yaw1, double pitch1, double roll1)
{
  double yaw2, pitch2, roll2;

  tf2::getEulerYPR(t, yaw2, pitch2, roll2);

  EXPECT_NEAR(yaw1, yaw2, epsilon);
  EXPECT_NEAR(pitch1, pitch2, epsilon);
  EXPECT_NEAR(roll1, roll2, epsilon);
  EXPECT_NEAR(tf2::getYaw(t), yaw1, epsilon);
}

TEST(tf2Utils, yaw)
{
  double x, y, z, w;
  x = 0.4;
  y = 0.5;
  z = 0.6;
  w = 0.7;

  double yaw1, pitch1, roll1;
  // Compute results one way with KDL
  KDL::Rotation::Quaternion(x, y, z, w).GetRPY(roll1, pitch1, yaw1);
  {
    // geometry_msgs::msg::Quaternion
    geometry_msgs::msg::Quaternion q;
    q.x = x; q.y = y; q.z = z; q.w = w;
    yprTest(q, yaw1, pitch1, roll1);

    // geometry_msgs::msg::QuaternionStamped
    geometry_msgs::msg::QuaternionStamped qst;
    qst.quaternion = q;
    yprTest(qst, yaw1, pitch1, roll1);
  }


  {
    // tf2::Quaternion
    tf2::Quaternion q(x, y, z, w);
    yprTest(q, yaw1, pitch1, roll1);

    // TODO (ahcorde): This PR fix this issue https://github.com/ros/geometry2/pull/357
    // // tf2::Stamped<tf2::Quaternion>
    // tf2::Stamped<tf2::Quaternion> sq;
    // sq.setData(q);
    // yprTest(sq, yaw1, pitch1, roll1);
  }
}

// Angle of the rotation between q and the rotation built from the given Euler angles.
double rotationError(const tf2::Quaternion & q, double yaw, double pitch, double roll)
{
  tf2::Quaternion q2;
  q2.setRPY(roll, pitch, yaw);
  double d = std::fabs(q.normalized().dot(q2));
  return 2 * std::acos(std::min(d, 1.0));
}

const double kRoundTripTolerance = 1e-6;

void expectMatrixRoundTrip(const tf2::Matrix3x3 & m, const tf2::Quaternion & q)
{
  double yaw, pitch, roll;
  for (unsigned int solution : {1u, 2u}) {
    m.getEulerYPR(yaw, pitch, roll, solution);
    EXPECT_LT(rotationError(q, yaw, pitch, roll), kRoundTripTolerance) << "solution " << solution;
  }
}

void expectRoundTrip(const tf2::Quaternion & q)
{
  double yaw, pitch, roll;
  tf2::getEulerYPR(q, yaw, pitch, roll);
  EXPECT_LT(rotationError(q, yaw, pitch, roll), kRoundTripTolerance);
  EXPECT_LE(std::fabs(pitch), TF2SIMD_HALF_PI);
  EXPECT_LE(std::fabs(yaw), TF2SIMD_PI);
  EXPECT_LE(std::fabs(roll), TF2SIMD_PI);
  EXPECT_EQ(tf2::getYaw(q), yaw);

  expectMatrixRoundTrip(tf2::Matrix3x3(q), q);
}

const double kPitches[] = {
  TF2SIMD_HALF_PI, TF2SIMD_HALF_PI - 1e-15, TF2SIMD_HALF_PI - 1e-12,
  TF2SIMD_HALF_PI - 1e-9, TF2SIMD_HALF_PI - 1e-6, TF2SIMD_HALF_PI - 1e-3, 1.0, 0.0};

TEST(tf2Utils, singularityGimbalLock)
{
  for (double p : kPitches) {
    for (double r = -3.0; r <= 3.0; r += 0.5) {
      for (double y = -3.0; y <= 3.0; y += 0.5) {
        for (double sign : {1.0, -1.0}) {
          tf2::Quaternion q;
          q.setRPY(r, sign * p, y);
          SCOPED_TRACE(::testing::Message() << "r=" << r << " p=" << sign * p << " y=" << y);
          expectRoundTrip(q);
          expectRoundTrip(tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w()));
        }
      }
    }
  }

  double yaw, pitch, roll;
  tf2::Quaternion q;
  q.setRPY(0.1, TF2SIMD_HALF_PI, 0.2);
  tf2::getEulerYPR(q, yaw, pitch, roll);
  EXPECT_NEAR(pitch, TF2SIMD_HALF_PI, 1e-9);
  q.setRPY(0.3, -TF2SIMD_HALF_PI, 0.4);
  tf2::getEulerYPR(q, yaw, pitch, roll);
  EXPECT_NEAR(pitch, -TF2SIMD_HALF_PI, 1e-9);
}

// Rounding error in the matrix, of any size, must not be amplified near gimbal lock.
TEST(tf2Utils, singularityNoisyMatrix)
{
  for (double noise : {1e-15, 1e-12, 1e-9}) {
    for (double p : kPitches) {
      for (double r = -3.0; r <= 3.0; r += 0.5) {
        for (double y = -3.0; y <= 3.0; y += 0.5) {
          tf2::Quaternion q;
          q.setRPY(r, p, y);
          tf2::Matrix3x3 m(q);
          for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
              m[i][j] += noise * std::sin(17.0 * i + 5.0 * j + r + y);
            }
          }
          SCOPED_TRACE(
            ::testing::Message() << "noise=" << noise << " r=" << r << " p=" << p << " y=" << y);
          expectMatrixRoundTrip(m, q);
        }
      }
    }
  }
}

// Roll 90 degrees, pitch -90 degrees, with and without the rounding error that
// lookupTransform can introduce (https://github.com/ros2/geometry2/issues/796).
TEST(tf2Utils, singularityRoundedQuaternion)
{
  const tf2::Quaternion quaternions[] = {
    tf2::Quaternion(0.5, -0.5, 0.5, 0.5),
    tf2::Quaternion(0.5, -0.4999999999999999, 0.5, 0.5),
    tf2::Quaternion(0.5, -0.49999999999999989, 0.5, 0.5)};
  for (const tf2::Quaternion & q : quaternions) {
    expectRoundTrip(q);

    double yaw, pitch, roll;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    EXPECT_NEAR(roll, TF2SIMD_HALF_PI, 1e-6);
    EXPECT_NEAR(pitch, -TF2SIMD_HALF_PI, 1e-6);
    EXPECT_EQ(yaw, 0.0);
  }
}

// At gimbal lock both implementations report yaw = 0 and put the combined angle in roll,
// whatever rounding error the input has, as long as it is below the tolerance.
TEST(tf2Utils, singularityDeterministic)
{
  for (double sign : {1.0, -1.0}) {
    for (double offset : {0.0, 1e-15, 1e-12, 1e-10}) {
      for (double r = -3.0; r <= 3.0; r += 0.5) {
        for (double y = -3.0; y <= 3.0; y += 0.5) {
          tf2::Quaternion q;
          q.setRPY(r, sign * (TF2SIMD_HALF_PI - offset), y);
          // pitch = +pi/2 determines roll - yaw, and pitch = -pi/2 determines roll + yaw.
          const double expected_roll = std::remainder(r - sign * y, 2 * TF2SIMD_PI);
          SCOPED_TRACE(
            ::testing::Message() << "r=" << r << " p=" << sign * (TF2SIMD_HALF_PI - offset) <<
              " y=" << y);

          double yaw, pitch, roll;
          tf2::getEulerYPR(q, yaw, pitch, roll);
          EXPECT_EQ(yaw, 0.0);
          EXPECT_EQ(tf2::getYaw(q), 0.0);
          EXPECT_NEAR(std::remainder(roll - expected_roll, 2 * TF2SIMD_PI), 0.0, 1e-8);

          tf2::Matrix3x3 m(q);
          for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
              m[i][j] += 1e-10 * std::sin(17.0 * i + 5.0 * j + r + y);
            }
          }
          m.getEulerYPR(yaw, pitch, roll);
          EXPECT_EQ(yaw, 0.0);
          EXPECT_NEAR(std::remainder(roll - expected_roll, 2 * TF2SIMD_PI), 0.0, 1e-8);
        }
      }
    }
  }
}

TEST(tf2Utils, identity)
{
  geometry_msgs::msg::Transform t;
  t.translation.x = 0.1;
  t.translation.y = 0.2;
  t.translation.z = 0.3;
  t.rotation.x = 0.4;
  t.rotation.y = 0.5;
  t.rotation.z = 0.6;
  t.rotation.w = 0.7;

  // Test identity
  t = tf2::getTransformIdentity<geometry_msgs::msg::Transform>();

  EXPECT_EQ(t.translation.x, 0);
  EXPECT_EQ(t.translation.y, 0);
  EXPECT_EQ(t.translation.z, 0);
  EXPECT_EQ(t.rotation.x, 0);
  EXPECT_EQ(t.rotation.y, 0);
  EXPECT_EQ(t.rotation.z, 0);
  EXPECT_EQ(t.rotation.w, 1);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  auto ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
