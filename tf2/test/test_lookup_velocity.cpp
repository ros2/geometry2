// Copyright (c) 2026 1X Tech. All rights reserved.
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
//    * Neither the name of the Willow Garage nor the names of its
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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/velocity_stamped.hpp"
#include "tf2/buffer_core.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"

namespace
{

constexpr double omega = 1.0;                // rad/s about world z
constexpr double t0 = 1.0;                   // first sample time [s]
constexpr double dt = 0.01;                  // 100 Hz samples
constexpr int samples = 301;                 // 3 s of data
constexpr double query_time = 2.0;           // query time [s]
constexpr double averaging_interval = 0.01;  // averaging interval [s]
constexpr double tolerance = 1e-4;

std::chrono::nanoseconds toDuration(double s)
{
  return std::chrono::nanoseconds(static_cast<int64_t>(std::llround(s * 1e9)));
}

tf2::TimePoint toTime(double s)
{
  return tf2::TimePoint(toDuration(s));
}

geometry_msgs::msg::TransformStamped makeTransform(
  const std::string & parent, const std::string & child, const tf2::TimePoint & stamp,
  const tf2::Vector3 & origin, const tf2::Quaternion & rotation)
{
  const auto since_epoch = stamp.time_since_epoch();
  const auto s = std::chrono::duration_cast<std::chrono::seconds>(since_epoch);
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp.sec = static_cast<int32_t>(s.count());
  msg.header.stamp.nanosec = static_cast<uint32_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(since_epoch - s).count());
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  msg.transform.translation.x = origin.x();
  msg.transform.translation.y = origin.y();
  msg.transform.translation.z = origin.z();
  msg.transform.rotation.x = rotation.x();
  msg.transform.rotation.y = rotation.y();
  msg.transform.rotation.z = rotation.z();
  msg.transform.rotation.w = rotation.w();
  return msg;
}

tf2::Quaternion aboutZ(double angle)
{
  return tf2::Quaternion(tf2::Vector3(0, 0, 1), angle);
}

tf2::Matrix3x3 rotZ(double angle)
{
  return tf2::Matrix3x3(aboutZ(angle));
}

// world->a: rotation Rz(w t) about a fixed point (1,0,0). a->b: static (1,0,0).
// Also world->m: pure translation p(t) = (1,2,3) t.
void fillBuffer(tf2::BufferCore & buffer)
{
  const tf2::Quaternion identity(0, 0, 0, 1);
  for (int k = 0; k < samples; ++k) {
    const double t = t0 + k * dt;
    ASSERT_TRUE(
      buffer.setTransform(
        makeTransform("world", "a", toTime(t), tf2::Vector3(1, 0, 0), aboutZ(omega * t)), "test"));
    ASSERT_TRUE(
      buffer.setTransform(
        makeTransform("world", "m", toTime(t), tf2::Vector3(1, 2, 3) * t, identity), "test"));
  }
  ASSERT_TRUE(
    buffer.setTransform(
      makeTransform("a", "b", toTime(t0), tf2::Vector3(1, 0, 0), identity), "test", true));
}

void expectTwist(
  const geometry_msgs::msg::VelocityStamped & got, const tf2::Vector3 & linear,
  const tf2::Vector3 & angular)
{
  const tf2::Vector3 got_linear(
    got.velocity.linear.x, got.velocity.linear.y, got.velocity.linear.z);
  const tf2::Vector3 got_angular(
    got.velocity.angular.x, got.velocity.angular.y, got.velocity.angular.z);
  EXPECT_LT((got_linear - linear).length(), tolerance)
    << "linear got (" << got_linear.x() << ", " << got_linear.y() << ", " << got_linear.z()
    << ") want (" << linear.x() << ", " << linear.y() << ", " << linear.z() << ")";
  EXPECT_LT((got_angular - angular).length(), tolerance)
    << "angular got (" << got_angular.x() << ", " << got_angular.y() << ", " << got_angular.z()
    << ") want (" << angular.x() << ", " << angular.y() << ", " << angular.z() << ")";
}

void expectStamp(const geometry_msgs::msg::VelocityStamped & got, const tf2::TimePoint & want)
{
  EXPECT_EQ(
    std::chrono::seconds(got.header.stamp.sec) + std::chrono::nanoseconds(got.header.stamp.nanosec),
    want.time_since_epoch());
}

class LookupVelocityTest : public ::testing::Test
{
protected:
  void SetUp() override {fillBuffer(buffer_);}

  tf2::BufferCore buffer_{std::chrono::seconds(10)};
  tf2::Duration interval_ = toDuration(averaging_interval);
  tf2::TimePoint query_ = toTime(query_time);
  double th_ = omega * query_time;
  tf2::Matrix3x3 r_wb_ = rotZ(th_);
  // b origin in world: (1,0,0) + Rz(th) (1,0,0); its velocity: w x Rz(th)(1,0,0).
  tf2::Vector3 v_wb_ = omega * tf2::Vector3(-std::sin(th_), std::cos(th_), 0);
  tf2::Vector3 p_wb_ = tf2::Vector3(1, 0, 0) + r_wb_ * tf2::Vector3(1, 0, 0);
  tf2::Vector3 w_w_ = tf2::Vector3(0, 0, omega);
};

TEST_F(LookupVelocityTest, PureTranslation)
{
  expectTwist(buffer_.lookupVelocity("m", "world", query_, interval_), {1, 2, 3}, {0, 0, 0});
}

TEST_F(LookupVelocityTest, RotatingOriginInObservationFrame)
{
  expectTwist(buffer_.lookupVelocity("b", "world", query_, interval_), v_wb_, w_w_);
}

TEST_F(LookupVelocityTest, RotatingOriginInBodyFrame)
{
  // Body twist of b wrt world, expressed in b, about b's origin.
  const auto got = buffer_.lookupVelocity(
    "b", "world", "b", tf2::Vector3(0, 0, 0), "b", query_, interval_);
  const tf2::Matrix3x3 r_bw = r_wb_.transpose();
  expectTwist(got, r_bw * v_wb_, r_bw * w_w_);
}

TEST_F(LookupVelocityTest, ReferencePointOnRotationAxis)
{
  // The point of body b that sits at the pivot (1,0,0) in world does not move.
  const auto got = buffer_.lookupVelocity(
    "b", "world", "world", tf2::Vector3(1, 0, 0), "world", query_, interval_);
  expectTwist(got, {0, 0, 0}, w_w_);
}

TEST_F(LookupVelocityTest, ReferencePointOffAxis)
{
  // Point of body b at world (0,1,0): v = w x (p - pivot) = (0,0,1) x (-1,1,0) = (-1,-1,0).
  const auto got = buffer_.lookupVelocity(
    "b", "world", "world", tf2::Vector3(0, 1, 0), "world", query_, interval_);
  expectTwist(got, {-1, -1, 0}, w_w_);
}

TEST_F(LookupVelocityTest, ObservedFromRotatingFrame)
{
  // World origin observed from b, expressed in b, about world origin: relative twist of world
  // wrt b. In b coordinates the world spins at -w about z; the world origin is at R^T(-p_wb).
  const tf2::Matrix3x3 r_bw = r_wb_.transpose();
  const tf2::Vector3 w_b = -(r_bw * w_w_);
  const tf2::Vector3 p_bw = -(r_bw * p_wb_);
  // Velocity, seen in b, of the world origin: d/dt(R^T(-p)) = w_b x p_bw + R^T(-v)
  const tf2::Vector3 v = w_b.cross(p_bw) + r_bw * (-v_wb_);
  expectTwist(buffer_.lookupVelocity("world", "b", query_, interval_), v, w_b);
}

TEST_F(LookupVelocityTest, LatestTime)
{
  // The window is shifted back to end at the latest data, so the result belongs to its midpoint.
  const tf2::TimePoint latest = toTime(t0 + (samples - 1) * dt);
  const auto got = buffer_.lookupVelocity("b", "world", tf2::TimePointZero, interval_);
  expectStamp(got, latest - interval_ / 2);
  const double th = omega * (t0 + (samples - 1) * dt - averaging_interval / 2);
  expectTwist(got, omega * tf2::Vector3(-std::sin(th), std::cos(th), 0), w_w_);
}

TEST_F(LookupVelocityTest, LatestTimeAtRotationPivotIsStationary)
{
  // The reference point is evaluated at the window midpoint, not at the latest sample.
  const auto got = buffer_.lookupVelocity(
    "b", "world", "world", tf2::Vector3(1, 0, 0), "world", tf2::TimePointZero, interval_);
  expectTwist(got, {0, 0, 0}, w_w_);
}

TEST_F(LookupVelocityTest, UnclampedStampIsQueryTime)
{
  expectStamp(buffer_.lookupVelocity("m", "world", query_, interval_), query_);
  // An odd number of nanoseconds must not shift the midpoint.
  expectStamp(
    buffer_.lookupVelocity("m", "world", query_, std::chrono::nanoseconds(33333333)), query_);
}

TEST_F(LookupVelocityTest, StaticChainAtLatestTimeIsStationary)
{
  const tf2::Vector3 origin(0, 0, 0);
  // The reference frame moves, so the reference lookups must not ask for a time before the data.
  auto got = buffer_.lookupVelocity("b", "a", "world", origin, "b", tf2::TimePointZero, interval_);
  expectTwist(got, {0, 0, 0}, {0, 0, 0});
  got = buffer_.lookupVelocity("b", "a", "a", origin, "world", tf2::TimePointZero, interval_);
  expectTwist(got, {0, 0, 0}, {0, 0, 0});
  got = buffer_.lookupVelocity("b", "a", tf2::TimePointZero, interval_);
  expectTwist(got, {0, 0, 0}, {0, 0, 0});
  expectStamp(got, tf2::TimePointZero);
  expectTwist(
    buffer_.lookupVelocity("b", "a", tf2::TimePointZero, std::chrono::nanoseconds(2)),
    {0, 0, 0}, {0, 0, 0});
}

TEST_F(LookupVelocityTest, LatestTimeInMovingReferenceFrame)
{
  // Reference lookups happen at the window midpoint, where a has rotated by omega * t.
  const double t = t0 + (samples - 1) * dt - averaging_interval / 2;
  const auto got = buffer_.lookupVelocity(
    "m", "world", "a", tf2::Vector3(0, 0, 0), "m", tf2::TimePointZero, interval_);
  expectTwist(got, rotZ(omega * t).transpose() * tf2::Vector3(1, 2, 3), {0, 0, 0});
}

TEST_F(LookupVelocityTest, StaticOnlyChain)
{
  const auto got = buffer_.lookupVelocity("b", "a", query_, interval_);
  expectTwist(got, {0, 0, 0}, {0, 0, 0});
  expectStamp(got, query_);
}

TEST_F(LookupVelocityTest, ZeroIntervalThrows)
{
  EXPECT_THROW(
    buffer_.lookupVelocity("b", "world", query_, std::chrono::nanoseconds(0)),
    tf2::InvalidArgumentException);
}

TEST_F(LookupVelocityTest, TiltedReferenceFrameRotatesLinearAndAngular)
{
  constexpr double tilt_angle = 0.7;  // rad about x
  const tf2::Quaternion tilt(tf2::Vector3(1, 0, 0), tilt_angle);
  ASSERT_TRUE(
    buffer_.setTransform(
      makeTransform("world", "tilted", toTime(t0), tf2::Vector3(0.3, -0.2, 0.5), tilt), "test",
      true));
  const tf2::Matrix3x3 r_tw = tf2::Matrix3x3(tilt).transpose();

  const auto got = buffer_.lookupVelocity(
    "b", "world", "tilted", tf2::Vector3(0, 0, 0), "b", query_, interval_);
  expectTwist(got, r_tw * v_wb_, r_tw * w_w_);
}

TEST(LookupVelocityWindowTest, SingleSampleWindowThrows)
{
  tf2::BufferCore buffer{std::chrono::seconds(10)};
  ASSERT_TRUE(
    buffer.setTransform(
      makeTransform(
        "world", "c", tf2::TimePoint(std::chrono::nanoseconds(1)), tf2::Vector3(0, 0, 0),
        tf2::Quaternion(0, 0, 0, 1)), "test"));
  EXPECT_THROW(
    buffer.lookupVelocity("c", "world", tf2::TimePointZero, toDuration(averaging_interval)),
    tf2::InvalidArgumentException);
}

TEST(LookupVelocityWindowTest, WindowStartAtTimeZeroIsNotLatest)
{
  // x = t sampled on [0, 3] s. A 2 s window around 1 s starts before the data, and a start
  // time of 0 would mean "latest".
  tf2::BufferCore buffer{std::chrono::seconds(10)};
  for (int k = 0; k <= 300; ++k) {
    ASSERT_TRUE(
      buffer.setTransform(
        makeTransform(
          "world", "line", toTime(k * dt), tf2::Vector3(k * dt, 0, 0), tf2::Quaternion(0, 0, 0, 1)),
        "test"));
  }
  const auto got = buffer.lookupVelocity("line", "world", toTime(1.0), std::chrono::seconds(2));
  expectTwist(got, {1, 0, 0}, {0, 0, 0});
}

TEST_F(LookupVelocityTest, ConcurrentSetTransformOfNewFramesDoesNotRace)
{
  constexpr int new_frame_count = 2000;
  std::atomic<bool> done{false};
  std::thread writer(
    [this, &done] {
      for (int k = 0; k < new_frame_count; ++k) {
        EXPECT_TRUE(
          buffer_.setTransform(
            makeTransform(
              "world", "new_frame_" + std::to_string(k), toTime(t0), tf2::Vector3(0, 0, k),
              tf2::Quaternion(0, 0, 0, 1)), "test"));
      }
      done = true;
    });
  // A missing lock is detected only when built with ThreadSanitizer.
  while (!done) {
    EXPECT_NO_THROW(buffer_.lookupVelocity("a", "world", query_, interval_));
  }
  writer.join();
}

}  // namespace
