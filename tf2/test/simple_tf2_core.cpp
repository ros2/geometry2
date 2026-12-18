// Copyright 2008, Willow Garage, Inc. All rights reserved.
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

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <numeric>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2/buffer_core.hpp"
#include "tf2/convert.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"

TEST(tf2, setTransformFail)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  EXPECT_FALSE(tfc.setTransform(st, "authority1"));
}

TEST(tf2, setTransformValid)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "child";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
}

namespace
{
// Exposes the internal transformable request API for testing.
class TestBufferCore : public tf2::BufferCore
{
public:
  using tf2::BufferCore::BufferCore;
  using tf2::BufferCore::TransformableRequestResult;
  using tf2::BufferCore::addTransformableRequest;
  using tf2::BufferCore::cancelTransformableRequest;
};
}  // namespace

TEST(tf2, setTransformValidWithCallback)
{
  TestBufferCore buffer;

  // Input
  const std::string target_frame = "foo";
  const std::string source_frame = "bar";
  const tf2::TimePoint time_point = tf2::timeFromSec(1.0);

  tf2::TransformableRequestHandle received_request_handle = 0;
  TestBufferCore::TransformableRequestResult received_result;

  auto cb =
    [&received_request_handle, &received_result](
    tf2::TransformableRequestHandle request_handle,
    const TestBufferCore::TransformableRequestResult & result)
    {
      received_request_handle = request_handle;
      received_result = result;
    };

  auto request = buffer.addTransformableRequest(cb, target_frame, source_frame, time_point);
  ASSERT_TRUE(std::holds_alternative<tf2::TransformableRequestHandle>(request));
  const auto request_handle = std::get<tf2::TransformableRequestHandle>(request);
  EXPECT_NE(request_handle, 0u);

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.frame_id = target_frame;
  transform_msg.header.stamp = builtin_interfaces::msg::Time();
  transform_msg.header.stamp.sec = 1;
  transform_msg.header.stamp.nanosec = 0;
  transform_msg.child_frame_id = source_frame;
  transform_msg.transform.rotation.w = 1;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));

  // Setting the transform should trigger the callback
  EXPECT_EQ(received_request_handle, request_handle);
  EXPECT_TRUE(received_result.available);
  EXPECT_EQ(received_result.transform.header.frame_id, target_frame);
  EXPECT_EQ(received_result.transform.child_frame_id, source_frame);
  EXPECT_EQ(received_result.transform.header.stamp.sec, 1);
}

TEST(tf2, TransformableRequestWithTransform)
{
  TestBufferCore buffer;
  const std::string target_frame = "target";
  const std::string source_frame = "source";
  const tf2::TimePoint time_point = tf2::timeFromSec(1.0);

  bool called = false;
  TestBufferCore::TransformableRequestResult received_result;
  auto cb = [&called, &received_result](
    tf2::TransformableRequestHandle, const TestBufferCore::TransformableRequestResult & result)
    {
      called = true;
      received_result = result;
    };

  // Not yet available: the request is queued and the transform is delivered to the callback.
  auto request = buffer.addTransformableRequest(cb, target_frame, source_frame, time_point);
  ASSERT_TRUE(std::holds_alternative<tf2::TransformableRequestHandle>(request));

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.frame_id = target_frame;
  transform_msg.header.stamp.sec = 1;
  transform_msg.child_frame_id = source_frame;
  transform_msg.transform.translation.x = 1.0;
  transform_msg.transform.translation.y = 2.0;
  transform_msg.transform.translation.z = 3.0;
  transform_msg.transform.rotation.w = 1;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));

  ASSERT_TRUE(called);
  EXPECT_TRUE(received_result.available);
  EXPECT_EQ(received_result.transform.header.frame_id, target_frame);
  EXPECT_EQ(received_result.transform.child_frame_id, source_frame);
  EXPECT_EQ(received_result.transform.header.stamp.sec, 1);
  EXPECT_DOUBLE_EQ(received_result.transform.transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(received_result.transform.transform.translation.y, 2.0);
  EXPECT_DOUBLE_EQ(received_result.transform.transform.translation.z, 3.0);

  // Already available: the result is returned and the callback is not called.
  called = false;
  request = buffer.addTransformableRequest(cb, target_frame, source_frame, time_point);
  ASSERT_TRUE(std::holds_alternative<TestBufferCore::TransformableRequestResult>(request));
  EXPECT_FALSE(called);
  const auto & immediate = std::get<TestBufferCore::TransformableRequestResult>(request);
  EXPECT_TRUE(immediate.available);
  EXPECT_EQ(immediate.transform.header.frame_id, target_frame);
  EXPECT_EQ(immediate.transform.child_frame_id, source_frame);
  EXPECT_DOUBLE_EQ(immediate.transform.transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(immediate.transform.transform.translation.y, 2.0);
  EXPECT_DOUBLE_EQ(immediate.transform.transform.translation.z, 3.0);
}

TEST(tf2, TransformableRequestNeverAvailable)
{
  TestBufferCore buffer;
  const std::string target_frame = "target";
  const std::string source_frame = "source";

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.frame_id = target_frame;
  transform_msg.header.stamp.sec = 100;
  transform_msg.child_frame_id = source_frame;
  transform_msg.transform.rotation.w = 1;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));

  // Older than the cache length before the latest data, so it can never be available.
  bool called = false;
  auto request = buffer.addTransformableRequest(
    [&called](tf2::TransformableRequestHandle, const TestBufferCore::TransformableRequestResult &)
    {
      called = true;
    },
    target_frame, source_frame, tf2::timeFromSec(1.0));
  ASSERT_TRUE(std::holds_alternative<TestBufferCore::TransformableRequestResult>(request));
  EXPECT_FALSE(called);
  const auto & result = std::get<TestBufferCore::TransformableRequestResult>(request);
  EXPECT_FALSE(result.available);
  EXPECT_NE(result.error.find("Failed to transform from [source] to [target]"), std::string::npos)
    << result.error;
}

TEST(tf2, CancelTransformableRequest)
{
  TestBufferCore buffer;

  // Input
  const std::string target_frame = "target";
  const std::string alpha_frame = "alpha";
  const std::string beta_frame = "beta";
  const std::string gamma_frame = "gamma";
  const tf2::TimePoint time_point = tf2::timeFromSec(1.0);

  tf2::TransformableRequestHandle received_request_handle;
  std::string received_source_frame;
  auto cb = [&received_request_handle, &received_source_frame](
    tf2::TransformableRequestHandle request_handle,
    const TestBufferCore::TransformableRequestResult & result) {
      received_request_handle = request_handle;
      received_source_frame = result.transform.child_frame_id;
    };

  /* Queue three requests */
  auto add_request = [&buffer, &cb, &target_frame, &time_point](const std::string & source_frame)
    {
      auto request = buffer.addTransformableRequest(cb, target_frame, source_frame, time_point);
      EXPECT_TRUE(std::holds_alternative<tf2::TransformableRequestHandle>(request));
      return std::get<tf2::TransformableRequestHandle>(request);
    };
  tf2::TransformableRequestHandle alpha_handle = add_request(alpha_frame);
  tf2::TransformableRequestHandle beta_handle = add_request(beta_frame);
  tf2::TransformableRequestHandle gamma_handle = add_request(gamma_frame);

  /* Cancel the first */
  buffer.cancelTransformableRequest(alpha_handle);

  /* Make sure the remaining two requests are still working.
       See https://github.com/ros2/geometry2/issues/766 for details. */
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.frame_id = target_frame;
  transform_msg.header.stamp = builtin_interfaces::msg::Time();
  transform_msg.header.stamp.sec = 1;
  transform_msg.header.stamp.nanosec = 0;
  transform_msg.transform.rotation.w = 1;

  transform_msg.child_frame_id = alpha_frame;
  received_source_frame.clear();
  received_request_handle = 0;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));
  EXPECT_EQ(received_request_handle, 0);
  EXPECT_TRUE(received_source_frame.empty()); /* alpha_handle was cancelled */

  transform_msg.child_frame_id = beta_frame;
  received_source_frame.clear();
  received_request_handle = 0;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));
  EXPECT_EQ(received_request_handle, beta_handle);
  EXPECT_EQ(received_source_frame, beta_frame);

  transform_msg.child_frame_id = gamma_frame;
  received_source_frame.clear();
  received_request_handle = 0;
  EXPECT_TRUE(buffer.setTransform(transform_msg, "authority1"));
  EXPECT_EQ(received_request_handle, gamma_handle);
  EXPECT_EQ(received_source_frame, gamma_frame);
}

TEST(tf2, setTransformInvalidQuaternion)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "child";
  st.transform.rotation.w = 0;
  EXPECT_FALSE(tfc.setTransform(st, "authority1"));
}

TEST(tf2_lookupTransform, LookupException_Nothing_Exists)
{
  tf2::BufferCore tfc;
  EXPECT_THROW(
    tfc.lookupTransform(
      "a", "b", tf2::TimePoint(
        std::chrono::seconds(
          1))), tf2::LookupException);
}

TEST(tf2_canTransform, Nothing_Exists)
{
  tf2::BufferCore tfc;
  EXPECT_FALSE(tfc.canTransform("a", "b", tf2::TimePoint(std::chrono::seconds(1))));
}

TEST(tf2_lookupTransform, LookupException_One_Exists)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "child";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          1))), tf2::LookupException);
}

TEST(tf2_lookupTransform, TransformException_Backward_Forward)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 2;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  EXPECT_NO_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          2))));
  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          4))), tf2::TransformException);
  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          4))), tf2::ExtrapolationException);
  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          4))), tf2::NoDataForExtrapolationException);

  st.header.stamp.sec = 3;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          1))), tf2::BackwardExtrapolationException);

  EXPECT_THROW(
    tfc.lookupTransform(
      "foo", "bar", tf2::TimePoint(
        std::chrono::seconds(
          4))), tf2::ForwardExtrapolationException);
}

TEST(tf2_lookupTransform, ExtrapolationErrorMessage)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp.sec = 2;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  st.header.stamp.sec = 3;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  // Without an error string, only the result is reported.
  EXPECT_FALSE(tfc.canTransform("foo", "bar", tf2::timeFromSec(4.0)));

  // With one, the extrapolation details are included.
  std::string error_msg;
  EXPECT_FALSE(tfc.canTransform("foo", "bar", tf2::timeFromSec(4.0), &error_msg));
  EXPECT_NE(error_msg.find("extrapolation into the future"), std::string::npos) << error_msg;

  try {
    tfc.lookupTransform("foo", "bar", tf2::timeFromSec(4.0));
    FAIL() << "Expected tf2::ForwardExtrapolationException";
  } catch (const tf2::ForwardExtrapolationException & e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("extrapolation into the future"), std::string::npos) << what;
    EXPECT_NE(what.find("from frame [bar] to frame [foo]"), std::string::npos) << what;
  }
}

// Regression test for https://github.com/ros2/geometry2/issues/600
// Tree: world -> stale (data at t=1,2), world -> fresh (data at t=1,3).
// Looking up stale -> fresh at t=3 fails on the source side (stale), while the
// target side (fresh) succeeds. The extrapolation error must not be lost.
TEST(tf2_lookupTransform, ExtrapolationErrorNotLostOnSiblingBranch)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "world";
  st.transform.rotation.w = 1;

  st.child_frame_id = "stale";
  st.header.stamp.sec = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  st.header.stamp.sec = 2;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  st.child_frame_id = "fresh";
  st.header.stamp.sec = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  st.header.stamp.sec = 3;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  const tf2::TimePoint t3 = tf2::timeFromSec(3.0);
  EXPECT_FALSE(tfc.canTransform("fresh", "stale", t3));
  EXPECT_THROW(tfc.lookupTransform("fresh", "stale", t3), tf2::ForwardExtrapolationException);
}

TEST(tf2_canTransform, One_Exists)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "child";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  EXPECT_FALSE(tfc.canTransform("foo", "bar", tf2::TimePoint(std::chrono::seconds(1))));
}

TEST(tf2_canTransform, ConcurrentSetTransformAndCanTransform)
{
  // Regression test for https://github.com/ros2/geometry2/issues/895:
  // canTransform looked frames up in frameIDs_ without holding frame_mutex_
  // while setTransform inserted new frame ids into the same map, which
  // ThreadSanitizer reported as a data race (unordered_map rehash vs find).
  // One writer thread inserts a new child frame per setTransform while a
  // reader thread calls canTransform concurrently. Under a ThreadSanitizer
  // build this test reports the race without the fix and passes with it.
  tf2::BufferCore buffer;
  std::atomic<bool> done(false);
  std::atomic<bool> writer_ok(true);

  std::thread writer([&buffer, &done, &writer_ok]() {
      for (int i = 0; i < 2000; ++i) {
        geometry_msgs::msg::TransformStamped st;
        st.header.frame_id = "base";
        st.header.stamp.sec = 1 + i / 1000;
        st.header.stamp.nanosec = static_cast<uint32_t>((i % 1000) * 1000000);
        st.child_frame_id = "frame_" + std::to_string(i);
        st.transform.rotation.w = 1;
        if (!buffer.setTransform(st, "authority")) {
          writer_ok = false;
        }
      }
      done = true;
    });

  std::thread reader([&buffer, &done]() {
      while (!done.load()) {
        buffer.canTransform("base", "frame_0", tf2::TimePoint());
      }
    });

  writer.join();
  reader.join();
  EXPECT_TRUE(writer_ok);
  EXPECT_TRUE(buffer.canTransform("base", "frame_0", tf2::TimePoint()));
}

TEST(tf2_clear, LookUp_Static_Transform_Succeed)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1;
  tfc.clear();
  EXPECT_TRUE(tfc.setTransform(st, "authority1", true));
  EXPECT_NO_THROW(
    auto trans = tfc.lookupTransform("foo", "bar", tf2::TimePoint(std::chrono::seconds(2)));
  );
}

TEST(tf2_clear, LookUp_Static_Transform_Fail)
{
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp = builtin_interfaces::msg::Time();
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));
  tfc.clear();
  EXPECT_TRUE(tfc.setTransform(st, "authority1", true));
  EXPECT_NO_THROW(
    auto trans = tfc.lookupTransform("foo", "bar", tf2::TimePoint(std::chrono::seconds(2)));
  );
}

TEST(tf2_time, Display_Time_Point)
{
  tf2::TimePoint t = tf2::get_now();
  // Check ability to stringify
  std::string s = tf2::displayTimePoint(t);
}

TEST(tf2_time, To_From_Sec)
{
  // Exact representation of a time.
  tf2::TimePoint t1 = tf2::get_now();

  // Approximate representation of the time in seconds as a double (floating point
  // error introduced).
  double t1_sec = tf2::timeToSec(t1);

  // Time point from the t1_sec approximation.
  tf2::TimePoint t2 = tf2::timeFromSec(t1_sec);

  // Check that the difference due to t1_sec being approximate is small.
  tf2::Duration diff = t2 > t1 ? t2 - t1 : t1 - t2;
  EXPECT_TRUE(diff < tf2::Duration(std::chrono::nanoseconds(200)));

  // No new floating point errors are expected after converting to and from time points.
  double t2_sec = tf2::timeToSec(t2);
  EXPECT_EQ(t1_sec, t2_sec);
  EXPECT_EQ(tf2::timeFromSec(t1_sec), tf2::timeFromSec(t2_sec));
}

TEST(tf2_time, To_From_Duration)
{
  tf2::TimePoint t1 = tf2::get_now();

  std::vector<double> values = {
    -0.01, -0.2, -0.5, -0.7, -0.99, -5.7, -1000000, -123456789.123456789,
    0.01, 0.2, 0.5, 0.7, 0.99, 5.7, 10000000, 123456789.123456789,
    0.0,
  };

  for (double expected_diff_sec : values) {
    tf2::TimePoint t2 = tf2::timeFromSec(tf2::timeToSec(t1) + expected_diff_sec);

    // Check durationToSec.
    tf2::Duration duration1 = t2 - t1;

    // Approximate representation of the duration in seconds as a double (floating point
    // error introduced).
    double duration1_sec = tf2::durationToSec(duration1);

    // Check that the difference due to duration_sec being approximate is small.
    double error_sec = duration1_sec - expected_diff_sec;
    EXPECT_TRUE(std::abs(error_sec) < 200 * 1e-9);

    // Check durationFromSec.
    tf2::Duration duration2 = tf2::durationFromSec(tf2::durationToSec(duration1));
    tf2::Duration error_duration = duration1 - duration2;
    // Get the absolute difference between Durations.
    error_duration = error_duration > tf2::Duration(0) ? error_duration : -error_duration;
    // Increased tolerance for larger differences.
    int32_t tol_ns = std::abs(expected_diff_sec) > 100000 ? 10 : 1;

    EXPECT_TRUE(error_duration < tf2::Duration(std::chrono::nanoseconds(tol_ns)));
  }
}

TEST(tf2_canTransform, ExtrapolationErrorReportsCorrectLatestTime)
{
  // this test verifies if correct time difference between transforms
  // are reported when transform from a to b fails in both source-to-root
  // and root-to-source walks.
  tf2::BufferCore tfc;
  geometry_msgs::msg::TransformStamped st;
  std::string error_msg;

  // 1. publish map -> odom (stale by 10s, latest is 90.01)
  st.header.frame_id = "map";
  st.child_frame_id = "odom";
  st.transform.rotation.w = 1.0;

  st.header.stamp.sec = 90;
  st.header.stamp.nanosec = 0;
  tfc.setTransform(st, "authority1");

  st.header.stamp.sec = 90;
  // 90.01s
  st.header.stamp.nanosec = 10000000;
  tfc.setTransform(st, "authority1");

  // 2. publish odom -> base_link (stale by 0.1s, latest is 99.91)
  st.header.frame_id = "odom";
  st.child_frame_id = "base_link";

  st.header.stamp.sec = 99;
  // 99.90s
  st.header.stamp.nanosec = 900000000;
  tfc.setTransform(st, "authority1");

  st.header.stamp.sec = 99;
  // 99.91s
  st.header.stamp.nanosec = 910000000;
  tfc.setTransform(st, "authority1");

  // 3. query odom -> base_link at T=100.0s
  bool can_transform = tfc.canTransform(
    "odom", "base_link",
    tf2::timeFromSec(100.0),
    &error_msg);

  EXPECT_FALSE(can_transform);

  // 4. verify the error message:
  // the message should report the latest data for odom->base_link (99.91),
  // not map->odom (90.01).
  EXPECT_NE(error_msg.find("99.91"), std::string::npos);

  EXPECT_EQ(error_msg.find("90.01"), std::string::npos);
}

TEST(tf2_convert, Covariance_RowMajor_To_Nested)
{
  // test verifies the correct conversion of the flat covariance array to a
  // nested covariance array.
  // create a dummy input with some values
  std::array<double, 36> input;
  std::iota(input.begin(), input.end(), 0);

  // setup the expected output
  std::array<std::array<double, 6>, 6> expected;
  double start = 0;
  for (std::array<double, 6> & ee : expected) {
    std::iota(ee.begin(), ee.end(), start);
    start += static_cast<double>(ee.size());
  }

  // call the tested method
  const std::array<std::array<double, 6>, 6> result = tf2::covarianceRowMajorToNested(input);

  // check the result
  ASSERT_EQ(expected, result);
}

TEST(tf2_quaternion, Normalize_Quaternion)
{
  tf2::Quaternion zero_value_q(-0, -0, -0, 0);
  zero_value_q.normalize();
  EXPECT_TRUE(std::isnan(zero_value_q.x()));
  EXPECT_TRUE(std::isnan(zero_value_q.y()));
  EXPECT_TRUE(std::isnan(zero_value_q.z()));
  EXPECT_TRUE(std::isnan(zero_value_q.w()));
}

TEST(tf2_canTransform, SameFrame_Empty_Invalid_And_Existent)
{
  tf2::BufferCore tfc;
  std::string error_msg;

  // Empty frame_ids should fail validation
  EXPECT_FALSE(tfc.canTransform("", "", tf2::TimePointZero, &error_msg));
  EXPECT_NE(error_msg.find("in tf2 frame_ids cannot be empty"), std::string::npos);

  // Frame IDs with leading slashes should fail validation
  error_msg.clear();
  EXPECT_FALSE(tfc.canTransform("/slash", "/slash", tf2::TimePointZero, &error_msg));
  EXPECT_NE(error_msg.find("in tf2 frame_ids cannot start with a '/'"), std::string::npos);

  // Valid frame names with same frame should succeed even without transforms in buffer
  EXPECT_TRUE(tfc.canTransform("frame1", "frame1", tf2::TimePointZero));

  // Non-existent frames with distinct target and source should fail validation
  error_msg.clear();
  EXPECT_FALSE(tfc.canTransform("frame1", "frame2", tf2::TimePointZero, &error_msg));
  EXPECT_NE(error_msg.find("frame does not exist"), std::string::npos);

  // Once frame exists, canTransform between same frames should succeed
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1.0;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  EXPECT_TRUE(tfc.canTransform("foo", "foo", tf2::TimePointZero));
  EXPECT_TRUE(tfc.canTransform("bar", "bar", tf2::TimePointZero));
}

TEST(tf2_lookupTransform, SameFrame_Empty_Invalid_And_Existent)
{
  tf2::BufferCore tfc;

  // Empty frame IDs should throw InvalidArgumentException
  EXPECT_THROW(
    tfc.lookupTransform("", "", tf2::TimePointZero),
    tf2::InvalidArgumentException);

  // Frame IDs starting with slash should throw InvalidArgumentException
  EXPECT_THROW(
    tfc.lookupTransform("/slash", "/slash", tf2::TimePointZero),
    tf2::InvalidArgumentException);

  // Valid frame names with same frame should succeed with identity transform even if not in buffer
  geometry_msgs::msg::TransformStamped same_frame_result;
  EXPECT_NO_THROW(same_frame_result = tfc.lookupTransform("frame1", "frame1", tf2::TimePointZero));
  EXPECT_EQ(same_frame_result.header.frame_id, "frame1");
  EXPECT_EQ(same_frame_result.child_frame_id, "frame1");
  EXPECT_DOUBLE_EQ(same_frame_result.transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(same_frame_result.transform.translation.y, 0.0);
  EXPECT_DOUBLE_EQ(same_frame_result.transform.translation.z, 0.0);
  EXPECT_DOUBLE_EQ(same_frame_result.transform.rotation.w, 1.0);

  // Non-existent distinct frames should throw LookupException
  EXPECT_THROW(
    tfc.lookupTransform("frame1", "frame2", tf2::TimePointZero),
    tf2::LookupException);

  // Once frame exists in buffer, looking up transform between same frames should succeed
  geometry_msgs::msg::TransformStamped st;
  st.header.frame_id = "foo";
  st.header.stamp.sec = 1;
  st.header.stamp.nanosec = 0;
  st.child_frame_id = "bar";
  st.transform.rotation.w = 1.0;
  EXPECT_TRUE(tfc.setTransform(st, "authority1"));

  geometry_msgs::msg::TransformStamped result;
  EXPECT_NO_THROW(result = tfc.lookupTransform("foo", "foo", tf2::TimePointZero));
  EXPECT_EQ(result.header.frame_id, "foo");
  EXPECT_EQ(result.child_frame_id, "foo");
  EXPECT_DOUBLE_EQ(result.transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(result.transform.translation.y, 0.0);
  EXPECT_DOUBLE_EQ(result.transform.translation.z, 0.0);
  EXPECT_DOUBLE_EQ(result.transform.rotation.w, 1.0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
