/*
 * Copyright (c) 2019, Open Source Robotics Foundation, Inc.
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

#ifndef TF2_ROS__ASYNC_BUFFER_INTERFACE_HPP_
#define TF2_ROS__ASYNC_BUFFER_INTERFACE_HPP_

#include <functional>
#include <future>
#include <string>
#include <utility>

#include "tf2_ros/visibility_control.hpp"
#include "tf2/buffer_core.hpp"
#include "tf2/time.hpp"
#include "tf2/transform_datatypes.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace tf2_ros
{

class TransformStampedFuture : public std::shared_future<geometry_msgs::msg::TransformStamped>
{
  using BaseType = std::shared_future<geometry_msgs::msg::TransformStamped>;

public:
  /// Constructor
  TF2_ROS_PUBLIC
  explicit TransformStampedFuture(BaseType && future) noexcept;

  /// Copy constructor
  TF2_ROS_PUBLIC
  TransformStampedFuture(const TransformStampedFuture & ts_future) noexcept;

  /// Move constructor
  TF2_ROS_PUBLIC
  TransformStampedFuture(TransformStampedFuture && ts_future) noexcept;

  TF2_ROS_PUBLIC
  void setHandle(const tf2::TransformableRequestHandle handle);

  TF2_ROS_PUBLIC
  tf2::TransformableRequestHandle getHandle() const;

private:
  tf2::TransformableRequestHandle handle_ {};
};

using TransformReadyCallback = std::function<void (const TransformStampedFuture &)>;

/**
 * \brief Abstract interface for asynchronous operations on a `tf2::BufferCoreInterface`.
 * Implementations include tf2_ros::Buffer.
 */
class AsyncBufferInterface
{
public:
  TF2_ROS_PUBLIC
  virtual
  ~AsyncBufferInterface() = default;

  /** \brief Wait for a transform between two frames to become available.
   *
   * The timeout is measured by a timer from the CreateTimerInterface, so it only fires
   * while the node owning that timer is being spun. Calling get() on the returned future
   * without that, e.g. from a callback on the only executor thread, blocks until the transform
   * arrives. To bound the wait in that case, check future.wait_for() first.
   *
   * \param target_frame The frame into which to transform.
   * \param source_frame The frame from which to transform.
   * \param time The time at which to transform.
   * \param timeout Duration after which waiting will be stopped.
   * \param callback The function to be called when the transform becomes available or a timeout
   *   occurs. In the case of timeout, an exception will be set on the future.
   * \return A future to the requested transform. If a timeout occurs a `tf2::TimeoutException`
   *    will be set on the future.
   */
  TF2_ROS_PUBLIC
  virtual TransformStampedFuture
  waitForTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const tf2::TimePoint & time,
    const tf2::Duration & timeout,
    TransformReadyCallback callback) = 0;

  /**
   * \brief Cancel the future to make sure the callback of requested transform is clean.
   * \param ts_future The future to the requested transform.
   */
  virtual void
  cancel(const TransformStampedFuture & ts_future) = 0;
};  // class AsyncBufferInterface

}  // namespace tf2_ros

#endif  // TF2_ROS__ASYNC_BUFFER_INTERFACE_HPP_
