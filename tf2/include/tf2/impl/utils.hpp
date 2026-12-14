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

#ifndef TF2__IMPL__UTILS_HPP_
#define TF2__IMPL__UTILS_HPP_

#include <cmath>

#include <tf2/convert.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>


namespace tf2
{

// Forward declare functions needed in this header
void fromMsg(const geometry_msgs::msg::Quaternion & in, tf2::Quaternion & out);

namespace impl
{

/** Function needed for the generalization of toQuaternion
 * \param q a tf2::Quaternion
 * \return a copy of the same quaternion
 */
inline
tf2::Quaternion toQuaternion(const tf2::Quaternion & q)
{
  return q;
}

/** Function needed for the generalization of toQuaternion
 * \param q a geometry_msgs::msg::Quaternion
 * \return a copy of the same quaternion as a tf2::Quaternion
 */
inline
tf2::Quaternion toQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion res;
  fromMsg(q, res);
  return res;
}

/** Function needed for the generalization of toQuaternion
 * \param q a geometry_msgs::msg::QuaternionStamped
 * \return a copy of the same quaternion as a tf2::Quaternion
 */
inline
tf2::Quaternion toQuaternion(const geometry_msgs::msg::QuaternionStamped & q)
{
  tf2::Quaternion res;
  fromMsg(q.quaternion, res);
  return res;
}

/** Function needed for the generalization of toQuaternion
 * \param t some tf2::Stamped object
 * \return a copy of the same quaternion as a tf2::Quaternion
 */
template<typename T>
tf2::Quaternion toQuaternion(const tf2::Stamped<T> & t)
{
  geometry_msgs::msg::QuaternionStamped q = toMsg<tf2::Stamped<T>,
      geometry_msgs::msg::QuaternionStamped>(t);
  return toQuaternion(q);
}

/** Generic version of toQuaternion. It tries to convert the argument
 * to a geometry_msgs::msg::Quaternion
 * \param t some object
 * \return a copy of the same quaternion as a tf2::Quaternion
 */
template<typename T>
tf2::Quaternion toQuaternion(const T & t)
{
  geometry_msgs::msg::Quaternion q = toMsg<T, geometry_msgs::msg::QuaternionStamped>(t);
  return toQuaternion(q);
}

/// cos(pitch) below which getEulerYPR() and getYaw() report yaw = 0; the same as in
/// tf2::Matrix3x3::getEulerYPR(), which explains the choice.
constexpr double kGimbalLockTolerance = 1e-9;

/// Yaw from the first column (m00, m10) of the rotation matrix of q, all scaled by
/// |q|^2 = norm, and cos_pitch = sqrt(m00^2 + m10^2).  It is 0 at gimbal lock.
inline
double yawFromFirstColumn(double m00, double m10, double cos_pitch, double norm)
{
  return cos_pitch < kGimbalLockTolerance * norm ? 0.0 : std::atan2(m10, m00);
}

/** Computes the Euler roll, pitch and yaw from a tf2::Quaternion.
 * It is equivalent to tf2::Matrix3x3(q).getEulerYPR(yaw, pitch, roll), written in terms
 * of the quaternion; see there for how the angles are derived.  The quaternion does not
 * need to be normalized: every angle is an atan2 of two terms scaled alike.
 * \param q a tf2::Quaternion
 * \param yaw the computed yaw
 * \param pitch the computed pitch
 * \param roll the computed roll
 */
inline
void getEulerYPR(const tf2::Quaternion & q, double & yaw, double & pitch, double & roll)
{
  const double x = q.x(), y = q.y(), z = q.z(), w = q.w();

  // First column of the (unnormalized) rotation matrix: (m00, m10, m20).
  const double m00 = w * w + x * x - y * y - z * z;
  const double m10 = 2 * (x * y + w * z);
  const double m20 = 2 * (x * z - w * y);
  const double cos_pitch = std::sqrt(m00 * m00 + m10 * m10);

  yaw = yawFromFirstColumn(m00, m10, cos_pitch, x * x + y * y + z * z + w * w);
  pitch = std::atan2(-m20, cos_pitch);

  const double m01 = 2 * (x * y - w * z);
  const double m11 = w * w - x * x + y * y - z * z;
  const double m02 = 2 * (x * z + w * y);
  const double m12 = 2 * (y * z - w * x);
  const double sy = std::sin(yaw), cy = std::cos(yaw);
  roll = std::atan2(sy * m02 - cy * m12, cy * m11 - sy * m01);
}

/** Computes only the yaw that getEulerYPR() returns.  It is mostly useful in navigation
 * where only yaw matters.  At gimbal lock (pitch of +-pi/2) yaw is not determined by the
 * rotation, and 0 is returned.
 * \param q a tf2::Quaternion
 * \return the computed yaw
 */
inline
double getYaw(const tf2::Quaternion & q)
{
  const double x = q.x(), y = q.y(), z = q.z(), w = q.w();
  const double m00 = w * w + x * x - y * y - z * z;
  const double m10 = 2 * (x * y + w * z);
  const double cos_pitch = std::sqrt(m00 * m00 + m10 * m10);
  return yawFromFirstColumn(m00, m10, cos_pitch, x * x + y * y + z * z + w * w);
}

}  // namespace impl
}  // namespace tf2
#endif  // TF2__IMPL__UTILS_HPP_
