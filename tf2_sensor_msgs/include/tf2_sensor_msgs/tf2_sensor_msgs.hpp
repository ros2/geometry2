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

#ifndef TF2_SENSOR_MSGS__TF2_SENSOR_MSGS_HPP_
#define TF2_SENSOR_MSGS__TF2_SENSOR_MSGS_HPP_

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>

// Version 3.4.0 of Eigen in Ubuntu 22.04 has a bug that causes -Wclass-memaccess warnings on
// aarch64.  Upstream Eigen has already fixed this in
// https://gitlab.com/libeigen/eigen/-/merge_requests/645 .  The Debian fix for this is in
// https://salsa.debian.org/science-team/eigen3/-/merge_requests/1 .
// However, it is not clear that that fix is going to make it into Ubuntu 22.04 before it
// freezes, so disable the warning here.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wclass-memaccess"
#endif
#include <Eigen/Eigen>  // NOLINT
#include <Eigen/Geometry>  // NOLINT
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

#include "tf2_ros/buffer_interface.hpp"

#include "tf2/convert.hpp"
#include "tf2/time.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace tf2
{

/********************/
/** PointCloud2    **/
/********************/

// method to extract timestamp from object
template<>
inline
tf2::TimePoint getTimestamp(const sensor_msgs::msg::PointCloud2 & p)
{
  return tf2_ros::fromMsg(p.header.stamp);
}

// method to extract frame id from object
template<>
inline
std::string getFrameId(const sensor_msgs::msg::PointCloud2 & p) {return p.header.frame_id;}

namespace impl
{

// Return the field called name, or nullptr if the cloud doesn't have it.
inline const sensor_msgs::msg::PointField * findField(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name) {
      return &field;
    }
  }
  return nullptr;
}

// Return the common datatype of three fields that hold a 3D vector, which must be
// FLOAT32 or FLOAT64.
inline uint8_t vectorDatatype(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::array<std::string, 3> & names)
{
  uint8_t datatype = 0;
  for (const auto & name : names) {
    const auto * field = findField(cloud, name);
    if (field == nullptr) {
      throw std::runtime_error("Field " + name + " does not exist");
    }
    if (field->datatype != sensor_msgs::msg::PointField::FLOAT32 &&
      field->datatype != sensor_msgs::msg::PointField::FLOAT64)
    {
      throw std::runtime_error(
              "Field " + name + " has datatype " + std::to_string(field->datatype) +
              ", but only FLOAT32 (7) and FLOAT64 (8) can be transformed");
    }
    if (datatype != 0 && field->datatype != datatype) {
      throw std::runtime_error(
              "Fields " + names[0] + ", " + names[1] + " and " + names[2] +
              " must have the same datatype");
    }
    datatype = field->datatype;
  }
  return datatype;
}

// Apply t to the three fields of every point.
template<typename T>
void transformVectorFields(
  const sensor_msgs::msg::PointCloud2 & p_in, sensor_msgs::msg::PointCloud2 & p_out,
  const std::array<std::string, 3> & names, const Eigen::Transform<T, 3, Eigen::Affine> & t)
{
  sensor_msgs::PointCloud2ConstIterator<T> x_in(p_in, names[0]);
  sensor_msgs::PointCloud2ConstIterator<T> y_in(p_in, names[1]);
  sensor_msgs::PointCloud2ConstIterator<T> z_in(p_in, names[2]);
  sensor_msgs::PointCloud2Iterator<T> x_out(p_out, names[0]);
  sensor_msgs::PointCloud2Iterator<T> y_out(p_out, names[1]);
  sensor_msgs::PointCloud2Iterator<T> z_out(p_out, names[2]);
  for (; x_in != x_in.end(); ++x_in, ++y_in, ++z_in, ++x_out, ++y_out, ++z_out) {
    const Eigen::Matrix<T, 3, 1> v = t * Eigen::Matrix<T, 3, 1>(*x_in, *y_in, *z_in);
    *x_out = v.x();
    *y_out = v.y();
    *z_out = v.z();
  }
}

template<typename T>
Eigen::Transform<T, 3, Eigen::Affine> toEigen(
  const geometry_msgs::msg::Transform & t_in, bool with_translation)
{
  const Eigen::Quaternion<T> rotation(
    static_cast<T>(t_in.rotation.w),
    static_cast<T>(t_in.rotation.x),
    static_cast<T>(t_in.rotation.y),
    static_cast<T>(t_in.rotation.z));
  if (!with_translation) {
    return Eigen::Transform<T, 3, Eigen::Affine>(rotation);
  }
  const Eigen::Translation<T, 3> translation(
    static_cast<T>(t_in.translation.x),
    static_cast<T>(t_in.translation.y),
    static_cast<T>(t_in.translation.z));
  return translation * rotation;
}

// Transform three FLOAT32 or FLOAT64 fields. Points get the full transform, and
// directions (normals) only the rotation.
inline void transformVectorFields(
  const sensor_msgs::msg::PointCloud2 & p_in, sensor_msgs::msg::PointCloud2 & p_out,
  const std::array<std::string, 3> & names, const geometry_msgs::msg::Transform & t_in,
  bool with_translation)
{
  if (vectorDatatype(p_in, names) == sensor_msgs::msg::PointField::FLOAT64) {
    transformVectorFields<double>(p_in, p_out, names, toEigen<double>(t_in, with_translation));
  } else {
    // FIXME(clalancette): The static casts to float aren't ideal; the incoming
    // transform uses double, and hence may have values that are too large to represent
    // in a float.
    transformVectorFields<float>(p_in, p_out, names, toEigen<float>(t_in, with_translation));
  }
}

}  // namespace impl

/** \brief Apply a transform to a PointCloud2.
 *
 * The x, y and z fields are transformed, and normal_x, normal_y and normal_z are rotated when the
 * cloud has all three. Each group of fields can be FLOAT32 or FLOAT64. The output header is the
 * header of the transform, and every other field is copied.
 * \param p_in The cloud to transform.
 * \param p_out The transformed cloud.
 * \param t_in The transform.
 * \throws std::runtime_error if x, y or z is missing, or isn't FLOAT32 or FLOAT64.
 */
template<>
inline
void doTransform(
  const sensor_msgs::msg::PointCloud2 & p_in, sensor_msgs::msg::PointCloud2 & p_out,
  const geometry_msgs::msg::TransformStamped & t_in)
{
  const std::array<std::string, 3> point_fields{"x", "y", "z"};
  const std::array<std::string, 3> normal_fields{"normal_x", "normal_y", "normal_z"};
  // Check the input before touching the output.
  impl::vectorDatatype(p_in, point_fields);
  const bool normals =
    impl::findField(p_in, normal_fields[0]) != nullptr &&
    impl::findField(p_in, normal_fields[1]) != nullptr &&
    impl::findField(p_in, normal_fields[2]) != nullptr;

  p_out = p_in;
  p_out.header = t_in.header;
  impl::transformVectorFields(p_in, p_out, point_fields, t_in.transform, true);
  if (normals) {
    impl::transformVectorFields(p_in, p_out, normal_fields, t_in.transform, false);
  }
}

inline
sensor_msgs::msg::PointCloud2 toMsg(const sensor_msgs::msg::PointCloud2 & in)
{
  return in;
}
inline
void fromMsg(const sensor_msgs::msg::PointCloud2 & msg, sensor_msgs::msg::PointCloud2 & out)
{
  out = msg;
}

/**********/
/** IMU  **/
/**********/

/**
* method to extract timestamp from object
*/
template<>
inline
tf2::TimePoint getTimestamp(const sensor_msgs::msg::Imu & p)
{
  return tf2_ros::fromMsg(p.header.stamp);
}

/**
* method to extract frame id from object
*/
template<>
inline
std::string getFrameId(const sensor_msgs::msg::Imu & p) {return p.header.frame_id;}

/**
* Transforms a covariance array from one frame to another
*/
inline
void transformCovariance(
  const std::array<double, 9> & in, std::array<double, 9> & out,
  Eigen::Quaternion<double> r)
{
  Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> cov_in(in.data());
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> cov_out(out.data());
  cov_out = r * cov_in * r.inverse();
}

/**
* Transforms sensor_msgs::Imu data from one frame to another
*/
template<>
inline
void doTransform(
  const sensor_msgs::msg::Imu & imu_in, sensor_msgs::msg::Imu & imu_out,
  const geometry_msgs::msg::TransformStamped & t_in)
{
  imu_out.header = t_in.header;

  // Discard translation, only use orientation for IMU transform
  Eigen::Quaternion<double> r(
    t_in.transform.rotation.w,
    t_in.transform.rotation.x,
    t_in.transform.rotation.y,
    t_in.transform.rotation.z);
  Eigen::Transform<double, 3, Eigen::Affine> t(r);

  Eigen::Vector3d vel = t * Eigen::Vector3d(
      imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);

  imu_out.angular_velocity.x = vel.x();
  imu_out.angular_velocity.y = vel.y();
  imu_out.angular_velocity.z = vel.z();

  transformCovariance(imu_in.angular_velocity_covariance, imu_out.angular_velocity_covariance, r);

  Eigen::Vector3d accel = t * Eigen::Vector3d(
      imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);

  imu_out.linear_acceleration.x = accel.x();
  imu_out.linear_acceleration.y = accel.y();
  imu_out.linear_acceleration.z = accel.z();

  transformCovariance(
    imu_in.linear_acceleration_covariance, imu_out.linear_acceleration_covariance, r);

  // Orientation expresses attitude of the new frame_id in a fixed world frame.
  // This is why the transform here applies in the opposite direction.
  Eigen::Quaternion<double> orientation = Eigen::Quaternion<double>(
      imu_in.orientation.w,
      imu_in.orientation.x,
      imu_in.orientation.y,
      imu_in.orientation.z) * r.inverse();

  imu_out.orientation.w = orientation.w();
  imu_out.orientation.x = orientation.x();
  imu_out.orientation.y = orientation.y();
  imu_out.orientation.z = orientation.z();

  // Orientation is measured relative to the fixed world frame,
  // so it doesn't change when applying a static transform to the sensor frame.
  imu_out.orientation_covariance = imu_in.orientation_covariance;
}

inline
sensor_msgs::msg::Imu toMsg(const sensor_msgs::msg::Imu & in)
{
  return in;
}

inline
void fromMsg(const sensor_msgs::msg::Imu & msg, sensor_msgs::msg::Imu & out)
{
  out = msg;
}

/*********************/
/** Magnetic Field  **/
/*********************/

/**
* method to extract timestamp from object
*/
template<>
inline
tf2::TimePoint getTimestamp(const sensor_msgs::msg::MagneticField & p)
{
  return tf2_ros::fromMsg(p.header.stamp);
}

/**
* method to extract frame id from object
*/
template<>
inline
std::string getFrameId(const sensor_msgs::msg::MagneticField & p) {return p.header.frame_id;}

/**
* Transforms sensor_msgs::MagneticField data from one frame to another
*/
template<>
inline
void doTransform(
  const sensor_msgs::msg::MagneticField & mag_in,
  sensor_msgs::msg::MagneticField & mag_out,
  const geometry_msgs::msg::TransformStamped & t_in)
{
  mag_out.header = t_in.header;

  // Discard translation, only use orientation for Magnetic Field transform
  Eigen::Quaternion<double> r(
    t_in.transform.rotation.w,
    t_in.transform.rotation.x,
    t_in.transform.rotation.y,
    t_in.transform.rotation.z);
  Eigen::Transform<double, 3, Eigen::Affine> t(r);

  Eigen::Vector3d mag = t * Eigen::Vector3d(
      mag_in.magnetic_field.x, mag_in.magnetic_field.y, mag_in.magnetic_field.z);

  mag_out.magnetic_field.x = mag.x();
  mag_out.magnetic_field.y = mag.y();
  mag_out.magnetic_field.z = mag.z();

  transformCovariance(mag_in.magnetic_field_covariance, mag_out.magnetic_field_covariance, r);
}

inline
sensor_msgs::msg::MagneticField toMsg(const sensor_msgs::msg::MagneticField & in)
{
  return in;
}

inline
void fromMsg(const sensor_msgs::msg::MagneticField & msg, sensor_msgs::msg::MagneticField & out)
{
  out = msg;
}

}  // namespace tf2

#endif  // TF2_SENSOR_MSGS__TF2_SENSOR_MSGS_HPP_
