# Copyright 2008 Willow Garage, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Willow Garage, Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import copy
from typing import Union

from geometry_msgs.msg import Transform, TransformStamped
import numpy as np
try:
    from numpy.lib.recfunctions import (structured_to_unstructured, unstructured_to_structured)
except ImportError:
    # Fix for RHEL because its NumPy version does not include these functions
    from sensor_msgs_py.numpy_compat import (structured_to_unstructured,
                                             unstructured_to_structured)
from sensor_msgs.msg import Imu, MagneticField, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud, read_points
from std_msgs.msg import Header
import tf2_ros


def to_msg_msg(msg):
    return msg


for _msg_type in (PointCloud2, Imu, MagneticField):
    tf2_ros.ConvertRegistration().add_to_msg(_msg_type, to_msg_msg)


def from_msg_msg(msg):
    return msg


for _msg_type in (PointCloud2, Imu, MagneticField):
    tf2_ros.ConvertRegistration().add_from_msg(_msg_type, from_msg_msg)


def transform_points(
        point_cloud: np.ndarray,
        transform: Transform) -> np.ndarray:
    """
    Transform a bulk of points from an numpy array using a provided `Transform`.

    :param point_cloud: nx3 Array of points where n is the number of points
    :param transform: TF2 transform used for the transformation
    :returns: Array with the same shape as the input array, but with the transformation applied
    """
    # Build affine transformation
    transform_translation = np.array([
        transform.translation.x,
        transform.translation.y,
        transform.translation.z
    ])
    transform_rotation_matrix = _get_mat_from_quat(
        np.array([
            transform.rotation.w,
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z
        ]))

    # "Batched" matmul meaning a matmul for each point
    # First we offset all points by the translation part
    # followed by a rotation using the rotation matrix
    return np.einsum(
        'ij, pj -> pi',
        transform_rotation_matrix,
        point_cloud) + transform_translation


def do_transform_cloud(
        cloud: PointCloud2,
        transform: Union[Transform, TransformStamped]) -> PointCloud2:
    """
    Apply a `Transform` or `TransformStamped` on a `PointCloud2`.

    The x, y, and z values are transformed into a different frame, and normal_x, normal_y and
    normal_z are rotated when the cloud has all three, while the rest of the cloud is kept
    untouched. With a `TransformStamped` the output gets the header of the transform, as in
    C++; with a `Transform` it keeps the header of the cloud.

    :param cloud: The point cloud that should be transformed
    :param transform: The transform which will applied to the point cloud
    :returns: The transformed point cloud
    """
    # Create new Header so original header is not altered
    new_header = Header(
        stamp=cloud.header.stamp,
        frame_id=cloud.header.frame_id)

    # With a TransformStamped the output takes the header of the transform, like the C++
    # doTransform() and the other tf2 message conversions
    if isinstance(transform, TransformStamped):
        new_header = Header(
            stamp=transform.header.stamp,
            frame_id=transform.header.frame_id)
        transform = transform.transform

    # Check if xyz are a subset of the field names
    required_fields = set('xyz')
    present_fields = {field.name for field in cloud.fields}
    assert required_fields <= present_fields, \
        'Point cloud needs the fields x, y, and z for the transformation'

    # Read points as structured NumPy array
    points = read_points(cloud)

    # Transform xyz part of the pointcloud using the given transform
    transformed_xyz = transform_points(
        structured_to_unstructured(points[['x', 'y', 'z']]),
        transform)

    # Write the transformed coordinates back into the structured array, so that any other
    # fields and the padding of each point are kept
    # The copy is needed as the original message would be altered otherwise
    points = points.copy()
    points[['x', 'y', 'z']] = unstructured_to_structured(transformed_xyz)

    # Rotate the normals, without the translation
    normal_fields = ['normal_x', 'normal_y', 'normal_z']
    if set(normal_fields) <= present_fields:
        rotation = _get_rotation_matrix(transform)
        normals = structured_to_unstructured(points[normal_fields])
        points[normal_fields] = unstructured_to_structured(
            np.einsum('ij, pj -> pi', rotation, normals))

    # Serialize pointcloud message
    transformed_cloud = create_cloud(new_header, cloud.fields, points)

    # create_cloud lays the points out as a single row, so restore the layout of the input
    transformed_cloud.height = cloud.height
    transformed_cloud.width = cloud.width
    transformed_cloud.row_step = transformed_cloud.point_step * cloud.width
    transformed_cloud.is_dense = cloud.is_dense
    return transformed_cloud


tf2_ros.TransformRegistration().add(PointCloud2, do_transform_cloud)


def _get_rotation_matrix(transform: Transform) -> np.ndarray:
    return _get_mat_from_quat(np.array([
        transform.rotation.w,
        transform.rotation.x,
        transform.rotation.y,
        transform.rotation.z]))


def _rotate_vector(rotation: np.ndarray, vector):
    rotated = rotation @ np.array([vector.x, vector.y, vector.z])
    vector.x, vector.y, vector.z = (float(v) for v in rotated)


def _rotate_covariance(rotation: np.ndarray, covariance) -> np.ndarray:
    # Rotate a 3x3 row-major covariance: R * C * R^T
    cov = np.array(covariance, dtype=np.float64).reshape(3, 3)
    return (rotation @ cov @ rotation.T).flatten()


def _quaternion_multiply(a, b):
    # Hamilton product of two (w, x, y, z) quaternions
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw)


def do_transform_imu(imu: Imu, transform: TransformStamped) -> Imu:
    """
    Apply a `TransformStamped` on an `Imu` message, like the C++ doTransform().

    Only the rotation of the transform is used: the angular velocity, the linear acceleration and
    their covariances are rotated, and the orientation is multiplied by the inverse rotation,
    because it is measured relative to a fixed world frame. The orientation covariance is copied.

    :param imu: The IMU message that should be transformed
    :param transform: The transform which will be applied to the message
    :returns: The transformed IMU message
    """
    res = Imu()
    res.header = transform.header
    rotation = _get_rotation_matrix(transform.transform)

    res.angular_velocity = copy.deepcopy(imu.angular_velocity)
    _rotate_vector(rotation, res.angular_velocity)
    res.angular_velocity_covariance = _rotate_covariance(
        rotation, imu.angular_velocity_covariance)

    res.linear_acceleration = copy.deepcopy(imu.linear_acceleration)
    _rotate_vector(rotation, res.linear_acceleration)
    res.linear_acceleration_covariance = _rotate_covariance(
        rotation, imu.linear_acceleration_covariance)

    q = transform.transform.rotation
    w, x, y, z = _quaternion_multiply(
        (imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z),
        (q.w, -q.x, -q.y, -q.z))
    res.orientation.w, res.orientation.x, res.orientation.y, res.orientation.z = w, x, y, z
    res.orientation_covariance = imu.orientation_covariance
    return res


tf2_ros.TransformRegistration().add(Imu, do_transform_imu)


def do_transform_magnetic_field(
        magnetic_field: MagneticField, transform: TransformStamped) -> MagneticField:
    """
    Apply a `TransformStamped` on a `MagneticField` message, like the C++ doTransform().

    Only the rotation of the transform is used: the field and its covariance are rotated.

    :param magnetic_field: The magnetic field message that should be transformed
    :param transform: The transform which will be applied to the message
    :returns: The transformed magnetic field message
    """
    res = MagneticField()
    res.header = transform.header
    rotation = _get_rotation_matrix(transform.transform)
    res.magnetic_field = copy.deepcopy(magnetic_field.magnetic_field)
    _rotate_vector(rotation, res.magnetic_field)
    res.magnetic_field_covariance = _rotate_covariance(
        rotation, magnetic_field.magnetic_field_covariance)
    return res


tf2_ros.TransformRegistration().add(MagneticField, do_transform_magnetic_field)


def _get_mat_from_quat(quaternion: np.ndarray) -> np.ndarray:
    """
    Convert a quaternion to a rotation matrix.

    This method is currently needed because transforms3d is not released as a `.dep` and
    would require user interaction to set up.

    For reference see: https://github.com/matthew-brett/transforms3d/blob/
    f185e866ecccb66c545559bc9f2e19cb5025e0ab/transforms3d/quaternions.py#L101

    :param quaternion: A numpy array containing the w, x, y, and z components of the quaternion
    :returns: An array containing an X, Y, and Z translation component
    """
    Nq = np.sum(np.square(quaternion))
    if Nq < np.finfo(np.float64).eps:
        return np.eye(3)

    XYZ = quaternion[1:] * 2.0 / Nq
    wXYZ = XYZ * quaternion[0]
    xXYZ = XYZ * quaternion[1]
    yYZ = XYZ[1:] * quaternion[2]
    zZ = XYZ[2] * quaternion[3]

    return np.array(
        [[1.0-(yYZ[0]+zZ), xXYZ[1]-wXYZ[2], xXYZ[2]+wXYZ[1]],
         [xXYZ[1]+wXYZ[2], 1.0-(xXYZ[0]+zZ), yYZ[1]-wXYZ[0]],
         [xXYZ[2]-wXYZ[1], yYZ[1]+wXYZ[0], 1.0-(xXYZ[0]+yYZ[0])]])
