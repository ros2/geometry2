#!/usr/bin/env python
#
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
import unittest

from geometry_msgs.msg import Transform, TransformStamped
import numpy as np
from sensor_msgs.msg import Imu, MagneticField, PointField
from sensor_msgs_py.point_cloud2 import create_cloud, create_cloud_xyz32, read_points_numpy
from std_msgs.msg import Header
import tf2_ros
from tf2_sensor_msgs import do_transform_cloud, do_transform_imu, do_transform_magnetic_field
from tf2_sensor_msgs import transform_points


class PointCloudConversions(unittest.TestCase):

    def setUp(self):
        self.points = np.array([[1, 2, 0], [10, 20, 30]], dtype=np.float32)

        self.point_cloud_in = create_cloud_xyz32(
            Header(frame_id='test'),
            self.points)

    def test_simple_transform(self):
        k = 300.0
        transform_translate_xyz = TransformStamped()
        transform_translate_xyz.transform.translation.x = k
        transform_translate_xyz.transform.translation.y = k
        transform_translate_xyz.transform.translation.z = k
        # no rotation so we only set w
        transform_translate_xyz.transform.rotation.w = 1.0

        # Copy current state of the original message for later check
        old_data = copy.deepcopy(self.point_cloud_in.data)

        # Apply transform
        point_cloud_transformed = do_transform_cloud(
            self.point_cloud_in, transform_translate_xyz)

        # Expected output
        expected_coordinates = self.points + k

        new_points = read_points_numpy(point_cloud_transformed)
        self.assertTrue(np.allclose(expected_coordinates, new_points))

        # checking no modification in input cloud
        self.assertEqual(old_data, self.point_cloud_in.data)

    def test_simple_rotation_transform(self):
        # Create a transform containing only a 180° rotation around the x-axis
        transform_rot = TransformStamped()
        transform_rot.transform.rotation.x = 1.0
        transform_rot.transform.rotation.w = 0.0

        # Apply transform
        point_cloud_transformed = do_transform_cloud(self.point_cloud_in, transform_rot)

        # Expected output
        expected_coordinates = np.array([[1, -2, 0], [10, -20, -30]], dtype=np.float32)

        # Compare to ground truth
        new_points = read_points_numpy(point_cloud_transformed)
        self.assertTrue(np.allclose(expected_coordinates, new_points))

    def test_rotation_and_translation_transform(self):
        # Create a transform combining a 100m z translation with
        # a 180° rotation around the x-axis
        transform = TransformStamped()
        transform.transform.translation.z = 100.0
        transform.transform.rotation.x = 1.0
        transform.transform.rotation.w = 0.0

        # Apply transform
        point_cloud_transformed = do_transform_cloud(
            self.point_cloud_in, transform)

        # Expected output
        expected_coordinates = np.array([[1, -2, 100], [10, -20, 70]], dtype=np.float32)

        # Compare to ground truth
        new_points = read_points_numpy(point_cloud_transformed)
        self.assertTrue(np.allclose(expected_coordinates, new_points))

    def test_direct_transform(self):
        # Create a transform combining a 100m z translation with
        # a 180° rotation around the x-axis
        transform = Transform()
        transform.translation.z = 100.0
        transform.rotation.x = 1.0
        transform.rotation.w = 0.0

        # Transform points
        points = transform_points(self.points, transform)

        # Expected output
        expected_coordinates = np.array([[1, -2, 100], [10, -20, 70]], dtype=np.float32)

        # Compare to ground truth
        self.assertTrue(np.allclose(expected_coordinates, points))

    def test_tf2_ros_transform(self):
        # Our target frame
        target_frame_name = 'base_footprint'

        # We need to create a local test tf buffer
        tf_buffer = tf2_ros.Buffer()

        # We need to fill this tf_buffer with a possible transform
        # So we create a transform with a 100m z translation
        transform = TransformStamped()
        transform.header.frame_id = 'test'
        transform.child_frame_id = target_frame_name
        transform.transform.translation.z = 100.0
        transform.transform.rotation.w = 1.0

        # Set the new transform in our local tf_buffer
        tf_buffer.set_transform_static(transform, 'unittest')

        point_cloud_transformed = tf_buffer.transform(self.point_cloud_in, target_frame_name)

        # Check if our pointloud is in the correct frame
        self.assertEqual(point_cloud_transformed.header.frame_id, target_frame_name)

        # Check if the points are viewed from the target frame (inverse of the transform above)
        self.assertTrue(np.allclose(
            read_points_numpy(point_cloud_transformed),
            self.points -
            np.array([
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z])))

    def test_non_coordinate_fields(self):
        # Test if point clouds with additional fields (non xyz) behave as desired

        # Create points with an additional field in addition to the x, y, and z ones
        points = np.array([[1, 2, 0, 9], [10, 20, 30, 9]], dtype=np.float32)

        # Create the field layout
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='a', offset=12, datatype=PointField.FLOAT32, count=1)]

        # Create cloud with four fields
        point_cloud = create_cloud(
            Header(frame_id='test'),
            fields,
            points)

        # Create the test transformation
        k = 300.0
        transform_translate_xyz = TransformStamped()
        transform_translate_xyz.transform.translation.x = k
        transform_translate_xyz.transform.translation.y = k
        transform_translate_xyz.transform.translation.z = k
        # no rotation so we only set w
        transform_translate_xyz.transform.rotation.w = 1.0

        # Copy current state of the original message for later check
        old_data = copy.deepcopy(point_cloud.data)

        # Check if the created point cloud contains our points
        self.assertTrue(np.allclose(
            read_points_numpy(point_cloud),
            points))

        # Apply transform
        point_cloud_transformed = do_transform_cloud(
            point_cloud, transform_translate_xyz)

        # Expected output, the last field should be unaltered
        expected_coordinates = points + np.array([k, k, k, 0])

        # Check if this is the case
        new_points = read_points_numpy(point_cloud_transformed)
        self.assertTrue(np.allclose(expected_coordinates, new_points))

        # Checking for no modification in input cloud
        self.assertEqual(old_data, point_cloud.data)

    def test_keeps_cloud_layout(self):
        # An organized, dense cloud whose points are padded to 16 bytes,
        # as produced for pcl::PointXYZ
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)]
        points = np.zeros(
            6,
            dtype=np.dtype({
                'names': ['x', 'y', 'z'],
                'formats': ['f4', 'f4', 'f4'],
                'offsets': [0, 4, 8],
                'itemsize': 16}))
        points['x'] = np.arange(6)
        point_cloud = create_cloud(Header(frame_id='test'), fields, points)
        point_cloud.height = 2
        point_cloud.width = 3
        point_cloud.row_step = 3 * point_cloud.point_step
        point_cloud.is_dense = True

        transform = TransformStamped()
        transform.transform.translation.x = 1.0
        transform.transform.rotation.w = 1.0

        point_cloud_transformed = do_transform_cloud(point_cloud, transform)

        self.assertEqual(point_cloud_transformed.height, 2)
        self.assertEqual(point_cloud_transformed.width, 3)
        self.assertEqual(point_cloud_transformed.point_step, 16)
        self.assertEqual(point_cloud_transformed.row_step, 48)
        self.assertTrue(point_cloud_transformed.is_dense)
        self.assertEqual(len(point_cloud_transformed.data), len(point_cloud.data))
        expected = np.zeros((6, 3), dtype=np.float32)
        expected[:, 0] = np.arange(6) + 1.0
        self.assertTrue(np.allclose(
            read_points_numpy(point_cloud_transformed).reshape(-1, 3),
            expected))

    def test_normals_are_rotated(self):
        fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate(['x', 'y', 'z', 'normal_x', 'normal_y', 'normal_z'])]
        cloud = create_cloud(Header(frame_id='test'), fields, [(0.0, 0.0, 0.0, 1.0, 0.0, 0.0)])

        # 90 degrees around z and 1 m along x
        transform = TransformStamped()
        transform.transform.translation.x = 1.0
        transform.transform.rotation.z = np.sqrt(0.5)
        transform.transform.rotation.w = np.sqrt(0.5)

        out = read_points_numpy(do_transform_cloud(cloud, transform))
        # The point gets the translation, the normal only the rotation
        self.assertTrue(np.allclose(out[0], [1.0, 0.0, 0.0, 0.0, 1.0, 0.0], atol=1e-6))

    def test_header_comes_from_the_transform(self):
        self.point_cloud_in.header.stamp.sec = 10
        transform = TransformStamped()
        transform.header.frame_id = 'target'
        transform.header.stamp.sec = 42
        transform.transform.rotation.w = 1.0

        out = do_transform_cloud(self.point_cloud_in, transform)
        self.assertEqual(out.header.frame_id, 'target')
        self.assertEqual(out.header.stamp.sec, 42)

        # A Transform without a header keeps the header of the cloud
        out = do_transform_cloud(self.point_cloud_in, transform.transform)
        self.assertEqual(out.header.frame_id, 'test')
        self.assertEqual(out.header.stamp.sec, 10)


class ImuAndMagneticFieldConversions(unittest.TestCase):

    def setUp(self):
        # Same values as test_imu_transforms.cpp: +90 degrees yaw
        self.transform = TransformStamped()
        self.transform.header.frame_id = 'test'
        self.transform.header.stamp.sec = 1
        self.transform.child_frame_id = 'test2'
        self.transform.transform.translation.x = 1e6
        self.transform.transform.rotation.z = np.sqrt(0.5)
        self.transform.transform.rotation.w = np.sqrt(0.5)

    def test_imu(self):
        imu = Imu()
        imu.header.frame_id = 'test2'
        imu.header.stamp.sec = 1
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = 1.0, 2.0, 3.0
        imu.linear_acceleration.x = 1.0
        imu.linear_acceleration.y = 2.0
        imu.linear_acceleration.z = 3.0
        imu.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0]
        imu.linear_acceleration_covariance = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0]
        imu.orientation_covariance = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0]
        imu.orientation.w = 1.0

        out = do_transform_imu(imu, self.transform)
        self.assertEqual(out.header.frame_id, 'test')
        vel = out.angular_velocity
        acc = out.linear_acceleration
        self.assertTrue(np.allclose([vel.x, vel.y, vel.z], [-2.0, 1.0, 3.0]))
        self.assertTrue(np.allclose([acc.x, acc.y, acc.z], [-2.0, 1.0, 3.0]))
        self.assertTrue(np.allclose(
            out.angular_velocity_covariance, [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 3.0]))
        self.assertTrue(np.allclose(
            out.linear_acceleration_covariance, [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 3.0]))
        # The orientation is rotated by the inverse of the transform
        q = out.orientation
        self.assertTrue(np.allclose([q.w, q.x, q.y, q.z], [np.sqrt(0.5), 0.0, 0.0, -np.sqrt(0.5)]))
        self.assertTrue(np.allclose(out.orientation_covariance, imu.orientation_covariance))

    def test_magnetic_field(self):
        mag = MagneticField()
        mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = 1.0, 2.0, 3.0
        mag.magnetic_field_covariance = [1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0]

        out = do_transform_magnetic_field(mag, self.transform)
        self.assertEqual(out.header.frame_id, 'test')
        field = out.magnetic_field
        self.assertTrue(np.allclose([field.x, field.y, field.z], [-2.0, 1.0, 3.0]))
        self.assertTrue(np.allclose(
            out.magnetic_field_covariance, [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 3.0]))

    def test_tf2_ros_transform(self):
        tf_buffer = tf2_ros.Buffer()
        tf_buffer.set_transform_static(self.transform, 'unittest')
        imu = Imu()
        imu.header.frame_id = 'test2'
        imu.angular_velocity.x = 1.0
        imu.orientation.w = 1.0
        out = tf_buffer.transform(imu, 'test')
        self.assertEqual(out.header.frame_id, 'test')
        self.assertTrue(np.allclose(
            [out.angular_velocity.x, out.angular_velocity.y], [0.0, 1.0]))

        mag = MagneticField()
        mag.header.frame_id = 'test2'
        mag.magnetic_field.x = 1.0
        out = tf_buffer.transform(mag, 'test')
        self.assertTrue(np.allclose([out.magnetic_field.x, out.magnetic_field.y], [0.0, 1.0]))


if __name__ == '__main__':
    unittest.main()
