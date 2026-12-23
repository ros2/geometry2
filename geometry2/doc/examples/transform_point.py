# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Transform a point from the robot frame to the world frame."""

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
# Importing tf2_geometry_msgs registers the geometry_msgs types with tf2_ros.
import tf2_geometry_msgs  # noqa: F401
import tf2_ros


def main():
    rclpy.init()
    node = rclpy.create_node('transform_point')
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)

    point = PointStamped()
    point.header.frame_id = 'robot'
    point.header.stamp = Time().to_msg()  # time 0: the latest transform
    point.point.x = 1.0

    # Spin until the transform arrives, then transform the point.
    while not buffer.can_transform('world', 'robot', Time()):
        rclpy.spin_once(node, timeout_sec=0.1)
    result = buffer.transform(point, 'world', timeout=Duration(seconds=1.0))
    p = result.point
    node.get_logger().info(
        f'(1, 0, 0) in robot is ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) in world')

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
