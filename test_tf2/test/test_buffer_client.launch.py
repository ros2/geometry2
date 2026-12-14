# generated from buildfarm_perf_tests/test/test_performance.py.in
# generated code does not contain a copyright notice

import threading
import unittest

from geometry_msgs.msg import PointStamped
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_testing_ros.actions import EnableRmwIsolation
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
import tf2_geometry_msgs  # noqa: F401
import tf2_kdl
import tf2_ros

# The static transform from 'a' to 'b' that this test publishes has this
# translation and no rotation.
TRANSLATION = (5.0, 6.0, 7.0)


def generate_test_description():
    node_static_transform_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['--x', str(TRANSLATION[0]), '--y', str(TRANSLATION[1]),
                   '--z', str(TRANSLATION[2]),
                   '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                   '--frame-id', 'a', '--child-frame-id', 'b'],
    )

    node_buffer_server = Node(
        package='test_tf2',
        executable='test_buffer_server',
        output='screen',
        arguments=[],
        sigterm_timeout=LaunchConfiguration('sigterm_timeout', default=2),
    )

    return LaunchDescription([
        EnableRmwIsolation(),
        node_static_transform_publisher,
        node_buffer_server,
        launch_testing.actions.ReadyToTest(),
    ])


class TestBufferClient(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.node = rclpy.create_node('TestBufferClient', context=cls.context)
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.executor.remove_node(cls.node)
        cls.node.destroy_node()
        cls.executor.shutdown()
        rclpy.shutdown(context=cls.context)

    def setUp(self):
        self.spinning = threading.Event()
        self.spin_thread = threading.Thread(target=self.spin)
        self.spin_thread.start()
        self.buffer_client = tf2_ros.BufferClient(
            self.node, 'tf_action', check_frequency=10.0, timeout_padding=Duration())
        self.assertTrue(self.buffer_client.action_client.wait_for_server(timeout_sec=10.0))

    def tearDown(self):
        self.buffer_client.destroy()
        self.spinning.set()
        self.spin_thread.join()

    def spin(self):
        while self.context.ok() and not self.spinning.is_set():
            self.executor.spin_once(timeout_sec=0.05)

    def make_point(self):
        p = PointStamped()
        p.header.frame_id = 'a'
        p.header.stamp = Time(seconds=1.0).to_msg()
        return p

    def test_buffer_client(self):
        p = self.buffer_client.transform(self.make_point(), 'b', timeout=Duration(seconds=5))
        self.assertIsInstance(p, PointStamped)
        self.assertEqual(p.header.frame_id, 'b')
        self.assertEqual((p.point.x, p.point.y, p.point.z), tuple(-t for t in TRANSLATION))

    def test_transform_type(self):
        v = self.buffer_client.transform(self.make_point(), 'b', timeout=Duration(seconds=5),
                                         new_type=tf2_kdl.StampedVector)
        self.assertIsInstance(v, tf2_kdl.StampedVector)
        self.assertEqual(v.header.frame_id, 'b')
        self.assertEqual((v.x(), v.y(), v.z()), tuple(-t for t in TRANSLATION))


@launch_testing.post_shutdown_test()
class BufferClientTestAfterShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        # Check that the static transform publisher and buffer server exit cleanly.
        launch_testing.asserts.assertExitCodes(proc_info)
