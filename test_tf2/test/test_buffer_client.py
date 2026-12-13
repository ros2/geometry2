#!/usr/bin/python3
#***********************************************************
#* Software License Agreement (BSD License)
#*
#*  Copyright (c) 2009, Willow Garage, Inc.
#*  All rights reserved.
#*
#*  Redistribution and use in source and binary forms, with or without
#*  modification, are permitted provided that the following conditions
#*  are met:
#*
#*   * Redistributions of source code must retain the above copyright
#*     notice, this list of conditions and the following disclaimer.
#*   * Redistributions in binary form must reproduce the above
#*     copyright notice, this list of conditions and the following
#*     disclaimer in the documentation and/or other materials provided
#*     with the distribution.
#*   * Neither the name of Willow Garage, Inc. nor the names of its
#*     contributors may be used to endorse or promote products derived
#*     from this software without specific prior written permission.
#*
#*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
#*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
#*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
#*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
#*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
#*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
#*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
#*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
#*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
#*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
#*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
#*  POSSIBILITY OF SUCH DAMAGE.
#*
#* Author: Eitan Marder-Eppstein
#***********************************************************
import sys
import threading
import unittest

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
import tf2_geometry_msgs  # noqa: F401
import tf2_kdl
import tf2_ros

# test_buffer_client.launch.py publishes a static transform from 'a' to 'b'
# with this translation and no rotation.
TRANSLATION = (5.0, 6.0, 7.0)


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
        p = self.buffer_client.transform(self.make_point(), 'b', timeout=Duration(seconds=1))
        self.assertIsInstance(p, PointStamped)
        self.assertEqual(p.header.frame_id, 'b')
        self.assertEqual((p.point.x, p.point.y, p.point.z), tuple(-t for t in TRANSLATION))

    def test_transform_type(self):
        v = self.buffer_client.transform(self.make_point(), 'b', timeout=Duration(seconds=1),
                                         new_type=tf2_kdl.StampedVector)
        self.assertIsInstance(v, tf2_kdl.StampedVector)
        self.assertEqual(v.header.frame_id, 'b')
        self.assertEqual((v.x(), v.y(), v.z()), tuple(-t for t in TRANSLATION))


if __name__ == '__main__':
    sys.argv = [sys.argv[0]]
    unittest.main()
