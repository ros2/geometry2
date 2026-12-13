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
import math

import builtin_interfaces
from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import Vector3
from geometry_msgs.msg import WrenchStamped
import PyKDL
import pytest
import rclpy
from rclpy.time import Time
import tf2_kdl
import tf2_ros


class TestKDLConversions:

    def test_transform(self):
        tf_buffer = tf2_ros.Buffer()
        t = TransformStamped()
        t.transform.translation = Vector3(x=2.0, y=4.0, z=6.0)
        t.transform.rotation = Quaternion(w=0.0, x=1.0, y=0.0, z=0.0)
        t.header.stamp = builtin_interfaces.msg.Time(sec=2)
        t.header.frame_id = 'a'
        t.child_frame_id = 'b'
        tf_buffer.set_transform(t, 'test')
        out = tf_buffer.lookup_transform('a', 'b',
                                         Time(seconds=2),
                                         rclpy.time.Duration(seconds=2))
        assert out.transform.translation.x == 2
        assert out.transform.rotation.x == 1
        assert out.header.frame_id == 'a'
        assert out.child_frame_id == 'b'

        # Vector
        v = PyKDL.Vector(1, 2, 3)
        out = tf_buffer.transform(
            tf2_kdl.StampedVector(v, builtin_interfaces.msg.Time(sec=2), 'a'), 'b')
        assert out.x() == -1
        assert out.y() == 2
        assert out.z() == 3
        assert out.header.stamp.sec == 2

        f = PyKDL.Frame(PyKDL.Rotation.RotZ(math.pi / 2), PyKDL.Vector(1, 2, 3))
        out = tf_buffer.transform(
            tf2_kdl.StampedFrame(f, builtin_interfaces.msg.Time(sec=2), 'a'), 'b')
        assert out.p.x() == -1
        assert out.p.y() == 2
        assert out.p.z() == 3
        # The 180 degree rotation about X, applied to a 90 degree rotation about Z.
        expected_rotation = [[0, -1, 0],
                             [-1, 0, 0],
                             [0, 0, -1]]
        for i in range(3):
            for j in range(3):
                assert out.M[i, j] == pytest.approx(expected_rotation[i][j], abs=1e-12)
        assert out.header.stamp.sec == 2

        t = PyKDL.Twist(PyKDL.Vector(1, 2, 3), PyKDL.Vector(4, 5, 6))
        out = tf_buffer.transform(
            tf2_kdl.StampedTwist(t, builtin_interfaces.msg.Time(sec=2), 'a'), 'b')
        assert out.vel.x() == 7
        assert out.vel.y() == 10
        assert out.vel.z() == -9
        assert out.rot.x() == 4
        assert out.rot.y() == -5
        assert out.rot.z() == -6
        assert out.header.stamp.sec == 2

        w = PyKDL.Wrench(PyKDL.Vector(1, 0, 0), PyKDL.Vector(4, 5, 6))
        out = tf_buffer.transform(
            tf2_kdl.StampedWrench(w, builtin_interfaces.msg.Time(sec=2), 'a'), 'b')
        assert out.force.x() == 1
        assert out.force.y() == 0
        assert out.force.z() == 0
        assert out.torque.x() == 4
        assert out.torque.y() == 1
        assert out.torque.z() == -10
        assert out.header.stamp.sec == 2

    def test_convert_vector(self):
        # Create the PyKDL and geometry_msgs objects
        v = PyKDL.Vector(1, 2, 3)
        vs = tf2_kdl.StampedVector(v, builtin_interfaces.msg.Time(sec=1.0), 'a')
        ros_v = PointStamped()
        ros_v.point.x = 1
        ros_v.point.y = 2
        ros_v.point.z = 3
        ros_v.header.stamp = builtin_interfaces.msg.Time(sec=1.0)
        ros_v.header.frame_id = 'a'

        # Test each form of conversion between PyKDL and geometry_msgs types
        vs2 = tf2_ros.convert(vs, tf2_kdl.StampedVector)
        vs3 = tf2_ros.convert(vs, PointStamped)
        vs4 = tf2_ros.convert(ros_v, tf2_kdl.StampedVector)
        vs5 = tf2_ros.convert(ros_v, PointStamped)

        # Ensure each set of conversions remains constant
        assert vs2.x() == 1
        assert vs2.y() == 2
        assert vs2.z() == 3

        assert vs3.point.x == 1
        assert vs3.point.y == 2
        assert vs3.point.z == 3

        assert vs4.x() == 1
        assert vs4.y() == 2
        assert vs4.z() == 3

        assert vs5.point.x == 1
        assert vs5.point.y == 2
        assert vs5.point.z == 3

    def test_convert_frame(self):
        # Create the PyKDL and geometry_msgs objects
        v = PyKDL.Vector(1, 2, 3)
        r = PyKDL.Rotation.Quaternion(0, 0, math.sqrt(0.5), math.sqrt(0.5))
        fs = tf2_kdl.StampedFrame(PyKDL.Frame(r, v), builtin_interfaces.msg.Time(sec=1.0), 'a')
        ros_p = PoseStamped()
        ros_p.pose.position.x = 1
        ros_p.pose.position.y = 2
        ros_p.pose.position.z = 3
        ros_p.pose.orientation.x = 0
        ros_p.pose.orientation.y = 0
        ros_p.pose.orientation.z = math.sqrt(0.5)
        ros_p.pose.orientation.w = math.sqrt(0.5)
        ros_p.header.stamp = builtin_interfaces.msg.Time(sec=1.0)
        ros_p.header.frame_id = 'a'

        # Test each form of conversion between PyKDL and geometry_msgs types
        fs2 = tf2_ros.convert(fs, tf2_kdl.StampedFrame)
        fs3 = tf2_ros.convert(fs, PoseStamped)
        fs4 = tf2_ros.convert(ros_p, tf2_kdl.StampedFrame)
        fs5 = tf2_ros.convert(ros_p, PoseStamped)

        # Ensure each set of conversions remains constant
        assert fs2.p[0] == 1
        assert fs2.p[1] == 2
        assert fs2.p[2] == 3
        assert fs2.M.GetQuaternion() == pytest.approx(
            (0, 0, math.sqrt(0.5), math.sqrt(0.5)), abs=1e-12)

        assert fs3.pose.position.x == 1
        assert fs3.pose.position.y == 2
        assert fs3.pose.position.z == 3
        assert fs3.pose.orientation.x == pytest.approx(0, abs=1e-12)
        assert fs3.pose.orientation.y == pytest.approx(0, abs=1e-12)
        assert fs3.pose.orientation.z == pytest.approx(math.sqrt(0.5), abs=1e-12)
        assert fs3.pose.orientation.w == pytest.approx(math.sqrt(0.5), abs=1e-12)

        assert fs4.p[0] == 1
        assert fs4.p[1] == 2
        assert fs4.p[2] == 3
        assert fs4.M.GetQuaternion() == pytest.approx(
            (0, 0, math.sqrt(0.5), math.sqrt(0.5)), abs=1e-12)

        assert fs5.pose.position.x == 1
        assert fs5.pose.position.y == 2
        assert fs5.pose.position.z == 3
        assert fs5.pose.orientation.x == pytest.approx(0, abs=1e-12)
        assert fs5.pose.orientation.y == pytest.approx(0, abs=1e-12)
        assert fs5.pose.orientation.z == pytest.approx(math.sqrt(0.5), abs=1e-12)
        assert fs5.pose.orientation.w == pytest.approx(math.sqrt(0.5), abs=1e-12)

    def test_convert_twist(self):
        # Create the PyKDL and geometry_msgs objects
        v = PyKDL.Vector(1, 2, 3)
        v2 = PyKDL.Vector(4, 5, 6)
        ts = tf2_kdl.StampedTwist(PyKDL.Twist(v, v2), builtin_interfaces.msg.Time(sec=1.0), 'a')
        ros_t = TwistStamped()
        ros_t.twist.linear.x = 1
        ros_t.twist.linear.y = 2
        ros_t.twist.linear.z = 3
        ros_t.twist.angular.x = 4
        ros_t.twist.angular.y = 5
        ros_t.twist.angular.z = 6
        ros_t.header.stamp = builtin_interfaces.msg.Time(sec=1.0)
        ros_t.header.frame_id = 'a'

        # Test each form of conversion between PyKDL and geometry_msgs types
        ts2 = tf2_ros.convert(ts, tf2_kdl.StampedTwist)
        ts3 = tf2_ros.convert(ts, TwistStamped)
        ts4 = tf2_ros.convert(ros_t, tf2_kdl.StampedTwist)
        ts5 = tf2_ros.convert(ros_t, TwistStamped)

        # Ensure each set of conversions remains constant
        assert ts2.vel[0] == 1
        assert ts2.vel[1] == 2
        assert ts2.vel[2] == 3
        assert ts2.rot[0] == 4
        assert ts2.rot[1] == 5
        assert ts2.rot[2] == 6

        assert ts3.twist.linear.x == 1
        assert ts3.twist.linear.y == 2
        assert ts3.twist.linear.z == 3
        assert ts3.twist.angular.x == 4
        assert ts3.twist.angular.y == 5
        assert ts3.twist.angular.z == 6

        assert ts4.vel[0] == 1
        assert ts4.vel[1] == 2
        assert ts4.vel[2] == 3
        assert ts4.rot[0] == 4
        assert ts4.rot[1] == 5
        assert ts4.rot[2] == 6

        assert ts5.twist.linear.x == 1
        assert ts5.twist.linear.y == 2
        assert ts5.twist.linear.z == 3
        assert ts5.twist.angular.x == 4
        assert ts5.twist.angular.y == 5
        assert ts5.twist.angular.z == 6

    def test_convert_wrench(self):
        # Create the PyKDL and geometry_msgs objects
        v = PyKDL.Vector(1, 2, 3)
        v2 = PyKDL.Vector(4, 5, 6)
        w = PyKDL.Wrench(v, v2)
        ws = tf2_kdl.StampedWrench(w, builtin_interfaces.msg.Time(sec=1.0), 'a')
        ros_w = WrenchStamped()
        ros_w.wrench.force.x = 1
        ros_w.wrench.force.y = 2
        ros_w.wrench.force.z = 3
        ros_w.wrench.torque.x = 4
        ros_w.wrench.torque.y = 5
        ros_w.wrench.torque.z = 6
        ros_w.header.stamp = builtin_interfaces.msg.Time(sec=1.0)
        ros_w.header.frame_id = 'a'

        # Test each form of conversion between PyKDL and geometry_msgs types
        ws2 = tf2_ros.convert(ws, tf2_kdl.StampedWrench)
        ws3 = tf2_ros.convert(ws, WrenchStamped)
        ws4 = tf2_ros.convert(ros_w, tf2_kdl.StampedWrench)
        ws5 = tf2_ros.convert(ros_w, WrenchStamped)

        # Ensure each set of conversions remains constant
        assert ws2.force[0] == 1
        assert ws2.force[1] == 2
        assert ws2.force[2] == 3
        assert ws2.torque[0] == 4
        assert ws2.torque[1] == 5
        assert ws2.torque[2] == 6

        assert ws3.wrench.force.x == 1
        assert ws3.wrench.force.y == 2
        assert ws3.wrench.force.z == 3
        assert ws3.wrench.torque.x == 4
        assert ws3.wrench.torque.y == 5
        assert ws3.wrench.torque.z == 6

        assert ws4.force[0] == 1
        assert ws4.force[1] == 2
        assert ws4.force[2] == 3
        assert ws4.torque[0] == 4
        assert ws4.torque[1] == 5
        assert ws4.torque[2] == 6

        assert ws5.wrench.force.x == 1
        assert ws5.wrench.force.y == 2
        assert ws5.wrench.force.z == 3
        assert ws5.wrench.torque.x == 4
        assert ws5.wrench.torque.y == 5
        assert ws5.wrench.torque.z == 6

    @pytest.mark.parametrize('stamped_type, value', [
        (tf2_kdl.StampedVector, PyKDL.Vector(1, 2, 3)),
        (tf2_kdl.StampedFrame,
         PyKDL.Frame(PyKDL.Rotation.RotZ(math.pi / 2), PyKDL.Vector(1, 2, 3))),
        (tf2_kdl.StampedTwist, PyKDL.Twist(PyKDL.Vector(1, 2, 3), PyKDL.Vector(4, 5, 6))),
        (tf2_kdl.StampedWrench, PyKDL.Wrench(PyKDL.Vector(1, 2, 3), PyKDL.Vector(4, 5, 6))),
    ])
    def test_copy_keeps_stamp(self, stamped_type, value):
        stamped = stamped_type(value, builtin_interfaces.msg.Time(sec=1), 'a')
        for copied in (tf2_ros.convert(stamped, stamped_type),
                       copy.copy(stamped),
                       copy.deepcopy(stamped)):
            assert type(copied) is stamped_type
            assert copied is not stamped
            assert copied == stamped
            assert copied.header.stamp.sec == 1
            assert copied.header.frame_id == 'a'

    def test_stamped_data_is_the_object(self):
        source = PyKDL.Vector(1, 2, 3)
        vs = tf2_kdl.StampedVector(source, builtin_interfaces.msg.Time(sec=1), 'a')

        # The stamped vector is a copy of the source, not a view of it.
        source[0] = 50
        assert vs.x() == 1

        # Changes to the stamped vector are what gets converted.
        vs[0] = 100
        assert tf2_ros.convert(vs, PointStamped).point.x == 100

        vs.set_data(PyKDL.Vector(7, 8, 9))
        assert (vs.x(), vs.y(), vs.z()) == (7, 8, 9)
        assert tf2_ros.convert(vs, PointStamped).point.z == 9

    def test_convert_unstamped_vector(self):
        v = PyKDL.Vector(1, 2, 3)
        v2 = tf2_ros.convert(v, PyKDL.Vector)
        assert type(v2) is PyKDL.Vector
        assert v2 is not v
        assert v2 == v

    def test_frame_and_pose(self):
        f = PyKDL.Frame(PyKDL.Rotation.RotZ(math.pi / 2), PyKDL.Vector(1, 2, 3))

        pose = tf2_ros.convert(f, Pose)
        assert (pose.position.x, pose.position.y, pose.position.z) == (1, 2, 3)
        assert (pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w) == pytest.approx(
            (0, 0, math.sqrt(0.5), math.sqrt(0.5)), abs=1e-12)

        f2 = tf2_ros.convert(pose, PyKDL.Frame)
        assert PyKDL.Equal(f2, f, 1e-12)

        t = tf2_kdl.kdl_to_transform(f)
        assert (t.transform.translation.x, t.transform.translation.y,
                t.transform.translation.z) == (1, 2, 3)
        assert (t.transform.rotation.x, t.transform.rotation.y,
                t.transform.rotation.z, t.transform.rotation.w) == pytest.approx(
            (0, 0, math.sqrt(0.5), math.sqrt(0.5)), abs=1e-12)
        assert PyKDL.Equal(tf2_kdl.transform_to_kdl(t), f, 1e-12)
