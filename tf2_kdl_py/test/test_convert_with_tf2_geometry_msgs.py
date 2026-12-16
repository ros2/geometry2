# Copyright (c) 2026 Open Source Robotics Foundation, Inc. All rights reserved.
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
#    * Neither the name of the copyright holder nor the names of its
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

import importlib

from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import PoseStamped
import pytest
import tf2_geometry_msgs  # noqa: F401
import tf2_kdl
import tf2_ros


# tf2_ros keeps conversions in a global registry that each package fills in when it
# is imported.  Re-running a package's registrations has the same effect as
# importing it last, so these tests run once with each package registered last.
@pytest.fixture(params=['tf2_kdl.tf2_kdl', 'tf2_geometry_msgs.tf2_geometry_msgs'])
def registered_last(request):
    importlib.reload(importlib.import_module(request.param))
    return request.param


def make_point():
    msg = PointStamped()
    msg.header.frame_id = 'a'
    msg.point.x = 1.0
    msg.point.y = 2.0
    msg.point.z = 3.0
    return msg


def make_pose():
    msg = PoseStamped()
    msg.header.frame_id = 'a'
    msg.pose.position.x = 1.0
    msg.pose.orientation.w = 1.0
    return msg


def test_msg_to_kdl(registered_last):
    v = tf2_ros.convert(make_point(), tf2_kdl.StampedVector)
    assert isinstance(v, tf2_kdl.StampedVector)
    assert (v.x(), v.y(), v.z()) == (1.0, 2.0, 3.0)
    assert v.header.frame_id == 'a'

    f = tf2_ros.convert(make_pose(), tf2_kdl.StampedFrame)
    assert isinstance(f, tf2_kdl.StampedFrame)
    assert f.p.x() == 1.0
    assert f.header.frame_id == 'a'


def test_kdl_to_msg(registered_last):
    v = tf2_ros.convert(make_point(), tf2_kdl.StampedVector)
    msg = tf2_ros.convert(v, PointStamped)
    assert isinstance(msg, PointStamped)
    assert (msg.point.x, msg.point.y, msg.point.z) == (1.0, 2.0, 3.0)
    assert msg.header.frame_id == 'a'


def test_tf2_geometry_msgs_registrations_intact(registered_last):
    registration = tf2_ros.ConvertRegistration()
    point = make_point()
    pose = make_pose()
    assert registration.get_from_msg(PointStamped)(point) is point
    assert registration.get_from_msg(PoseStamped)(pose) is pose
    assert registration.get_to_msg(PointStamped)(point) is point
    assert registration.get_to_msg(PoseStamped)(pose) is pose
