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

from geometry_msgs.msg import TransformStamped
import tf2_ros
from tf2_tools.view_frames import get_frames


def _transform(parent, child):
    t = TransformStamped()
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.rotation.w = 1.0
    return t


def test_get_frames_reads_the_given_buffer():
    buf = tf2_ros.Buffer()
    buf.set_transform_static(_transform('world', 'base_link'), 'test')
    buf.set_transform_static(_transform('base_link', 'laser'), 'test')

    frames = get_frames(buf)

    assert set(frames) == {'base_link', 'laser'}
    assert frames['base_link']['parent'] == 'world'
    assert frames['laser']['parent'] == 'base_link'


def test_get_frames_of_an_empty_buffer():
    assert get_frames(tf2_ros.Buffer()) == {}
