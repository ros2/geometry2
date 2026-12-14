# Copyright 2024 Open Source Robotics Foundation, Inc.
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
#    * Neither the name of the Open Source Robotics Foundation, Inc. nor the names of its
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

from builtin_interfaces.msg import Time as TimeMsg
import PyKDL


class Header:

    def __init__(self, stamp_, frame_id_):
        self.stamp = stamp_
        self.frame_id = frame_id_


class _Stamped:
    """
    Give a PyKDL type a header that survives copying.

    PyKDL's own __copy__ and __deepcopy__ return the plain PyKDL type, which
    would drop the header, so these take precedence over them.
    """

    def __copy__(self):
        return type(self)(self, self.header.stamp, self.header.frame_id)

    def __deepcopy__(self, memo):
        return type(self)(self, copy.deepcopy(self.header.stamp, memo), self.header.frame_id)


class StampedVector(_Stamped, PyKDL.Vector):

    def __init__(self, vector, timestamp: TimeMsg, frame_id: str):
        super().__init__(vector)
        self.header = Header(timestamp, frame_id)

    def set_data(self, vector):
        for i in range(3):
            self[i] = vector[i]


class StampedFrame(_Stamped, PyKDL.Frame):

    def __init__(self, frame, timestamp: TimeMsg, frame_id: str):
        super().__init__(frame)
        self.header = Header(timestamp, frame_id)

    def set_data(self, frame):
        self.M = frame.M
        self.p = frame.p


class StampedTwist(_Stamped, PyKDL.Twist):

    def __init__(self, twist, timestamp: TimeMsg, frame_id: str):
        super().__init__(twist)
        self.header = Header(timestamp, frame_id)

    def set_data(self, twist):
        self.vel = twist.vel
        self.rot = twist.rot


class StampedWrench(_Stamped, PyKDL.Wrench):

    def __init__(self, wrench, timestamp: TimeMsg, frame_id: str):
        super().__init__(wrench)
        self.header = Header(timestamp, frame_id)

    def set_data(self, wrench):
        self.force = wrench.force
        self.torque = wrench.torque
