# Copyright (c) 2008 Willow Garage, Inc. All rights reserved.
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

# author: Wim Meeussen

from threading import Thread

from typing import Optional
from typing import Union

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage
from tf2_ros.buffer import Buffer

DEFAULT_TF_TOPIC = '/tf'
DEFAULT_STATIC_TF_TOPIC = '/tf_static'


def _create_listener_node(node: Node, suffix: int) -> Node:
    """
    Create a node for the subscriptions of a listener that spins in its own thread.

    A node can only be in one executor, so subscriptions on the caller's node would stop
    being served as soon as the caller spins that node itself.
    """
    # Unique name, also given in cli_args to override any __node passed on the command line.
    name = f'transform_listener_impl_{suffix:010x}'
    return Node(name,
                context=node.context,
                namespace=node.get_namespace(),
                cli_args=['--ros-args', '-r', '__node:=' + name],
                enable_rosout=False,
                start_parameter_services=False,
                parameter_overrides=[Parameter('use_sim_time', value=False)])


class TransformListener:
    """
    :class:`TransformListener` receives transforms.

    It is a convenient way to listen for coordinate frame transformation info.
    This class takes an object that instantiates the :class:`BufferInterface` interface, to which
    it propagates changes to the tf frame graph. It listens to both static and dynamic
    transforms.
    """

    def __init__(
        self,
        buffer: Buffer,
        node: Optional[Node],
        *,
        spin_thread: bool = False,
        qos: Optional[Union[QoSProfile, int]] = None,
        static_qos: Optional[Union[QoSProfile, int]] = None,
        tf_topic: str = DEFAULT_TF_TOPIC,
        tf_static_topic: str = DEFAULT_STATIC_TF_TOPIC,
        static_only: bool = False
    ) -> None:
        """
        Construct the TransformListener.

        :param buffer: The buffer to propagate changes to when tf info updates.
        :param node: The ROS2 node. Pass None to automatically create one.
        :param spin_thread: Whether to create a dedicated thread to receive transforms. The
            subscriptions are then made on an internal node, and the thread also spins the given
            node until it is added to another executor.
        :param qos: A QoSProfile or a history depth to apply to subscribers.
        :param static_qos: A QoSProfile or a history depth to apply to tf_static subscribers.
        :param tf_topic: Which topic to listen to for dynamic transforms.
        :param tf_static_topic: Which topic to listen to for static transforms.
        :param static_only: A bool which allows the listener to be strictly static.
        """
        if static_qos is None:
            static_qos = QoSProfile(
                depth=100,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                )
        self.buffer = buffer
        owns_node = node is None
        if owns_node:
            # Sim time is definitely not needed in TF listener node
            params = [Parameter('use_sim_time', value=False)]
            # create a unique name for the node
            # but specify its name in cli_args to override any __node passed on the command line.
            name = f'transform_listener_impl_{id(self):010x}'
            cli = ['--ros-args', '-r', '__node:=' + name]
            node = Node(name,
                        cli_args=cli,
                        enable_rosout=False,
                        start_parameter_services=False,
                        parameter_overrides=params)
        self.node = node
        # Default callback group is mutually exclusive, which would prevent waiting for transforms
        # from another callback in the same group.
        self.group = ReentrantCallbackGroup()
        self._sub_node = node
        if spin_thread and not owns_node:
            self._sub_node = _create_listener_node(node, id(self))
            # Resolve with the caller's node, so that its remappings apply.
            tf_topic = node.resolve_topic_name(tf_topic)
            tf_static_topic = node.resolve_topic_name(tf_static_topic)

        # Turn the class into a StaticTransformListener by enabling static_only.
        if static_only is False:
            if qos is None:
                qos = QoSProfile(
                    depth=100,
                    durability=DurabilityPolicy.VOLATILE,
                    history=HistoryPolicy.KEEP_LAST,
                    )
            self.tf_sub = self._sub_node.create_subscription(
                TFMessage, tf_topic, self.callback, qos, callback_group=self.group)

        self.tf_static_sub = self._sub_node.create_subscription(
            TFMessage, tf_static_topic, self.static_callback, static_qos,
            callback_group=self.group)

        if spin_thread:
            self.executor = SingleThreadedExecutor(context=self.node.context)

            def run_func():
                self.executor.add_node(self._sub_node)
                if self._sub_node is not self.node:
                    self.executor.add_node(self.node)
                try:
                    self.executor.spin()
                except ExternalShutdownException:
                    pass
                self.executor.remove_node(self.node)
                self.executor.remove_node(self._sub_node)

            self.dedicated_listener_thread = Thread(target=run_func)
            self.dedicated_listener_thread.start()

    def __del__(self) -> None:
        if hasattr(self, 'dedicated_listener_thread') and hasattr(self, 'executor'):
            self.executor.shutdown()
            self.dedicated_listener_thread.join()

        self.unregister()

    def unregister(self) -> None:
        """Unregisters all tf subscribers."""
        if hasattr(self, 'tf_sub'):
            self._sub_node.destroy_subscription(self.tf_sub)
        self._sub_node.destroy_subscription(self.tf_static_sub)

    def callback(self, data: TFMessage) -> None:
        who = 'default_authority'
        for transform in data.transforms:
            self.buffer.set_transform(transform, who)

    def static_callback(self, data: TFMessage) -> None:
        who = 'default_authority'
        for transform in data.transforms:
            self.buffer.set_transform_static(transform, who)
