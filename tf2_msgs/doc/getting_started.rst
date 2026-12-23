Getting started
===============

``tf2_msgs`` contains the interfaces that carry tf2 data between nodes.
You rarely create these messages yourself: the broadcasters and listeners of
`tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`__ publish and read them for you.
Knowing them helps when you debug a system with ``ros2 topic``, ``ros2 action`` or
``ros2 service``.

.. list-table::
   :header-rows: 1

   * - Interface
     - Used for
   * - ``tf2_msgs/msg/TFMessage``
     - The ``/tf`` and ``/tf_static`` topics.
   * - ``tf2_msgs/msg/TF2Error``
     - The error in the result of the ``LookupTransform`` action.
   * - ``tf2_msgs/action/LookupTransform``
     - Asking a ``BufferServer`` for a transform.
   * - ``tf2_msgs/srv/FrameGraph``
     - The ``tf2_frames`` service, which lists the frames a buffer knows.

.. image:: images/tf2_msgs_flow.png
   :alt: Static and dynamic broadcasters publish TFMessage on /tf_static and /tf;
         a TransformListener fills a Buffer; a BufferServer answers LookupTransform
         goals; the tf2_frames service returns a FrameGraph.

The two transform topics
------------------------

Every transform is sent as a ``TFMessage``, a list of ``geometry_msgs/msg/TransformStamped``:

.. code-block:: text

   geometry_msgs/TransformStamped[] transforms

Transforms that never change, like the position of a sensor on a robot, go to
``/tf_static``.
Transforms that change over time go to ``/tf``.

1. In a terminal, publish a static transform from ``base_link`` to ``laser``:

   .. code-block:: bash

      ros2 run tf2_ros static_transform_publisher --x 0.2 --z 0.5 --frame-id base_link --child-frame-id laser

2. In a second terminal, run a node that broadcasts ``world`` to ``base_link`` and turns
   around the z axis 10 times per second.
   Save this as ``turning_base.py``:

   .. code-block:: python

      import math

      from geometry_msgs.msg import TransformStamped
      import rclpy
      from rclpy.executors import ExternalShutdownException
      from rclpy.node import Node
      from tf2_ros import TransformBroadcaster


      class TurningBase(Node):

          def __init__(self):
              super().__init__('turning_base')
              self.broadcaster = TransformBroadcaster(self)
              self.angle = 0.0
              self.create_timer(0.1, self.publish)

          def publish(self):
              self.angle += 0.1
              t = TransformStamped()
              t.header.stamp = self.get_clock().now().to_msg()
              t.header.frame_id = 'world'
              t.child_frame_id = 'base_link'
              t.transform.rotation.z = math.sin(self.angle / 2)
              t.transform.rotation.w = math.cos(self.angle / 2)
              self.broadcaster.sendTransform(t)


      def main():
          rclpy.init()
          try:
              rclpy.spin(TurningBase())
          except (KeyboardInterrupt, ExternalShutdownException):
              pass


      if __name__ == '__main__':
          main()

   and run it:

   .. code-block:: bash

      python3 turning_base.py

3. In a third terminal, look at one message of each topic:

   .. code-block:: console

      $ ros2 topic echo --once /tf_static
      transforms:
      - header:
          stamp:
            sec: 1797540699
            nanosec: 475278220
          frame_id: base_link
        child_frame_id: laser
        transform:
          translation:
            x: 0.2
            y: 0.0
            z: 0.5
          rotation:
            x: 0.0
            y: 0.0
            z: 0.0
            w: 1.0
      ---

   .. code-block:: console

      $ ros2 topic echo --once /tf
      transforms:
      - header:
          stamp:
            sec: 1797540703
            nanosec: 909685635
          frame_id: world
        child_frame_id: base_link
        transform:
          translation:
            x: 0.0
            y: 0.0
            z: 0.0
          rotation:
            x: 0.0
            y: 0.0
            z: 0.8084964038195901
            w: -0.5885011172553458
      ---

   ``frame_id`` is the parent frame and ``child_frame_id`` the child frame.
   A single ``TFMessage`` can carry several transforms.

Quality of service
------------------

The two topics use different durability.
``ros2 topic info -v`` shows the publishers (output shortened):

.. code-block:: console

   $ ros2 topic info -v /tf_static
   Type: tf2_msgs/msg/TFMessage

   Publisher count: 1

   Node name: static_transform_publisher_hOiqUZczm974Hfay
   ...
   QoS profile:
     Reliability: RELIABLE
     History (Depth): KEEP_LAST (1)
     Durability: TRANSIENT_LOCAL
   ...

.. code-block:: console

   $ ros2 topic info -v /tf
   Type: tf2_msgs/msg/TFMessage

   Publisher count: 1

   Node name: turning_base
   ...
   QoS profile:
     Reliability: RELIABLE
     History (Depth): KEEP_LAST (100)
     Durability: VOLATILE
   ...

With a ``TransformListener`` running (here inside ``ros2 run tf2_ros buffer_server``), the
subscriptions are:

.. list-table::
   :header-rows: 1

   * - Topic
     - Publisher
     - Subscription
   * - ``/tf_static``
     - reliable, transient local, depth 1
     - reliable, transient local, depth 100
   * - ``/tf``
     - reliable, volatile, depth 100
     - reliable, volatile, depth 100

Because ``/tf_static`` is transient local, a node that starts late still gets every static
transform once.
If you write your own publisher or subscriber for ``/tf_static``, use transient local
durability too, or it won't match these endpoints for late joiners.

Where to go next
----------------

* :doc:`tutorials`: ask a ``buffer_server`` for transforms with the ``LookupTransform`` action,
  read the ``TF2Error`` codes, and list frames with ``FrameGraph``.
* :doc:`reference`: every field and constant of the four interfaces.
* `tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`__ for the broadcasters, listeners and
  buffers that use these interfaces.
