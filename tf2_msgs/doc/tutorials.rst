Tutorials
=========

These tutorials use the same two broadcasters as :doc:`getting_started`: the static
``base_link`` to ``laser`` transform and ``turning_base.py``, each in its own terminal.

Looking up a transform with the LookupTransform action
------------------------------------------------------

``tf2_ros`` provides ``buffer_server``, a node that listens to ``/tf`` and ``/tf_static`` and
answers ``tf2_msgs/action/LookupTransform`` goals.
A ``tf2_ros::BufferClient`` (or ``tf2_ros.BufferClient`` in Python) sends these goals for you;
here they are sent by hand to see the messages.

1. Next to the two broadcasters, start a second static transform that is not connected to the
   rest of the tree, and the buffer server, each in its own terminal:

   .. code-block:: bash

      ros2 run tf2_ros static_transform_publisher --x 1.0 --frame-id map --child-frame-id odom

   .. code-block:: bash

      ros2 run tf2_ros buffer_server

2. The action server is called ``tf2_buffer_server``:

   .. code-block:: console

      $ ros2 action list -t
      /tf2_buffer_server [tf2_msgs/action/LookupTransform]

3. Ask for the latest transform from ``laser`` to ``world``.
   A ``source_time`` of zero means "the latest available", and ``timeout`` is how long the
   server waits for the transform before it gives up:

   .. code-block:: console

      $ ros2 action send_goal /tf2_buffer_server tf2_msgs/action/LookupTransform "{target_frame: world, source_frame: laser, timeout: {sec: 1}}"
      Waiting for an action server to become available...
      Sending goal:
           target_frame: world
           source_frame: laser
           source_time:
             sec: 0
             nanosec: 0
           timeout:
             sec: 1
             nanosec: 0
           target_time:
             sec: 0
             nanosec: 0
           fixed_frame: ''
           advanced: false
      Goal accepted with ID: da1a3911b7fa43dcb27967a7f0e599c8
      Result:
          transform:
            header:
              stamp:
                sec: 1797540722
                nanosec: 209035184
              frame_id: world
            child_frame_id: laser
            transform:
              translation:
                x: -0.002477732692578269
                y: -0.1999846515128202
                z: 0.5
              rotation:
                x: 0.0
                y: 0.0
                z: 0.7114733527908447
                w: -0.7027130767735537
          error:
            error: 0
            error_string: ''
      Goal finished with status: SUCCEEDED

   The result holds the transform and a ``TF2Error`` with ``error: 0`` (``NO_ERROR``).

The goal has two modes:

* **Simple** (``advanced: false``): the transform from ``source_frame`` to ``target_frame`` at
  ``source_time``.
* **Advanced** (``advanced: true``): the transform from ``source_frame`` at ``source_time`` to
  ``target_frame`` at ``target_time``, going through ``fixed_frame``, a frame that doesn't move
  between the two times (for example ``world`` or ``map``).

Reading the error codes
-----------------------

When the server can't compute the transform, the goal ends with status ``ABORTED``, the
transform is empty, and ``error`` says why.
These are real results from the same running system (only the result is shown):

* A frame that nobody publishes gives ``LOOKUP_ERROR`` (1):

  .. code-block:: console

     $ ros2 action send_goal /tf2_buffer_server tf2_msgs/action/LookupTransform "{target_frame: world, source_frame: camera, timeout: {sec: 1}}"
     ...
         error:
           error: 1
           error_string: '"camera" passed to lookupTransform argument source_frame does not exist. '
     Goal finished with status: ABORTED

* Two frames in different trees give ``CONNECTIVITY_ERROR`` (2):

  .. code-block:: console

     $ ros2 action send_goal /tf2_buffer_server tf2_msgs/action/LookupTransform "{target_frame: world, source_frame: odom, timeout: {sec: 1}}"
     ...
         error:
           error: 2
           error_string: Could not find a connection between 'world' and 'odom' because they are not part of the same tree.Tf has two or more unconnected trees.
     Goal finished with status: ABORTED

* A time outside the buffer gives ``EXTRAPOLATION_ERROR`` (3):

  .. code-block:: console

     $ ros2 action send_goal /tf2_buffer_server tf2_msgs/action/LookupTransform "{target_frame: world, source_frame: laser, source_time: {sec: 100}, timeout: {sec: 1}}"
     ...
         error:
           error: 3
           error_string: Lookup would require extrapolation into the past.  Requested time 100.000000 but the earliest data is at time 1797540717.609430, when looking up transform from frame [laser] to frame [world]
     Goal finished with status: ABORTED

* An empty frame name gives ``INVALID_ARGUMENT_ERROR`` (4):

  .. code-block:: console

     $ ros2 action send_goal /tf2_buffer_server tf2_msgs/action/LookupTransform "{target_frame: '', source_frame: laser, timeout: {sec: 1}}"
     ...
         error:
           error: 4
           error_string: Invalid argument "" passed to lookupTransform argument target_frame - in tf2 frame_ids cannot be empty
     Goal finished with status: ABORTED

``BufferClient`` turns these codes back into the matching tf2 exceptions
(``tf2::LookupException``, ``tf2::ConnectivityException`` and so on), so code that uses a
``BufferClient`` handles errors the same way as code that uses a local ``Buffer``.
The full list of codes is in :doc:`reference`.

Listing the known frames with FrameGraph
----------------------------------------

A ``tf2_ros`` buffer created with a node can offer a ``tf2_frames`` service of type
``tf2_msgs/srv/FrameGraph``.
Its response is a YAML document with one entry per frame: its parent, the broadcaster, the
publishing rate and the time range kept in the buffer.
``ros2 run tf2_tools view_frames`` uses this service to draw the tree of frames.

In Python, ``Buffer(node=...)`` creates the service.
Save this as ``frames_node.py``:

.. code-block:: python

   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from tf2_ros import Buffer, TransformListener


   class FramesNode(Node):

       def __init__(self):
           super().__init__('frames_node')
           self.buffer = Buffer(node=self)
           self.listener = TransformListener(self.buffer, self)


   def main():
       rclpy.init()
       try:
           rclpy.spin(FramesNode())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

With the two broadcasters running, start it in another terminal:

.. code-block:: bash

   python3 frames_node.py

and call the service:

.. code-block:: console

   $ ros2 service call /tf2_frames tf2_msgs/srv/FrameGraph
   waiting for service to become available...
   requester: making request: tf2_msgs.srv.FrameGraph_Request()

   response:
   tf2_msgs.srv.FrameGraph_Response(frame_yaml="laser: \n  parent: 'base_link'\n  broadcaster: 'default_authority'\n  rate: 10000.000\n  most_recent_transform: 0.000000\n  oldest_transform: 0.000000\n  buffer_length: 0.000\nbase_link: \n  parent: 'world'\n  broadcaster: 'default_authority'\n  rate: 10.227\n  most_recent_transform: 1797540844.226953\n  oldest_transform: 1797540839.827023\n  buffer_length: 4.400\n")

Printed as YAML, the same ``frame_yaml`` is:

.. code-block:: yaml

   laser:
     parent: 'base_link'
     broadcaster: 'default_authority'
     rate: 10000.000
     most_recent_transform: 0.000000
     oldest_transform: 0.000000
     buffer_length: 0.000
   base_link:
     parent: 'world'
     broadcaster: 'default_authority'
     rate: 10.227
     most_recent_transform: 1797540844.226953
     oldest_transform: 1797540839.827023
     buffer_length: 4.400

Static transforms show times of zero, because they are valid at any time.
``base_link`` is published about 10 times per second, and the buffer holds the last
4.4 seconds of it.
