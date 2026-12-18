The examples
============

Run each command in its own terminal and stop it with :kbd:`Ctrl+C`.
The listeners need the broadcasters, so start ``broadcasters.launch.xml`` first unless the
section says otherwise.

static_broadcaster
------------------

Publishes the frames that never change: ``platform`` on top of ``base_link``, and ``camera``,
``sonar_0``, ``sonar_1`` and ``sonar_2`` on the platform.

.. code-block:: console

   $ ros2 run examples_tf2_py static_broadcaster

It publishes all five transforms once, in one message on ``/tf_static``.
That topic is *transient local*: a listener that starts later still receives the message.
In a second terminal:

.. code-block:: console

   $ ros2 topic echo --once /tf_static

.. code-block:: text

   transforms:
   - header:
       stamp:
         sec: 1797540677
         nanosec: 407386268
       frame_id: base_link
     child_frame_id: platform
     transform:
       translation:
         x: 0.0
         y: 0.0
         z: 0.1
       rotation:
         x: 0.0
         y: 0.0
         z: 0.0
         w: 1.0
   - header:
     ...

**How it works.** A ``StaticTransformBroadcaster`` sends a tuple of ``TransformStamped``
messages once, from the constructor:

.. code-block:: python

   def __init__(self):
       super().__init__('example_static_frame_publisher')

       self._tf_publisher = StaticTransformBroadcaster(self)

       # Publish static transforms once at startup
       self._tf_publisher.sendTransform(self.make_transforms())

Each transform names its parent (``header.frame_id``) and child (``child_frame_id``):

.. code-block:: python

   base_link_to_platform = TransformStamped()
   base_link_to_platform.header.frame_id = 'base_link'
   base_link_to_platform.header.stamp = self.get_clock().now().to_msg()
   base_link_to_platform.child_frame_id = 'platform'
   base_link_to_platform.transform.translation.x = 0.0
   base_link_to_platform.transform.translation.y = 0.0
   base_link_to_platform.transform.translation.z = 0.1
   base_link_to_platform.transform.rotation.w = 1.0
   base_link_to_platform.transform.rotation.x = 0.0
   base_link_to_platform.transform.rotation.y = 0.0
   base_link_to_platform.transform.rotation.z = 0.0

dynamic_broadcaster
-------------------

Publishes the two wheel frames, ``port_wheel`` and ``starboard_wheel``, 30 times per second.

.. code-block:: console

   $ ros2 run examples_tf2_py dynamic_broadcaster

The program runs two nodes in one executor:

* ``fake_joint_state_publisher`` publishes ``sensor_msgs/msg/JointState`` messages on
  ``/joints`` with an angle for each wheel, which grows with the time.
* ``example_dynamic_frame_publisher`` turns each message into one transform per wheel: the
  wheel is 0.05 m to the side of ``base_link`` and turned around its ``y`` axis by the angle.

Check the rate and one of the wheels in other terminals:

.. code-block:: console

   $ ros2 topic hz /tf

.. code-block:: text

   average rate: 30.003
   	min: 0.033s max: 0.034s std dev: 0.00007s window: 29
   average rate: 30.001
   	min: 0.033s max: 0.034s std dev: 0.00014s window: 59

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link port_wheel

.. code-block:: text

   [INFO] [<time>] [tf2_echo]: Waiting for transform base_link ->  port_wheel: Invalid frame ID "base_link" passed to canTransform argument target_frame - frame does not exist
   At time 1797540697.129883430
   - Translation: [0.000, 0.050, 0.000]
   - Rotation: in Quaternion (xyzw) [0.000, -0.901, 0.000, -0.434]
   - Rotation: in RPY (radian) [-3.142, 0.898, -3.142]
   - Rotation: in RPY (degree) [-180.000, 51.454, -180.000]
   - Matrix:
    -0.623  0.000  0.782  0.000
    -0.000  1.000  0.000  0.050
    -0.782 -0.000 -0.623  0.000
     0.000  0.000  0.000  1.000

Unlike the static frames, these transforms have a time stamp, taken from the joint state.

**How it works.** A ``TransformBroadcaster`` sends the transforms from the subscription
callback:

.. code-block:: python

   def on_joint_state(self, joint_state_msg):
       transforms = []

       for joint, position in zip(joint_state_msg.name, joint_state_msg.position):
           if 'port_wheel' == joint or 'starboard_wheel' == joint:
               tfs = TransformStamped()
               tfs.header.frame_id = 'base_link'
               tfs.header.stamp = joint_state_msg.header.stamp
               tfs.child_frame_id = joint
               tfs.transform.translation.x = 0.0
               if 'port_wheel' == joint:
                   tfs.transform.translation.y = 0.05
               else:
                   tfs.transform.translation.y = -0.05
               tfs.transform.translation.z = 0.0
               tfs.transform.rotation.w = math.cos(position / 2)
               tfs.transform.rotation.x = 0.0
               tfs.transform.rotation.y = math.sin(position / 2)
               tfs.transform.rotation.z = 0.0
               transforms.append(tfs)

       if transforms:
           self._tf_publisher.sendTransform(transforms)

broadcasters.launch.xml
-----------------------

Starts both broadcasters:

.. code-block:: console

   $ ros2 launch examples_tf2_py broadcasters.launch.xml

.. code-block:: xml

   <?xml version="1.0"?>
   <launch>
     <node pkg="examples_tf2_py" exec="dynamic_broadcaster" output="screen" name="example_dynamic_broadcaster"/>
     <node pkg="examples_tf2_py" exec="static_broadcaster" output="screen" name="example_static_broadcaster"/>
   </launch>

frame_dumper
------------

Prints every second what its tf2 buffer knows about each frame, as YAML.
With the broadcasters running:

.. code-block:: console

   $ ros2 run examples_tf2_py frame_dumper

.. code-block:: text

   port_wheel: 
     parent: 'base_link'
     broadcaster: 'default_authority'
     rate: 31.155
     most_recent_transform: 1797540702.329864
     oldest_transform: 1797540701.463234
     buffer_length: 0.867
   starboard_wheel: 
     parent: 'base_link'
     broadcaster: 'default_authority'
     rate: 31.155
     most_recent_transform: 1797540702.329864
     oldest_transform: 1797540701.463234

For each frame you see its parent, the rate at which it is published and the time range kept in
the buffer.
Static frames show a rate of ``10000.000`` and times of ``0.000000``: they are valid at any time.

**How it works.** A ``Buffer`` stores the transforms that a ``TransformListener`` receives.
Here the listener uses the node's executor instead of its own thread (``spin_thread=False``):

.. code-block:: python

   def __init__(self):
       super().__init__('example_frame_dumper')

       self._tf_buffer = Buffer()
       self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

       self._output_timer = self.create_timer(1.0, self.on_timer)

   def on_timer(self):
       print(self._tf_buffer.all_frames_as_yaml())

Waiting for a transform
-----------------------

A transform is often not there yet when a node starts: the broadcaster may start later, or the
transform may be for a time that hasn't arrived.
The next three programs wait for the transform from ``sonar_2`` to ``starboard_wheel`` in three
ways.
Each one asks for it once per second.

blocking_waits_for_transform
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Blocks inside the timer callback until the transform is available, for up to 5 seconds.
Start it before the broadcasters to see it wait:

.. code-block:: console

   $ ros2 run examples_tf2_py blocking_waits_for_transform

Then start ``broadcasters.launch.xml`` in another terminal:

.. code-block:: text

   [INFO] [<time>] [example_blocking_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [INFO] [<time>] [example_blocking_waits_for_transform]: Got transform
   [INFO] [<time>] [example_blocking_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [INFO] [<time>] [example_blocking_waits_for_transform]: Got transform

The first ``Got transform`` comes when the broadcasters start.
Timer calls that came due while it was blocked run right after it, so several lines appear at
once.

**How it works.** ``lookup_transform`` with a ``timeout`` blocks the thread that runs the
callback:

.. code-block:: python

   def on_timer(self):
       from_frame = 'sonar_2'
       to_frame = 'starboard_wheel'
       self.get_logger().info('Waiting for transform from {} to {}'.format(from_frame, to_frame))
       try:
           # Block until the transform is available
           when = rclpy.time.Time()
           self._tf_buffer.lookup_transform(
               to_frame, from_frame, when, timeout=Duration(seconds=5.0))
       except LookupException:
           self.get_logger().info('transform not ready')
       else:
           self.get_logger().info('Got transform')

While the callback is blocked, the ``TransformListener`` must still receive messages, so
``main()`` uses a ``MultiThreadedExecutor``:

.. code-block:: python

   node = BlockingWaitsForTransform()
   # this node blocks in a callback, so a MultiThreadedExecutor is required
   executor = MultiThreadedExecutor()
   executor.add_node(node)
   executor.spin()

async_waits_for_transform
^^^^^^^^^^^^^^^^^^^^^^^^^

Waits with a coroutine: the timer callback is ``async`` and ``await``\ s the transform, so the
executor keeps running other callbacks in the meantime.
It works with the default single-threaded ``rclpy.spin()``.

.. code-block:: console

   $ ros2 run examples_tf2_py async_waits_for_transform

.. code-block:: text

   [INFO] [<time>] [example_async_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [INFO] [<time>] [example_async_waits_for_transform]: Got geometry_msgs.msg.TransformStamped(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=1797540745, nanosec=716764743), frame_id='starboard_wheel'), child_frame_id='sonar_2', transform=geometry_msgs.msg.Transform(translation=geometry_msgs.msg.Vector3(x=0.04543076652248752, y=0.01464466094067262, z=-0.09584385975731168), rotation=geometry_msgs.msg.Quaternion(x=-0.45036250857581744, y=0.8073157737193781, z=-0.1857757154754946, w=0.3330198731498567)))

It prints the whole ``TransformStamped`` it received.

**How it works.** ``lookup_transform_async`` returns an awaitable that completes when the
transform is available:

.. code-block:: python

   async def on_timer(self):
       from_frame = 'sonar_2'
       to_frame = 'starboard_wheel'

       self.get_logger().info('Waiting for transform from {} to {}'.format(from_frame, to_frame))

       # Get latest available
       when = rclpy.time.Time()

       try:
           # Suspends callback until transform becomes available
           transform = await self._tf_buffer.lookup_transform_async(to_frame, from_frame, when)
           self.get_logger().info('Got {}'.format(repr(transform)))
       except LookupException as e:
           self.get_logger().error('failed to get transform {}'.format(repr(e)))

This is the pattern to use when a callback needs a transform that may not be there yet.

waits_for_transform
^^^^^^^^^^^^^^^^^^^

Waits with a future and a done callback instead of a coroutine.
``wait_for_transform_async`` returns a future, and ``on_tf_ready`` runs when it completes and
then looks the transform up:

.. code-block:: console

   $ ros2 run examples_tf2_py waits_for_transform

Started before broadcasters.launch.xml, it warns every second until the transform appears,
then gets it on every timer call:

.. code-block:: text

   [INFO] [<time>] [example_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [WARN] [<time>] [example_waits_for_transform]: Still waiting for transform
   [WARN] [<time>] [example_waits_for_transform]: Still waiting for transform
   [INFO] [<time>] [example_waits_for_transform]: Got transform
   [INFO] [<time>] [example_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [INFO] [<time>] [example_waits_for_transform]: Got transform
   [INFO] [<time>] [example_waits_for_transform]: Waiting for transform from sonar_2 to starboard_wheel
   [INFO] [<time>] [example_waits_for_transform]: Got transform

.. code-block:: python

   def on_tf_ready(self, future):
       with self._lock:
           self._tf_future = None
           if future.result():
               try:
                   self._tf_buffer.lookup_transform(self._to_frame, self._from_frame, self._when)
               except LookupException:
                   self.get_logger().info('transform no longer available')
               else:
                   self.get_logger().info('Got transform')

   def on_timer(self):
       if self._tf_future:
           self.get_logger().warning('Still waiting for transform')
           return

       with self._lock:
           self._from_frame = 'sonar_2'
           self._to_frame = 'starboard_wheel'
           self._when = rclpy.time.Time()
           self._tf_future = self._tf_buffer.wait_for_transform_async(
               self._to_frame, self._from_frame, self._when)
           self.get_logger().info('Waiting for transform from {} to {}'.format(
               self._from_frame, self._to_frame))
       # Register the callback without holding the lock: if the transform is already
       # available, the future is done and on_tf_ready() runs right away in this thread.
       self._tf_future.add_done_callback(self.on_tf_ready)

The callback is registered after the lock is released: when the transform is already
available, the future is already done and add_done_callback calls on_tf_ready right
away, in the same thread, and on_tf_ready takes the same lock.

For new code, the coroutine version in ``async_waits_for_transform`` is shorter and doesn't
need a lock.
