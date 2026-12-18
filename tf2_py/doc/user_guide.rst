Using BufferCore
================

This page covers what ``tf2_py.BufferCore`` does beyond the first example in :doc:`getting_started`.
Everything here also applies to ``tf2_ros.Buffer``, which is a subclass.

Adding transforms
-----------------

``set_transform(transform, authority)`` and ``set_transform_static(transform, authority)`` take a
``geometry_msgs.msg.TransformStamped`` and a string. They return ``True`` if the transform was added.

A transform that tf2 can't use is not added: the method returns ``False`` and tf2 prints the reason.
For example, a frame that is its own parent, or a rotation that isn't a unit quaternion:

.. code-block:: python

   from geometry_msgs.msg import TransformStamped
   import tf2_py

   buffer = tf2_py.BufferCore()

   t = TransformStamped()
   t.header.frame_id = 'world'
   t.child_frame_id = 'world'  # same as the parent
   t.transform.rotation.w = 1.0
   print(buffer.set_transform(t, 'demo'))

   t.child_frame_id = 'base_link'
   t.transform.rotation.w = 0.0  # not a valid rotation
   print(buffer.set_transform(t, 'demo'))

   print(repr(buffer.all_frames_as_string()))

.. code-block:: text

   [ERROR] [<time>] []: TF_SELF_TRANSFORM: Ignoring transform from authority "demo" with frame_id and  child_frame_id "world" because they are the same
   [ERROR] [<time>] []: TF_DENORMALIZED_QUATERNION: Ignoring transform for child_frame_id "base_link" from authority "demo" because of an invalid quaternion in the transform (0.000000 0.000000 0.000000 0.000000)
   False
   False
   ''

Other rejected transforms are those with an empty ``frame_id`` or ``child_frame_id``, or a ``NaN``
anywhere in the translation or rotation.
Check the return value to know whether a transform was added.
``tf2_ros.Buffer`` overrides both methods and still returns ``None``, so with it use
``can_transform_core()`` or ``all_frames_as_string()`` instead.
A leading ``/`` in a frame name is removed when a transform is added (``/map`` is stored as ``map``),
but lookups reject frame names that start with ``/``.

Times and the cache
-------------------

Every argument that is a time accepts a ``builtin_interfaces.msg.Time`` (anything with ``sec`` and
``nanosec``) or an ``rclpy.time.Time`` (anything with ``nanoseconds``).
The constructor's cache length works the same way with ``builtin_interfaces.msg.Duration`` or
``rclpy.duration.Duration``. Anything else raises ``TypeError``.

By default each frame keeps 10 seconds of history. With a shorter cache, older samples are dropped
as new ones arrive; tf2 always keeps one sample older than the window so that it can still
interpolate at its start:

.. code-block:: python

   from builtin_interfaces.msg import Time as TimeMsg
   from geometry_msgs.msg import TransformStamped
   from rclpy.clock import ClockType
   from rclpy.duration import Duration
   from rclpy.time import Time
   import tf2_py

   # The cache length can be an rclpy Duration or a builtin_interfaces Duration.
   buffer = tf2_py.BufferCore(Duration(seconds=5))

   for sec in (10, 20, 30):
       t = TransformStamped()
       t.header.frame_id = 'world'
       t.child_frame_id = 'base_link'
       t.header.stamp.sec = sec
       t.transform.translation.x = sec / 10.0
       t.transform.rotation.w = 1.0
       buffer.set_transform(t, 'demo')

   # Both time types are accepted.
   print(buffer.lookup_transform_core('world', 'base_link', TimeMsg(sec=20)).transform.translation.x)
   print(buffer.lookup_transform_core('world', 'base_link', Time(seconds=20)).transform.translation.x)

   # Only about 5 s of history are kept: t=10 is gone, t=20 is still there.
   print(buffer.can_transform_core('world', 'base_link', TimeMsg(sec=10))[0])
   print(buffer.can_transform_core('world', 'base_link', TimeMsg(sec=20))[0])

   latest = buffer.get_latest_common_time('world', 'base_link')
   print(repr(latest))
   print(latest.clock_type == ClockType.SYSTEM_TIME)

.. code-block:: text

   2.0
   2.0
   False
   True
   Time(nanoseconds=30000000000, clock_type=SYSTEM_TIME)
   True

``get_latest_common_time(target_frame, source_frame)`` returns an ``rclpy.time.Time`` whose clock
type is always ``SYSTEM_TIME``, whatever clock the stamps came from.
To compare it with a time from a ROS clock, compare ``.nanoseconds``: ``rclpy`` refuses to compare
times with different clock types.

Errors
------

All lookup errors are subclasses of ``tf2_py.TransformException``, so one ``except`` catches them all.
``tf2_ros`` exports the same classes, so ``tf2_ros.LookupException`` and ``tf2_py.LookupException``
are interchangeable.

.. code-block:: python

   from builtin_interfaces.msg import Time
   from geometry_msgs.msg import TransformStamped
   import tf2_py


   def make_transform(parent, child, sec):
       t = TransformStamped()
       t.header.frame_id = parent
       t.child_frame_id = child
       t.header.stamp.sec = sec
       t.transform.rotation.w = 1.0
       return t


   buffer = tf2_py.BufferCore()
   buffer.set_transform(make_transform('world', 'base_link', 10), 'demo')
   buffer.set_transform(make_transform('world', 'base_link', 20), 'demo')
   buffer.set_transform(make_transform('map', 'odom', 10), 'demo')

   lookups = [
       ('world', 'camera', Time(sec=15)),     # unknown frame
       ('world', 'odom', Time(sec=10)),       # two separate trees
       ('world', 'base_link', Time(sec=30)),  # after the newest sample
       ('', 'base_link', Time(sec=15)),       # empty frame name
   ]
   for target, source, time in lookups:
       try:
           buffer.lookup_transform_core(target, source, time)
       except tf2_py.TransformException as e:
           print(f'{type(e).__name__}: {e}')

.. code-block:: text

   LookupException: "camera" passed to lookupTransform argument source_frame does not exist. 
   ConnectivityException: Could not find a connection between 'world' and 'odom' because they are not part of the same tree.Tf has two or more unconnected trees.
   ExtrapolationException: Lookup would require extrapolation into the future.  Requested time 30.000000 but the latest data is at time 20.000000, when looking up transform from frame [base_link] to frame [world]
   InvalidArgumentException: Invalid argument "" passed to lookupTransform argument target_frame - in tf2 frame_ids cannot be empty

* ``LookupException``: a frame is not in the buffer.
* ``ConnectivityException``: both frames exist, but no chain of transforms joins them.
* ``ExtrapolationException``: the time is before the oldest sample or after the newest one of some
  transform in the chain.
* ``InvalidArgumentException``: a frame name is empty, or starts with ``/``.
* ``TimeoutException``: not raised by ``tf2_py`` itself; ``tf2_ros.Buffer`` raises it when a lookup
  with a timeout gives up.

``can_transform_core()`` never raises these exceptions: it returns ``False`` and the same message.

Full lookups and velocities
---------------------------

``lookup_transform_full_core()`` compares a frame at two different times. It needs a *fixed frame*:
one that doesn't move between the two times, like ``world`` or ``map``.
``lookupVelocityCore()`` estimates the linear and angular velocity of one frame seen from another,
from two lookups ``averaging_interval`` apart:

.. code-block:: python

   from builtin_interfaces.msg import Time
   from geometry_msgs.msg import TransformStamped
   from rclpy.duration import Duration
   import tf2_py

   buffer = tf2_py.BufferCore()
   for sec, x in ((10, 1.0), (20, 2.0)):
       t = TransformStamped()
       t.header.frame_id = 'world'
       t.child_frame_id = 'base_link'
       t.header.stamp.sec = sec
       t.transform.translation.x = x
       t.transform.rotation.w = 1.0
       buffer.set_transform(t, 'demo')

   # Where is base_link at t=18, seen from base_link at t=12, using world as
   # the frame that doesn't move?
   t = buffer.lookup_transform_full_core(
       target_frame='base_link', target_time=Time(sec=12),
       source_frame='base_link', source_time=Time(sec=18),
       fixed_frame='world')
   print(round(t.transform.translation.x, 3))

   # Velocity of base_link seen from world, averaged over 4 s around t=15.
   linear, angular = buffer.lookupVelocityCore(
       tracking_frame='base_link', observation_frame='world',
       time=Time(sec=15), averaging_interval=Duration(seconds=4))
   print([round(v, 3) for v in linear], angular)

.. code-block:: text

   0.6
   [0.1, 0.0, 0.0] (0.0, 0.0, 0.0)

The robot moved 0.6 m between t=12 and t=18, and its speed is 0.1 m/s along x.

Clearing the buffer
-------------------

``clear()`` removes all the stored transforms, static ones included.
The frame names stay known, with no parent:

.. code-block:: python

   from builtin_interfaces.msg import Time
   from geometry_msgs.msg import TransformStamped
   import tf2_py

   buffer = tf2_py.BufferCore()
   t = TransformStamped()
   t.header.frame_id = 'base_link'
   t.child_frame_id = 'laser'
   t.transform.rotation.w = 1.0
   buffer.set_transform_static(t, 'demo')

   buffer.clear()
   print(buffer.all_frames_as_string())
   try:
       buffer.lookup_transform_core('base_link', 'laser', Time())
   except tf2_py.TransformException as e:
       print(f'{type(e).__name__}: {e}')

.. code-block:: text

   Frame laser exists with parent NO_PARENT.

   LookupException: Static cache is empty, when looking up transform from frame [laser] to frame [base_link]

Inspecting the tree
-------------------

``all_frames_as_string()`` gives one line per frame with its parent, and ``all_frames_as_yaml()``
adds, for each frame, who sent it, its rate, and the times of its oldest and newest samples.
The methods whose names start with an underscore (``_chain``, ``_frameExists``,
``_getFrameStrings``, ``_allFramesAsDot``) are helpers for tools such as ``tf2_tools``; see
:doc:`reference`.
