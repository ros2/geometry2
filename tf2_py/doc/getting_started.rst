Getting started
===============

``tf2_py`` is the Python binding of the tf2 C++ library.
It is a C extension, ``tf2_py._tf2_py``, that wraps ``tf2::BufferCore``: the part of tf2 that keeps
the tree of coordinate frames, a short history of each transform, and interpolates between them.
It also defines the tf2 exceptions.

It has no ROS node, no subscriptions and no waiting.
Most programs don't use it directly: they use
`tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__ (package ``tf2_ros_py``), whose
``tf2_ros.Buffer`` is a subclass of ``tf2_py.BufferCore`` and adds a ``TransformListener`` that
fills it from ``/tf`` and ``/tf_static``, broadcasters, and lookups that wait with a timeout.

.. image:: images/layers.png
   :alt: Your node normally uses tf2_ros, whose Buffer subclasses tf2_py.BufferCore, which wraps
         the C++ tf2::BufferCore. A program can also use tf2_py directly, without a ROS node.

Both packages share the same classes:

.. code-block:: python

   import tf2_py
   import tf2_ros

   print(issubclass(tf2_ros.Buffer, tf2_py.BufferCore))
   print(tf2_ros.LookupException is tf2_py.LookupException)

.. code-block:: text

   True
   True

When to use tf2_py directly
---------------------------

Use ``tf2_py.BufferCore`` when the transforms don't come from ROS topics, or when no node is running,
for example:

* in unit tests that need a small frame tree;
* in offline tools that read transforms from a file or a bag and look them up;
* to compute a transform once from known values.

For anything that listens to ``/tf``, use ``tf2_ros.Buffer`` with a ``tf2_ros.TransformListener``.

A first BufferCore
------------------

Make sure your package depends on ``tf2_py`` and ``geometry_msgs``:

.. code-block:: xml

   <exec_depend>geometry_msgs</exec_depend>
   <exec_depend>tf2_py</exec_depend>

This program builds a tree with a moving robot and a fixed laser, and looks up where the laser is:

.. code-block:: python

   from builtin_interfaces.msg import Time
   from geometry_msgs.msg import TransformStamped
   import tf2_py


   def make_transform(parent, child, x, sec):
       t = TransformStamped()
       t.header.frame_id = parent
       t.child_frame_id = child
       t.header.stamp.sec = sec
       t.transform.translation.x = x
       t.transform.rotation.w = 1.0
       return t


   buffer = tf2_py.BufferCore()

   # The robot moves along x: 1 m at t=10 s, 2 m at t=20 s.
   buffer.set_transform(make_transform('world', 'base_link', 1.0, 10), 'demo')
   buffer.set_transform(make_transform('world', 'base_link', 2.0, 20), 'demo')
   # The laser is fixed 0.5 m in front of the robot.
   buffer.set_transform_static(make_transform('base_link', 'laser', 0.5, 0), 'demo')

   print(buffer.all_frames_as_string())

   # Halfway between the two samples: interpolated.
   t = buffer.lookup_transform_core('world', 'laser', Time(sec=15))
   print('at t=15:', t.transform.translation.x)

   # Time zero means "the latest common time".
   t = buffer.lookup_transform_core('world', 'laser', Time())
   print('latest:', t.header.stamp.sec, t.transform.translation.x)

   print(buffer.can_transform_core('world', 'laser', Time(sec=15)))
   print(buffer.can_transform_core('world', 'laser', Time(sec=30)))

Running it (with your ROS 2 installation sourced) prints:

.. code-block:: text

   Frame base_link exists with parent world.
   Frame laser exists with parent base_link.

   at t=15: 2.0
   latest: 20 2.5
   (True, '')
   (False, 'Lookup would require extrapolation into the future.  Requested time 30.000000 but the latest data is at time 20.000000, when looking up transform from frame [laser] to frame [world]')

* ``set_transform()`` adds a sample to the history of a frame; ``set_transform_static()`` adds a
  transform that is valid at any time. The second argument, the *authority*, is a free text that
  names who sent the transform; it shows up in ``all_frames_as_yaml()`` and in error messages.
* ``lookup_transform_core(target_frame, source_frame, time)`` returns a
  ``geometry_msgs.msg.TransformStamped`` that takes data from ``source_frame`` to ``target_frame``.
  At t=15 the robot is halfway between its two samples, so the laser is at 1.5 + 0.5 = 2.0.
* A time of zero means *the latest time at which every transform in the chain is known*:
  here t=20, where the laser is at 2.0 + 0.5 = 2.5.
* ``can_transform_core()`` returns a tuple: ``True`` or ``False``, and the reason when it is ``False``.

Next steps
----------

* :doc:`user_guide` explains times, the cache, errors, full and velocity lookups, and ``clear()``.
* :doc:`reference` lists every method and exception.
* The `tf2_ros documentation <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__ shows how to listen to
  and broadcast transforms in a node, and the `tf2 documentation <https://docs.ros.org/en/rolling/p/tf2/>`__
  explains frames, time and interpolation.
