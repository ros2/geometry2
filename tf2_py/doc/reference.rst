Reference
=========

``tf2_py`` is a C extension, which rosdoc2 can't import to document automatically, so this page
is written by hand. The same short descriptions are in the docstrings, for ``help()``:

.. code-block:: text

   $ python3 -c "import tf2_py; help(tf2_py.BufferCore.set_transform)"
   Help on method descriptor set_transform:

   set_transform(self, transform, authority, /) unbound _tf2.BufferCore method
       Add a geometry_msgs.msg.TransformStamped sample.

       authority is a string naming the sender. Invalid transforms are not added,
       and tf2 prints the reason.

All names are importable from ``tf2_py``.

Times and durations
-------------------

*Time* arguments accept a ``builtin_interfaces.msg.Time`` (or anything with ``sec`` and ``nanosec``)
or an ``rclpy.time.Time`` (or anything with ``nanoseconds``). A time of zero means the latest time
at which every transform in the chain is known.
*Duration* arguments accept a ``builtin_interfaces.msg.Duration`` or an ``rclpy.duration.Duration``,
in the same way. Any other type raises ``TypeError``.

BufferCore
----------

``BufferCore(cache_time=None)``
   A buffer of transforms. ``cache_time`` is how much history to keep per frame, a *duration*;
   the default is 10 seconds.

Adding transforms
^^^^^^^^^^^^^^^^^

``set_transform(transform, authority)``
   Add a ``geometry_msgs.msg.TransformStamped`` sample. ``authority`` is a string naming the sender.
   Returns ``None``. Invalid transforms are not added; tf2 prints the reason.

``set_transform_static(transform, authority)``
   Same, for a transform that is valid at any time.

``clear()``
   Remove every stored transform, static ones included. Frame names stay known, with no parent.

Lookups
^^^^^^^

``lookup_transform_core(target_frame, source_frame, time)``
   Return the ``geometry_msgs.msg.TransformStamped`` that takes data from ``source_frame`` to
   ``target_frame`` at ``time``. Its ``header.frame_id`` is ``target_frame``, its
   ``child_frame_id`` is ``source_frame``, and its stamp is the time used.
   Raises a ``TransformException`` subclass if it can't.

``lookup_transform_full_core(target_frame, target_time, source_frame, source_time, fixed_frame)``
   Like ``lookup_transform_core()``, but between ``source_frame`` at ``source_time`` and
   ``target_frame`` at ``target_time``, going through ``fixed_frame``, which must not move between
   the two times.

``can_transform_core(target_frame, source_frame, time)``
   Return ``(1, '')`` if ``lookup_transform_core()`` would succeed, or ``(0, reason)``. Never raises
   the tf2 exceptions.

``can_transform_full_core(target_frame, target_time, source_frame, source_time, fixed_frame)``
   Same, for ``lookup_transform_full_core()``.

``get_latest_common_time(target_frame, source_frame)``
   Return the latest time at which the whole chain between the two frames is known, as an
   ``rclpy.time.Time`` with clock type ``SYSTEM_TIME``. Raises a ``TransformException`` subclass
   if the frames aren't connected.

``lookupVelocityCore(tracking_frame, observation_frame, time, averaging_interval)``
   Return ``((vx, vy, vz), (wx, wy, wz))``: the linear and angular velocity of ``tracking_frame``
   as seen from ``observation_frame``, averaged over ``averaging_interval`` (a *duration*) around
   ``time``.

``lookupVelocityFullCore(tracking_frame, observation_frame, reference_frame, reference_point, reference_point_frame, time, averaging_interval)``
   The same, with the velocity expressed in ``reference_frame`` and measured at
   ``reference_point``, a tuple ``(x, y, z)`` in ``reference_point_frame``. Arguments are
   positional only.

Inspecting the tree
^^^^^^^^^^^^^^^^^^^

``all_frames_as_string()``
   One line per frame: ``Frame <name> exists with parent <parent>.``

``all_frames_as_yaml()``
   A YAML mapping with, for each frame: ``parent``, ``broadcaster`` (the authority), ``rate``,
   ``most_recent_transform``, ``oldest_transform`` and ``buffer_length``.

The methods that start with ``_`` are helpers for other tools, such as ``tf2_ros`` and
``tf2_tools``, and may change without notice.

``_chain(target_frame, target_time, source_frame, source_time, fixed_frame)``
   The list of frames between the two frames.

``_frameExists(frame_id)``
   ``True`` if the frame is known.

``_getFrameStrings()``
   The list of known frame names.

``_allFramesAsDot(time=None)``
   The frame tree in Graphviz ``dot`` format, as used by ``tf2_tools``.

Exceptions
----------

.. code-block:: text

   Exception
   └── TransformException
       ├── LookupException
       ├── ConnectivityException
       ├── ExtrapolationException
       ├── InvalidArgumentException
       └── TimeoutException

``TransformException``
   Base class of every tf2 error.

``LookupException``
   A frame is not in the buffer.

``ConnectivityException``
   Both frames exist, but no chain of transforms joins them.

``ExtrapolationException``
   The time is outside the stored history of some transform in the chain.

``InvalidArgumentException``
   A frame name is empty or starts with ``/``.

``TimeoutException``
   Raised by ``tf2_ros.Buffer`` when a lookup with a timeout gives up; ``tf2_py`` itself never
   raises it.

The classes are the same objects as ``tf2_ros.TransformException`` and the others. Their
``__module__`` is ``tf2``, so they print as, for example, ``tf2.LookupException``.
