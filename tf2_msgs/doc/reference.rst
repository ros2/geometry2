Reference
=========

The full definitions are also in the generated
:doc:`message <../interfaces/message_definitions>`,
:doc:`service <../interfaces/service_definitions>` and
:doc:`action <../interfaces/action_definitions>` pages.

TFMessage
---------

``tf2_msgs/msg/TFMessage``:

.. code-block:: text

   geometry_msgs/TransformStamped[] transforms

A list of transforms. Each ``TransformStamped`` has a ``header`` (stamp and parent frame in
``frame_id``), the ``child_frame_id``, and the ``transform`` (translation and rotation
quaternion) that expresses the child frame in the parent frame.

.. list-table::
   :header-rows: 1

   * - Topic
     - Published by
     - QoS of the tf2_ros publishers
   * - ``/tf``
     - ``tf2_ros`` ``TransformBroadcaster``
     - reliable, volatile, keep last 100
   * - ``/tf_static``
     - ``tf2_ros`` ``StaticTransformBroadcaster`` (for example ``static_transform_publisher``)
     - reliable, transient local, keep last 1

``tf2_ros`` ``TransformListener`` subscribes to both with reliable, depth 100, and the same
durability as the publisher (transient local for ``/tf_static``).

For the ROS 1 bridge, ``tfmessage_bridge_mapping_rule.yaml`` maps ROS 1 ``tf/tfMessage`` to
``tf2_msgs/msg/TFMessage``; the package exports it in ``package.xml`` (``ros1_bridge``).

TF2Error
--------

``tf2_msgs/msg/TF2Error``:

.. code-block:: text

   uint8 NO_ERROR = 0
   uint8 LOOKUP_ERROR = 1
   uint8 CONNECTIVITY_ERROR = 2
   uint8 EXTRAPOLATION_ERROR = 3
   uint8 INVALID_ARGUMENT_ERROR = 4
   uint8 TIMEOUT_ERROR = 5
   uint8 TRANSFORM_ERROR = 6

   uint8 error
   string error_string

``error`` is one of the constants and ``error_string`` the message of the tf2 exception.
``BufferServer`` sets them from the exception it catches, and ``BufferClient`` raises the same
exception again:

.. list-table::
   :header-rows: 1

   * - Code
     - Constant
     - tf2 exception
     - Typical cause
   * - 0
     - ``NO_ERROR``
     - none
     - found
   * - 1
     - ``LOOKUP_ERROR``
     - ``LookupException``
     - unknown frame
   * - 2
     - ``CONNECTIVITY_ERROR``
     - ``ConnectivityException``
     - different trees
   * - 3
     - ``EXTRAPOLATION_ERROR``
     - ``ExtrapolationException``
     - time not buffered
   * - 4
     - ``INVALID_ARGUMENT_ERROR``
     - ``InvalidArgumentException``
     - e.g. empty frame
   * - 5
     - ``TIMEOUT_ERROR``
     - ``TimeoutException``
     - timed out
   * - 6
     - ``TRANSFORM_ERROR``
     - ``TransformException``
     - other errors

LookupTransform
---------------

``tf2_msgs/action/LookupTransform``:

.. code-block:: text

   #Simple API
   string target_frame
   string source_frame
   builtin_interfaces/Time source_time
   builtin_interfaces/Duration timeout

   #Advanced API
   builtin_interfaces/Time target_time
   string fixed_frame

   #Whether or not to use the advanced API
   bool advanced

   ---
   geometry_msgs/TransformStamped transform
   tf2_msgs/TF2Error error
   ---

.. list-table::
   :header-rows: 1

   * - Field
     - Meaning
   * - ``target_frame``, ``source_frame``
     - The result transforms data from ``source_frame`` into ``target_frame``.
   * - ``source_time``
     - Time of the transform; zero means the latest available.
   * - ``timeout``
     - How long the server waits for the transform to become available.
   * - ``target_time``, ``fixed_frame``
     - Advanced API only: the time of ``target_frame`` and the frame that doesn't move
       between ``source_time`` and ``target_time``.
   * - ``advanced``
     - ``true`` to use the advanced API.
   * - ``transform`` (result)
     - The transform; empty when ``error`` is not ``NO_ERROR``.
   * - ``error`` (result)
     - A ``TF2Error``.

The action has no feedback.
``ros2 run tf2_ros buffer_server`` serves it as ``tf2_buffer_server``; the goal ends
``SUCCEEDED`` with ``NO_ERROR``, or ``ABORTED`` with one of the error codes.

FrameGraph
----------

``tf2_msgs/srv/FrameGraph``:

.. code-block:: text

   ---
   string frame_yaml

The request is empty. ``frame_yaml`` is a YAML document with one entry per frame:

.. list-table::
   :header-rows: 1

   * - Key
     - Meaning
   * - ``parent``
     - The parent frame.
   * - ``broadcaster``
     - Publisher authority (``default_authority`` unless set).
   * - ``rate``
     - Rate in Hz (10000 if static).
   * - ``most_recent_transform``, ``oldest_transform``
     - Buffered time range, in s (0 if static).
   * - ``buffer_length``
     - Their difference, in s.

A ``tf2_ros`` buffer created with a node serves it as ``tf2_frames``; ``view_frames`` in
`tf2_tools <https://docs.ros.org/en/rolling/p/tf2_tools/>`__ reads it.
