The geometry2 packages
======================

The `geometry2 repository <https://github.com/ros2/geometry2>`_ contains tf2 and the packages around it.
This page says what each package is for and which ones you need.

.. image:: images/packages.png
   :alt: Dependencies between the geometry2 packages: tf2 and tf2_msgs at the bottom, the C++ and Python ROS bindings on top of them, the conversion packages and tf2_tools on top of the bindings

An arrow means "depends on".
``examples_tf2_py`` is in the repository but not in the ``geometry2`` metapackage.

Which package do I need?
------------------------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - To ...
     - Use
   * - Publish or listen to transforms from C++
     - ``tf2_ros``
   * - Publish or listen to transforms from Python
     - ``tf2_ros_py`` (Python module ``tf2_ros``)
   * - Transform ``geometry_msgs`` types (points, poses, vectors, ...)
     - ``tf2_geometry_msgs``
   * - Transform a ``sensor_msgs/msg/PointCloud2``
     - ``tf2_sensor_msgs``
   * - Use Eigen, KDL or Bullet types with tf2
     - ``tf2_eigen``, ``tf2_kdl`` / ``tf2_kdl_py``, ``tf2_bullet``
   * - Convert between Eigen and KDL
     - ``tf2_eigen_kdl``
   * - Publish a fixed transform, or print one
     - ``static_transform_publisher`` and ``tf2_echo`` in ``tf2_ros``
   * - Draw the frame tree
     - ``view_frames`` in ``tf2_tools``
   * - Use the tf2 messages, service or action
     - ``tf2_msgs``
   * - Learn with complete Python programs
     - ``examples_tf2_py``

You rarely need ``tf2`` or ``tf2_py`` directly: ``tf2_ros`` and ``tf2_ros_py`` are built on them and add the ROS communication.

To transform a message, add the conversion package for its type, not only ``tf2_ros``.
In Python, import it (for example ``import tf2_geometry_msgs``); in C++, include its header (for example ``tf2_geometry_msgs/tf2_geometry_msgs.hpp``).
:doc:`getting_started` shows the error you get without it.

Packages
--------

Core
^^^^

`tf2 <https://docs.ros.org/en/rolling/p/tf2/>`__
   The C++ library that stores the tree of coordinate frames over time and computes the transform between any two frames.
   It has no ROS communication: the ROS bindings fill it with transforms.

`tf2_msgs <https://docs.ros.org/en/rolling/p/tf2_msgs/>`__
   The interfaces: the ``TFMessage`` message published on ``/tf`` and ``/tf_static``, ``TF2Error``, the ``FrameGraph`` service and the ``LookupTransform`` action.

ROS bindings
^^^^^^^^^^^^

`tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`__
   The C++ API most programs use: ``Buffer``, ``TransformListener``, ``TransformBroadcaster``, ``StaticTransformBroadcaster``, ``MessageFilter`` and the buffer server and client.
   It also has the command line tools ``static_transform_publisher``, ``tf2_echo``, ``tf2_monitor`` and ``buffer_server``.

`tf2_ros_py <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__
   The same for Python, in the ``tf2_ros`` module: ``Buffer``, ``TransformListener``, ``TransformBroadcaster``, ``StaticTransformBroadcaster`` and ``BufferClient``.

`tf2_py <https://docs.ros.org/en/rolling/p/tf2_py/>`__
   Python bindings of the ``tf2`` C++ library (``BufferCore`` and the tf2 exceptions), used by ``tf2_ros_py``.

Conversions
^^^^^^^^^^^

`tf2_geometry_msgs <https://docs.ros.org/en/rolling/p/tf2_geometry_msgs/>`__
   Lets tf2 transform ``geometry_msgs`` types, in C++ and in Python (``do_transform_point``, ``do_transform_pose``, ``do_transform_vector3``, ...).

`tf2_sensor_msgs <https://docs.ros.org/en/rolling/p/tf2_sensor_msgs/>`__
   Lets tf2 transform ``sensor_msgs/msg/PointCloud2``, in C++ and in Python (``do_transform_cloud``).

`tf2_eigen <https://docs.ros.org/en/rolling/p/tf2_eigen/>`__
   Conversions between Eigen types and ``geometry_msgs``, for use with tf2 in C++.

`tf2_kdl <https://docs.ros.org/en/rolling/p/tf2_kdl/>`__ and `tf2_kdl_py <https://docs.ros.org/en/rolling/p/tf2_kdl_py/>`__
   Conversions for the KDL kinematics library: ``tf2_kdl`` for C++, ``tf2_kdl_py`` for Python (module ``tf2_kdl``, with ``do_transform_frame``, ``do_transform_vector``, ...).

`tf2_bullet <https://docs.ros.org/en/rolling/p/tf2_bullet/>`__
   Conversions for the Bullet physics library, in C++.

`tf2_eigen_kdl <https://docs.ros.org/en/rolling/p/tf2_eigen_kdl/>`__
   Conversions between Eigen and KDL types, in C++.

Tools and examples
^^^^^^^^^^^^^^^^^^

`tf2_tools <https://docs.ros.org/en/rolling/p/tf2_tools/>`__
   ``view_frames``: listens to the transforms for a few seconds and writes the frame tree to a PDF file (and its Graphviz ``.gv`` source).

`examples_tf2_py <https://docs.ros.org/en/rolling/p/examples_tf2_py/>`__
   Python programs that broadcast transforms and wait for them in different ways (``static_broadcaster``, ``dynamic_broadcaster``, ``frame_dumper``, ``waits_for_transform``, ...).
   It is not installed by ``geometry2``.

``test_tf2`` contains tests for the packages above and is not meant to be used directly.
