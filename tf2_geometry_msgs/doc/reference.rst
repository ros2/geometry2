Reference
=========

The C++ API is in one header, ``tf2_geometry_msgs/tf2_geometry_msgs.hpp``, made of
specializations of the templates declared in ``tf2/convert.hpp``.
The Python API is the ``tf2_geometry_msgs`` module.
Both are also documented in the generated API pages of this package.

C++
---

All functions are in the ``tf2`` namespace.

``doTransform(in, out, transform)``
   Applies ``transform`` (a ``geometry_msgs::msg::TransformStamped``) to ``in`` and writes the
   result to ``out``.
   Stamped outputs take the header of the transform.
   Available for ``Point``, ``Point32``, ``PointStamped``, ``Vector3``, ``Vector3Stamped``,
   ``Quaternion``, ``QuaternionStamped``, ``Pose``, ``PoseStamped``, ``PoseWithCovariance``,
   ``PoseWithCovarianceStamped``, ``Polygon``, ``PolygonStamped``, ``Transform``,
   ``TransformStamped``, ``Wrench``, ``WrenchStamped`` and ``VelocityStamped``.

``getFrameId(msg)``, ``getTimestamp(msg)``
   Read the header of a stamped message.
   ``tf2_ros::Buffer::transform()`` needs them, so it accepts ``PointStamped``,
   ``Vector3Stamped``, ``QuaternionStamped``, ``PoseStamped``, ``PoseWithCovarianceStamped``,
   ``PolygonStamped``, ``TransformStamped`` and ``WrenchStamped``.

``getCovarianceMatrix(msg)``
   Returns the covariance of a ``PoseWithCovariance`` or ``PoseWithCovarianceStamped`` as a
   6x6 ``std::array``.

``transformCovariance(cov_in, transform)``
   Rotates a 6x6 pose covariance by the rotation of a ``tf2::Transform``.

.. _conversions:

``toMsg()`` and ``fromMsg()``
   Convert between tf2 types and messages.
   ``tf2::convert(a, b)`` uses them to convert between any two types that have the same message
   type.

   .. list-table::
      :header-rows: 1

      * - tf2 type
        - Message
      * - ``tf2::Vector3``
        - ``Vector3``, ``Point``, ``Point32``
      * - ``tf2::Quaternion``
        - ``Quaternion``
      * - ``tf2::Stamped<tf2::Quaternion>``
        - ``QuaternionStamped``
      * - ``tf2::Transform``
        - ``Transform``, ``Pose``
      * - ``tf2::Stamped<tf2::Transform>``
        - ``TransformStamped``

   Stamped messages also have a trivial ``toMsg()``/``fromMsg()`` that returns or copies the same
   message, so that ``convert()`` works between two messages of the same type.

Python
------

The functions take the message and a ``geometry_msgs.msg.TransformStamped``, and return a new
message.
Importing the module registers them with ``tf2_ros``, so that ``Buffer.transform()`` can use them.

.. list-table::
   :header-rows: 1

   * - Function
     - Input and output
   * - ``do_transform_point(point, transform)``
     - ``PointStamped``
   * - ``do_transform_vector3(vector3, transform)``
     - ``Vector3Stamped`` (rotation only)
   * - ``do_transform_pose(pose, transform)``
     - ``Pose`` (not registered with ``tf2_ros``)
   * - ``do_transform_pose_stamped(pose, transform)``
     - ``PoseStamped``
   * - ``do_transform_pose_with_covariance_stamped(pose, transform)``
     - ``PoseWithCovarianceStamped``
   * - ``do_transform_polygon_stamped(polygon, transform)``
     - ``PolygonStamped``
   * - ``do_transform_quaternion(quaternion, transform)``
     - ``QuaternionStamped`` (rotation only)
   * - ``do_transform_transform(transform_in, transform)``
     - ``TransformStamped`` (keeps ``child_frame_id``)
   * - ``do_transform_wrench(wrench, transform)``
     - ``WrenchStamped``
   * - ``do_transform_velocity(velocity, transform)``
     - ``VelocityStamped`` (keeps ``body_frame_id`` and ``reference_frame_id``)
   * - ``transform_covariance(cov_in, transform)``
     - a 36-element covariance, rotated by the transform

Dependencies
------------

``tf2_geometry_msgs`` depends on ``geometry_msgs``, ``tf2``, ``tf2_ros`` and ``orocos_kdl`` in C++,
and on ``tf2_ros_py`` and ``numpy`` in Python.
The CMake target ``tf2_geometry_msgs::tf2_geometry_msgs`` is an interface library that brings
these in.
