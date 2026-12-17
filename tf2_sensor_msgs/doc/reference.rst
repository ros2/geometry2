Reference
=========

Supported messages
------------------

The C++ header is ``tf2_sensor_msgs/tf2_sensor_msgs.hpp`` and the Python module is
``tf2_sensor_msgs``.

.. list-table::
   :header-rows: 1

   * - Message
     - C++
     - Python
   * - ``sensor_msgs/msg/PointCloud2``
     - Yes
     - Yes
   * - ``sensor_msgs/msg/Imu``
     - Yes
     - Yes
   * - ``sensor_msgs/msg/MagneticField``
     - Yes
     - Yes

C++
---

Include ``tf2_sensor_msgs/tf2_sensor_msgs.hpp`` and link against the
``tf2_sensor_msgs::tf2_sensor_msgs`` CMake target (header-only).
For each supported message the header specializes the functions that
``tf2_ros::Buffer::transform()`` and ``tf2::convert()`` use:

``tf2::doTransform(const T & in, T & out, const geometry_msgs::msg::TransformStamped & transform)``
  Transforms ``in`` into ``out``; ``out`` gets the header of ``transform``.
  See :doc:`tutorials` for what each message type does.

``tf2::getTimestamp(const T &)``, ``tf2::getFrameId(const T &)``
  Return ``header.stamp`` and ``header.frame_id``; the buffer uses them to look the
  transform up.

``tf2::toMsg()``, ``tf2::fromMsg()``
  Copy the message; they let ``tf2::convert()`` and ``Buffer::transform()`` return the same
  type.

``tf2::transformCovariance(in, out, rotation)``
  Rotates a 3x3 row-major covariance: ``out = R * in * Rᵀ``.
  Used for the IMU and magnetic field covariances.

The full list is in the C++ API pages generated from the header.

Python
------

``import tf2_sensor_msgs`` registers ``PointCloud2``, ``Imu`` and ``MagneticField`` with
``tf2_ros``, so ``tf2_ros.Buffer.transform()`` accepts them.

``do_transform_cloud(cloud, transform)``
  Returns a new ``PointCloud2`` with ``x``, ``y`` and ``z`` transformed by a
  ``geometry_msgs/msg/TransformStamped`` or ``geometry_msgs/msg/Transform``, and the normals
  (``normal_x``, ``normal_y``, ``normal_z``, when all three exist) rotated.
  Other fields are copied, and the layout (``height``, ``width``, ``is_dense``) is kept.
  With a ``TransformStamped`` the output gets its header; with a ``Transform`` it keeps the
  cloud's header.
  Raises ``AssertionError`` if the cloud has no ``x``, ``y`` or ``z`` field.

``transform_points(points, transform)``
  Applies a ``geometry_msgs/msg/Transform`` to an ``N x 3`` NumPy array and returns an
  array of the same shape.

``do_transform_imu(imu, transform)``, ``do_transform_magnetic_field(magnetic_field, transform)``
  Return a new message transformed by a ``geometry_msgs/msg/TransformStamped``, like the C++
  ``doTransform()``: only the rotation is used, and the output gets the header of the
  transform. See :doc:`tutorials`.

Dependencies
------------

``package.xml`` of a package that uses it:

* C++: ``<depend>tf2_sensor_msgs</depend>``, plus ``tf2_ros`` for the buffer.
* Python: ``<exec_depend>tf2_sensor_msgs</exec_depend>``, plus ``tf2_ros_py``.
  The Python module needs NumPy and ``sensor_msgs_py``, which ``tf2_sensor_msgs`` already
  depends on.

Related packages
----------------

* `tf2 <https://docs.ros.org/en/rolling/p/tf2/>`__: frames, transforms and the conversion
  mechanism.
* `tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`__ and
  `tf2_ros_py <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__: buffers, listeners and
  broadcasters.
* `tf2_geometry_msgs <https://docs.ros.org/en/rolling/p/tf2_geometry_msgs/>`__: the same
  conversions for ``geometry_msgs``.
* `sensor_msgs_py <https://docs.ros.org/en/rolling/p/sensor_msgs_py/>`__: reading and
  creating ``PointCloud2`` messages in Python.
