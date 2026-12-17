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
     - No
   * - ``sensor_msgs/msg/MagneticField``
     - Yes
     - No

C++
---

Include ``tf2_sensor_msgs/tf2_sensor_msgs.hpp`` and link against the
``tf2_sensor_msgs::tf2_sensor_msgs`` CMake target (header-only).
For each supported message the header specializes the functions that
``tf2_ros::Buffer::transform()`` and ``tf2::convert()`` use:

``tf2::doTransform(const T & in, T & out, const geometry_msgs::msg::TransformStamped & transform)``
  Transforms ``in`` into ``out``; ``out`` gets the header of ``transform``.
  For ``PointCloud2``, ``x``, ``y``, ``z`` and the normals must be ``FLOAT32`` or ``FLOAT64``;
  otherwise it throws ``std::runtime_error``.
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

``import tf2_sensor_msgs`` registers ``PointCloud2`` with ``tf2_ros``, so
``tf2_ros.Buffer.transform()`` accepts clouds.

``do_transform_cloud(cloud, transform)``
  Returns a new ``PointCloud2`` with ``x``, ``y`` and ``z`` transformed by a
  ``geometry_msgs/msg/TransformStamped`` or ``geometry_msgs/msg/Transform``.
  Other fields are copied, and the layout (``height``, ``width``, ``is_dense``) is kept.
  With a ``TransformStamped`` the output gets its ``frame_id``; the stamp is the cloud's.
  Raises ``AssertionError`` if the cloud has no ``x``, ``y`` or ``z`` field.

``transform_points(points, transform)``
  Applies a ``geometry_msgs/msg/Transform`` to an ``N x 3`` NumPy array and returns an
  array of the same shape.
  With a ``Transform`` that only has a rotation, it rotates vectors, for example normals,
  which ``do_transform_cloud()`` copies unchanged:

  .. code-block:: python

     import numpy as np
     from geometry_msgs.msg import Transform
     from sensor_msgs_py import point_cloud2
     from tf2_sensor_msgs import do_transform_cloud, transform_points

     out = do_transform_cloud(cloud, t)
     points = point_cloud2.read_points(out)
     rotation_only = Transform(rotation=t.transform.rotation)
     normals = transform_points(
         np.column_stack([points['normal_x'], points['normal_y'], points['normal_z']]),
         rotation_only)
     points['normal_x'], points['normal_y'], points['normal_z'] = normals.T
     out = point_cloud2.create_cloud(out.header, out.fields, points)

  ``create_cloud()`` writes a single row; set ``height``, ``width`` and ``row_step`` again for
  an organized cloud.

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
