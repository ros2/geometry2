Tutorials
=========

The examples use the ``cloud_tf_tutorial`` package from :doc:`getting_started`.

Transforming without a buffer
-----------------------------

``Buffer::transform()`` looks the transform up for you.
If you already have a ``geometry_msgs/msg/TransformStamped`` (from your own lookup, or a
fixed calibration), call the conversion directly: ``tf2::doTransform()`` in C++ and
``do_transform_cloud()`` in Python.

This program transforms a cloud with three points.
Besides ``x``, ``y`` and ``z``, each point has an ``intensity`` and a normal
(``normal_x``, ``normal_y``, ``normal_z``).

``src/transform_once.cpp``:

.. code-block:: c++

   #include <cmath>
   #include <cstdio>

   #include "geometry_msgs/msg/transform_stamped.hpp"
   #include "sensor_msgs/msg/point_cloud2.hpp"
   #include "sensor_msgs/point_cloud2_iterator.hpp"
   #include "tf2/LinearMath/Quaternion.hpp"
   #include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

   int main()
   {
     // A cloud with three points, an intensity and a normal per point.
     sensor_msgs::msg::PointCloud2 cloud;
     cloud.header.frame_id = "sensor";
     cloud.header.stamp.sec = 10;
     sensor_msgs::PointCloud2Modifier modifier(cloud);
     modifier.setPointCloud2Fields(
       7,
       "x", 1, sensor_msgs::msg::PointField::FLOAT32,
       "y", 1, sensor_msgs::msg::PointField::FLOAT32,
       "z", 1, sensor_msgs::msg::PointField::FLOAT32,
       "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
       "normal_x", 1, sensor_msgs::msg::PointField::FLOAT32,
       "normal_y", 1, sensor_msgs::msg::PointField::FLOAT32,
       "normal_z", 1, sensor_msgs::msg::PointField::FLOAT32);
     modifier.resize(3);
     const float points[3][7] = {
       {1, 0, 0, 10, 1, 0, 0},
       {0, 2, 0, 20, 0, 1, 0},
       {0, 0, 3, 30, 0, 0, 1}};
     sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
     for (const auto & p : points) {
       for (int i = 0; i < 7; ++i) {
         it[i] = p[i];
       }
       ++it;
     }

     // sensor -> base_link: 1 m forward, 0.5 m up, rotated 90 degrees around z.
     geometry_msgs::msg::TransformStamped t;
     t.header.frame_id = "base_link";
     t.header.stamp.sec = 42;
     t.child_frame_id = "sensor";
     t.transform.translation.x = 1.0;
     t.transform.translation.z = 0.5;
     tf2::Quaternion q;
     q.setRPY(0, 0, M_PI / 2);
     t.transform.rotation.x = q.x();
     t.transform.rotation.y = q.y();
     t.transform.rotation.z = q.z();
     t.transform.rotation.w = q.w();

     sensor_msgs::msg::PointCloud2 out;
     tf2::doTransform(cloud, out, t);

     std::printf(
       "frame_id: %s, stamp: %d, size: %ux%u\n", out.header.frame_id.c_str(),
       out.header.stamp.sec, out.height, out.width);
     for (sensor_msgs::PointCloud2ConstIterator<float> o(out, "x"); o != o.end(); ++o) {
       std::printf(
         "xyz: (%5.2f, %5.2f, %5.2f)  intensity: %4.1f  normal: (%5.2f, %5.2f, %5.2f)\n",
         o[0], o[1], o[2], o[3], o[4], o[5], o[6]);
     }
     return 0;
   }

.. code-block:: console

   ros2 run cloud_tf_tutorial transform_once

.. code-block:: text

   frame_id: base_link, stamp: 42, size: 1x3
   xyz: ( 1.00,  1.00,  0.50)  intensity: 10.0  normal: ( 0.00,  1.00,  0.00)
   xyz: (-1.00,  0.00,  0.50)  intensity: 20.0  normal: (-1.00,  0.00,  0.00)
   xyz: ( 1.00,  0.00,  3.50)  intensity: 30.0  normal: ( 0.00,  0.00,  1.00)

The same in Python, ``scripts/transform_once.py``:

.. code-block:: python

   #!/usr/bin/env python3
   import math

   from geometry_msgs.msg import TransformStamped
   from sensor_msgs.msg import PointField
   from sensor_msgs_py import point_cloud2
   from std_msgs.msg import Header
   from tf2_sensor_msgs import do_transform_cloud

   # A cloud with three points, an intensity and a normal per point.
   fields = [
       PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
       for i, name in enumerate(
           ['x', 'y', 'z', 'intensity', 'normal_x', 'normal_y', 'normal_z'])
   ]
   points = [
       (1.0, 0.0, 0.0, 10.0, 1.0, 0.0, 0.0),
       (0.0, 2.0, 0.0, 20.0, 0.0, 1.0, 0.0),
       (0.0, 0.0, 3.0, 30.0, 0.0, 0.0, 1.0),
   ]
   header = Header(frame_id='sensor')
   header.stamp.sec = 10
   cloud = point_cloud2.create_cloud(header, fields, points)

   # sensor -> base_link: 1 m forward, 0.5 m up, rotated 90 degrees around z.
   t = TransformStamped()
   t.header.frame_id = 'base_link'
   t.header.stamp.sec = 42
   t.child_frame_id = 'sensor'
   t.transform.translation.x = 1.0
   t.transform.translation.z = 0.5
   t.transform.rotation.z = math.sin(math.pi / 4)
   t.transform.rotation.w = math.cos(math.pi / 4)

   out = do_transform_cloud(cloud, t)

   print(f'frame_id: {out.header.frame_id}, stamp: {out.header.stamp.sec}, '
         f'size: {out.height}x{out.width}')
   for p in point_cloud2.read_points(out):
       print('xyz: ({:5.2f}, {:5.2f}, {:5.2f})  intensity: {:4.1f}  '
             'normal: ({:5.2f}, {:5.2f}, {:5.2f})'.format(*p))

.. code-block:: console

   ros2 run cloud_tf_tutorial transform_once.py

.. code-block:: text

   frame_id: base_link, stamp: 10, size: 1x3
   xyz: ( 1.00,  1.00,  0.50)  intensity: 10.0  normal: ( 1.00,  0.00,  0.00)
   xyz: (-1.00,  0.00,  0.50)  intensity: 20.0  normal: ( 0.00,  1.00,  0.00)
   xyz: ( 1.00,  0.00,  3.50)  intensity: 30.0  normal: ( 0.00,  0.00,  1.00)

The points are the same; the two outputs differ in the normals and in the time stamp,
as the next sections explain.

What is transformed
-------------------

.. list-table::
   :header-rows: 1

   * - Part of the cloud
     - C++ ``doTransform()``
     - Python ``do_transform_cloud()``
   * - ``x``, ``y``, ``z``
     - Rotated and translated
     - Rotated and translated
   * - ``normal_*``
     - Rotated only
     - Copied unchanged
   * - Other fields
     - Copied unchanged
     - Copied unchanged
   * - ``header.frame_id``
     - From the transform
     - From the transform
   * - ``header.stamp``
     - From the transform
     - From the cloud
   * - ``height``, ``width``, ``is_dense``
     - Kept
     - Kept

Other fields, like ``intensity`` or ``rgb``, are copied as they are.
In C++ the normals are rotated when the cloud has all three of ``normal_x``, ``normal_y`` and
``normal_z``; a cloud with only some of them is transformed as usual and those fields are
copied unchanged.
In Python, transform the normals yourself with ``transform_points()`` if you need them, as
shown in :doc:`reference`.

Point layouts
-------------

**Field types.**
In C++, ``x``, ``y`` and ``z`` (and the normals) must be ``FLOAT32``, the type almost every
driver uses, or ``FLOAT64``; the three fields of a group must have the same type, and the
output keeps it.
Any other type throws ``std::runtime_error``, for example with ``INT16`` coordinates:

.. code-block:: text

   Field x has datatype 3, but only FLOAT32 (7) and FLOAT64 (8) can be transformed

The Python function reads the fields with ``sensor_msgs_py.point_cloud2.read_points()``,
so any numeric type works, and the output keeps the input types.

**Required fields.**
Both functions need ``x``, ``y`` and ``z``.
Without them, C++ throws ``std::runtime_error`` (``Field z does not exist``) and Python
raises ``AssertionError`` (``Point cloud needs the fields x, y, and z for the
transformation``).

**Organized clouds.**
The output keeps ``height`` and ``width``, so a ``3x3`` cloud stays ``3x3`` and the pixel
that produced each point is unchanged, as in :doc:`getting_started`.
Invalid points (``NaN``) stay ``NaN``.

Time stamps and frames
----------------------

``Buffer::transform()`` looks the transform up at the cloud's ``header.stamp``, so the
output keeps the cloud's time stamp in both languages.
Calling ``doTransform()`` directly is different: in C++ the output takes the whole header of
the transform you pass (``stamp: 42`` in the example above), while Python keeps the cloud's
stamp (``stamp: 10``).
Set the transform's stamp to the cloud's stamp if you need the same result in both.

In Python, ``do_transform_cloud()`` also accepts a ``geometry_msgs/msg/Transform`` without a
header; the output then keeps the cloud's ``frame_id``.

For ``FLOAT32`` clouds the C++ conversion casts the transform to ``float`` before applying
it, so translations of many kilometres lose precision; keep point clouds in a local frame,
or use ``FLOAT64`` coordinates, which are transformed in double precision.

IMU and magnetic field (C++)
----------------------------

In C++ the header also registers ``sensor_msgs/msg/Imu`` and
``sensor_msgs/msg/MagneticField``, so ``Buffer::transform()`` and ``tf2::doTransform()``
work with them too.
Only the rotation of the transform is used: an IMU measures the same angular velocity
and acceleration wherever it is mounted on a rigid body (the lever-arm effects are not
modelled).

For an ``Imu`` message:

* ``angular_velocity`` and ``linear_acceleration`` are rotated, and their covariances are
  rotated as ``R * C * Rᵀ``.
* ``orientation`` is the attitude of the frame in a fixed world frame, so it is multiplied by
  the inverse rotation; its covariance is copied.

For ``MagneticField``, the field vector and its covariance are rotated the same way.

``src/imu_once.cpp`` turns an IMU mounted 90 degrees to the left into ``base_link``:

.. code-block:: c++

   #include <cmath>
   #include <cstdio>

   #include "geometry_msgs/msg/transform_stamped.hpp"
   #include "sensor_msgs/msg/imu.hpp"
   #include "tf2/LinearMath/Quaternion.hpp"
   #include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

   int main()
   {
     // An IMU mounted rotated 90 degrees around z, 0.2 m in front of base_link.
     sensor_msgs::msg::Imu imu;
     imu.header.frame_id = "imu_link";
     imu.angular_velocity.x = 0.1;                // turning around the IMU's x axis
     imu.linear_acceleration.x = 1.0;             // accelerating along the IMU's x axis
     imu.linear_acceleration.z = 9.81;
     imu.linear_acceleration_covariance = {0.01, 0, 0, 0, 0.04, 0, 0, 0, 0.09};
     imu.orientation.w = 1.0;                     // identity: imu_link aligned with the world

     geometry_msgs::msg::TransformStamped t;
     t.header.frame_id = "base_link";
     t.child_frame_id = "imu_link";
     t.transform.translation.x = 0.2;
     tf2::Quaternion q;
     q.setRPY(0, 0, M_PI / 2);
     t.transform.rotation.x = q.x();
     t.transform.rotation.y = q.y();
     t.transform.rotation.z = q.z();
     t.transform.rotation.w = q.w();

     sensor_msgs::msg::Imu out;
     tf2::doTransform(imu, out, t);

     const auto & c = out.linear_acceleration_covariance;
     std::printf("frame_id: %s\n", out.header.frame_id.c_str());
     std::printf(
       "angular_velocity:    (%5.2f, %5.2f, %5.2f)\n",
       out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z);
     std::printf(
       "linear_acceleration: (%5.2f, %5.2f, %5.2f)\n",
       out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z);
     std::printf("acceleration covariance diagonal: (%4.2f, %4.2f, %4.2f)\n", c[0], c[4], c[8]);
     std::printf(
       "orientation (x, y, z, w): (%5.3f, %5.3f, %5.3f, %5.3f)\n",
       out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w);
     return 0;
   }

.. code-block:: console

   ros2 run cloud_tf_tutorial imu_once

.. code-block:: text

   frame_id: base_link
   angular_velocity:    ( 0.00,  0.10,  0.00)
   linear_acceleration: ( 0.00,  1.00,  9.81)
   acceleration covariance diagonal: (0.04, 0.01, 0.09)
   orientation (x, y, z, w): (0.000, 0.000, -0.707, 0.707)

The acceleration along the IMU's x axis is along ``base_link``'s y axis, the x and y
variances swap, and the translation of 0.2 m is ignored.
The Python module only registers ``PointCloud2``: ``Buffer.transform()`` on an ``Imu``
raises ``TypeException: Type <class 'sensor_msgs.msg._imu.Imu'> is not loaded or
supported``.

Performance
-----------

Both conversions copy the cloud and transform every point.
Measured on one core for an unorganized ``xyz`` cloud of ``FLOAT32`` points:

.. list-table::
   :header-rows: 1

   * - Points
     - C++ ``doTransform()`` (Release build)
     - Python ``do_transform_cloud()``
   * - 100 000
     - 1 ms
     - 6 ms
   * - 1 000 000
     - 7 ms
     - 56 ms

The numbers depend on the machine; transforming in C++, close to the driver, is the usual
choice for clouds of several hundred thousand points at sensor rate.
