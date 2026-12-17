Tutorials
=========

The examples on this page use the same setup as :doc:`getting_started`: a robot at ``(1, 2, 0)``
in the ``world`` frame, turned 90 degrees to the left.

Transforming without a buffer
-----------------------------

``Buffer::transform()`` looks up the transform and then calls ``tf2::doTransform()``.
When you already have the transform, for example from ``lookupTransform()`` or from a message, you
can call ``doTransform()`` yourself.
It also works with messages that ``Buffer::transform()`` doesn't accept, such as a ``Pose``
without a header (see :ref:`supported-types`).

This program builds the transform by hand and applies it to several types:

.. code-block:: cpp

   #include <cmath>
   #include <cstdio>

   #include "geometry_msgs/msg/point_stamped.hpp"
   #include "geometry_msgs/msg/pose_stamped.hpp"
   #include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
   #include "geometry_msgs/msg/transform_stamped.hpp"
   #include "geometry_msgs/msg/vector3_stamped.hpp"
   #include "geometry_msgs/msg/wrench_stamped.hpp"
   #include "tf2/LinearMath/Quaternion.hpp"
   #include "tf2/utils.hpp"
   #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

   int main()
   {
     // The pose of 'robot' in 'world': 1 m along x, 2 m along y,
     // turned 90 degrees to the left.
     geometry_msgs::msg::TransformStamped t;
     t.header.frame_id = "world";
     t.child_frame_id = "robot";
     t.transform.translation.x = 1.0;
     t.transform.translation.y = 2.0;
     tf2::Quaternion q;
     q.setRPY(0.0, 0.0, M_PI / 2);
     t.transform.rotation = tf2::toMsg(q);

     // A point is rotated and translated.
     geometry_msgs::msg::PointStamped p_in, p_out;
     p_in.header.frame_id = "robot";
     p_in.point.x = 1.0;
     tf2::doTransform(p_in, p_out, t);
     std::printf("point   (1, 0, 0) -> (%.2f, %.2f, %.2f)\n",
       p_out.point.x, p_out.point.y, p_out.point.z);

     // A vector is only rotated.
     geometry_msgs::msg::Vector3Stamped v_in, v_out;
     v_in.vector.x = 1.0;
     tf2::doTransform(v_in, v_out, t);
     std::printf("vector  (1, 0, 0) -> (%.2f, %.2f, %.2f)\n",
       v_out.vector.x, v_out.vector.y, v_out.vector.z);

     // A pose gets both its position and its orientation transformed.
     geometry_msgs::msg::PoseStamped pose_in, pose_out;
     pose_in.pose.position.x = 1.0;
     pose_in.pose.orientation.w = 1.0;
     tf2::doTransform(pose_in, pose_out, t);
     tf2::Quaternion q_out;
     tf2::fromMsg(pose_out.pose.orientation, q_out);
     std::printf("pose    (1, 0, 0), yaw 0 -> (%.2f, %.2f, %.2f), yaw %.2f\n",
       pose_out.pose.position.x, pose_out.pose.position.y, pose_out.pose.position.z,
       tf2::getYaw(q_out));

     // A force of 1 N along x, applied at the origin of 'robot'.
     geometry_msgs::msg::WrenchStamped w_in, w_out;
     w_in.wrench.force.x = 1.0;
     tf2::doTransform(w_in, w_out, t);
     std::printf("wrench  force (1, 0, 0) -> force (%.2f, %.2f, %.2f), torque (%.2f, %.2f, %.2f)\n",
       w_out.wrench.force.x, w_out.wrench.force.y, w_out.wrench.force.z,
       w_out.wrench.torque.x, w_out.wrench.torque.y, w_out.wrench.torque.z);

     // The covariance is rotated too: the uncertainty along x of 'robot'
     // becomes uncertainty along y of 'world'.
     geometry_msgs::msg::PoseWithCovarianceStamped c_in, c_out;
     c_in.pose.pose.orientation.w = 1.0;
     c_in.pose.covariance[0] = 1.0;   // x
     c_in.pose.covariance[7] = 4.0;   // y
     tf2::doTransform(c_in, c_out, t);
     std::printf("covariance diag (x, y) (1.00, 4.00) -> (%.2f, %.2f)\n",
       c_out.pose.covariance[0], c_out.pose.covariance[7]);

     std::printf("frame of the results: '%s'\n", p_out.header.frame_id.c_str());
     return 0;
   }

.. code-block:: console

   $ ros2 run my_package do_transform
   point   (1, 0, 0) -> (1.00, 3.00, 0.00)
   vector  (1, 0, 0) -> (0.00, 1.00, 0.00)
   pose    (1, 0, 0), yaw 0 -> (1.00, 3.00, 0.00), yaw 1.57
   wrench  force (1, 0, 0) -> force (0.00, 1.00, 0.00), torque (0.00, 0.00, 1.00)
   covariance diag (x, y) (1.00, 4.00) -> (4.00, 1.00)
   frame of the results: 'world'

Each type is transformed in the way that makes sense for what it represents:

* A **point** is rotated and then translated: ``(1, 0, 0)`` becomes ``(1, 3, 0)``.
* A **vector** (``Vector3``) is a direction, so it is only rotated: ``(1, 0, 0)`` becomes
  ``(0, 1, 0)``.
  A velocity or an acceleration stored as a ``Vector3`` must not move with the frame.
* A **pose** gets its position transformed like a point and its orientation rotated.
* A **wrench** gets its force and torque rotated, and the force, now applied at the origin of
  ``world``, adds a torque: ``(1, 2, 0) × (0, 1, 0) = (0, 0, 1)``.
* The **covariance** of a ``PoseWithCovariance`` is rotated too: the uncertainty along the x axis
  of ``robot`` is the uncertainty along the y axis of ``world``.

The result takes the header of the transform, so its frame is ``world``.

In Python, the module has one function per type:

.. code-block:: python

   #!/usr/bin/env python3
   import math

   from geometry_msgs.msg import (Point32, PointStamped, PolygonStamped, PoseStamped,
                                  PoseWithCovarianceStamped, TransformStamped, Vector3Stamped)
   import tf2_geometry_msgs

   # The pose of 'robot' in 'world': 1 m along x, 2 m along y,
   # turned 90 degrees to the left.
   t = TransformStamped()
   t.header.frame_id = 'world'
   t.child_frame_id = 'robot'
   t.transform.translation.x = 1.0
   t.transform.translation.y = 2.0
   t.transform.rotation.z = math.sin(math.pi / 4)
   t.transform.rotation.w = math.cos(math.pi / 4)

   p = PointStamped()
   p.header.frame_id = 'robot'
   p.point.x = 1.0
   p_out = tf2_geometry_msgs.do_transform_point(p, t)
   print(f'point   (1, 0, 0) -> ({p_out.point.x:.2f}, {p_out.point.y:.2f}, {p_out.point.z:.2f})')

   v = Vector3Stamped()
   v.vector.x = 1.0
   v_out = tf2_geometry_msgs.do_transform_vector3(v, t)
   print(f'vector  (1, 0, 0) -> ({v_out.vector.x:.2f}, {v_out.vector.y:.2f}, {v_out.vector.z:.2f})')

   pose = PoseStamped()
   pose.pose.position.x = 1.0
   pose.pose.orientation.w = 1.0
   pose_out = tf2_geometry_msgs.do_transform_pose_stamped(pose, t)
   o = pose_out.pose.orientation
   yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
   print(f'pose    (1, 0, 0), yaw 0 -> ({pose_out.pose.position.x:.2f}, '
         f'{pose_out.pose.position.y:.2f}, {pose_out.pose.position.z:.2f}), yaw {yaw:.2f}')

   c = PoseWithCovarianceStamped()
   c.pose.pose.orientation.w = 1.0
   c.pose.covariance[0] = 1.0   # x
   c.pose.covariance[7] = 4.0   # y
   c_out = tf2_geometry_msgs.do_transform_pose_with_covariance_stamped(c, t)
   print(f'covariance diag (x, y) (1.00, 4.00) -> '
         f'({c_out.pose.covariance[0]:.2f}, {c_out.pose.covariance[7]:.2f})')

   poly = PolygonStamped()
   poly.polygon.points = [Point32(x=0.0), Point32(x=1.0), Point32(y=1.0)]
   poly_out = tf2_geometry_msgs.do_transform_polygon_stamped(poly, t)
   print('polygon ' + ' '.join(f'({q.x:.2f}, {q.y:.2f})' for q in poly_out.polygon.points))

   print(f"frame of the results: '{p_out.header.frame_id}'")

.. code-block:: console

   $ ros2 run my_package do_transform.py
   point   (1, 0, 0) -> (1.00, 3.00, 0.00)
   vector  (1, 0, 0) -> (0.00, 1.00, 0.00)
   pose    (1, 0, 0), yaw 0 -> (1.00, 3.00, 0.00), yaw 1.57
   covariance diag (x, y) (1.00, 4.00) -> (4.00, 1.00)
   polygon (1.00, 2.00) (1.00, 3.00) (0.00, 2.00)
   frame of the results: 'world'

``do_transform_pose()`` takes and returns a ``Pose`` without a header; the other functions take
stamped messages.

Converting between messages and tf2 types
-----------------------------------------

To do math, convert the messages to the tf2 types, which have operators and methods such as
``inverse()`` or ``getRotation()``.
``tf2::toMsg()`` goes from a tf2 type to a message, ``tf2::fromMsg()`` from a message to a tf2
type, and ``tf2::convert()`` between any two types that share a message type:

.. code-block:: cpp

   #include <cstdio>

   #include "geometry_msgs/msg/pose.hpp"
   #include "geometry_msgs/msg/quaternion.hpp"
   #include "tf2/LinearMath/Quaternion.hpp"
   #include "tf2/LinearMath/Transform.hpp"
   #include "tf2/convert.hpp"
   #include "tf2/utils.hpp"
   #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

   int main()
   {
     // tf2 type -> message: toMsg()
     tf2::Quaternion q;
     q.setRPY(0.0, 0.0, 1.0);
     geometry_msgs::msg::Quaternion q_msg = tf2::toMsg(q);
     std::printf("toMsg:   quaternion (x, y, z, w) = (%.3f, %.3f, %.3f, %.3f)\n",
       q_msg.x, q_msg.y, q_msg.z, q_msg.w);

     // message -> tf2 type: fromMsg()
     geometry_msgs::msg::Pose pose;
     pose.position.x = 2.0;
     pose.orientation = q_msg;
     tf2::Transform tf_pose;
     tf2::fromMsg(pose, tf_pose);
     std::printf("fromMsg: origin (%.1f, %.1f, %.1f), yaw %.3f\n",
       tf_pose.getOrigin().x(), tf_pose.getOrigin().y(), tf_pose.getOrigin().z(),
       tf2::getYaw(tf_pose.getRotation()));

     // Any two types with a common message type: convert()
     tf2::Quaternion q_back;
     tf2::convert(q_msg, q_back);
     std::printf("convert: yaw %.3f\n", tf2::getYaw(q_back));
     return 0;
   }

.. code-block:: console

   $ ros2 run my_package convert_types
   toMsg:   quaternion (x, y, z, w) = (0.000, 0.000, 0.479, 0.878)
   fromMsg: origin (2.0, 0.0, 0.0), yaw 1.000
   convert: yaw 1.000

The pairs are listed in :ref:`conversions`.
The Python module has no equivalent: use ``numpy`` or the message fields directly.

.. _supported-types:

Which types can be transformed
------------------------------

C++ supports more types than Python.
In C++, ``Buffer::transform()`` needs a stamped type, because it reads the frame and the time from
the header; the others only work with ``doTransform()``.

.. list-table::
   :header-rows: 1

   * - Type
     - C++ ``doTransform()``
     - C++ ``Buffer::transform()``
     - Python
   * - ``Point``, ``Point32``, ``Vector3``, ``Quaternion``, ``Pose``, ``Polygon``,
       ``PoseWithCovariance``, ``Transform``, ``Wrench``
     - yes
     - no
     - no (only ``do_transform_pose()`` for ``Pose``)
   * - ``PointStamped``, ``PoseStamped``, ``PoseWithCovarianceStamped``, ``Vector3Stamped``,
       ``PolygonStamped``
     - yes
     - yes
     - yes
   * - ``QuaternionStamped``, ``TransformStamped``, ``WrenchStamped``, ``VelocityStamped``
     - yes
     - yes
     - no

A ``VelocityStamped`` keeps its ``body_frame_id`` and ``reference_frame_id``: the transform only
changes the frame the velocity is expressed in (``header.frame_id``).
For example, a velocity in ``robot``, where ``robot`` is 1 m along x of ``world`` and turned 90°
around z, gives:

.. code-block:: text

   frame_id: world, body_frame_id: base_link, reference_frame_id: odom
   linear: 0 0.5 0, angular: 0 0 0.5

The linear part includes the effect of the angular velocity at the frame's offset.

In Python, this script tries ``Buffer.transform()`` with some of the types:

.. code-block:: python

   import tf2_geometry_msgs  # noqa: F401
   import tf2_ros
   ...
   for msg in (PoseWithCovarianceStamped(), PolygonStamped(), QuaternionStamped(),
               WrenchStamped(), Pose(), Point()):
       ...
       out = buffer.transform(msg, 'world')

.. code-block:: text

   PoseWithCovarianceStamped  -> PoseWithCovarianceStamped in 'world'
   PolygonStamped             -> PolygonStamped in 'world'
   QuaternionStamped          -> TypeException: Type <class 'geometry_msgs.msg._quaternion_stamped.QuaternionStamped'> is not loaded or supported
   WrenchStamped              -> TypeException: Type <class 'geometry_msgs.msg._wrench_stamped.WrenchStamped'> is not loaded or supported
   Pose                       -> TypeException: Type <class 'geometry_msgs.msg._pose.Pose'> is not loaded or supported
   Point                      -> TypeException: Type <class 'geometry_msgs.msg._point.Point'> is not loaded or supported

Common mistakes
---------------

**Forgetting the import in Python.**
Without ``import tf2_geometry_msgs``, the buffer doesn't know any ``geometry_msgs`` type:

.. code-block:: text

   Traceback (most recent call last):
     File "~/ws/no_import.py", line 16, in <module>
       buffer.transform(p, 'world')
       ~~~~~~~~~~~~~~~~^^^^^^^^^^^^
     File "/opt/ros/rolling/lib/python3.14/site-packages/tf2_ros/buffer_interface.py", line 110, in transform
       do_transform = self.registration.get(type(object_stamped))
     File "/opt/ros/rolling/lib/python3.14/site-packages/tf2_ros/buffer_interface.py", line 303, in get
       raise TypeException('Type %s is not loaded or supported' % str(key))
   tf2_ros.buffer_interface.TypeException: Type <class 'geometry_msgs.msg._point_stamped.PointStamped'> is not loaded or supported

**Passing an unstamped message to** ``Buffer::transform()`` **in C++.**
The code compiles, but the link fails, because there is no ``getFrameId()`` or ``getTimestamp()``
for the type:

.. code-block:: text

   undefined reference to `... tf2::getTimestamp<geometry_msgs::msg::Pose_<std::allocator<void> > >(...)'
   undefined reference to `... tf2::getFrameId<geometry_msgs::msg::Pose_<std::allocator<void> > >(...)'

Look up the transform and call ``doTransform()`` instead, or use the stamped message.

**Using a** ``Vector3`` **for a position.**
A ``Vector3Stamped`` is only rotated, as shown above.
Use a ``PointStamped`` for positions.

**Expecting the input time stamp in the output.**
The output takes the header of the transform.
When the input stamp is zero, the transform is the latest one, so the output stamp is the time of
that transform, not zero.
With transforms at 5 s and 7 s in the buffer:

.. code-block:: text

   input stamp 0 -> 7
   input stamp 6 -> 6
