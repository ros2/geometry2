Getting started
===============

``tf2_geometry_msgs`` lets tf2 work with the message types of ``geometry_msgs``.
It provides, for C++ and for Python:

* functions that apply a transform to a message, such as a ``PointStamped`` or a ``PoseStamped``,
  so that ``tf2_ros::Buffer::transform()`` can express it in another frame;
* conversions between the messages and the tf2 math types, such as ``tf2::Quaternion`` and
  ``tf2::Transform``.

This page assumes you know what frames and transforms are.
If not, start with the `tf2 tutorials`_, and see the `tf2`_, `tf2_ros`_ and `tf2_ros_py`_ docs for
the buffer, the listener and the broadcasters.

.. _tf2 tutorials: https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html
.. _tf2: https://docs.ros.org/en/rolling/p/tf2/
.. _tf2_ros: https://docs.ros.org/en/rolling/p/tf2_ros/
.. _tf2_ros_py: https://docs.ros.org/en/rolling/p/tf2_ros_py/

How it works
------------

.. image:: images/transform_flow.png
   :alt: A PointStamped in 'robot' goes to tf2_ros::Buffer, which looks up the transform from
         'robot' to 'world'; tf2::doTransform() applies it and returns a PointStamped in 'world'.

``Buffer::transform(msg, "world")`` reads the frame and the time stamp from the header of the
message, looks up the transform to ``world``, and calls the ``doTransform()`` function for the
message type.
That function comes from ``tf2_geometry_msgs``: without it, the buffer doesn't know how to
transform a ``geometry_msgs`` message.

Depending on the package
------------------------

In C++, include the header and link the target:

.. code-block:: cpp

   #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

.. code-block:: cmake

   find_package(tf2_geometry_msgs REQUIRED)
   target_link_libraries(my_node tf2_geometry_msgs::tf2_geometry_msgs)

In Python, import the module.
The import registers the functions with ``tf2_ros``, even if you never use the name:

.. code-block:: python

   import tf2_geometry_msgs  # noqa: F401

In both cases, add the dependency to ``package.xml``:

.. code-block:: xml

   <depend>tf2_geometry_msgs</depend>

Transforming a point
--------------------

This example takes a point one meter in front of a robot and expresses it in the ``world`` frame.
The robot is at ``(1, 2, 0)`` in ``world``, turned 90 degrees to the left, so the point ends up at
``(1, 3, 0)``.

1. Publish the pose of ``robot`` in ``world`` with a static transform, and leave it running:

   .. code-block:: console

      $ ros2 run tf2_ros static_transform_publisher --x 1 --y 2 --yaw 1.5708 \
          --frame-id world --child-frame-id robot
      [INFO] [<time>] [static_transform_publisher_<id>]: Spinning until stopped - publishing transform
      translation: ('1.000000', '2.000000', '0.000000')
      rotation: ('0.000000', '0.000000', '0.707108', '0.707105')
      from 'world' to 'robot'

2. In C++, create a buffer and a listener, and call ``transform()``:

   .. code-block:: cpp

      #include <chrono>
      #include <memory>

      #include "geometry_msgs/msg/point_stamped.hpp"
      #include "rclcpp/rclcpp.hpp"
      #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
      #include "tf2_ros/buffer.hpp"
      #include "tf2_ros/transform_listener.hpp"

      using namespace std::chrono_literals;

      int main(int argc, char ** argv)
      {
        rclcpp::init(argc, argv);
        auto node = rclcpp::Node::make_shared("transform_point");

        tf2_ros::Buffer buffer(node->get_clock());
        tf2_ros::TransformListener listener(buffer);

        // A point one meter in front of the robot.
        geometry_msgs::msg::PointStamped in;
        in.header.frame_id = "robot";
        in.point.x = 1.0;

        // Express it in the world frame. The timeout lets the listener
        // receive the transform first.
        geometry_msgs::msg::PointStamped out = buffer.transform(in, "world", 2s);

        RCLCPP_INFO(
          node->get_logger(), "(%.2f, %.2f, %.2f) in '%s' is (%.2f, %.2f, %.2f) in '%s'",
          in.point.x, in.point.y, in.point.z, in.header.frame_id.c_str(),
          out.point.x, out.point.y, out.point.z, out.header.frame_id.c_str());

        rclcpp::shutdown();
        return 0;
      }

   Build it with the CMake lines above, plus ``rclcpp`` and ``tf2_ros``, and run it in a second
   terminal:

   .. code-block:: console

      $ ros2 run my_package transform_point
      [INFO] [<time>] [transform_point]: (1.00, 0.00, 0.00) in 'robot' is (1.00, 3.00, 0.00) in 'world'

3. The same in Python:

   .. code-block:: python

      #!/usr/bin/env python3
      from geometry_msgs.msg import PointStamped
      import rclpy
      from rclpy.duration import Duration
      # Importing tf2_geometry_msgs registers the geometry_msgs types with tf2_ros.
      import tf2_geometry_msgs  # noqa: F401
      import tf2_ros


      def main():
          rclpy.init()
          node = rclpy.create_node('transform_point')
          buffer = tf2_ros.Buffer()
          tf2_ros.TransformListener(buffer, node, spin_thread=True)

          # A point one meter in front of the robot.
          p_in = PointStamped()
          p_in.header.frame_id = 'robot'
          p_in.point.x = 1.0

          # Express it in the world frame. The timeout lets the listener
          # receive the transform first.
          p_out = buffer.transform(p_in, 'world', timeout=Duration(seconds=2.0))

          node.get_logger().info(
              f'({p_in.point.x:.2f}, {p_in.point.y:.2f}, {p_in.point.z:.2f}) in '
              f"'{p_in.header.frame_id}' is ({p_out.point.x:.2f}, {p_out.point.y:.2f}, "
              f"{p_out.point.z:.2f}) in '{p_out.header.frame_id}'")
          rclpy.shutdown()


      if __name__ == '__main__':
          main()

   .. code-block:: console

      $ ros2 run my_package transform_point.py
      [INFO] [<time>] [transform_point]: (1.00, 0.00, 0.00) in 'robot' is (1.00, 3.00, 0.00) in 'world'

A few things to note:

* The output takes the frame and the time stamp of the transform, not of the input.
* A time stamp of zero, as in this example, means "the latest transform available".
* The timeout gives the listener time to receive the transform.
  Without it, a node that calls ``transform()`` right after starting fails with
  ``LookupException: "world" passed to lookupTransform argument target_frame does not exist.``

Next steps
----------

* :doc:`tutorials` shows the transforms for each type without a buffer, the conversions, which
  types C++ and Python support, and common mistakes.
* :doc:`reference` lists every function.
* To transform point clouds, see `tf2_sensor_msgs`_.

.. _tf2_sensor_msgs: https://docs.ros.org/en/rolling/p/tf2_sensor_msgs/
