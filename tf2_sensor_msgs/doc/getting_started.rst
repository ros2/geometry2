Getting started
===============

``tf2_sensor_msgs`` teaches tf2 how to transform ``sensor_msgs`` messages.
Once its header (C++) or module (Python) is loaded, a ``tf2_ros`` buffer can move a
``sensor_msgs/msg/PointCloud2`` from the frame it was measured in to any other frame:

.. code-block:: c++

   #include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

   auto cloud_in_base = buffer.transform(cloud, "base_link", 100ms);

.. code-block:: python

   import tf2_sensor_msgs  # registers PointCloud2 with tf2_ros

   cloud_in_base = buffer.transform(cloud, 'base_link')

The package doesn't run any node.
It provides the conversion functions that ``Buffer::transform()`` calls; see the
`tf2_ros documentation <https://docs.ros.org/en/rolling/p/tf2_ros/>`__ for buffers and listeners,
and the `tf2 documentation <https://docs.ros.org/en/rolling/p/tf2/>`__ for the concepts.

In C++ it also transforms ``sensor_msgs/msg/Imu`` and ``sensor_msgs/msg/MagneticField``
(see :doc:`tutorials`).

This guide builds a small pipeline: a sensor publishes a cloud in its own frame, a node
moves it to ``base_link`` using a static transform, and a third node prints the result.

.. image:: images/pipeline.png
   :alt: static_transform_publisher and cloud_publisher feed cloud_transformer, which publishes the cloud in base_link to cloud_printer

A package for the examples
--------------------------

Create a package and declare the dependencies.
``tf2_sensor_msgs`` is enough for the conversions; ``tf2_ros`` provides the buffer and
the listener.

``package.xml``:

.. code-block:: xml

   <?xml version="1.0"?>
   <?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
   <package format="3">
     <name>cloud_tf_tutorial</name>
     <version>0.0.0</version>
     <description>Transform point clouds and IMU data with tf2_sensor_msgs</description>
     <maintainer email="you@example.com">You</maintainer>
     <license>Apache-2.0</license>

     <buildtool_depend>ament_cmake</buildtool_depend>

     <depend>geometry_msgs</depend>
     <depend>rclcpp</depend>
     <depend>sensor_msgs</depend>
     <depend>tf2</depend>
     <depend>tf2_ros</depend>
     <depend>tf2_sensor_msgs</depend>

     <exec_depend>rclpy</exec_depend>
     <exec_depend>sensor_msgs_py</exec_depend>
     <exec_depend>tf2_ros_py</exec_depend>

     <export>
       <build_type>ament_cmake</build_type>
     </export>
   </package>

``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(cloud_tf_tutorial)

   find_package(ament_cmake REQUIRED)
   find_package(geometry_msgs REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(sensor_msgs REQUIRED)
   find_package(tf2 REQUIRED)
   find_package(tf2_ros REQUIRED)
   find_package(tf2_sensor_msgs REQUIRED)

   add_executable(cloud_transformer src/cloud_transformer.cpp)
   target_link_libraries(cloud_transformer PRIVATE
     rclcpp::rclcpp sensor_msgs::sensor_msgs tf2_ros::tf2_ros tf2_sensor_msgs::tf2_sensor_msgs)

   add_executable(transform_once src/transform_once.cpp)
   target_link_libraries(transform_once PRIVATE
     geometry_msgs::geometry_msgs sensor_msgs::sensor_msgs tf2::tf2 tf2_sensor_msgs::tf2_sensor_msgs)

   add_executable(imu_once src/imu_once.cpp)
   target_link_libraries(imu_once PRIVATE
     geometry_msgs::geometry_msgs sensor_msgs::sensor_msgs tf2::tf2 tf2_sensor_msgs::tf2_sensor_msgs)

   install(TARGETS cloud_transformer transform_once imu_once DESTINATION lib/${PROJECT_NAME})
   install(PROGRAMS
     scripts/cloud_publisher.py
     scripts/cloud_printer.py
     scripts/cloud_transformer.py
     scripts/transform_once.py
     DESTINATION lib/${PROJECT_NAME})

   ament_package()

The C++ library is header-only: link against ``tf2_sensor_msgs::tf2_sensor_msgs``.

Publishing a cloud in the sensor frame
--------------------------------------

The sensor of this example is a small Python node that publishes a 3x3 grid of points,
2 m in front of it, every second.
It is an *organized* cloud: 3 rows of 3 points.

``scripts/cloud_publisher.py``:

.. code-block:: python

   #!/usr/bin/env python3
   """Publish a small synthetic cloud in the sensor frame: a 3x3 grid 2 m in front of it."""
   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from sensor_msgs.msg import PointCloud2
   from sensor_msgs_py import point_cloud2


   class CloudPublisher(Node):

       def __init__(self):
           super().__init__('cloud_publisher')
           self.pub = self.create_publisher(PointCloud2, 'cloud_in', 10)
           self.points = [(2.0, y, z) for z in (-0.5, 0.0, 0.5) for y in (-0.5, 0.0, 0.5)]
           self.create_timer(1.0, self.publish)

       def publish(self):
           header = self.get_clock().now().to_msg()
           cloud = point_cloud2.create_cloud_xyz32(None, self.points)
           cloud.header.stamp = header
           cloud.header.frame_id = 'sensor'
           # Keep the 3x3 grid as an organized cloud.
           cloud.height, cloud.width = 3, 3
           cloud.row_step = cloud.point_step * 3
           self.pub.publish(cloud)


   def main():
       rclpy.init()
       try:
           rclpy.spin(CloudPublisher())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

To look at the clouds, ``scripts/cloud_printer.py`` prints the frame, the layout and the
points, one row per line:

.. code-block:: python

   #!/usr/bin/env python3
   """Print the frame, the layout and the points of the clouds on a topic."""
   import sys

   import rclpy
   from rclpy.executors import ExternalShutdownException
   from sensor_msgs.msg import PointCloud2
   from sensor_msgs_py import point_cloud2


   def main():
       topic = sys.argv[1] if len(sys.argv) > 1 else 'cloud_out'
       rclpy.init()
       node = rclpy.create_node('cloud_printer')

       def callback(msg):
           points = list(point_cloud2.read_points(msg, field_names=('x', 'y', 'z')))
           lines = [f'frame_id: {msg.header.frame_id}, size: {msg.height}x{msg.width}']
           for row in range(msg.height):
               lines.append('  ' + '  '.join(
                   '({:5.2f}, {:5.2f}, {:5.2f})'.format(*p)
                   for p in points[row * msg.width:(row + 1) * msg.width]))
           print('\n'.join(lines), flush=True)

       node.create_subscription(PointCloud2, topic, callback, 10)
       try:
           rclpy.spin(node)
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

Transforming the cloud
----------------------

The transformer subscribes to ``cloud_in``, asks the buffer for the cloud in
``base_link`` and publishes it on ``cloud_out``.
``Buffer::transform()`` looks up the transform at the cloud's time stamp and calls
``tf2::doTransform()`` for ``PointCloud2``, which this package provides.

``src/cloud_transformer.cpp``:

.. code-block:: c++

   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "sensor_msgs/msg/point_cloud2.hpp"
   #include "tf2_ros/buffer.hpp"
   #include "tf2_ros/transform_listener.hpp"
   #include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

   using namespace std::chrono_literals;

   class CloudTransformer : public rclcpp::Node
   {
   public:
     CloudTransformer()
     : Node("cloud_transformer")
     {
       target_frame_ = declare_parameter("target_frame", "base_link");
       buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
       listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);
       pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_out", 10);
       sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
         "cloud_in", 10,
         [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
           try {
             // Looks up sensor -> target_frame at the cloud's time stamp and
             // calls tf2::doTransform for PointCloud2.
             pub_->publish(buffer_->transform(*msg, target_frame_, 100ms));
           } catch (const tf2::TransformException & e) {
             RCLCPP_WARN(get_logger(), "%s", e.what());
           }
         });
     }

   private:
     std::string target_frame_;
     std::unique_ptr<tf2_ros::Buffer> buffer_;
     std::unique_ptr<tf2_ros::TransformListener> listener_;
     rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
     rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<CloudTransformer>());
     rclcpp::shutdown();
     return 0;
   }

The same node in Python.
The ``import tf2_sensor_msgs`` line is what registers ``PointCloud2`` with
``Buffer.transform()``; without it the buffer doesn't know the type.

``scripts/cloud_transformer.py``:

.. code-block:: python

   #!/usr/bin/env python3
   import rclpy
   from rclpy.duration import Duration
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from sensor_msgs.msg import PointCloud2
   from tf2_ros import Buffer, TransformException, TransformListener
   # Importing tf2_sensor_msgs registers PointCloud2 with Buffer.transform().
   import tf2_sensor_msgs  # noqa: F401


   class CloudTransformer(Node):

       def __init__(self):
           super().__init__('cloud_transformer_py')
           self.target_frame = self.declare_parameter('target_frame', 'base_link').value
           self.buffer = Buffer()
           self.listener = TransformListener(self.buffer, self)
           self.pub = self.create_publisher(PointCloud2, 'cloud_out', 10)
           self.create_subscription(PointCloud2, 'cloud_in', self.callback, 10)

       def callback(self, msg):
           try:
               self.pub.publish(self.buffer.transform(
                   msg, self.target_frame, timeout=Duration(seconds=0.1)))
           except TransformException as e:
               self.get_logger().warning(str(e))


   def main():
       rclpy.init()
       try:
           rclpy.spin(CloudTransformer())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

Build the package:

.. code-block:: console

   cd ~/ws
   colcon build --packages-select cloud_tf_tutorial
   source install/setup.bash

Running it
----------

Open four terminals and source the workspace in each.

Terminal 1, the transform: the sensor is 0.3 m in front of ``base_link`` and 0.2 m up,
turned 90 degrees to the left.

.. code-block:: console

   ros2 run tf2_ros static_transform_publisher --x 0.3 --z 0.2 --yaw 1.5707963 --frame-id base_link --child-frame-id sensor

.. code-block:: text

   [INFO] [<time>] [static_transform_publisher_<id>]: Spinning until stopped - publishing transform
   translation: ('0.300000', '0.000000', '0.200000')
   rotation: ('0.000000', '0.000000', '0.707107', '0.707107')
   from 'base_link' to 'sensor'

Terminal 2, the sensor:

.. code-block:: console

   ros2 run cloud_tf_tutorial cloud_publisher.py

Terminal 3, the transformer:

.. code-block:: console

   ros2 run cloud_tf_tutorial cloud_transformer

Terminal 4, the result:

.. code-block:: console

   ros2 run cloud_tf_tutorial cloud_printer.py

.. code-block:: text

   frame_id: base_link, size: 3x3
     ( 0.80,  2.00, -0.30)  ( 0.30,  2.00, -0.30)  (-0.20,  2.00, -0.30)
     ( 0.80,  2.00,  0.20)  ( 0.30,  2.00,  0.20)  (-0.20,  2.00,  0.20)
     ( 0.80,  2.00,  0.70)  ( 0.30,  2.00,  0.70)  (-0.20,  2.00,  0.70)
   frame_id: base_link, size: 3x3
     ( 0.80,  2.00, -0.30)  ( 0.30,  2.00, -0.30)  (-0.20,  2.00, -0.30)
     ( 0.80,  2.00,  0.20)  ( 0.30,  2.00,  0.20)  (-0.20,  2.00,  0.20)
     ( 0.80,  2.00,  0.70)  ( 0.30,  2.00,  0.70)  (-0.20,  2.00,  0.70)

The input, printed with ``ros2 run cloud_tf_tutorial cloud_printer.py cloud_in``:

.. code-block:: text

   frame_id: sensor, size: 3x3
     ( 2.00, -0.50, -0.50)  ( 2.00,  0.00, -0.50)  ( 2.00,  0.50, -0.50)
     ( 2.00, -0.50,  0.00)  ( 2.00,  0.00,  0.00)  ( 2.00,  0.50,  0.00)
     ( 2.00, -0.50,  0.50)  ( 2.00,  0.00,  0.50)  ( 2.00,  0.50,  0.50)

Check one point by hand: the rotation of 90 degrees around z turns ``(x, y, z)`` into
``(-y, x, z)``, and the translation adds ``(0.3, 0, 0.2)``.
So ``(2.00, -0.50, -0.50)`` becomes ``(0.50 + 0.30, 2.00, -0.50 + 0.20) = (0.80, 2.00, -0.30)``,
the first point of the output.
The cloud keeps its 3x3 layout.

Stop all terminals with :kbd:`Ctrl+C`.
To use the Python transformer, run ``ros2 run cloud_tf_tutorial cloud_transformer.py`` in
terminal 3 instead; it prints the same points:

.. code-block:: text

   frame_id: base_link, size: 3x3
     ( 0.80,  2.00, -0.30)  ( 0.30,  2.00, -0.30)  (-0.20,  2.00, -0.30)
     ( 0.80,  2.00,  0.20)  ( 0.30,  2.00,  0.20)  (-0.20,  2.00,  0.20)
     ( 0.80,  2.00,  0.70)  ( 0.30,  2.00,  0.70)  (-0.20,  2.00,  0.70)

If the transform isn't available yet (for example, without terminal 1), ``transform()``
throws and the node logs it:

.. code-block:: text

   [WARN] [<time>] [cloud_transformer]: "base_link" passed to lookupTransform argument target_frame does not exist. 

Next steps
----------

* :doc:`tutorials`: transforming without a buffer, which fields are transformed,
  point layouts, time stamps, IMU and magnetic field messages, and performance.
* :doc:`reference`: the C++ and Python functions.
