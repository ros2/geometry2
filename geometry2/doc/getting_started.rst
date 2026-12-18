Getting started
===============

``geometry2`` is a metapackage: it has no code of its own.
It installs the packages of tf2, the ROS 2 library that keeps track of coordinate frames over time.
To see what each package does and which ones you need, read :doc:`packages`.

What it installs
----------------

``geometry2`` depends on these 13 packages:

.. code-block:: console

   $ ros2 pkg xml geometry2 --tag exec_depend
   tf2
   tf2_bullet
   tf2_eigen
   tf2_eigen_kdl
   tf2_geometry_msgs
   tf2_kdl
   tf2_kdl_py
   tf2_msgs
   tf2_py
   tf2_ros
   tf2_ros_py
   tf2_sensor_msgs
   tf2_tools

Two packages of the geometry2 repository are not included: ``examples_tf2_py`` (Python examples) and ``test_tf2`` (tests).

Installing
----------

From the ROS 2 packages, for example on Ubuntu:

.. code-block:: console

   $ sudo apt install ros-rolling-geometry2

Or from source, in a workspace with the `geometry2 repository <https://github.com/ros2/geometry2>`_ in ``src``:

.. code-block:: console

   $ colcon build --packages-up-to geometry2
   ...
   Summary: 14 packages finished [31.8s]

Checking that it works
----------------------

Publish a transform and read it back.

1. In a first terminal, publish a static transform: the ``robot`` frame is 1 m along x and 2 m along y from ``world``, and rotated 90 degrees around z:

   .. code-block:: console

      $ ros2 run tf2_ros static_transform_publisher \
          --x 1 --y 2 --z 0 --yaw 1.5708 --frame-id world --child-frame-id robot
      [INFO] [1797540689.587968501] [static_transform_publisher_rN34VNhWDkktMzrz]: Spinning until stopped - publishing transform
      translation: ('1.000000', '2.000000', '0.000000')
      rotation: ('0.000000', '0.000000', '0.707108', '0.707105')
      from 'world' to 'robot'

2. In a second terminal, print the transform from ``world`` to ``robot`` once per second:

   .. code-block:: console

      $ ros2 run tf2_ros tf2_echo world robot
      [INFO] [1797540691.528763655] [tf2_echo]: Waiting for transform world ->  robot: Invalid frame ID "world" passed to canTransform argument target_frame - frame does not exist
      At time 0.0
      - Translation: [1.000, 2.000, 0.000]
      - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.707, 0.707]
      - Rotation: in RPY (radian) [0.000, -0.000, 1.571]
      - Rotation: in RPY (degree) [0.000, -0.000, 90.000]
      - Matrix:
       -0.000 -1.000  0.000  1.000
        1.000 -0.000  0.000  2.000
        0.000  0.000  1.000  0.000
        0.000  0.000  0.000  1.000

   The first line only means that ``tf2_echo`` started before it received the transform.
   ``At time 0.0`` is normal for static transforms: they are valid at any time.

3. Stop both programs with Ctrl+C.

Transforming data from Python
-----------------------------

This program waits for the transform and converts a point from ``robot`` to ``world``.
It uses ``tf2_ros`` (from ``tf2_ros_py``) for the buffer and the listener, and ``tf2_geometry_msgs`` so that ``Buffer.transform()`` knows how to transform a ``geometry_msgs/msg/PointStamped``:

.. literalinclude:: examples/transform_point.py
   :language: python
   :lines: 15-

With the static transform publisher of the previous section still running, in a second terminal:

.. code-block:: console

   $ python3 transform_point.py
   [INFO] [1797540798.623826913] [transform_point]: (1, 0, 0) in robot is (1.000, 3.000, 0.000) in world

Without the ``import tf2_geometry_msgs`` line, ``transform()`` fails, because no package has registered that message type:

.. code-block:: text

   tf2_ros.buffer_interface.TypeException: Type <class 'geometry_msgs.msg._point_stamped.PointStamped'> is not loaded or supported

The same applies to other types: import ``tf2_sensor_msgs`` for ``PointCloud2``, ``tf2_kdl`` for KDL types, and so on.
In C++, include the header of the conversion package instead, for example ``tf2_geometry_msgs/tf2_geometry_msgs.hpp``.

Where to go next
----------------

* :doc:`packages`: every package of the repository, and which ones you need.
* `tf2 tutorials <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html>`_ in the ROS 2 documentation: writing broadcasters and listeners, adding frames, time travel.
* `Debugging tf2 problems <https://docs.ros.org/en/rolling/Developer-Tools/Debugging/Debugging-Tf2-Problems/Debugging-Tf2-Problems.html>`_.
