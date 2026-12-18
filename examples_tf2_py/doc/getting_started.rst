Getting started
===============

``examples_tf2_py`` is a set of small Python programs that show how to use the tf2 Python API
from `tf2_ros_py <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__.
They publish and read the frames of a small robot with two wheels, a platform, a camera and three
sonars.

What is in the package
----------------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Program
     - What it shows
   * - ``static_broadcaster``
     - Publishing frames that never change, once, on ``/tf_static``.
   * - ``dynamic_broadcaster``
     - Publishing frames that move, many times per second, on ``/tf``.
   * - ``frame_dumper``
     - Listening to all transforms and printing what the buffer knows.
   * - ``blocking_waits_for_transform``
     - Waiting for a transform by blocking a callback.
   * - ``async_waits_for_transform``
     - Waiting for a transform with a coroutine, without blocking.
   * - ``waits_for_transform``
     - Waiting for a transform with a future and a done callback.

The launch file ``broadcasters.launch.xml`` starts the two broadcasters together.

All the frames hang from ``base_link``:

.. image:: images/frames.png
   :alt: Frame tree: base_link has the children port_wheel and starboard_wheel, published by
         dynamic_broadcaster, and platform, published by static_broadcaster; platform has the
         children camera, sonar_0, sonar_1 and sonar_2.

The three ``*_waits_for_transform`` programs look up the transform from ``sonar_2`` to
``starboard_wheel``, which needs both broadcasters.

Check that the package is installed:

.. code-block:: console

   $ ros2 pkg executables examples_tf2_py
   examples_tf2_py async_waits_for_transform
   examples_tf2_py blocking_waits_for_transform
   examples_tf2_py dynamic_broadcaster
   examples_tf2_py frame_dumper
   examples_tf2_py static_broadcaster
   examples_tf2_py waits_for_transform

If it isn't, build it from source in your workspace:

.. code-block:: console

   $ colcon build --packages-select examples_tf2_py

First run
---------

1. Start the broadcasters in one terminal:

   .. code-block:: console

      $ ros2 launch examples_tf2_py broadcasters.launch.xml

   .. code-block:: text

      [INFO] [launch]: All log files can be found below <log dir>
      [INFO] [launch]: Default logging verbosity is set to INFO
      [INFO] [dynamic_broadcaster-1]: process started with pid [<pid>]
      [INFO] [static_broadcaster-2]: process started with pid [<pid>]

2. In a second terminal, ask tf2 for the transform from ``base_link`` to ``sonar_2``.
   ``tf2_echo`` prints it once per second:

   .. code-block:: console

      $ ros2 run tf2_ros tf2_echo base_link sonar_2

   .. code-block:: text

      [INFO] [<time>] [tf2_echo]: Waiting for transform base_link ->  sonar_2: Invalid frame ID "base_link" passed to canTransform argument target_frame - frame does not exist
      At time 0.0
      - Translation: [0.035, -0.035, 0.100]
      - Rotation: in Quaternion (xyzw) [0.000, 0.000, -0.383, 0.924]
      - Rotation: in RPY (radian) [0.000, 0.000, -0.785]
      - Rotation: in RPY (degree) [0.000, 0.000, -45.000]
      - Matrix:
        0.707  0.707  0.000  0.035
       -0.707  0.707 -0.000 -0.035
       -0.000  0.000  1.000  0.100
        0.000  0.000  0.000  1.000

   The first line is printed before the first transform arrives, and can be ignored.
   ``sonar_2`` is ``0.1`` m above ``base_link`` (``base_link`` to ``platform``) plus its place
   on the platform, and points 45 degrees to the right.
   The time is ``0.0`` because static transforms are valid at any time.
   Press :kbd:`Ctrl+C` to stop it.

3. To see the whole tree, run ``view_frames`` while the broadcasters are running.
   It listens for 5 seconds and writes a PDF in the current directory:

   .. code-block:: console

      $ ros2 run tf2_tools view_frames

   .. code-block:: text

      [INFO] [<time>] [view_frames]: Listening to tf data for 5.0 seconds...
      [INFO] [<time>] [view_frames]: Generating graph...
      [INFO] [<time>] [view_frames]: Exporting graph in frames_2026-12-17_21.54.00.pdf file...

   See the `tf2_tools documentation <https://docs.ros.org/en/rolling/p/tf2_tools/>`__ for
   ``view_frames``.

4. Press :kbd:`Ctrl+C` in the first terminal to stop the broadcasters.

:doc:`the_examples` explains each program and its code.

Using an example in your own package
------------------------------------

Each example is a single module with a ``main()`` function.
To start your own node from one:

1. Copy the module into your ``ament_python`` package, for example as
   ``my_package/my_static_broadcaster.py``.
2. Add an entry point to ``setup.py``:

   .. code-block:: python

      entry_points={
          'console_scripts': [
              'my_static_broadcaster = my_package.my_static_broadcaster:main',
          ],
      },

3. Add the packages it imports to ``package.xml``.
   For the broadcasters these are ``rclpy``, ``geometry_msgs`` and ``tf2_ros_py``, plus
   ``sensor_msgs`` for ``dynamic_broadcaster``.

More about tf2
--------------

* `tf2_ros_py API <https://docs.ros.org/en/rolling/p/tf2_ros_py/>`__: ``Buffer``,
  ``TransformListener`` and the broadcasters used here.
* `About tf2 <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/Working-with-interfaces/About-Tf2/About-Tf2.html>`__
  and the `tf2 tutorials <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html>`__,
  which write a static broadcaster, a broadcaster and a listener step by step.
* `Debugging tf2 problems <https://docs.ros.org/en/rolling/Developer-Tools/Debugging/Debugging-Tf2-Problems/Debugging-Tf2-Problems.html>`__.
