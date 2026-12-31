^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_sensor_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.48.1 (2026-12-31)
-------------------

0.48.0 (2026-12-23)
-------------------

0.47.0 (2026-12-09)
-------------------
* Keep the cloud layout in Python do_transform_cloud (`#1010 <https://github.com/ros2/geometry2/issues/1010>`_)
  create_cloud() lays the points out as one row and marks the cloud as not
  dense, and for a cloud with only x, y and z fields the transformed
  coordinates were serialized without the input's per-point padding. So an
  organized 640x480 cloud came out as 307200x1, is_dense was lost, and a
  pcl::PointXYZ cloud's point_step went from 16 to 12. The C++ doTransform
  keeps all of these.
  Always write the coordinates back into the structured array read from the
  cloud, and copy height, width and is_dense from the input.
* Remove unused ROS 1 launch files (`#1018 <https://github.com/ros2/geometry2/issues/1018>`_)
* Contributors: Alejandro Hernández Cordero, Rahul Seervi

0.46.5 (2026-10-23)
-------------------

0.46.4 (2026-09-15)
-------------------
* granular rclcpp/rclcpp.hpp and include what you use (`#984 <https://github.com/ros2/geometry2/issues/984>`_)
* Contributors: Alejandro Hernández Cordero

0.46.3 (2026-07-28)
-------------------

0.46.2 (2026-07-14)
-------------------
* use C++ 20 in default. (`#953 <https://github.com/ros2/geometry2/issues/953>`_)
* Contributors: Tomoya Fujita

0.46.1 (2026-06-29)
-------------------

0.46.0 (2026-05-07)
-------------------

0.45.7 (2026-04-09)
-------------------
* fix typos (`#921 <https://github.com/ros2/geometry2/issues/921>`_)
* Use new ROSIDL aggregate CMake target (`#907 <https://github.com/ros2/geometry2/issues/907>`_)
* Contributors: Auguste Lalande, Emerson Knapp

0.45.6 (2026-01-09)
-------------------

0.45.5 (2025-12-16)
-------------------
* Modernize conf.py files to only include modified Copyright, eliminati… (`#865 <https://github.com/ros2/geometry2/issues/865>`_)
* Contributors: R Kent James

0.45.4 (2025-11-28)
-------------------

0.45.3 (2025-11-24)
-------------------

0.45.2 (2025-11-07)
-------------------
* Solved TODO with copyright in tf2_sensor_msgs (`#836 <https://github.com/ros2/geometry2/issues/836>`_)
* Contributors: Alejandro Hernández Cordero

0.45.1 (2025-10-17)
-------------------
* Removed orocos kdl vendor dependency (`#826 <https://github.com/ros2/geometry2/issues/826>`_)
* Contributors: Alejandro Hernández Cordero

0.45.0 (2025-08-27)
-------------------

0.44.0 (2025-07-29)
-------------------
* Add imu & mag support in `tf2_sensor_msgs` (`#800 <https://github.com/ros2/geometry2/issues/800>`_) (`#813 <https://github.com/ros2/geometry2/issues/813>`_)
* Contributors: Patrick Roncagliolo

0.43.1 (2025-07-18)
-------------------
* Change tf2_ros C to C++ headers (`#805 <https://github.com/ros2/geometry2/issues/805>`_)
* Contributors: Gary Servin

0.43.0 (2025-07-01)
-------------------

0.42.2 (2025-06-19)
-------------------
* Add normals rotation in `PointCloud2` `doTransform` (`#792 <https://github.com/ros2/geometry2/issues/792>`_)
* Contributors: Patrick Roncagliolo

0.42.1 (2025-05-14)
-------------------

0.42.0 (2025-04-25)
-------------------

0.41.0 (2025-04-25)
-------------------

0.40.1 (2025-01-15)
-------------------

0.40.0 (2024-12-20)
-------------------
* Deprecate C Headers (`#720 <https://github.com/ros2/geometry2/issues/720>`_)
* Contributors: Lucas Wendland

0.39.3 (2024-11-25)
-------------------
* Add a python3-dev dependency to tf2_py. (`#733 <https://github.com/ros2/geometry2/issues/733>`_)
* Contributors: Chris Lalancette

0.39.2 (2024-11-20)
-------------------

0.39.1 (2024-10-15)
-------------------
* Remove use of python_cmake_module (`#651 <https://github.com/ros2/geometry2//issues/651>`_)
* Contributors: Chris Lalancette

0.39.0 (2024-10-03)
-------------------

0.38.2 (2024-07-19)
-------------------

0.38.1 (2024-07-09)
-------------------

0.38.0 (2024-06-17)
-------------------

0.37.1 (2024-05-29)
-------------------

0.37.0 (2024-04-26)
-------------------

0.36.2 (2024-04-10)
-------------------

0.36.1 (2024-03-28)
-------------------

0.36.0 (2024-02-07)
-------------------
* Removed obsolete headers (`#645 <https://github.com/ros2/geometry2/issues/645>`_)
* Contributors: Alejandro Hernández Cordero

0.35.1 (2024-01-24)
-------------------

0.35.0 (2023-12-26)
-------------------

0.34.0 (2023-11-06)
-------------------

0.33.2 (2023-10-04)
-------------------
* Fix clang build warnings. (`#628 <https://github.com/ros2/geometry2/issues/628>`_)
* Contributors: Chris Lalancette

0.33.1 (2023-09-07)
-------------------

0.33.0 (2023-08-21)
-------------------

0.32.2 (2023-07-11)
-------------------

0.32.1 (2023-05-11)
-------------------

0.32.0 (2023-04-27)
-------------------

0.31.2 (2023-04-13)
-------------------

0.31.1 (2023-04-12)
-------------------

0.31.0 (2023-04-11)
-------------------

0.30.0 (2023-02-14)
-------------------
* Update the demos to C++17. (`#578 <https://github.com/ros2/geometry2/issues/578>`_)
* Contributors: Chris Lalancette

0.29.0 (2022-11-21)
-------------------
* Update maintainers (`#560 <https://github.com/ros2/geometry2/issues/560>`_)
* Contributors: Audrow Nash

0.28.0 (2022-11-02)
-------------------

0.27.0 (2022-09-13)
-------------------

0.26.2 (2022-08-15)
-------------------
* feat: export tf2 sensor msgs target (`#536 <https://github.com/ros2/geometry2/issues/536>`_)
* Contributors: Daisuke Nishimatsu

0.26.1 (2022-06-24)
-------------------
* tf2_sensor_msgs find the right Python executable. (`#525 <https://github.com/ros2/geometry2/issues/525>`_)
* Contributors: Jorge Perez

0.26.0 (2022-04-29)
-------------------
* Add missing ament_cmake_pytest package needed because of newly-enabled test (`#520 <https://github.com/ros2/geometry2/issues/520>`_)
* Port point cloud transformation to numpy (`#507 <https://github.com/ros2/geometry2/issues/507>`_)
* Contributors: Florian Vahl, Michael Jeronimo

0.25.0 (2022-04-05)
-------------------

0.24.0 (2022-03-31)
-------------------

0.23.0 (2022-03-28)
-------------------
* Disable mem-access warnings on aarch64. (`#506 <https://github.com/ros2/geometry2/issues/506>`_)
* Contributors: Chris Lalancette

0.22.0 (2022-03-01)
-------------------

0.21.0 (2022-01-14)
-------------------
* Fix cpplint errors (`#497 <https://github.com/ros2/geometry2/issues/497>`_)
* Contributors: Jacob Perron

0.20.0 (2021-12-17)
-------------------

0.19.0 (2021-10-15)
-------------------

0.18.0 (2021-06-01)
-------------------
* Reenable sensor_msgs test (`#422 <https://github.com/ros2/geometry2/issues/422>`_)
* Deprecate tf2_sensor_msgs.h (`#416 <https://github.com/ros2/geometry2/issues/416>`_)
* Contributors: Bjar Ne, Chris Lalancette

0.17.1 (2021-04-06)
-------------------

0.17.0 (2021-03-19)
-------------------

0.16.0 (2021-01-25)
-------------------

0.15.1 (2020-12-08)
-------------------

0.15.0 (2020-11-02)
-------------------
* Update maintainers of the ros2/geometry2 fork. (`#328 <https://github.com/ros2/geometry2/issues/328>`_)
* Contributors: Chris Lalancette

0.14.1 (2020-09-21)
-------------------
* Activate usual compiler warnings and fix errors (`#270 <https://github.com/ros2/geometry2/issues/270>`_)
* Contributors: Ivan Santiago Paunovic

0.14.0 (2020-08-14)
-------------------
* Split tf2_ros in tf2_ros and tf2_ros_py (`#210 <https://github.com/ros2/geometry2/issues/210>`_)
* Contributors: Alejandro Hernández Cordero

0.13.4 (2020-06-03)
-------------------

0.13.3 (2020-05-26)
-------------------

0.13.2 (2020-05-18)
-------------------

0.13.1 (2020-05-08)
-------------------

0.13.0 (2020-04-30)
-------------------
* use target_include_directories (`#231 <https://github.com/ros2/geometry2/issues/231>`_)
* Export tf2_sensor_msgs package dependency on Eigen3. (`#211 <https://github.com/ros2/geometry2/issues/211>`_)
* Contributors: Karsten Knese, Michel Hidalgo

0.12.4 (2019-11-19)
-------------------

0.12.3 (2019-11-18)
-------------------
* Remove unused setup.py files (`#190 <https://github.com/ros2/geometry2/issues/190>`_)
* Contributors: Vasilii Artemev

0.12.2 (2019-11-18)
-------------------

0.12.1 (2019-10-23)
-------------------
* Use smart pointers for global buffer variables in tests
* Contributors: Josh Langsfeld

0.12.0 (2019-09-26)
-------------------
* Use eigen3_cmake_module (`#144 <https://github.com/ros2/geometry2/issues/144>`_)
* Added missing header (for tf2::fromMsg) (`#126 <https://github.com/ros2/geometry2/issues/126>`_)
* Contributors: Esteve Fernandez, Shane Loretz

0.11.3 (2019-05-24)
-------------------

0.11.2 (2019-05-20)
-------------------

0.11.1 (2019-05-09)
-------------------

0.11.0 (2019-04-14)
-------------------

0.10.1 (2018-12-06)
-------------------

0.10.0 (2018-11-22)
-------------------
* Remove cmake_modules dependency from package.xml (`#83 <https://github.com/ros2/geometry2/issues/83>`_)
* Fix Eigen3 dependency. (`#77 <https://github.com/ros2/geometry2/issues/77>`_)
* Porting tf2_sensor_msgs in C++ (`#2 <https://github.com/ros2/geometry2/issues/2>`_) (`#75 <https://github.com/ros2/geometry2/issues/75>`_)
* Contributors: Jacob Perron, Michael Carroll, Ruffin, Steven Macenski

0.5.15 (2017-01-24)
-------------------

0.5.14 (2017-01-16)
-------------------

0.5.13 (2016-03-04)
-------------------
* add missing Python runtime dependency
* fix wrong comment
* Adding tests to package
* Fixing do_transform_cloud for python
  The previous code was not used at all (it was a mistake in the __init_\_.py so
  the do_transform_cloud was not available to the python users).
  The python code need some little correction (e.g there is no method named
  read_cloud but it's read_points for instance, and as we are in python we can't
  use the same trick as in c++ when we got an immutable)
* Contributors: Laurent GEORGE, Vincent Rabaud

0.5.12 (2015-08-05)
-------------------

0.5.11 (2015-04-22)
-------------------

0.5.10 (2015-04-21)
-------------------

0.5.9 (2015-03-25)
------------------

0.5.8 (2015-03-17)
------------------
* ODR violation fixes and more conversions
* Fix keeping original pointcloud header in transformed pointcloud
* Contributors: Paul Bovbel, Tully Foote, Vincent Rabaud

0.5.7 (2014-12-23)
------------------
* add support for transforming sensor_msgs::PointCloud2
* Contributors: Vincent Rabaud
