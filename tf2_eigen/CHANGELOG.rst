^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_eigen
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.48.1 (2026-12-31)
-------------------

0.48.0 (2026-12-23)
-------------------
* Restoring tf2_eigen Tests (`#670 <https://github.com/ros2/geometry2/issues/670>`_)
  * Adding Tests
  * Use using-declarations for the Eigen namespace conversion functions.
  The non-stamped toMsg()/fromMsg() overloads for Eigen types were
  duplicated as forwarding functions in namespace Eigen so that the
  unqualified calls in tf2::convert() can find them via ADL.  However,
  any lookup that sees both namespaces (e.g. MSVC without /permissive-,
  or user code with "using namespace tf2") then found two distinct
  functions with identical signatures and reported an ambiguous call.
  Replace the forwarding functions with using-declarations of tf2::toMsg
  and tf2::fromMsg, so both names refer to the same functions and
  overload resolution is no longer ambiguous.
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Lucas Wendland

0.47.0 (2026-12-09)
-------------------
* Remove custom ament_cppcheck usage. (`#1005 <https://github.com/ros2/geometry2/issues/1005>`_)
  ament_cppcheck has been effectively dead since 2022, when it was disabled for
  the 2.x versions having very long scan times.  We haven't seemed to miss it
  in the intervening 4 years, so I think it is time to stop using it at all.
  Remove the custom ament_cppcheck setup in this repository.
* Contributors: Chris Lalancette

0.46.5 (2026-10-23)
-------------------
* Delete old-style ament_export_include_directories() and ament_export_libraries() calls (`#996 <https://github.com/ros2/geometry2//issues/996>`_)
* Contributors: Francois Gonothi Toure

0.46.4 (2026-09-15)
-------------------

0.46.3 (2026-07-28)
-------------------
* Removed redundant header in tf2_eigen (`#964 <https://github.com/ros2/geometry2/issues/964>`_)
* Contributors: Alejandro Hernández Cordero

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
* added toMsg for eigen-accel as well as its tests (`#887 <https://github.com/ros2/geometry2/issues/887>`_)
* Contributors: Alireza Moayyedi

0.45.5 (2025-12-16)
-------------------
* Move \author tags to \file \brief (`#870 <https://github.com/ros2/geometry2/issues/870>`_)
* Modernize conf.py files to only include modified Copyright, eliminati… (`#865 <https://github.com/ros2/geometry2/issues/865>`_)
* Contributors: R Kent James

0.45.4 (2025-11-28)
-------------------
* Add fromMsg for converting from Accel to Eigen (`#844 <https://github.com/ros2/geometry2/issues/844>`_)
* Contributors: Alireza Moayyedi

0.45.3 (2025-11-24)
-------------------
* Disable TAGFILES in rosdoc2 to separate namespace tf2 documentation into packages (`#856 <https://github.com/ros2/geometry2/issues/856>`_)
* Contributors: R Kent James

0.45.2 (2025-11-07)
-------------------

0.45.1 (2025-10-17)
-------------------

0.45.0 (2025-08-27)
-------------------

0.44.0 (2025-07-29)
-------------------

0.43.1 (2025-07-18)
-------------------
* Change tf2_ros C to C++ headers (`#805 <https://github.com/ros2/geometry2/issues/805>`_)
* Contributors: Gary Servin

0.43.0 (2025-07-01)
-------------------

0.42.2 (2025-06-19)
-------------------

0.42.1 (2025-05-14)
-------------------

0.42.0 (2025-04-25)
-------------------

0.41.0 (2025-04-25)
-------------------
* Uniform cmake min version (`#764 <https://github.com/ros2/geometry2/issues/764>`_)
* Contributors: mosfet80

0.40.1 (2025-01-15)
-------------------

0.40.0 (2024-12-20)
-------------------
* Deprecate C Headers (`#720 <https://github.com/ros2/geometry2/issues/720>`_)
* Contributors: Lucas Wendland

0.39.3 (2024-11-25)
-------------------

0.39.2 (2024-11-20)
-------------------

0.39.1 (2024-10-15)
-------------------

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
* normalize quaternions on tf2_eigen (`#644 <https://github.com/ros2/geometry2/issues/644>`_)
* Contributors: Alejandro Hernández Cordero, Paul Gesel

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
* Add another reference for twist transformation. Comment correction. (`#620 <https://github.com/ros2/geometry2/issues/620>`_)
* Contributors: AndyZe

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

0.26.1 (2022-06-24)
-------------------

0.26.0 (2022-04-29)
-------------------

0.25.0 (2022-04-05)
-------------------
* Workaround broken RHEL FindEigen3.cmake (`#513 <https://github.com/ros2/geometry2/issues/513>`_)
* Install includes to include/${PROJECT_NAME} and use modern CMake (`#493 <https://github.com/ros2/geometry2/issues/493>`_)
* Contributors: Shane Loretz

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
* Remove some references to the ROS 1 wiki.
* Add doTransform function for twists or wrenches (`#406 <https://github.com/ros2/geometry2/issues/406>`_)
* Contributors: AndyZe, Chris Lalancette

0.18.0 (2021-06-01)
-------------------
* Reenable stamped eigen tests (`#429 <https://github.com/ros2/geometry2/issues/429>`_)
* Deprecate tf2_eigen.h (`#413 <https://github.com/ros2/geometry2/issues/413>`_)
* Contributors: Bjar Ne, Chris Lalancette

0.17.1 (2021-04-06)
-------------------

0.17.0 (2021-03-19)
-------------------
* Fix linter errors (`#385 <https://github.com/ros2/geometry2/issues/385>`_)
* Fix up the style in tf2_eigen. (`#378 <https://github.com/ros2/geometry2/issues/378>`_)
* Fix doTransform with Eigen Quaternion (`#369 <https://github.com/ros2/geometry2/issues/369>`_)
* Contributors: Audrow Nash, Bjar Ne, Chris Lalancette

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
* Added doxyfiles and sphinx Makefiles (`#257 <https://github.com/ros2/geometry2/issues/257>`_)
* Contributors: Alejandro Hernández Cordero

0.12.4 (2019-11-19)
-------------------

0.12.3 (2019-11-18)
-------------------

0.12.2 (2019-11-18)
-------------------

0.12.1 (2019-10-23)
-------------------

0.12.0 (2019-09-26)
-------------------
* Adds toMsg & fromMsg for Eigen Vector3
* Adds additional conversions for tf2, KDL, Eigen
* Use eigen3_cmake_module (`#144 <https://github.com/ros2/geometry2/issues/144>`_)
* Contributors: Ian McMahon, Shane Loretz

0.11.3 (2019-05-24)
-------------------

0.11.2 (2019-05-20)
-------------------
* Port tf2_kdl (`#90 <https://github.com/ros2/geometry2/issues/90>`_)
  * tf2_eigen, leftover from the cherry-pick
  While cherry-picking changes to get isometry3d in
  * Update tf2_eigen, add toMsg2
  Convert a Eigen::Vector3d type to a geometry_msgs::msg::Vector3
  while avoiding overloading issues with previous definitions
  * Default to C++14
  * Define _USE_MATH_DEFINES so Windows gets M_PI symbol.
* Contributors: Víctor Mayoral Vilches

0.11.1 (2019-05-09)
-------------------
* also export Eigen3 include directories (`#102 <https://github.com/ros2/geometry2/issues/102>`_)
* Contributors: Marcus Scheunemann

0.11.0 (2019-04-14)
-------------------
* Updated to use ament_target_dependencies where possible. (`#98 <https://github.com/ros2/geometry2/issues/98>`_)
* Contributors: ivanpauno

0.10.1 (2018-12-06)
-------------------

0.10.0 (2018-11-22)
-------------------

0.5.15 (2017-01-24)
-------------------
* fixup `#186 <https://github.com/ros/geometry2/issues/186>`_: inline template specializations (`#200 <https://github.com/ros/geometry2/issues/200>`_)
* Contributors: Robert Haschke

0.5.14 (2017-01-16)
-------------------
* Add tf2_eigen conversions for Pose and Point (not stamped) (`#186 <https://github.com/ros/geometry2/issues/186>`_)
  * tf2_eigen: added conversions for Point msg type (not timestamped) to Eigen::Vector3d
  * tf2_eigen: added conversions for Pose msg type (not timestamped) to Eigen::Affine3d
  * tf2_eigen: new functions are inline now
  * tf2_eigen test compiling again
  * tf2_eigen: added tests for Affine3d and Vector3d conversion
  * tf2_eigen: added redefinitions of non-stamped conversion function to make usage in tf2::convert() possible
  * tf2_eigen: reduced redundancy by reusing non-stamped conversion-functions in their stamped counterparts
  * tf2_eigen: added notes at doTransform-implementations which can not work with tf2_ros::BufferInterface::transform
  * tf2_eigen: fixed typos
* Don't export local include dirs (`#180 <https://github.com/ros/geometry2/issues/180>`_)
* Improve documentation.
* Contributors: Jackie Kay, Jochen Sprickerhof, cwecht

0.5.13 (2016-03-04)
-------------------
* Added missing inline
* Added unit test
  - Testing conversion to msg forward/backward
* Added eigenTotransform function
* Contributors: Davide Tateo, boris-il-forte

0.5.12 (2015-08-05)
-------------------

0.5.11 (2015-04-22)
-------------------

0.5.10 (2015-04-21)
-------------------
* fixing CMakeLists.txt from `#97 <https://github.com/ros/geometry_experimental/issues/97>`_
* create tf2_eigen.
* Contributors: Tully Foote, koji
