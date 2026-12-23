^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.45.13 (2026-12-23)
--------------------
* Remove ADD_LINTER_TESTS from generated-code lint on interface packages (`#1003 <https://github.com/ros2/geometry2/issues/1003>`_) (`#1060 <https://github.com/ros2/geometry2/issues/1060>`_)
  rosidl_generate_interfaces(... ADD_LINTER_TESTS) makes the generator
  lint its own generated C/C++/Python message bindings (cpplint,
  cppcheck, uncrustify, mypy) as part of every colcon test run of this
  package. That check belongs to the generator test suite
  (ros2/rosidl rosidl_generator_tests), which exists to catch style
  regressions in the generator itself - it is not actionable from an
  interface package, since any failure here is a rosidl bug, not
  something this package can fix.
  On CI dashboards this shows up as a large, mostly-fixed chunk of test
  wall-clock time spent relinting generated code on every build,
  disproportionately so on Windows where each lint invocation is a
  separate subprocess spawn. See
  https://github.com/mjcarroll/ros-project-management/issues/19 for the
  measurements.
  (cherry picked from commit 589b027998f5920aa241a4d5ef5edb5da2eb1bc3)
* Contributors: Michael Carroll

0.45.12 (2026-12-08)
--------------------

0.45.11 (2026-12-07)
--------------------

0.45.10 (2026-09-15)
--------------------

0.45.9 (2026-07-28)
-------------------

0.45.8 (2026-07-14)
-------------------

0.45.7 (2026-04-09)
-------------------
* fix typos (`#921 <https://github.com/ros2/geometry2/issues/921>`_)
* Contributors: Auguste Lalande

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

0.45.1 (2025-10-17)
-------------------

0.45.0 (2025-08-27)
-------------------

0.44.0 (2025-07-29)
-------------------

0.43.1 (2025-07-18)
-------------------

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

0.35.1 (2024-01-24)
-------------------

0.35.0 (2023-12-26)
-------------------

0.34.0 (2023-11-06)
-------------------

0.33.2 (2023-10-04)
-------------------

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
* Update geometry2 to C++17 (`#584 <https://github.com/ros2/geometry2/issues/584>`_)
* Contributors: Chris Lalancette

0.29.0 (2022-11-21)
-------------------
* Update maintainers (`#560 <https://github.com/ros2/geometry2/issues/560>`_)
* Contributors: Audrow Nash

0.28.0 (2022-11-02)
-------------------

0.27.0 (2022-09-13)
-------------------
* Remove action_msgs dependency (`#547 <https://github.com/ros2/geometry2/issues/547>`_)
* Contributors: Jacob Perron

0.26.2 (2022-08-15)
-------------------

0.26.1 (2022-06-24)
-------------------

0.26.0 (2022-04-29)
-------------------

0.25.0 (2022-04-05)
-------------------

0.24.0 (2022-03-31)
-------------------

0.23.0 (2022-03-28)
-------------------

0.22.0 (2022-03-01)
-------------------

0.21.0 (2022-01-14)
-------------------

0.20.0 (2021-12-17)
-------------------

0.19.0 (2021-10-15)
-------------------

0.18.0 (2021-06-01)
-------------------
* Remove dead file from tf2_msgs (`#415 <https://github.com/ros2/geometry2/issues/415>`_)
* Contributors: Chris Lalancette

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
* Added linter test to tf2_msgs (`#209 <https://github.com/ros2/geometry2/issues/209>`_)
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

0.11.3 (2019-05-24)
-------------------

0.11.2 (2019-05-20)
-------------------

0.11.1 (2019-05-09)
-------------------
* Tf2_msgs including actions (`#109 <https://github.com/ros2/geometry2/issues/109>`_)
* Contributors: Alejandro Hernández Cordero

0.11.0 (2019-04-14)
-------------------

0.10.1 (2018-12-06)
-------------------

0.10.0 (2018-11-22)
-------------------
* use add_compile_options instead of setting only cxx flags
* Contributors: Mikael Arguedas

0.5.15 (2017-01-24)
-------------------

0.5.14 (2017-01-16)
-------------------

0.5.13 (2016-03-04)
-------------------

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
* remove useless Makefile files
* Contributors: Vincent Rabaud

0.5.7 (2014-12-23)
------------------

0.5.6 (2014-09-18)
------------------

0.5.5 (2014-06-23)
------------------

0.5.4 (2014-05-07)
------------------

0.5.3 (2014-02-21)
------------------

0.5.2 (2014-02-20)
------------------

0.5.1 (2014-02-14)
------------------

0.5.0 (2014-02-14)
------------------

0.4.10 (2013-12-26)
-------------------

0.4.9 (2013-11-06)
------------------

0.4.8 (2013-11-06)
------------------

0.4.7 (2013-08-28)
------------------

0.4.6 (2013-08-28)
------------------

0.4.5 (2013-07-11)
------------------

0.4.4 (2013-07-09)
------------------

0.4.3 (2013-07-05)
------------------

0.4.2 (2013-07-05)
------------------

0.4.1 (2013-07-05)
------------------

0.4.0 (2013-06-27)
------------------
* Restoring test packages and bullet packages.
  reverting 3570e8c42f9b394ecbfd9db076b920b41300ad55 to get back more of the packages previously implemented
  reverting 04cf29d1b58c660fdc999ab83563a5d4b76ab331 to fix `#7 <https://github.com/ros/geometry_experimental/issues/7>`_

0.3.6 (2013-03-03)
------------------

0.3.5 (2013-02-15 14:46)
------------------------
* 0.3.4 -> 0.3.5

0.3.4 (2013-02-15 13:14)
------------------------
* 0.3.3 -> 0.3.4

0.3.3 (2013-02-15 11:30)
------------------------
* 0.3.2 -> 0.3.3

0.3.2 (2013-02-15 00:42)
------------------------
* 0.3.1 -> 0.3.2

0.3.1 (2013-02-14)
------------------
* 0.3.0 -> 0.3.1

0.3.0 (2013-02-13)
------------------
* switching to version 0.3.0
* removing packages with missing deps
* adding include folder
* adding tf2_msgs/srv/FrameGraph.srv
* catkin fixes
* catkinizing geometry-experimental
* catkinizing tf2_msgs
* Adding ROS service interface to cpp Buffer
* fix tf messages dependency and name
* add python transform listener
* Compiling version of the buffer server
* Compiling version of the buffer client
* Adding a message that encapsulates errors that can be returned by tf
* A fully specified version of the LookupTransform.action
* Commiting so I can merge
* Adding action for LookupTransform
* Updating CMake to call genaction
* Moving tfMessage to TFMessage to adhere to naming conventions
* Copying tfMessage from tf to new tf2_msgs package
* Creating a package for new tf messages
