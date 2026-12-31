^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package test_tf2
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.48.1 (2026-12-31)
-------------------

0.48.0 (2026-12-23)
-------------------
* Split tf2_kdl and Port Python Functionality (`#665 <https://github.com/ros2/geometry2/issues/665>`_)
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix numerical precision issues in quaternion to RPY conversion (`#811 <https://github.com/ros2/geometry2/issues/811>`_)
  * Fix numerical precision issues in quaternion to RPY conversion
  Addresses numerical precision errors that occur during quaternion-to-matrix
  conversion, particularly near gimbal lock singularities. When matrix elements
  contain small numerical errors (around 1e-12), the atan2 function can return
  incorrect angles, such as 45° instead of 0° for roll values.
  Changes:
  - Add epsilon thresholding (1e-10) to matrix elements before RPY computation
  - Improve singularity detection to handle near-singular cases
  - Add safety checks to prevent division by near-zero cosine values
  - Protect atan2 calls when both arguments are very small
  - Apply fixes to both Matrix3x3::getEulerYPR() and tf2::impl utilities
  - Update .gitignore with comprehensive build and temporary file patterns
  This resolves issues where tf2_echo and other tf2 tools would report
  incorrect RPY angles due to floating-point precision limitations.
  * Adjust numerical precision threshold to prevent test failures
  Changes the epsilon threshold from 1e-10 to 1e-8 to be more conservative
  and avoid interfering with legitimate small values in normal quaternion
  conversions. The 1e-8 threshold still effectively catches the numerical
  precision errors that cause incorrect RPY results while ensuring existing
  tests continue to pass.
  Analysis showed that quaternion-to-matrix conversion preserves error
  magnitude, so a threshold of 1e-8 provides adequate safety margin above
  typical floating-point precision errors without affecting normal operations.
  * Fix code style issues in utils.hpp
  - Reorder headers to follow cpplint convention (C++ system headers first)
  - Remove trailing whitespace from empty lines
  - Addresses cpplint and uncrustify test failures
  * Delete .gitignore
  * Add tests for gimbal lock scenarios and improve numerical stability in quaternion computations
  * Create .gitignore
  * Update .gitignore
  * Restored gitignore
  * Compute Euler angles without a gimbal-lock threshold
  Replace the epsilon thresholding with a formulation that needs no
  threshold.
  Matrix3x3::getEulerYPR() computed the combined roll/yaw angle at gimbal
  lock from m_el[2].y() and m_el[2].z(), which are cos(pitch) times
  sin/cos(roll) and so are 0 there; atan2 of the rounding noise gave an
  arbitrary angle (`#796 <https://github.com/ros2/geometry2/issues/796>`_).  Any threshold on |m_el[2].x()| trades error
  inside the band against amplified rounding noise outside it, and the
  right value depends on how noisy the input is.
  Instead, take yaw from the first column and pitch from
  atan2(-m20, hypot(m00, m10)), which is accurate at every pitch, and
  then derive roll from the chosen yaw: row 1 of Rz(-yaw) * R is
  (0, cos(roll), -sin(roll)) for any yaw.  At gimbal lock yaw is
  arbitrary, but roll absorbs it, so the angles always reproduce the
  rotation.  When the first column is exactly (0, 0, +-1), yaw is 0.
  tf2::impl::getEulerYPR() and getYaw() returned a pitch of +-pi/4 at
  gimbal lock and a yaw off by pi, and treated everything within 0.26
  degrees of +-90 degrees pitch as gimbal lock.  Use the same formulation,
  written in terms of the quaternion, so that they now match
  Matrix3x3::getEulerYPR(), and getYaw() matches the yaw of getEulerYPR().
  Test both implementations, and both Matrix3x3 solutions, by rebuilding
  the rotation from the returned angles over a sweep of roll and yaw at
  and near +-90 degrees pitch, with rounding noise added to the matrix,
  and with the quaternions from `#796 <https://github.com/ros2/geometry2/issues/796>`_.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  * Report yaw = 0 near gimbal lock
  At gimbal lock only the combination of yaw and roll is determined, and
  the yaw taken from the first column is rounding noise, so the same
  rotation could give different angles depending on how its matrix or
  quaternion was computed.
  Report yaw = 0, with roll carrying the combined angle, whenever
  cos(pitch) is below 1e-9.  Roll is still derived from the chosen yaw, so
  this changes the rotation by at most twice the tolerance; the tolerance
  only decides how much rounding error still gives the same angles.  Use
  the same rule in Matrix3x3::getEulerYPR(), tf2::impl::getEulerYPR() and
  getYaw(), so that they keep agreeing.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  ---------
  Co-authored-by: Roman Wu <me@romanwu.com>
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Join the spin thread via RAII in test_buffer_client (`#1045 <https://github.com/ros2/geometry2/issues/1045>`_)
  A failed ASSERT returned before spin_thread.join(), so the test died with SIGABRT instead of failing normally. Share ExecutorSpinner with test_static_publisher.
* Contributors: Lucas Wendland, Michael Carroll, Roman Wu

0.47.0 (2026-12-09)
-------------------
* Look up the transform atomically when a transformable request is ready (`#1034 <https://github.com/ros2/geometry2/issues/1034>`_)
  BufferCore decided that a transformable request was ready with
  canTransformInternal(), and tf2_ros::Buffer::waitForTransform then
  fetched the transform with a separate lookupTransform() call.  Each call
  took frame_mutex\_ independently, so the buffer could be cleared in
  between (e.g. on a time jump backwards).  The lookup would then throw,
  either out of waitForTransform() or, for a request that became ready
  later, out of setTransform() on the listener thread, leaving the future
  unsatisfied.
  BufferCore now performs the lookup itself while holding frame_mutex\_, so
  availability and the delivered transform always come from the same state
  of the buffer.  The separate short frame_mutex\_ holds around
  lookupFrameNumber() and getLatestCommonTime() in
  testTransformableRequests() and addTransformableRequest() are folded
  into that hold.  In testTransformableRequests() the lock is taken once
  per request rather than across the whole loop, so that other users of
  the buffer are not blocked for the duration of the loop when many
  requests are pending.  Within that hold, the cheaper canTransform walk
  runs first and the full lookup only runs once it passes, since most
  pending requests are not ready on any given update.
  To deliver the transform, the transformable request API, which is only
  meant for tf2_ros::Buffer, is reworked:
  * TransformableCallback now receives a TransformableRequestResult holding
  whether the transform is available, the transform itself, and why it
  will never be available otherwise.
  * addTransformableRequest() returns either the handle of the queued
  request, or the result if it could be decided immediately.  This
  replaces the 0 and 0xffffffffffffffff sentinel handles.
  * The tf2::TransformableResult enum is removed.
  * addTransformableRequest(), cancelTransformableRequest() and their types
  are now protected, since they were already documented as internal use
  only.  The tests access them through small subclasses.
  tf2_ros::Buffer::waitForTransform uses the delivered transform and no
  longer calls lookupTransform() itself.  When a request can never be
  satisfied because it is older than the cache allows, its LookupException
  now says why, rather than only naming the frames.  The handle stored in
  TransformStampedFuture for requests decided immediately is unchanged.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Remove unused ROS 1 launch files (`#1018 <https://github.com/ros2/geometry2/issues/1018>`_)
* Join the spin thread via RAII in test_static_publisher (`#1015 <https://github.com/ros2/geometry2/issues/1015>`_)
  A failed ASSERT returned before spin_thread.join(), so the joinable std::thread destructor called std::terminate and the test died with SIGABRT instead of failing normally.
* Wait for static transforms instead of sleeping in test_static_publisher. (`#1006 <https://github.com/ros2/geometry2/issues/1006>`_)
  multiple_parent_test slept for a fixed 200 ms after sending a static
  transform and then asserted that the listener had received it.  On a
  loaded machine discovery between the new publisher and the listener can
  take longer than that, which made the test flaky.
  Replace the fixed sleeps, and the hand-rolled MAX_ATTEMPTS polling loops
  at the start of each test, with a waitForTransform() helper that polls
  every 10 ms until the transform is available or a 5 second deadline
  passes.
  Co-authored-by: Claude Fable 5.1 <noreply@anthropic.com>
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Michael Carroll

0.46.5 (2026-10-23)
-------------------

0.46.4 (2026-09-15)
-------------------
* granular rclcpp/rclcpp.hpp and include what you use (`#984 <https://github.com/ros2/geometry2/issues/984>`_)
* Enable RMW isolation for single process tests (`#983 <https://github.com/ros2/geometry2/issues/983>`_)
* Contributors: Alejandro Hernández Cordero, yadunund

0.46.3 (2026-07-28)
-------------------
* Removed redundant header in tf2_eigen (`#964 <https://github.com/ros2/geometry2/issues/964>`_)
* Run RMW tests in isolation (`#960 <https://github.com/ros2/geometry2/issues/960>`_)
* Contributors: Alejandro Hernández Cordero, yadunund

0.46.2 (2026-07-14)
-------------------
* use C++ 20 in default. (`#953 <https://github.com/ros2/geometry2/issues/953>`_)
* Contributors: Tomoya Fujita

0.46.1 (2026-06-29)
-------------------
* Optimize header includes (`#952 <https://github.com/ros2/geometry2/issues/952>`_)
* Contributors: Alejandro Hernández Cordero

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

0.45.3 (2025-11-24)
-------------------

0.45.2 (2025-11-07)
-------------------

0.45.1 (2025-10-17)
-------------------

0.45.0 (2025-08-27)
-------------------
* Adding NodeInterfaces API Design (`#714 <https://github.com/ros2/geometry2/issues/714>`_)
* Contributors: Lucas Wendland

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
* Add `rclcpp::shutdown` (`#762 <https://github.com/ros2/geometry2/issues/762>`_)
* Contributors: Yuyuan Yuan, mosfet80

0.40.1 (2025-01-15)
-------------------
* Remove many extra conversions from Matrix3x3 to Quaternion (`#741 <https://github.com/ros2/geometry2/issues/741>`_)
  Co-authored-by: jmachowinski <jmachowinski@users.noreply.github.com>
  Co-authored-by: Katherine Scott <katherineAScott@gmail.com>
* Contributors: kyle-basis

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
* Switch to using a context manager for the python examples. (`#700 <https://github.com/ros2/geometry2/issues/700>`_)
  That way we can be sure to always clean up, but use less
  code doing so.
* Contributors: Chris Lalancette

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
* Compile fix for upcomming changes to rclcpp::Executor (`#668 <https://github.com/ros2/geometry2/issues/668>`_)
* Contributors: jmachowinski

0.36.1 (2024-03-28)
-------------------
* Adding addition BUILD_TESTING requirement (`#660 <https://github.com/ros2/geometry2/issues/660>`_)
* Contributors: Lucas Wendland

0.36.0 (2024-02-07)
-------------------
* normalize quaternions on tf2_eigen (`#644 <https://github.com/ros2/geometry2/issues/644>`_)
* Contributors: Paul Gesel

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
* Fix more instances of Eigen problems on RHEL. (`#515 <https://github.com/ros2/geometry2/issues/515>`_)
* Install includes to include/${PROJECT_NAME} and use modern CMake (`#493 <https://github.com/ros2/geometry2/issues/493>`_)
* Contributors: Chris Lalancette, Shane Loretz

0.24.0 (2022-03-31)
-------------------

0.23.0 (2022-03-28)
-------------------
* Fix precision loss from using rclcpp::Time::seconds() (`#511 <https://github.com/ros2/geometry2/issues/511>`_)
* Contributors: Kenji Brameld

0.22.0 (2022-03-01)
-------------------

0.21.0 (2022-01-14)
-------------------

0.20.0 (2021-12-17)
-------------------

0.19.0 (2021-10-15)
-------------------
* More Intuitive CLI for Static Transform Publisher (`#392 <https://github.com/ros2/geometry2/issues/392>`_)
* Contributors: Hunter L. Allen

0.18.0 (2021-06-01)
-------------------
* Conversion tests for toMsg() (`#423 <https://github.com/ros2/geometry2/issues/423>`_)
* Deprecate tf2_geometry_msgs.h (`#418 <https://github.com/ros2/geometry2/issues/418>`_)
* Deprecate tf2_kdl.h (`#414 <https://github.com/ros2/geometry2/issues/414>`_)
* Deprecate tf2_bullet.h (`#412 <https://github.com/ros2/geometry2/issues/412>`_)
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
* Fix a TOCTTOU race in tf2. (`#307 <https://github.com/ros2/geometry2/issues/307>`_)
* Fixed memory leak in Buffer::waitForTransform (`#281 <https://github.com/ros2/geometry2/issues/281>`_)
* relax test timings to pass with Connext (`#304 <https://github.com/ros2/geometry2/issues/304>`_)
* Explicitly initialize instances of tf2::Duration (`#291 <https://github.com/ros2/geometry2/issues/291>`_)
* Generate callbacks after updating message\_ (`#274 <https://github.com/ros2/geometry2/issues/274>`_)
* fix test_static_publisher in macos (`#284 <https://github.com/ros2/geometry2/issues/284>`_)
* Fix up the dependencies in test_tf2. (`#277 <https://github.com/ros2/geometry2/issues/277>`_)
* Split tf2_ros in tf2_ros and tf2_ros_py (`#210 <https://github.com/ros2/geometry2/issues/210>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Dirk Thomas, Martin Ganeff, Michael Carroll, ymd-stella

0.13.4 (2020-06-03)
-------------------

0.13.3 (2020-05-26)
-------------------

0.13.2 (2020-05-18)
-------------------
* Fix deprecation warnings from launch (`#264 <https://github.com/ros2/geometry2/issues/264>`_)
* Contributors: Chris Lalancette

0.13.1 (2020-05-08)
-------------------

0.13.0 (2020-04-30)
-------------------
* Replace deprecated launch_ros usage (`#250 <https://github.com/ros2/geometry2/issues/250>`_)
* Remote ready_fn from launch_testing tests (`#243 <https://github.com/ros2/geometry2/issues/243>`_)
* [test_tf2] Call project() and ament_package() if not building tests (`#233 <https://github.com/ros2/geometry2/issues/233>`_)
* Porting test_tf2  (`#203 <https://github.com/ros2/geometry2/issues/203>`_)
* Contributors: Alejandro Hernández Cordero, Jacob Perron, Peter Baughman

0.5.15 (2017-01-24)
-------------------

0.5.14 (2017-01-16)
-------------------
* Typos.
* Adds unit tests for TF loaded from parameter server.
  This tests both success (loading a valid TF into the param server) and
  failures (parameter does not exist, parameter contents are invalid).
* Code linting & reorganization
  - whitespace
  - indentation
  - re-organized code to remove duplications.
  whitespace & indentation changes only.
  simplified (de-duplicated) duplicate code.
  missing a duplicate variable.
  whitespace changes only.
* Contributors: Felix Duvallet

0.5.13 (2016-03-04)
-------------------
* Remove LGPL from license tags
  LGPL was erroneously included in 2a38724. As there are no files with it
  in the package.
* Contributors: Jochen Sprickerhof

0.5.12 (2015-08-05)
-------------------
* add utilities to get yaw, pitch, roll and identity transform
* provide more conversions between types
  The previous conversion always assumed that it was converting a
  non-message type to a non-message type. Now, one, both or none
  can be a message or a non-message.
* Contributors: Vincent Rabaud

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
* Removed AsyncSpinner workaround
* Contributors: Esteve Fernandez

0.5.4 (2014-05-07)
------------------
* Clean up warnings about autostart and add some assertions for coverage
* Contributors: Tully Foote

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
* fixing kdl linking for tests
* Contributors: Tully Foote

0.4.9 (2013-11-06)
------------------

0.4.8 (2013-11-06)
------------------
* Fixed static_transform_publisher duplicate check, added rostest.

0.4.7 (2013-08-28)
------------------

0.4.6 (2013-08-28)
------------------

0.4.5 (2013-07-11)
------------------
* fixing quaternion in unit test and adding a timeout on the waitForServer
* fixing usage string to show quaternions and using quaternions in the test app
* removing redundant declaration
* disabling whole cmake invocation in test_tf2 when not CATKIN_ENABLE_TESTING

0.4.4 (2013-07-09)
------------------

0.4.3 (2013-07-05)
------------------

0.4.2 (2013-07-05)
------------------

0.4.1 (2013-07-05)
------------------
* fixing test target dependencies
* fixing colliding target names between geometry and geometry_experimental
* stripping tf2_ros dependency from tf2_bullet.  Test was moved to test_tf2

0.4.0 (2013-06-27)
------------------
* splitting rospy dependency into tf2_py so tf2 is pure c++ library.
* switching to console_bridge from rosconsole
* moving convert methods back into tf2 because it does not have any ros dependencies beyond ros::Time which is already a dependency of tf2
* Cleaning up unnecessary dependency on roscpp
* converting contents of tf2_ros to be properly namespaced in the tf2_ros namespace
* Cleaning up packaging of tf2 including:
  removing unused nodehandle
  fixing overmatch on search and replace
  cleaning up a few dependencies and linking
  removing old backup of package.xml
  making diff minimally different from tf version of library
* Restoring test packages and bullet packages.
  reverting 3570e8c42f9b394ecbfd9db076b920b41300ad55 to get back more of the packages previously implemented
  reverting 04cf29d1b58c660fdc999ab83563a5d4b76ab331 to fix `#7 <https://github.com/ros/geometry_experimental/issues/7>`_

0.3.6 (2013-03-03)
------------------

0.3.5 (2013-02-15 14:46)
------------------------

0.3.4 (2013-02-15 13:14)
------------------------

0.3.3 (2013-02-15 11:30)
------------------------

0.3.2 (2013-02-15 00:42)
------------------------

0.3.1 (2013-02-14)
------------------

0.3.0 (2013-02-13)
------------------
* removing packages with missing deps
* catkinizing geometry-experimental
* add boost linkage
* fixing test for header cleanup
* fixing usage of bullet for migration to native bullet
* Cleanup on test code, all tests pass
* cleanup on optimized tests, still failing
* Cleanup in compound transform test
* Adding more frames to compound transform case
* Compound transform test fails on optimized case after more frames added
* Compound transform test has more frames in it
* Cleanup of compount transform test
* Compound transform at root node test fails for optimized branch
* compount transform test, non-optimized
* time-varying tests with different time-steps for optimized case
* Time-varying test inserts data at different time-steps for non-optimized case
* Helix (time-varying) test works on optimized branch
* Adding more complicated case to helix test
* Adding helix test for time-varying transforms in non-optimized case
* Corrected ring45 values in buffer core test
* Corrected values of ring45 test for non-optimized case
* Ring 45 test running on non-optimized tf2 branch, from Tully's commit r880
* filling out ring test case which finds errors in the optimization
* Add option to use a callback queue in the message filter
* another out-the-back test
* move the message filter to tf2_ros
* fix warnings
* merge from tf_rework
* tf2::MessageFilter + tests.  Still need to change it around to pass in a callback queue, since we're being triggered directly from the tf2 buffer
* adding in y configuration test
* a little more realistic
* Don't add the request if the transform is already available.  Add some new tests
* working transformable callbacks with a simple (incomplete) test case
* cleaning up test setup
* check_v implemented and passing v test and multi tree test
* working toward multi configuration tests
* removing restructuring for it won't nest like I thought
* continuing restructuring and filling in test case setup
* restructuring before scaling
* Completely remove lookupLists().  canTransform() now uses the same walking code as lookupTransform().  Also fixed a bug in the static transform publisher test
* testing chaining in a ring
* test dataset generator
* more complicated test with interleaving static and dynamic frames passing
* static transform tested and working
* test in progress, need to unshelve changes.
* tests passing and all throw catches removed too\!
* move to tf2_ros completed. tests pass again
* merge tf2_cpp and tf2_py into tf2_ros
* merging and fixing broken unittest
* Got transform with types working in python
* A working first version of transforming and converting between different types
* removing unused datatypes
* removing include of old tf from tf2
* testing new argument validation and catching bug
* unit test of single link one to try to debug eitan's client bug
* working towards interpolation too
* A working version of a test case for the python buffer client
* merging
* adding else to catch uncovered cases, and changing time for easier use
* Adding a test for the python buffer client
* using permuter now and doing a,b,c to a,b,c, at three different times including 0
* Moving tf2_tests to test_tf2
* moving test to new package
* initial package created for testing tf2
