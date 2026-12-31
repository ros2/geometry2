^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_ros_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.48.1 (2026-12-31)
-------------------

0.48.0 (2026-12-23)
-------------------
* Split tf2_kdl and Port Python Functionality (`#665 <https://github.com/ros2/geometry2/issues/665>`_)
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Keep TF flowing when a node with spin_thread is spun elsewhere (`#1057 <https://github.com/ros2/geometry2/issues/1057>`_)
  With spin_thread=True the Python listeners put the caller's node into
  their own executor. A node can only be in one executor, so spinning it
  anywhere else, even a single spin_once, stopped TF updates for good.
  Make the subscriptions on an internal node instead. The thread still
  spins the caller's node, as before, until it is added elsewhere.
* Copy the transforms the Python StaticTransformBroadcaster latches (`#1041 <https://github.com/ros2/geometry2/issues/1041>`_)
  sendTransform() kept the caller's TransformStamped objects in
  net_message. A caller that reused one message for the next frame
  (change child_frame_id and values, send again) also changed the frame
  already stored: the new frame matched the stored object itself and
  replaced it, so the latched /tf_static message lost the first frame,
  and late subscribers never received it. Store a copy of each
  transform, as the C++ broadcaster does.
* Contributors: Lucas Wendland, Michael Carroll, Rahul Seervi

0.47.0 (2026-12-09)
-------------------
* Spin the listeners' dedicated thread in the node's context (`#1012 <https://github.com/ros2/geometry2/issues/1012>`_)
  TransformListener and StaticTransformListener built their spin_thread
  executor on the default context. For a node created in its own context
  this either raised "Context must be initialized" (default context not
  initialized) or left the thread spinning after the node's context was
  shut down. Build the executor on the node's context instead.
* Exit StaticTransformListener's spin thread cleanly on shutdown (`#1011 <https://github.com/ros2/geometry2/issues/1011>`_)
  With spin_thread=True, the dedicated thread did not catch the
  ExternalShutdownException that executor.spin() raises when the context
  is shut down, so every rclpy.shutdown() (for example on Ctrl-C) printed
  a traceback from that thread and skipped remove_node(). Catch it as
  TransformListener already does.
* Contributors: Rahul Seervi

0.46.5 (2026-10-23)
-------------------

0.46.4 (2026-09-15)
-------------------
* Enable RMW isolation for single process tests (`#983 <https://github.com/ros2/geometry2/issues/983>`_)
* Contributors: yadunund

0.46.3 (2026-07-28)
-------------------

0.46.2 (2026-07-14)
-------------------

0.46.1 (2026-06-29)
-------------------

0.46.0 (2026-05-07)
-------------------
* tf2_ros_py: Make node parameter optional in TransformListener (`#935 <https://github.com/ros2/geometry2/issues/935>`_)
* tf2_ros_py: Ignore ExternalShutdownException in background thread (`#930 <https://github.com/ros2/geometry2/issues/930>`_)
* Contributors: Martin Pecka

0.45.7 (2026-04-09)
-------------------
* fix typos (`#921 <https://github.com/ros2/geometry2/issues/921>`_)
* flake8 fixes (`#919 <https://github.com/ros2/geometry2/issues/919>`_)
* prevent AttributeError when static_only=true (`#906 <https://github.com/ros2/geometry2/issues/906>`_)
* fixed typoe in buffer.py (`#905 <https://github.com/ros2/geometry2/issues/905>`_)
* Increase robustness of listener and broadcaster test (`#894 <https://github.com/ros2/geometry2/issues/894>`_)
* Contributors: Alejandro Hernández Cordero, Auguste Lalande, Michael Carlstrom, Michael Carroll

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
* Disable TAGFILES in rosdoc2 to separate namespace tf2 documentation into packages (`#856 <https://github.com/ros2/geometry2/issues/856>`_)
* Contributors: R Kent James

0.45.2 (2025-11-07)
-------------------
* Cleanup TF2 dependencies (`#843 <https://github.com/ros2/geometry2/issues/843>`_)
* Contributors: Chris Lalancette

0.45.1 (2025-10-17)
-------------------

0.45.0 (2025-08-27)
-------------------
* Fixed inconsistency of C++ and Python implementations of StaticTransformPublisher (`#820 <https://github.com/ros2/geometry2/issues/820>`_)
* Contributors: Dominik

0.44.0 (2025-07-29)
-------------------

0.43.1 (2025-07-18)
-------------------
* Fix deprecation warning (`#804 <https://github.com/ros2/geometry2/issues/804>`_)
* Contributors: mosfet80

0.43.0 (2025-07-01)
-------------------

0.42.2 (2025-06-19)
-------------------

0.42.1 (2025-05-14)
-------------------
* Remove deprecation warnings (`#790 <https://github.com/ros2/geometry2/issues/790>`_)
* Contributors: Alejandro Hernández Cordero

0.42.0 (2025-04-25)
-------------------

0.41.0 (2025-04-25)
-------------------
* Fix external docs mappings (`#757 <https://github.com/ros2/geometry2/issues/757>`_)
* Contributors: Emmanuel

0.40.1 (2025-01-15)
-------------------

0.40.0 (2024-12-20)
-------------------
* Add in the linters for tf2_ros_py. (`#740 <https://github.com/ros2/geometry2/issues/740>`_)
* Contributors: Chris Lalancette

0.39.3 (2024-11-25)
-------------------

0.39.2 (2024-11-20)
-------------------
* Adding StaticTransformListener in Python (`#719 <https://github.com/ros2/geometry2/issues/719>`_)
* Add in test_xmllint for geometry2 python packages. (`#725 <https://github.com/ros2/geometry2/issues/725>`_)
* Contributors: Chris Lalancette, Lucas Wendland

0.39.1 (2024-10-15)
-------------------
* Add configurable TF topics (`#709 <https://github.com/ros2/geometry2//issues/709>`_)
* Fix the time_jump_callback signature. (`#711 <https://github.com/ros2/geometry2//issues/711>`_)
* Contributors: Chris Lalancette, Ryan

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
* Transform Data Callback Python (`#664 <https://github.com/ros2/geometry2/issues/664>`_)
* Contributors: Lucas Wendland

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
* Make sure to cache transforms in tf2_ros_py. (`#634 <https://github.com/ros2/geometry2/issues/634>`_)
* Contributors: Chris Lalancette

0.33.2 (2023-10-04)
-------------------

0.33.1 (2023-09-07)
-------------------
* Remove 'efficient copy' prints (`#625 <https://github.com/ros2/geometry2/issues/625>`_)
* Contributors: Matthijs van der Burgh

0.33.0 (2023-08-21)
-------------------

0.32.2 (2023-07-11)
-------------------
* Add time jump callback (`#608 <https://github.com/ros2/geometry2/issues/608>`_)
* Contributors: Erich L Foster

0.32.1 (2023-05-11)
-------------------

0.32.0 (2023-04-27)
-------------------

0.31.2 (2023-04-13)
-------------------

0.31.1 (2023-04-12)
-------------------
* Update sys.path with wokring directory (`#594 <https://github.com/ros2/geometry2/issues/594>`_)
* Contributors: Yadu

0.31.0 (2023-04-11)
-------------------
* Enable document generation using rosdoc2 for ament_python pkgs (`#587 <https://github.com/ros2/geometry2/issues/587>`_)
* Contributors: Yadu

0.30.0 (2023-02-14)
-------------------

0.29.0 (2022-11-21)
-------------------
* Update maintainers (`#560 <https://github.com/ros2/geometry2/issues/560>`_)
* Use pytest rather than unittest to enable repeat (`#558 <https://github.com/ros2/geometry2/issues/558>`_)
* Contributors: Audrow Nash, Michael Carroll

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

0.24.0 (2022-03-31)
-------------------

0.23.0 (2022-03-28)
-------------------
* Drop PyKDL dependency in tf2_geometry_msgs (`#509 <https://github.com/ros2/geometry2/issues/509>`_)
* Contributors: Florian Vahl

0.22.0 (2022-03-01)
-------------------
* Add in one more destroy call that was missed in testing. (`#504 <https://github.com/ros2/geometry2/issues/504>`_)
* Contributors: Chris Lalancette

0.21.0 (2022-01-14)
-------------------
* Be much more careful about cleanup in the tf2_ros_py tests. (`#499 <https://github.com/ros2/geometry2/issues/499>`_)
* Use the correct type for BufferClient timeout_padding. (`#498 <https://github.com/ros2/geometry2/issues/498>`_)
  It should be a duration, not a float.
* Contributors: Chris Lalancette

0.20.0 (2021-12-17)
-------------------
* Update maintainers to Alejandro Hernandez Cordero and Chris Lalancette (`#481 <https://github.com/ros2/geometry2/issues/481>`_)
* Contributors: Audrow Nash

0.19.0 (2021-10-15)
-------------------
* Fix buffer_client.py using default timeout_padding (`#437 <https://github.com/ros2/geometry2/issues/437>`_)
* Contributors: Carlos Andrés Álvarez Restrepo

0.18.0 (2021-06-01)
-------------------
* Use underscores instead of dashes in setup.cfg. (`#403 <https://github.com/ros2/geometry2/issues/403>`_)
* Contributors: Chris Lalancette

0.17.1 (2021-04-06)
-------------------

0.17.0 (2021-03-19)
-------------------
* Use global namespace for TransformListener topics (`#390 <https://github.com/ros2/geometry2/issues/390>`_)
* Fix indentation of a comment in buffer.py (`#371 <https://github.com/ros2/geometry2/issues/371>`_)
* Contributors: Chris Lalancette, Jacob Perron

0.16.0 (2021-01-25)
-------------------

0.15.1 (2020-12-08)
-------------------

0.15.0 (2020-11-02)
-------------------
* Update rclpy.Rate TODO with url to issue (`#324 <https://github.com/ros2/geometry2/issues/324>`_)
* Update maintainers of the ros2/geometry2 fork. (`#328 <https://github.com/ros2/geometry2/issues/328>`_)
* Contributors: Chris Lalancette, surfertas

0.14.1 (2020-09-21)
-------------------
* Add deprecation warnings to lookup_transform to handle the passing of the incorrect Time object. (`#319 <https://github.com/ros2/geometry2/issues/319>`_)
* change signature to show true arguments (`#321 <https://github.com/ros2/geometry2/issues/321>`_)
* Handle when None passed to qos argument in the constructor of TransformBroadcaster. (`#320 <https://github.com/ros2/geometry2/issues/320>`_)
* Add type hints to tf2_ros_py code(`#275 <https://github.com/ros2/geometry2/issues/275>`_) (`#315 <https://github.com/ros2/geometry2/issues/315>`_)
* Contributors: surfertas

0.14.0 (2020-08-14)
-------------------
* Clear callbacks_to_remove variable after removing (`#303 <https://github.com/ros2/geometry2/issues/303>`_)
* Fix cache_time None check in buffer.py (`#297 <https://github.com/ros2/geometry2/issues/297>`_)
* Split tf2_ros in tf2_ros and tf2_ros_py (`#210 <https://github.com/ros2/geometry2/issues/210>`_)
* Contributors: Alejandro Hernández Cordero, Matthijs den Toom, ScottMcMichael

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

0.12.4 (2019-11-19)
-------------------

0.12.3 (2019-11-18 16:39)
-------------------------

0.12.2 (2019-11-18 22:25)
-------------------------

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

0.11.0 (2019-04-14)
-------------------

0.10.1 (2018-12-06)
-------------------

0.10.0 (2018-11-22 14:27)
-------------------------

0.9.2 (2018-11-22 13:46)
------------------------

0.9.1 (2018-06-27 15:46)
------------------------

0.9.0 (2018-06-27 10:07)
------------------------

0.8.0 (2017-12-08)
------------------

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

0.5.1 (2014-02-14 14:57)
------------------------

0.5.0 (2014-02-14 13:36)
------------------------

0.4.10 (2013-12-26)
-------------------

0.4.9 (2013-11-06 16:21)
------------------------

0.4.8 (2013-11-06 14:32)
------------------------

0.4.7 (2013-08-28 18:21)
------------------------

0.4.6 (2013-08-28 01:06)
------------------------

0.4.5 (2013-07-11)
------------------

0.4.4 (2013-07-09)
------------------

0.4.3 (2013-07-05 19:14)
------------------------

0.4.2 (2013-07-05 19:09)
------------------------

0.4.1 (2013-07-05 11:22)
------------------------

0.4.0 (2013-06-27)
------------------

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
