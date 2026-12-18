Tutorials
=========

All the examples use the tree from :doc:`getting_started`: a static transform from ``world`` to ``base_link`` and the ``dynamic_broadcaster`` example of ``examples_tf2_py``.
Start each command in its own terminal.

Reading the graph
-----------------

Each arrow goes from a parent frame to a child frame, and its label describes the transforms received for that child:

.. image:: images/frames.png
   :alt: TF tree with the labels of each transform.

Average rate
   Transforms per second received while ``view_frames`` was listening, for example ``30.2`` for the wheels.
   Static transforms show ``10000.0``: they are sent once and never expire, so there is no real rate.

Buffer length
   Seconds between the oldest and the most recent transform in the buffer.
   It is close to the listening time (5 s by default, ``--wait-time``), because ``view_frames`` only has what it received since it started.
   Static transforms show ``0.0``.

Most recent transform and Oldest transform
   The time stamps (in seconds, the ROS time of the messages) of the newest and the oldest transform received for this child.
   Static transforms show ``0.0``.
   Compare the most recent transform with the ``Recorded at time`` box at the top: a big difference means the broadcaster stopped or uses another clock.

Recorded at time
   The time (in seconds) when the graph was generated.

The labels don't say which node sent each transform: the transform messages don't carry the publisher.
To find the publishers, use ``ros2 topic info --verbose /tf`` (or ``/tf_static``).

Command line options
--------------------

``ros2 run tf2_tools view_frames -h`` lists them:

.. code-block:: console

   $ ros2 run tf2_tools view_frames -h
   usage: view_frames [-h] [--wait-time WAIT_TIME] [-o OUTPUT]
                      [--tf_topic TF_TOPIC] [--tf_static_topic TF_STATIC_TOPIC]

   Create a diagram of the TF frames being broadcast over ROS

   options:
     -h, --help            show this help message and exit
     --wait-time, -t WAIT_TIME
                           Listen to the /tf topic for this many seconds before
                           rendering the frame tree
     -o, --output OUTPUT   Output filename
     --tf_topic TF_TOPIC   Topic for dynamic transforms
     --tf_static_topic TF_STATIC_TOPIC
                           Topic for static transforms

Listening time and file name
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``-t`` changes how long ``view_frames`` listens, and ``-o`` gives the files a fixed name.
``-o`` takes the name without extension: ``.gv`` and ``.pdf`` are added to it.

.. code-block:: console

   $ ros2 run tf2_tools view_frames -t 1 -o my_robot
   [INFO] [1797540741.901946787] [view_frames]: Listening to tf data for 1.0 seconds...
   ...
   [INFO] [1797540742.914941512] [view_frames]: Exporting graph in my_robot.pdf file...
   $ ls
   my_robot.gv  my_robot.pdf

With ``-o my_robot.pdf`` the files would be ``my_robot.pdf.gv`` and ``my_robot.pdf.pdf``.

A tree on other topics
^^^^^^^^^^^^^^^^^^^^^^

When a robot publishes its transforms on other topics, for example in a namespace, give them with ``--tf_topic`` and ``--tf_static_topic``.
In this example the broadcasters are remapped to ``/robot1/tf`` and ``/robot1/tf_static``:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id base_link --ros-args -r /tf_static:=/robot1/tf_static

.. code-block:: console

   $ ros2 run examples_tf2_py dynamic_broadcaster --ros-args -r /tf:=/robot1/tf

.. code-block:: console

   $ ros2 run tf2_tools view_frames -t 2 -o robot1 --tf_topic /robot1/tf --tf_static_topic /robot1/tf_static

``robot1.pdf`` shows the same tree as before.
Without the two options ``view_frames`` listens on ``/tf`` and ``/tf_static`` and finds nothing.

Spotting a broken tree
----------------------

No transforms
^^^^^^^^^^^^^

If nothing is published on the topics, the graph has a single box with ``No tf data received``:

.. code-block:: console

   $ cat none.gv
   digraph G { "No tf data received" }

Check that the broadcasters are running, that they use the same ``ROS_DOMAIN_ID``, and that the topics are the ones ``view_frames`` listens to (see `A tree on other topics`_).

A frame with two parents
^^^^^^^^^^^^^^^^^^^^^^^^

A frame can only have one parent.
If two broadcasters publish the same child with different parents, the buffer keeps the last one it received and the other parent disappears from the tree.
Here ``base_link`` is published as a child of ``world`` and as a child of ``odom``:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id base_link

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_link --ros-args -r __node:=second_publisher

``view_frames`` only shows one of them, and nothing in the graph says that the other one exists:

.. image:: images/two_parents.png
   :alt: Graph with only odom to base_link.

The symptoms are frames that disappear from the graph and lookups that fail.
Here ``world`` no longer exists, because ``base_link`` was its only child:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo world base_link
   [INFO] [1797540815.433884236] [tf2_echo]: Waiting for transform world ->  base_link: Invalid frame ID "world" passed to canTransform argument target_frame - frame does not exist

To find out who publishes, count the publishers of the topic and look at their names with ``--verbose``:

.. code-block:: console

   $ ros2 topic info /tf_static
   Type: tf2_msgs/msg/TFMessage
   Publisher count: 2
   Subscription count: 0

Two trees that aren't connected
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

If two parts of the system never publish a transform between them, there are two trees.
Here one publisher sends ``world`` to ``base_link`` and another one ``map`` to ``odom``:

.. image:: images/disconnected.png
   :alt: Two separate trees: world to base_link and map to odom.

``view_frames`` draws both trees side by side.
A lookup between them fails:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo world odom
   [INFO] [1797540823.468620178] [tf2_echo]: Waiting for transform world ->  odom: Could not find a connection between 'world' and 'odom' because they are not part of the same tree.Tf has two or more unconnected trees.

Publish the missing transform (here, between ``world`` and ``map``, or ``odom`` and ``base_link``) to join them.

A loop
^^^^^^

If ``a`` is published as the parent of ``b`` and ``b`` as the parent of ``a``, the frames form a loop and none of them is the root of a tree:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id a --child-frame-id b

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id b --child-frame-id a --ros-args -r __node:=second_publisher

``view_frames`` warns about it and draws the loop:

.. code-block:: console

   $ ros2 run tf2_tools view_frames -t 2 -o loop
   [INFO] [1797586963.103079537] [view_frames]: Listening to tf data for 2.0 seconds...
   [INFO] [1797586965.184769698] [view_frames]: Generating graph...
   [INFO] [1797586965.185911902] [view_frames]: Result:tf2_msgs.srv.FrameGraph_Response(frame_yaml="b: \n  parent: 'a'\n ...")
   [WARN] [1797586965.186696798] [view_frames]: The TF tree has a loop: a -> b -> a. The graph shows it.
   [INFO] [1797586965.186931816] [view_frames]: Exporting graph in loop.pdf file...

.. image:: images/loop.png
   :alt: Graph with an arrow from a to b and another from b to a.

Remove one of the two transforms.

Other nodes with a ``/tf2_frames`` service
------------------------------------------

``view_frames`` gets the frames from a ``tf2_frames`` service that its own buffer creates.
Other nodes that create a tf2 buffer with a node, for example a Python node that calls ``tf2_ros.Buffer(node=self)``, offer a service with the same name, ``/tf2_frames``.
When one of them is running, ``view_frames`` can get the answer of that node instead of its own, and draw that node's frames (or ``No tf data received``).

To make sure ``view_frames`` asks its own buffer, remap the service to a private name:

.. code-block:: console

   $ ros2 run tf2_tools view_frames --ros-args -r tf2_frames:=~/tf2_frames
