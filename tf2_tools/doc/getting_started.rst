Getting started
===============

``tf2_tools`` has one tool, ``view_frames``.
It listens to the transforms being broadcast for a few seconds and draws the TF tree: every frame, its parent, and timing information about each transform.
The result is a PDF file and the Graphviz ``.gv`` file it was made from.

.. image:: images/how_it_works.png
   :alt: Broadcasters publish on /tf and /tf_static; view_frames listens with a TransformListener and Buffer, asks the /tf2_frames service for the frames as YAML, writes a .gv file and converts it to PDF with dot.

The concepts behind the tree (frames, parents, static and dynamic transforms) are explained in the `tf2_ros documentation <https://docs.ros.org/en/rolling/p/tf2_ros/>`__.
To look at one transform instead of the whole tree, use ``tf2_echo`` and ``tf2_monitor`` from ``tf2_ros``.

Requirements
------------

``view_frames`` calls the ``dot`` program from `Graphviz <https://graphviz.org/>`__ to make the PDF.
It is installed with ``tf2_tools`` as a dependency (``graphviz``).
If ``dot`` is missing, ``view_frames`` still writes the ``.gv`` file, then reports the error and exits with code 1:

.. code-block:: console

   $ ros2 run tf2_tools view_frames -t 2 -o tree
   ...
   [INFO] [1797586986.597939285] [view_frames]: Exporting graph in tree.pdf file...
   [ERROR] [1797586986.598658439] [view_frames]: Graphviz 'dot' was not found, so tree.pdf was not created. Install graphviz, or render tree.gv yourself.
   [ros2run]: Process exited with failure 1

Draw a small tree
-----------------

This example uses a static transform from ``world`` to ``base_link`` and two wheels that turn, published by the ``dynamic_broadcaster`` example of ``examples_tf2_py``.
Open three terminals and source your ROS 2 installation in each one.

In the first terminal, publish the static transform:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id base_link --z 0.1
   [INFO] [1797540830.474493612] [static_transform_publisher_aEBtVYcCXaepUmVJ]: Spinning until stopped - publishing transform
   translation: ('0.000000', '0.000000', '0.100000')
   rotation: ('0.000000', '0.000000', '0.000000', '1.000000')
   from 'world' to 'base_link'

In the second terminal, publish the wheel transforms (``base_link`` to ``port_wheel`` and ``starboard_wheel``, 30 times per second):

.. code-block:: console

   $ ros2 run examples_tf2_py dynamic_broadcaster

In the third terminal, go to the directory where you want the files and run ``view_frames``:

.. code-block:: console

   $ ros2 run tf2_tools view_frames
   [INFO] [1797540833.669393361] [view_frames]: Listening to tf data for 5.0 seconds...
   [INFO] [1797540838.701427429] [view_frames]: Generating graph...
   [INFO] [1797540838.702746951] [view_frames]: Result:tf2_msgs.srv.FrameGraph_Response(frame_yaml="port_wheel: \n  parent: 'base_link'\n ...")
   [INFO] [1797540838.703829279] [view_frames]: Exporting graph in frames_2026-12-17_21.53.58.pdf file...

(The ``Result`` line prints all the frames as YAML; it is shortened here.)

``view_frames`` exits by itself and leaves two files in the current directory, named after the date and time:

.. code-block:: console

   $ ls
   frames_2026-12-17_21.53.58.gv  frames_2026-12-17_21.53.58.pdf

Open the PDF with any PDF viewer.
It shows this graph:

.. image:: images/frames.png
   :alt: TF tree: world to base_link, and base_link to port_wheel and starboard_wheel, each arrow labelled with average rate, buffer length, most recent and oldest transform.

The ``.gv`` file is the same graph in the Graphviz language.
You can render it again in another format, for example ``dot -Tpng frames_2026-12-17_21.53.58.gv -o frames.png``.

Stop the two broadcasters with ``Ctrl+C``.

Next steps
----------

* :doc:`tutorials` explains each label in the graph, the command line options and how to spot a broken tree.
* :doc:`reference` lists the options, the files and the messages of ``view_frames``.
