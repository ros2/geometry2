Reference
=========

view_frames
-----------

.. code-block:: text

   ros2 run tf2_tools view_frames [-h] [--wait-time WAIT_TIME] [-o OUTPUT]
                                  [--tf_topic TF_TOPIC] [--tf_static_topic TF_STATIC_TOPIC]
                                  [--ros-args ...]

Listens to the transforms for a while, then writes the TF tree as a Graphviz file and a PDF in the current directory, and exits.

Options
^^^^^^^

``-t``, ``--wait-time WAIT_TIME``
   Seconds to listen before drawing the tree (wall clock time). Default: ``5.0``.

``-o``, ``--output OUTPUT``
   Name of the output files, without extension: ``OUTPUT.gv`` and ``OUTPUT.pdf``.
   Default: ``frames_<YYYY-MM-DD_HH.MM.SS>``, with the local date and time.

``--tf_topic TF_TOPIC``
   Topic with the dynamic transforms. Default: ``/tf``.

``--tf_static_topic TF_STATIC_TOPIC``
   Topic with the static transforms. Default: ``/tf_static``.

``--ros-args ...``
   Standard ROS arguments, for example ``-r tf2_frames:=~/tf2_frames`` (see :doc:`tutorials`).

Files
^^^^^

``<name>.gv``
   The graph in the Graphviz ``dot`` language.

``<name>.pdf``
   The graph rendered by ``dot -Tpdf``.

Labels
^^^^^^

Every arrow goes from the parent to the child frame and is labelled with:

.. list-table::
   :header-rows: 1

   * - Label
     - Meaning
     - Static transforms
   * - Average rate
     - Transforms per second received
     - ``10000.0``
   * - Buffer length
     - Seconds of data in the buffer
     - ``0.0``
   * - Most recent transform
     - Time stamp of the newest transform (s)
     - ``0.0``
   * - Oldest transform
     - Time stamp of the oldest transform (s)
     - ``0.0``

The box at the top gives the time when the graph was recorded (``Recorded at time``).

How it works
^^^^^^^^^^^^

#. Creates a node called ``view_frames`` with a ``tf2_ros.Buffer`` and a ``TransformListener`` on the two topics.
   The buffer offers the ``tf2_frames`` service (``tf2_msgs/srv/FrameGraph``).
#. Listens for ``--wait-time`` seconds.
#. Calls the ``tf2_frames`` service, which returns every frame as YAML (parent, broadcaster, rate, buffer length, most recent and oldest transform).
#. Writes the ``.gv`` file and runs ``dot -Tpdf`` to make the PDF.

Messages
^^^^^^^^

``Listening to tf data for 5.0 seconds...``
   Listening started.

``Generating graph...``
   The listening time is over.

``service not available, waiting again...``
   The ``tf2_frames`` service isn't available yet; printed every second until it is.

``Result:...``
   The YAML returned by the service.

``The TF tree has a loop: a -> b -> a. The graph shows it.``
   Warning: following the parents of the frames comes back to a frame (see :doc:`tutorials`).

``Exporting graph in <name>.pdf file...``
   The files are being written.

``Graphviz 'dot' was not found, so <name>.pdf was not created. Install graphviz, or render <name>.gv yourself.``
   Error: the ``.gv`` file was written, but ``dot`` is not installed.

``'dot -Tpdf <name>.gv -o <name>.pdf' failed with exit code N.``
   Error: ``dot`` couldn't render the graph.

Exit codes
^^^^^^^^^^

``0``
   The files were written.

``1``
   The service call failed, or an error stopped it (for example, ``dot`` was not found).

``2``
   Invalid command line arguments.

Python API
----------

The module ``tf2_tools.view_frames`` has these functions:

``main()``
   The ``view_frames`` program.

``generate_dot(data, recorded_time)``
   Returns the Graphviz text for ``data``, the frames as returned by the ``tf2_frames`` service (a dictionary from child frame to its fields), and ``recorded_time``, a ``(seconds, nanoseconds)`` tuple.
   Returns ``digraph G { "No tf data received" }`` when ``data`` is empty.

``find_roots(data)``
   Returns the frames that are parents but have no parent themselves, sorted.
   The ``Recorded at time`` box is drawn above the first one (or above the first frame if there is a loop).

``find_loop(data)``
   Returns the frames of a loop in the parent links, for example ``['a', 'b', 'a']``, or an empty list.

``render_pdf(frames_gv, frames_pdf)``
   Runs ``dot -Tpdf`` and returns an error message, or ``None`` if the PDF was written.
