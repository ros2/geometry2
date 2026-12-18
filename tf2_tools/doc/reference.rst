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
   Standard ROS arguments, for example ``-p use_sim_time:=true``.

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
   * - Broadcaster
     - Always ``default_authority``
     - ``default_authority``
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
   The buffer is created without the node, so ``view_frames`` doesn't offer a ``tf2_frames`` service.
#. Listens for ``--wait-time`` seconds.
#. Reads every frame from its own buffer as YAML (parent, broadcaster, rate, buffer length, most recent and oldest transform), with ``all_frames_as_yaml()``.
#. Writes the ``.gv`` file and runs ``dot -Tpdf`` to make the PDF.

Messages
^^^^^^^^

``Listening to tf data for 5.0 seconds...``
   Listening started.

``Generating graph...``
   The listening time is over.

``Exporting graph in <name>.pdf file...``
   The files are being written.

Exit codes
^^^^^^^^^^

``0``
   The files were written.

``1``
   An error stopped it (for example, ``dot`` was not found).

``2``
   Invalid command line arguments.

Python API
----------

The module ``tf2_tools.view_frames`` has three functions:

``main()``
   The ``view_frames`` program.

``get_frames(buffer)``
   Returns the frames known to a ``tf2_ros.Buffer`` as a dictionary from child frame to its fields, read with ``all_frames_as_yaml()``.
   Returns an empty dictionary when the buffer has no frames.

``generate_dot(data, recorded_time)``
   Returns the Graphviz text for ``data``, the frames as returned by ``get_frames()``, and ``recorded_time``, a ``(seconds, nanoseconds)`` tuple.
   Returns ``digraph G { "No tf data received" }`` when ``data`` is empty.
