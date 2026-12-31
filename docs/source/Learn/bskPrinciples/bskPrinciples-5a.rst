.. _bskPrinciples-5a:

Visualizing Message Connections
===============================

.. sidebar:: Source Code

    The Python code shown below can be downloaded :download:`here </../../docs/source/codeSamples/bsk-5a.py>`.

The previous tutorial, :ref:`bskPrinciples-5`, shows how to create stand-alone messages and subscribe
module input messages to them.  Once a simulation grows beyond a few modules it can be difficult to
verify that every input is subscribed to the expected output or stand-alone message.  The
:ref:`SimulationBaseClass` helper ``ShowMessageConnectionFigure`` offers three ways to inspect the
same subscriptions.

* Use **SVG** to trace individual messages in a browser or share a diagram with the simulation documentation.
* Use **Matplotlib** (the default) to edit the plot in Python or return it in a scenario's ``figureList``.
* Use **Graphviz** to customize the DOT source or export a PDF, PNG, or SVG file.

The message flow diagram is an inspection tool.  It does not change task execution, message
connections, message logging, or the simulation results.  It can be called after the simulation
objects have been created and added to tasks, either before or after the simulation is executed.

The sample script below creates a module, connects a stand-alone input message, and records the
module output message.  The stand-alone input message is supplied through ``extraMessages`` so the
diagram can draw where the module input is connected. A downloaded copy writes the SVG and
optional Graphviz files beside the script. Running the sample from the repository's
``docs/source/codeSamples`` directory puts them in ``docs/source/_images/Scenarios``.

.. literalinclude:: ../../codeSamples/bsk-5a.py
   :language: python
   :linenos:
   :lines: 18-

Comparing the Three Views
-------------------------

Built-in SVG
~~~~~~~~~~~~

**Try the interactive diagram.** Select ``dataOutMsg`` to trace the solid arrow to
the recorder. Select ``dataInMsg`` to follow the dashed arrow back to ``inputMsg``.

.. image:: /_images/Scenarios/bsk-5a-flow.svg
   :class: bsk-message-flow
   :align: center
   :alt: The stand-alone input feeds cppModule1, whose output feeds the recorder.

* **Explore a module.** Hover over the colored ``cppModule1`` header to highlight
  only the arrows entering or leaving this module. Move away to restore your selection.
  Select the header to open the :ref:`cppModuleTemplate` guide in a new tab.
  In that guide, the module I/O diagram shows ``SysModel`` above the module.
  Select the ``SysModel`` box to open the base class documentation.
  The simulation header links to the module implementation, even when the simulation assigns a different
  ``ModelTag``. A subclass that inherits ``UpdateState`` links to the guide for the
  class that implements it. Headers without a matching guide have no link.
* **Inspect a message.** Hover over a port to preview its payload type. Select it to
  highlight every branch carrying the message. The panel below lists the publisher,
  subscribers, recording details and task periods.
  Select ``CModuleTemplateMsgPayload`` to open the payload definition in a new tab.
* **Follow a connection.** Select an endpoint in the panel to bring its port into view.
  In :ref:`scenario_FeedbackRW`, select ``rwSpeedOutMsg`` on **01 RWA** near the top
  of the diagram. Under **Subscriber**, select ``mrpFeedbackRWs.rwSpeedsInMsg`` to jump
  to card **29** near the bottom. Under **Publisher**, select ``RWA.rwSpeedOutMsg``
  to return.

Use Tab to explore headers and ports. To continue reading without tabbing through
each port, use **Skip diagram**, which appears when it receives keyboard focus.
Screen reader labels include the execution number and model tag to distinguish
modules that share a tag. Press Enter on a port to move into the details panel.
Press Escape or select **×** to clear the selection and return focus to the port.
You can also click the diagram background to clear the selection.

When a diagram is scaled down, select **Expand diagram** above it to see it at its original size.
Use **−** and **+** to zoom, or select the percentage to reset the zoom. Select **Close**
to return to the page. The diagram keeps your selection as you expand and close it.

The guide links, details panel and navigation are part of the HTML documentation.
The standalone SVG supports port tracing and module highlighting without JavaScript.
Both versions print all connections at full contrast, even with a port selected.
Printing with the viewer open includes the full diagram in its original position
on the page and preserves your zoom and selection.

This renderer uses the Python standard library. It writes a single scalable file and returns
its path. For example, to stack the same three cards vertically, use::

    outputPath = scSim.ShowMessageConnectionFigure(
        renderer="svg",
        fileName="messageFlow.svg",
        svgLayout="vertical",
        extraMessages={"inputMsg": inputMsg},
        includeUnlinked=False,
    )

The heading gives the process, task and period. Numbers on the cards show the order in the
configured schedule, even when a message source is placed before its reader for clarity.
Inputs are on the left or top and outputs on the right or bottom. A teal return path runs
around the outside of the diagram to an earlier row or column. Hollow ports indicate
unsubscribed inputs or outputs with no direct subscriber or recorder shown.
A question mark identifies a linked input whose source could not be resolved.
If the same publisher runs in several tasks, selecting
a subscriber highlights all occurrences of its source.

**No direct subscriber shown** means the diagram found no direct connection for
that output. The simulation may still use it through a gateway message or a hidden
recorder. For example, in :ref:`scenario_FeedbackRW`, ``mrpFeedbackRWs.cmdTorqueOutMsg``
writes to the gateway ``cmdTorqueMsg`` through ``CmdTorqueBodyMsg_C_addAuthor``.
The diagram shows the subscribers to ``cmdTorqueMsg`` but does not trace the
gateway back to its authors.

In larger simulations, a red ring marks the exact input or output being recorded.
Selecting a compact recorder in the panel takes you to that port.

Matplotlib
~~~~~~~~~~

The default call returns the following Matplotlib figure. Connected ports are orange.
You can use the figure's ``savefig`` method or modify its axes before saving it.

.. image:: /_images/Scenarios/bsk-5a.svg
   :align: center

Graphviz
~~~~~~~~

If Graphviz is installed, the sample also writes the following diagram and its DOT source
alongside the built-in SVG.

.. image:: /_images/Scenarios/bsk-5a-graphviz.svg
   :align: center

Creating the Figure
-------------------

The figure is created with::

    fig = scSim.ShowMessageConnectionFigure(
        show_plots=False,
        extraMessages=None,
        includeUnlinked=True,
        includeRecorders=True,
        renderer="matplotlib",
        fileName=None,
        graphvizFormat="svg",
        graphvizLayout="vertical",
        svgLayout="auto",
        svgRecorders="auto",
    )

The options are:

``show_plots``
    If this is ``True``, display the Matplotlib figure, open the built-in SVG in a browser,
    or open the rendered Graphviz file in its default viewer.

``extraMessages``
    Optional stand-alone source messages to include in the graph.  This can be a dictionary such as
    ``{"vehicleConfigMsg": vcMsg}``, or a list of dictionaries such as
    ``[{"vehicleConfigMsg": vcMsg}, {"rwConfigMsg": fswRwParamMsg}]``.  The dictionary keys become
    the labels used in the figure.  Use this option for stand-alone messages that are not owned by a
    module, such as vehicle configuration messages, reaction wheel configuration messages, commanded
    torque messages, or an epoch message.  Connections from these supplied messages are drawn with
    dashed lines.

``includeUnlinked``
    If this is ``True``, input message fields that are not subscribed to a source are shown as hollow
    ports in the built-in SVG or gray ports in the other views.  This is useful when checking whether a setup forgot to connect an input message.  If it
    is ``False``, these unused input message fields are hidden to reduce clutter.  Linked inputs
    whose source message cannot be found remain in the graph and are listed in the programmatic
    graph output as ``unresolvedInputs``. This includes recorders whose recorded input
    was unsubscribed and hidden.

``includeRecorders``
    If this is ``True``, message recorder modules created with ``.recorder()`` are included in the
    diagram.  This is useful when verifying that the desired message is being recorded.  If it is
    ``False``, recorder modules are hidden so the figure focuses on the regular Basilisk modules.
    Use ``svgRecorders`` to choose how the built-in SVG displays the recorders.

``renderer``
    The default ``"matplotlib"`` returns a figure. Both ``"svg"`` and ``"graphviz"`` write
    a file and return its path.

``fileName``
    Output path for SVG or Graphviz. The built-in renderer accepts an ``.svg`` extension or
    adds it if omitted. For Graphviz, the extension selects the format and defaults to
    ``graphvizFormat``. If the path is omitted, the file is written to a temporary directory.

``svgLayout``
    The default ``"auto"`` uses a horizontal layout for small, single-task diagrams and
    a vertical layout for larger ones. Use ``"horizontal"`` or ``"vertical"`` to set the direction.

``svgRecorders``
    With ``"expanded"``, each recorder has its own card. With ``"compact"``, recorders with a
    single identified source appear as rings on the recorded ports. The default ``"auto"``
    uses compact marks when the graph has more than three scheduled modules, including recorders.

``graphvizFormat``
    Output format used by the Graphviz renderer when ``fileName`` does not provide an extension.
    Common values are ``"svg"``, ``"png"``, ``"pdf"``, and ``"dot"``.  The ``"dot"`` value writes
    only the Graphviz source file and does not run the Graphviz layout command.

``graphvizLayout``
    Module layout direction used by the Graphviz renderer.  The default value ``"vertical"``
    stacks the modules from top to bottom to keep large scenarios narrower.  The value
    ``"horizontal"`` draws the execution order from left to right, matching the original
    Graphviz layout style.  The aliases ``"TB"`` and ``"LR"`` can also be used.

Creating and Showing a Graphviz Diagram
---------------------------------------

For larger simulations, Graphviz can route the connection lines around module boxes more cleanly
than the Matplotlib renderer.  The default Graphviz layout is vertical, which is usually more
compact for documentation pages than a wide left-to-right module chain.  Because Graphviz is
file-oriented, the result must be written to a file.  If ``show_plots`` is ``True``, Basilisk opens
that rendered file with the operating system's default viewer after it is written.

For example, this writes an SVG message-flow diagram, opens it with the default viewer, and returns
the SVG path::

    outputPath = scSim.ShowMessageConnectionFigure(
        show_plots=True,
        renderer="graphviz",
        fileName="messageConnections.svg",
        graphvizLayout="vertical",
        extraMessages={"inputMsg": inputMsg},
        includeUnlinked=False,
        includeRecorders=True,
    )

The Graphviz renderer also writes the intermediate ``messageConnections.dot`` file next to the SVG
file.  This DOT file can be useful when debugging the layout or when a user wants to run Graphviz
manually with custom command line options.

The Graphviz renderer requires the ``dot`` executable to be installed and available on the system
path.  The Python ``graphviz`` package is not required because Basilisk writes the DOT source
directly.

Extracting the Graph
--------------------

If the connections are needed for a unit test or custom analysis, use ``GetMessageConnectionGraph``
instead of drawing a figure::

    graph = scSim.GetMessageConnectionGraph(
        extraMessages={"inputMsg": inputMsg},
        includeUnlinked=False,
        includeRecorders=True,
    )

This method uses the same ``extraMessages``, ``includeUnlinked``, and ``includeRecorders`` options.
It returns a dictionary with the following entries:

``modules``
    The ordered module records, including process, task, priority, period, class name,
    Python module path (``modulePath``), implementation language (when known), inputs,
    and outputs. A subclass that inherits ``UpdateState`` keeps its own ``className``
    and ``modulePath``. Its ``inheritedFrom`` entry gives the class name and module
    path used for the language badge and documentation link.

``standaloneMessages``
    The stand-alone messages provided through ``extraMessages``.

``inputs`` and ``outputs``
    The endpoint records found on modules and supplied stand-alone messages.

``edges``
    The discovered source-to-target message connections.

``unlinkedInputs``
    Input endpoints that are not connected, included only when ``includeUnlinked`` is ``True``.

``unresolvedInputs``
    Linked input endpoints whose source message was not found among module outputs or
    ``extraMessages``.

The corresponding Graphviz DOT source can be retrieved without rendering a file using::

    dotText = scSim.GetMessageConnectionDot(
        extraMessages={"inputMsg": inputMsg},
        includeUnlinked=False,
        includeRecorders=True,
        graphvizLayout="vertical",
    )
