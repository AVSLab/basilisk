.. toctree::
   :maxdepth: 1
   :hidden:

.. _vizardGUI:

User Guide
==========

.. image:: /_images/static/basiliskVizardLogo.png
       :align: right
       :scale: 50 %

.. _vizardStartupPanel:

Startup Panel
-------------

Vizard opens on **Playback**. Choose **Live** to connect to a running
Basilisk simulation. You can switch tabs without losing the file you
selected or the address you entered. Vizard uses only the visible tab
when you start.

**Play a recording**

#. On **Playback**, click **Browse…** or the filename field.
#. Select a Basilisk message file ending in ``.bin``. Hover over the
   filename to check its full path.
#. Click **Start visualization**.

Use **Vizard 2.5 or later** for :ref:`compact recordings <vizardSetupFrames>`
from Basilisk 2.14. You can still open older ``.bin`` files without conversion.

.. image:: /_images/static/vizard-startup-playback.png
   :alt: Playback tab with a Basilisk recording selected and the Start visualization button.
   :align: center
   :width: 414px

**Connect to a simulation**

#. On **Live**, enter the full **Socket address**. For example, use
   ``tcp://localhost:5556`` for a two-way simulation running on the same
   computer with the default port.
#. Choose **Receive & reply** for two-way communication with Basilisk.
   To watch a broadcast, choose **Receive only** and use the broadcast
   address (by default, ``tcp://localhost:5570`` on the same computer).
#. Choose **Live display** to see the 3D scene. **No display** runs the
   connection without drawing the scene on screen.
#. Click **Connect**. If no frame arrives within ten seconds, check that
   Basilisk is running and that the address and connection type match.
   You can then try again.

.. image:: /_images/static/vizard-startup-live.png
   :alt: Live tab with Receive & reply and Live display selected for a local simulation.
   :align: center
   :width: 414px

Use **Tab** and **Shift+Tab** to move between controls and **Return** to
activate the focused control. Pressing **Return** in the socket field
connects. See :ref:`vizardLiveComm` for help setting up the Basilisk side.

View Modes
----------
To engage with the visualization, the
view point can be rotated and the user can zoom in and out. There are
three view modes available:

-  **Spacecraft-Centric View Mode** (default): Here the spacecraft is
   drawn 1:1 while showing other celestial objects about it. When
   rotating the center of the spacecraft is the center of rotation. The
   spacecraft trajectory is not shown in this view. You can zoom in and
   out locally, but if you zoom out too far then the view mode switched
   to a planet-centric view mode.
-  **Planet-Centric View Mode**: Here a planet-wide view is presented.
   When rotating the view point this is about with the center of the
   planet as the center of rotation. The spacecraft trajectory is shown.
   The spacecraft is drawn at an exaggerated size so it is visible as a
   3D object in this view. To return to a spacecraft-centric view mode
   double click on the spacecraft. If you zoom out far enough then the
   mode switches to a heliocentric view.
-  **Heliocentric View Mode**: Here a solar system wide view is shown.
   The planets are drawn enlarged to make them visible, and the planet
   trajectories are shown as well. If the spacecraft is orbiting a
   planet it is not visible in this view. If the spacecraft is on a
   heliocentric trajectory it is shown, also enlarged, in this view.
   Double clicking on a planet returns the user to a planet-centric
   view.

Space Vehicle States
--------------------
The following sections describe
the basic user interface elements of Vizard. Some settings can be set
via a Basilisk script as described in the :ref:`vizardSettings`.

Basic Position and Orientation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Vizard is able to show the position and orientation of the spacecraft
being simulated. If one or more planets are being modeled, then the
spacecraft is show relative to the nearest planet.

Reaction Wheel States
^^^^^^^^^^^^^^^^^^^^^

If Reaction Wheels or RWs are modeled, then a RW panel can be opened
from within the ``Actuator`` menu bar item. Here the RW wheel speeds and
motor torques are shown.

.. image:: ../_images/static/vizard-ImgRW.jpg
   :align: center
   :width: 90 %

Thruster States
^^^^^^^^^^^^^^^
If thrusters are being simulated then a range of visualizations can be
enables within the ``Actuator`` menu item. The options include to open
a Thruster Panel which shows the thruster firings as bar charts. The
thruster HUD uses a particle engine to illustrate if a thruster is
firing. Here the length and density of the particles is related to the
strength and duty cycle of the thruster. The thruster geometry option
draws small cones where the thrusters are modeled to be. This is
useful when debugging that a thruster configuration is being properly
modeled. Finally, the thruster normals option illustrates the thrust
axes being modeled.


.. image:: ../_images/static/vizard-ImgTHR.jpg
   :align: center
   :width: 90 %


``File`` Menu Item
------------------

.. _vizardInterfaceSize:

Desktop interface size
^^^^^^^^^^^^^^^^^^^^^^
Open **File > Settings > General > Interface**. Set **Menu and panel size**
to **125%** to make the controls easier to read. Choose **Reset** for
**100%**. Vizard remembers this choice for future simulations. The
:ref:`startup panel <vizardStartupPanel>` stays at **100%** and follows the
display's pixel density. The camera, spacecraft sprites and scene labels
have separate size controls.

Once the 3D scene opens, you can also use the keyboard to change the
interface size. Click outside any text field first.

.. list-table::
   :header-rows: 1

   * - Action
     - macOS
     - Windows and Linux
   * - Enlarge
     - Command and + or =
     - Ctrl and + or =
   * - Reduce
     - Command and minus
     - Ctrl and minus
   * - Reset to 100%
     - Command and 0
     - Ctrl and 0

By default, resizing the window leaves menu text the same size. When you
move the window between monitors, Vizard follows the display scale.
Linux uses an estimate based on the reported display density.

In a narrow window, look under **More…** for items that no longer fit
on the menu bar. For example, choose **More… > Skybox > Black** to hide
the stars when **Skybox** moves into that menu. Scroll inside a tall menu
to reach its last entries. Submenus open beside the selected row, on the
right when possible. If neither side has room, the submenu replaces the menu.

Playback controls move to two rows when needed. If a dialog is too large,
Vizard reduces its size until it fits. Enlarge the window to restore the
selected size.

If the size reads **Script**, the scenario requested window-relative
sizing with ``customGUIReferenceHeight``. Select a percentage to override
it or choose **Script** to return to the scenario's setting.

Settings Panel
^^^^^^^^^^^^^^
This panel provides access to some system defaults:

- ambient brightness
- keyboard controlled camera angular rate
- keyboard controlled camera zoom rate

In **File > Settings > General > Model Size**, each row controls one kind
of 3D model in one view. Choose **Spacecraft in Planet View** to resize
spacecraft near a planet. In Solar System View you can resize spacecraft
and celestial bodies independently.

Enter ``2.0`` to double the factory size or ``0.5`` to halve it. Press Enter
to apply the change. **Reset** returns just that row to ``1.0`` and saves
the factory size as your preference. Hover over **× default** to see the
distance represented by one scene unit.

A :ref:`scenario size factor <vizardSizeMultipliers>` applies when the
scenario opens. Simply viewing the panel leaves your saved preferences
intact. These controls leave Spacecraft View and sprite sizes unchanged.
To resize sprites, use **File > Settings > Sprites**.

Save Messages To File
^^^^^^^^^^^^^^^^^^^^^
Allows all the protobuffer message, or a sub-set, to be saved off to a file.  This document is located
inside a sub-folder ``VizardData`` inside the user's home directory.


``View`` Menu Item
------------------
The ``View`` menu tab contains a range of Vizard options.

Coordinate Frames
^^^^^^^^^^^^^^^^^
A range of coordinate frames can be toggled on or off, including ``Camera Target CS``, ``All Spacecraft CS``, ``All Effector CS``, ``All Planet/Moon CS``, ``Hill Frame`` and ``Velocity Frame``.

**Show Center of Mass** toggles the quartered circle and its C label on the focused
spacecraft. With **Camera Target CS** enabled, a dashed line connects the body
origin B to C. Turning off the marker hides all three elements.

.. image:: ../_images/static/vizard-imgAxes.jpg
   :align: center
   :width: 90 %

Orbit Lines
^^^^^^^^^^^
Both ``Osculating Orbit Lines`` and ``True Trajectory Lines`` follow the aggregate
center of mass C when the recording supplies it. Changing the camera tracking
point moves the view and leaves the physical orbit unchanged. Hill and velocity
frame directions use the motion of C relative to the parent body. A spacecraft
used as a body-fixed reference keeps its frame origin at B, even as an arm deploys.

In Vizard 2.5 on the desktop, pause the pointer over a spacecraft sprite
to preview its name. Right-click the sprite or model, or hold **Control**
and click on macOS. Choose **Osculating orbit** then **Show**.
The same menu offers **True trajectory**, **Osculating ground track** and
**True ground track**.

* **Show** and **Hide** override one line, even when you seek to a different time.
* **Follow fleet** gives this spacecraft the same setting as the rest of the fleet.
* **Use script** returns to the :ref:`recorded selection <vizardLineVisibility>`
  at the current time. Your menu choices leave the recording unchanged.

Each switch under **View** hides and restores its category without clearing
individual choices. If you turned a category off, turn it back on to see
your selections. If it started off, choosing **Show** on one spacecraft
displays just that line. Reference frame options apply to all visible
lines of that type.

Osculating Orbit Lines
~~~~~~~~~~~~~~~~~~~~~~
The osculating orbit is the instantaneous Keplerian orbit disregarding perturbations. These lines can be shown in the following modes:

- ``Celestial Body Relative Inertial`` (default). The relative celestial body is the parent by default, but can be changed through the ``Set Celestial Body (Relative Inertial)`` menu item.
- ``Spacecraft Relative``. This mode is available in scenarios with multiple spacecraft. The relative orbit chief is selected based on the camera target, but can be changed manually through the ``Set Spacecraft Relative Orbit Chief`` menu item.

True Trajectory Lines
~~~~~~~~~~~~~~~~~~~~~
The true trajectory lines can be shown in the following modes:

- Un-corrected Inertial (default). Inertial trajectories shown with respect to the solar system origin.
- ``Celestial Body Relative Inertial``. The relative celestial body is the parent by default, but can be changed through the ``Set Celestial Body (Relative Inertial)`` menu item. This view mode is highlighted in :ref:`scenarioOrbitManeuver` as shown below.

.. image:: ../_images/static/vizard-bodyInertialFrame.jpg
   :align: center
   :width: 50 %

- ``Spacecraft Relative``. This mode is available in scenarios with multiple spacecraft. The relative orbit chief is selected based on the camera target, but can be changed manually through the ``Set Spacecraft Relative Orbit Chief`` menu item. These can be expressed in the Hill frame, velocity frame, or inertial frame of the chief. This view mode is highlighted in :ref:`scenarioDataToViz` as shown below.

.. image:: ../_images/static/vizard-scRelative.jpg
   :align: center
   :width: 50 %

- ``Two-Body Rotating Frame``. In scenarios with two celestial bodies, the primary is selected to be the larger of the two, per 3-body problem convention. In scenarios with more than two celestial bodies, the bodies must be manually selected using through the ``Set Rotating Frame Celestial Bodies`` menu item. This view mode is highlighted in :ref:`scenarioHaloOrbit` as shown below.

.. image:: ../_images/static/vizard-rotatingFrame.jpg
   :align: center
   :width: 50 %

- ``Body-Fixed Frame``. The primary celestial body is default, but can be changed through the ``Set Body-Fixed Frame Body`` menu item. This view mode is highlighted in :ref:`scenarioAsteroidArrival` as shown below.

.. image:: ../_images/static/vizard-fixedFrame.jpg
   :align: center
   :width: 50 %


.. _vizardGroundTracks:

Ground Tracks
~~~~~~~~~~~~~
To see which terrain a spacecraft passes over, open **View** and choose
one of the following options.

* **True Trajectory Ground Tracks** uses the positions and body orientations
  in the recording or live stream.
* **Osculating Ground Tracks** uses the instantaneous orbit and the body's
  rotation. It shows where the spacecraft would pass if it stayed on that
  orbit. A future maneuver can change the actual path.

The marker shows the point below the spacecraft at the selected time.
On an irregular body, Vizard follows the loaded shape automatically. It
projects toward the center and uses the first surface encountered from
outside. This is a radial projection, so it can skip terrain under an
overhang. A small offset keeps the line visible above the surface.
The body hides the far side.

Try :ref:`scenarioAsteroidArrival` at **04:09:20**. Switch between the
two tracks and rotate the view to look along Bennu's edge. If you see
a spherical track, check that the asteroid model bundle is installed.
Vizard uses the reference sphere while the model loads and whenever
surface data is unavailable. Existing recordings work without changes.

.. figure:: /_images/static/vizard-bennu-recorded.png
   :alt: Cyan ground track following Bennu's ridges and disappearing behind the asteroid.
   :align: center
   :width: 90 %

   The recorded ground track on Bennu at 04:09:20 with the orbit lines hidden.

Edit Pointing Vector
^^^^^^^^^^^^^^^^^^^^
This allows a line to be drawn from the spacecraft aimed at another
celestial body such as the sun, a planet, etc. The spacecraft location
is referred to as “Inertial”. The purpose of these lines is to have a
quick visual reference in what direction another body is located. The
lines can be hidden or removed as needed. Some celestial bodies come
with default colors such as yellow for sun heading, or red for Mars
heading, etc. However, each line color can be customized as needed.

.. image:: ../_images/static/vizard-ImgPointing.jpg
   :align: center
   :width: 90 %

Edit Keep Out/In Cone
^^^^^^^^^^^^^^^^^^^^^
This feature allows for a cone to be added relative to the spacecraft
which indicates if a cone about a particular body-fixed axis intersects
with a celestial object. For example, this can be used to add a cone to
validate that the sensor axis doesn't get too close to the sun (keep out
cone), or if the solar panel normal axis stays within some cone to the
sun (keep in cone). If the cone in/out condition is not triggered, then
the cone is opaque. If the in/out condition is triggered, then the cone
becomes solid.

.. image:: ../_images/static/vizard-ImgCones.jpg
   :align: center
   :width: 90 %

Edit Location
^^^^^^^^^^^^^
Here you can control what ground or satellite locations are shown, as well as toggle if the location
boresight vector should be shown, or/and the location coverage cone.  These locations can also be scripted
in python.  However, this panel allows for locations to be added or edited on the fly.

Display VizMessage Log
^^^^^^^^^^^^^^^^^^^^^^
This opens up a panel which displays all the raw protobuffer message states.  You can downselect
what type of messages to how with toggles on the left side.  The messages are updated in realtime
as the simulation progresses.  Note, if a message is sent only once on start-up, it is only shown
on the first simulation frame.  This panel is useful when debugging protobuffer communication features.

Model Inventory Panel
^^^^^^^^^^^^^^^^^^^^^
If you want to see to the Vizard space object model inventory panel, then select ``View/Model Inventory`` as illustrated in the
following image:

.. image:: ../_images/static/vizard-ImgCAD-6.jpg
   :align: center
   :width: 90 %

Hot-Key Directory
^^^^^^^^^^^^^^^^^
The key ``h`` will open up a help panel showing all the hot-keys that are available.  This includes a
camera-centric flashlight model with ``L``, or ways to engage constant camera rates, or stopping all
camera rates with ``s``, etc.

.. image:: ../_images/static/vizard-HotKey.jpg
   :align: center
   :width: 90 %

Labels
^^^^^^
This allows you to turn on labels for spacecraft, planets, even actuators such as thrusters etc.

.. image:: ../_images/static/vizard-Labels.jpg
   :align: center
   :width: 90 %


Model Inventory
^^^^^^^^^^^^^^^
Brings up a panel to edit and modify the 3D CAD models that are used by a spacecraft or a planet.

.. image:: ../_images/static/vizard-sprites.jpg
   :align: center
   :width: 90 %

``Time`` Menu Item
------------------
The ``Time`` menu tab contains a range of Vizard time or mission date related option. Some of these items have
a keyboard short-cut assigned.

.. image:: ../_images/static/vizard-timeMenu.jpg
   :align: center
   :width: 90 %

- **Playback in Real time:** This mode syncs up the playback speed to be real time where 1s of simulation time takes
  1s of real time.  This can be increased or decreased as desired.
- **Playback at Frame:** This mode plays back each data frame as it arrives.  Thus, the visualization is playing
  back a data file as fast as it can without skipping any data frames.  If you press the Plus icon then the data
  playback speed is doubled to 2 by only showing every second frame.  Pressing Plus again doubles once more the data
  rate to 4 to showing only
  every 4th data frame.  If you press negative the trend is reversed.  You can slow down the playback as well in this
  mode in that a data rate of 1/2 means a data frame is held for 2 unit cycles.
- **Use 24 Hour Clock:** This toggles between a 12 hour clock using `am` and `pm` and a 24 hour clock.
- **Show Mission/Sim Time:** This toggles the time bar to show either the simulation elapsed time or the mission
  date and time.  Note that if the Basilisk simulation doesn't set an epoch date than January 1st, 2019, 00:00am
  is assumed by the simulation.
- **Show Data Rate**: This toggle shows the data frame rate.  If this is 1, then every data rate is being shown.
  If the rate is 2, then only every 2nd data frame is shown.  A data rate of 1/2 means a frame is held for
  one rendering cycle to slow down the simulation.
- **Show FPS**: This toggles on the frames-per-second on the lower right of the screen


``Cameras`` Menu Item
---------------------
Use **Change Main Camera Target** to select a spacecraft or celestial body.
In desktop spacecraft view, **Tracking Point** lets you follow **Body Origin (B)**
or **Center of Mass (C)** without changing the camera direction or zoom.
**Show CM Marker** is the same switch as **View → Show Center of Mass**.
By default it is on for C and off for B. Vizard remembers your choice for each.
If the current target has no mass data, Vizard follows B. See
:ref:`vizardCenterOfMass` for the corresponding script options.

The ``Cameras`` menu list contains 2 default camera options that can be turned on.  Selecting either camera
1 or camera 2 will open a stand-alone camera view as shown below.  Finally, if more camera views are required,
these can be added with the *Add Camera* menu option. Within a camera panel the user can
select from which object the camera is
simulated, and where this camera is pointing.  Below the camera is selected to point camera along a body fixed vector.

.. image:: ../_images/static/vizard-imgCamera1.jpg
   :align: center
   :width: 90 %

In this second illustration the camera is chosen to point toward another simulation object such as the Earth.
Here the user can select to point the camera at the target (nadir), along the velocity direction (along-track)
or orbit-normal,.

.. image:: ../_images/static/vizard-imgCamera2.jpg
   :align: center
   :width: 90 %

If you press the snap shot icon on the lower right of the camera panel, then the camera view is captured and stored
as a PNG image within the user's home directory.

.. _vizardImportModelGUI:

Import a Custom Shape Model
---------------------------

To try a spacecraft model during playback, choose **File > Import Model**.
The :ref:`custom model guide <vizardCustomModels>` includes a sample GLB
and explains how to prepare materials.

.. image:: ../_images/static/vizard-ImgCAD-2.jpg
   :align: center
   :width: 90 %

Choose the file type, then open your ``.glb`` or ``.obj`` file. For an OBJ,
keep the referenced material file and texture images in their original
relative locations.

.. image:: ../_images/static/vizard-ImgCAD-3.jpg
   :align: center
   :width: 90 %

Check the model center and bounding box. Adjust the origin offset, rotation
and scale to match the simulated body. Use meters for spacecraft and
kilometers for celestial bodies. Click **Apply Settings**.

.. image:: ../_images/static/vizard-ImgCAD-4.jpg
   :align: center
   :width: 90 %

Select the target objects and the model, then click **Apply Model to Selected
Objects**. You can also choose a primitive shape such as a sphere, cylinder
or cube. To apply the same model whenever a scenario loads, use
:ref:`vizSupport.createCustomModel() <vizardCreateCustomModel>` in Basilisk.

.. image:: ../_images/static/vizard-ImgCAD-5.jpg
   :align: center
   :width: 90 %


Built-In CAD Models of Celestial Bodies
---------------------------------------

While custom CAD shapes can be imported to display celestial bodies and spacecraft shapes,
Vizard has several built-in models that are automatically applied if the body has the
corresponding name.  For the gravitational bodies, :ref:`vizInterface` uses by default
the string ``planetName`` in the ``GravBodyData()`` structure as the gravity body label.  If
the optional string ``displayName`` is set, this this gravity body label over-rides the ``planetName``
string.  This is handy in that sometimes the gravity body might have an unintuitive Spice ID or name,
and the user wishes to label the planet with a more common name such as ``earth``, ``mars``, etc.
Further, or override the auto-shape selection and specify a specific shape, use the
``modelDictionaryKey`` string to specify CAD model to be used.  This allows the CAD keyword and the
planet label to be different.

This gravity body label is used in Vizard to select a default shape.  For example, Vizard seeks
for the label ``earth`` (regardless of capitalization) and will find it in ``earth``, ``earth_planet_data``, etc.
The following table is the list of built-in Vizard celestial bodies.

.. list-table:: Build-In Vizard Celestial Body Shapes
    :widths: 25 25 50
    :header-rows: 1

    * - Vizard Keyword
      - Features
      - Satellites
    * - Mercury
      -
      -
    * - Venus
      - atmospheric shader
      -
    * - Earth
      - atmospheric shader
      - moon
    * - Mars
      - atmospheric shader
      - Phobos, Deimos
    * - Jupiter
      -
      -
    * - Saturn
      -
      -
    * - Uranus
      -
      -
    * - Neptune
      -
      -
    * - Bennu
      -
      -
    * - Ryugu
      -
      -


Advanced Options
----------------

``File/Compress Messages`` Option
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This option will compress the number of stored vizMessages from the current run. This feature is especially useful during multi-day live streaming simulation runs when the number of saved :ref:`vizInterface` can grow too large for the app to continue running.

Selecting this option brings up a settings panel that allows the user to specify how many messages should be retained. For example, if the user opts to retain 1/2  stored messages, Vizard will delete every other message in the :ref:`vizInterface` dictionary, reducing the Vizard memory footprint.

.. warning::

   Compression can be applied when running the Vizard from a :ref:`vizInterface` archive file *or* when live streaming. Please note that the compression cannot be reversed, but that the archive file, if in use, will not be changed.


Sprite Representation of Space Objects
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
When several spacecraft are present, Vizard normally draws distant spacecraft
as two-dimensional markers in planet and heliocentric views. A close-up normally
shows the three-dimensional spacecraft. If a Basilisk script sets
:ref:`alwaysShowAsSprite <vizardAlwaysShowAsSprite>`, that spacecraft stays a
marker even in close-up or when you disable sprites for the fleet.
The default marker is a white circle.
When spacecraft labels are enabled, a nearby marker no longer hides another
spacecraft's name. Earth and other solid bodies still block labels behind them.

Small sprites have a minimum selectable diameter of 12 display points. This
leaves their drawn size unchanged. A sprite directly under the pointer takes
priority. In a gap between small sprites, Vizard picks the nearest visible
center within reach. The hover name, context menu and double-click camera
selection all use this rule. Pause playback to select a moving object more easily.

Open **File > Settings > Sprites**. Move the **Spacecraft size** slider
from 1 to 20 to resize the whole fleet immediately. The default is 5. Moving
the slider overrides scripted sizes and saves your preference for recordings
that omit the setting. Select the spacecraft and click **Use script** to
resume their recorded sizes and styles.

To edit colors, select one or more spacecraft, choose a geometric shape,
then use the color buttons and sliders to set the fill, outline and blink rates.
Zero width hides the outline. **Apply Sprite to Selected Objects** overrides the
recording for your selection. **Allow blinking** controls all spacecraft, including scripted markers.

See :ref:`vizardSpriteStyles` for a Basilisk example that updates these properties.

.. image:: ../_images/static/vizard-sprite-styles.png
   :alt: Sprite controls with a blue fill and an orange outline blinking at 1.75 Hz
   :align: center
   :width: 90 %
