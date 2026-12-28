
.. _vizardSettings:

BSK Scripting Settings
======================

.. image:: /_images/static/basiliskVizardLogo.png
       :align: right
       :scale: 50 %

Overview
--------

A Basilisk Python script can set the initial :ref:`vizard` display options for a recording.
When playback starts, each scripted option overrides the corresponding saved preference
or factory default. If the user changes an option during playback, the new value takes
precedence. Seeking within the recording does not reapply the scripted settings.

When calling the ``enableUnityVisualization`` macro method a copy of the
vizInterface module is returned. All scriptable Vizard settings are
stored inside the ``settings`` variable. For example, to set the Vizard
ambient lighting the following code is used:

.. code-block:: python

	viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject, saveFile=fileName)
	viz.settings.ambient = 0.5

Here ``scObject`` is a :ref:`spacecraft` instance.  This can also be a list of spacecraft objects
for a multi-satellite simulation:

.. code-block:: python

	viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject1, scObject2, scObject3]
	                                          , saveFile=fileName)

The spacecraft names are pulled from ``scObject.ModelTag``.
If a setting is not provided, then the Vizard
defaults are used. This allows the user to specify just a few or a lot
of settings, as is appropriate.

Listing of all BSK Scriptable Vizard Settings
---------------------------------------------

Omitting an option keeps the user's saved preference, or the factory default if no
preference has been saved.

General Settings
~~~~~~~~~~~~~~~~
The following settings can be set directly using::

    viz.settings.variableName = value

Note that for setting flags 1 means turn on, -1 means turn off, and a setting of 0 tells Vizard to use its own
default setting for that behavior.

.. list-table:: Vizard Simulation Parameters Read at Start Up
    :widths: 10 10 80
    :header-rows: 1

    * - Variable
      - Type
      - Description
    * - **Labels**
      -
      -
    * - ``showCSLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the coordinate system labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showSpacecraftLabels``
      - (-1,0,1)
      - Show (1) or hide (-1) spacecraft labels. Zero uses the Vizard default.
        See :ref:`vizardDynamicLabels` for individual overrides.
    * - ``showCameraLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the camera labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showLightLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the light labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showCelestialBodyLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the celestial body labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showLocationLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) labels for a celestial body or spacecraft location. Value of 0
        (protobuffer default) to use viz default.
    * - ``showQuadMapLabels``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) labels for QuadMap regions. Value of 0 (protobuffer default) to use viz default.
    * - **Coordinate Frame Settings**
      -
      -
    * - ``spacecraftCSon``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the spacecraft coordinate axes. Value of 0 (protobuffer default) to use
        viz default.
    * - ``planetCSon``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the planet coordinate axes. Value of 0 (protobuffer default) to use viz default.
    * - ``showHillFrame``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the orbit Hill frame of the spacecraft camera target. Value of 0
        (protobuffer default) to use viz default.
    * - ``showVelocityFrame``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the orbit velocity frame of the spacecraft camera target. Value of 0
        (protobuffer default) to use viz default.
    * - **Orbit Line Settings**
      -
      - See :ref:`vizardLineVisibility` to select individual spacecraft.
    * - ``orbitLinesOn``
      - (-1,0,1,2)
      - Toggle to show osculating orbit lines. Value of 0 (protobuffer default) to use viz default,
        -1 for false, 1 for relative to parent body, 2 for relative to chief spacecraft body.
    * - ``orbitLineSegments``
      - int
      - Number of line segments to use when drawing an osculating orbit lines or
        osculating ground track lines.
        Value of 0 (protobuffer default) to use viz default or any value greater than or equal to 4.
    * - ``relativeOrbitRange``
      - int
      - +/- Angular range in degrees of the osculating trajectory to show. Value of 0 (protobuffer default) to use
        viz default or any value greater than or equal to 1.
    * - ``relativeOrbitFrame``
      - (0,1,2)
      - Flag to set with respect to which frame the spacecraft relative orbit trajectory is drawn. Value of 0
        (protobuffer default) or 1 to use Hill Frame, 2 to use Velocity Frame.
    * - ``trueTrajectoryLinesOn``
      - (-1,0,1,2,3,4,5)
      - Toggle to show true orbit lines. Value of 0 (protobuffer default) to use viz default, -1 for false,
        1 to use inertial positions, 2 for relative to chief spacecraft body, 3 for relative to a celestial body,
        4 for rotating frame of two celestial bodies, 5 for fixed frame of spacecraft or celestial body.
    * - ``truePathRelativeBody``
      - string
      - String of the celestial body name to plot the true path trajectory line[s] against, empty string to use the
        spacecraft's primary body.
    * - ``truePathRotatingFrame``
      - string
      - String must contain the names of two distinct celestial bodies, separated by a space, to define the desired
        rotating frame for plotting true path trajectories.
    * - ``truePathFixedFrame``
      - string
      - String of the spacecraft or celestial body name whose rotation matrix will provide the fixed frame to plot the
        true path trajectory against.
    * - ``osculatingOrbitLineRange``
      - float(2)
      - Minimum and maximum angles to draw the osculating orbit lines
    * - ``osculatingGroundTrackRange``
      - float(2)
      - Minimum and maximum angles to draw the osculating ground track lines
    * - **Spacecraft Settings**
      -
      -
    * - ``viewCameraBoresightHUD``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the camera boresight line. Value of 0 (protobuffer default) to use viz default.
    * - ``viewCameraFrustumHUD``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the camera cone. Value of 0 (protobuffer default) to use viz default.
    * - ``viewCameraViewHUD``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the camera image in HUD. Value of 0 (protobuffer default) to use viz default.
    * - ``defaultThrusterColor``
      - int(4)
      - RGBA color values between (0,255).  Default values of -1 makes Vizard use the default thruster plume color
        You can use ``vizSupport.toRGBA255("red")`` to convert common color names to RGBA values.
    * - ``defaultThrusterPlumeLifeScalar``
      - double
      - Value of 1.0 or 0.0 to use viz default, values between 0 and 1 will decrease the length of all thruster plumes,
        >1 will increase lengths of all thruster plumes.
    * - **Sprites**
      -
      -
    * - ``defaultSpacecraftSprite``
      - string
      - Set sprite for ALL spacecraft through shape name and optional int RGB color values [0,255].
        Possible settings: ``CIRCLE``, ``SQUARE``, ``STAR``, ``TRIANGLE`` or ``bskSat`` for a 2D spacecraft
        sprite of the bskSat shape.  Default value is empty yielding a white ``CIRCLE``.
        Use ``vizSupport.setSprite("STAR", color="red")``. See :ref:`vizardSpriteStyles`
        for outlines, blinking and dynamic updates.
    * - ``spacecraftSpriteSize``
      - 1 to 20
      - Set the size of all spacecraft markers. Omit it or use -1 to keep the viewer preference
        (initially 5). See :ref:`vizardSpriteStyles` to size one spacecraft or resize it during a run.
    * - ``showSpacecraftAsSprites``
      - (-1,0,1)
      - Show distant spacecraft as sprites (1) or keep the 3D models (-1).
        The default (0) enables sprites for multiple spacecraft. On the desktop,
        :ref:`alwaysShowAsSprite <vizardAlwaysShowAsSprite>` takes priority for an individual spacecraft.
    * - ``showCelestialBodiesAsSprites``
      - (-1,0,1)
      - Flag to show celestial bodies as sprites if their visual size gets too small (1). Value of -1 or 0
        (protobuffer default) to use viz default.
    * - **Location Settings**
      -
      -
    * - ``showLocationCones``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) a cone protruding from a celestial body or spacecraft location. Value of 0
        (protobuffer default) to use viz default.
    * - ``showLocationCommLines``
      - (-1,0,1)
      - Show (1) or hide (-1) geometric access lines for the fleet.
        Zero keeps the Vizard default. Use :ref:`per-spacecraft overrides <vizardLocationLinks>`
        to show only selected spacecraft or active transfers.
    * - ``useSimpleLocationMarkers``
      - (-1,0,1)
      - Flag to use simplified Location markers (no cones, range, or communication lines) when the number of
        locations is greater than 100 (1), or force use of full-featured Location (-1). Value of 0 (protobuffer
        default) to use viz default.
    * - **View Settings**
      -
      -
    * - ``skyBox``
      - String
      - Used determine what star background should be shown. The empty string "" provides default NASA SVS Starmap,
        “ESO” shows the ESO Milky Way skybox, “black” provides a black background, or the user can provide a
        filepath to custom background image file.
    * - ``atmospheresOff``
      - (-1,0,1)
      - Flag to disable the atmosphere effect on celestial bodies (1). Value of -1 or 0 (protobuffer default) to use
        viz default.
    * - ``forceStartAtSpacecraftLocalView``
      - (-1,0,1)
      - Flag to force Vizard to initialize in spacecraft-view on start up (1). Value of -1 or 0 (protobuffer default)
        to use viz default.
    * - ``spacecraftPlanetViewSizeFactor``
      - float or ``None``
      - Size of spacecraft in Planet View relative to the factory size.
        See :ref:`vizardSizeMultipliers`.
    * - ``scViewToPlanetViewBoundaryMultiplier``
      - int
      - Multiplier x 1000m to set the boundary at which the spacecraft local view transitions to planet view.
        Valid range from 1 to 10 or 0 to use viz default.
    * - ``spacecraftHelioViewSizeFactor``
      - float or ``None``
      - Size of spacecraft in Solar System View relative to the factory size.
        See :ref:`vizardSizeMultipliers`.
    * - ``planetViewToHelioViewBoundaryMultiplier``
      - int
      - Multiplier x (10000 * current planet local scale) at which the planet view transitions to the solar
        system view. Valid range from 1 to 10 or 0 to use viz default.
    * - ``celestialBodyHelioViewSizeFactor``
      - float or ``None``
      - Size of celestial bodies in Solar System View relative to the factory size.
        See :ref:`vizardSizeMultipliers`.
    * - ``spacecraftOrbitLineWidth``
      - double
      - Values greater than 0 to scale spacecraft orbit line width, value of 0 (protobuffer default) to use viz default.
    * - ``celestialBodyOrbitLineWidth``
      - double
      - Values greater than 0 to scale celestial body orbit line width, value of 0 (protobuffer default) to use
        viz default.
    * - ``linesAndFramesLineWidth``
      - double
      - Value of 0 (protobuffer default) to use viz default, values greater than 0 to scale general line widths
    * - ``useLineRenderersForTargetLinesAndFrames``
      - int
      - Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true
    * - ``showOsculatingGroundTrackLines``
      - (-1,0,1)
      - Show osculating ground tracks for the fleet (1), hide them (-1), or use
        the viewer default (0). See :ref:`vizardLineVisibility` for individual selections.
    * - ``showTruePathGroundTrackLines``
      - (-1,0,1)
      - Show recorded ground tracks for the fleet (1), hide them (-1), or use
        the viewer default (0). See :ref:`vizardLineVisibility` for individual selections.
    * - **Lighting Settings**
      -
      -
    * - ``ambient``
      - double
      - Float value between 0.0 and 1.0 to specify the ambient Vizard lighting.
    * - ``spacecraftShadowBrightness``
      - double
      - Control the ambient light specific to spacecraft objects, value between 0 and 1, use negative value
        to use viz default.
    * - ``planetshineMultiplier``
      - double
      - Scale the sunlight reflected onto spacecraft by nearby bodies. Use ``0`` for off,
        ``1`` for normal strength (factory default) or ``2`` for double strength.
        Fractional values are supported. Omit it or use ``-1`` to keep the saved preference.
        See :ref:`vizardPlanetshine`.
    * - ``sunIntensity``
      - double
      - Multiplier for the intensity of the light being used as the main light source or sun, value of 0 to use
        viz default.
    * - ``attenuateSunLightWithDistance``
      - (-1,0,1)
      - Flag to reduce brightness of sun lighting with the square of the distance from the sun (1). Value of -1 or
        0 (protobuffer default) to use viz default.
    * - **Main Camera Settings**
      -
      -
    * - ``spacecraftReflectionQuality``
      - int
      - Reflection quality for the spacecraft in close-up view. Use ``0`` for Off (none),
        ``1`` for Low, ``2`` for Medium (factory default) or ``3`` for High.
        Omit it or use ``-1`` to keep the saved preference. See :ref:`vizardSpacecraftReflections`.
    * - ``heliocentricShadowLimit``
      - int
      - Maximum number of spacecraft with detailed self-shadows in heliocentric view.
        Use ``-1`` (Basilisk default) to keep the user's preference, ``0`` for off,
        or ``1``, ``4``, ``10``, ``16`` or ``32``. See :ref:`vizardHeliocentricShadowLimit`.
    * - ``mainCameraTarget``
      - string
      - If valid spacecraft or celestial body name is provided, the main camera will be targeted at
        that body at start.
    * - ``mainCameraTrackingPoint``
      - string
      - In spacecraft view, track the body origin (``"B"``, factory default) or the aggregate
        center of mass (``"C"``). Leave empty to keep the user preference.
        See :ref:`vizardCenterOfMass`.
    * - ``showCenterOfMass``
      - int
      - Show (``1``) or hide (``-1``) the marker for the initial tracking point.
        Use ``0`` to keep the user preference. By default the marker is visible when
        following C and hidden when following B.
    * - ``keyboardAngularRate``
      - pos. double
      - Non-dimensional angular rate at which the camera rotates with keyboard hot-keys.
    * - ``keyboardZoomRate``
      - pos. double
      - Non-dimensional speed at which the camera zooms in and out with keyboard hot-keys.
    * - **Playback Settings**
      -
      -
    * - ``messageBufferSize``
      - int
      - [bytes] Maximum size of vizMessages to be loaded into memory at one time,
        -1 to force loading of entire file into memory, 0 to use viz default.
    * - **GUI Settings**
      -
      -
    * - ``customGUIReferenceHeight``
      - double
      - [pixels] Leave unset or use 0 or -1 for the user's :ref:`desktop interface size <vizardInterfaceSize>`.
        A value above 300 requests the legacy mode in which the interface scales with
        window height. For example, 768 gives a scale of 2 at a height of 1536 pixels.
    * - ``show24hrClock``
      - (-1,0,1)
      - Flag to make mission date/time use a 24h clock instead of a 12h clock with AM/PM (1). Value of -1 or 0
        (protobuffer default) to use viz default.
    * - ``showDataRateDisplay``
      - (-1,0,1)
      - Flag to show (1) or hide (-1) the data rate. Value of 0 (protobuffer default) to use viz default.
    * - ``showMissionTime``
      - (-1,0,1)
      - Flag to show the mission time instead of the simulation time (1). Value of -1 or 0 (protobuffer default)
        to use viz default.
    * - **Live Communication Settings**
      -
      -
    * - ``keyboardLiveInput``
      - string
      - String of alphanumeric key inputs to listen for during 2-way communication.


While the prior settings are only read once during start up, the following settings are checked
with every message being sent.  The following live settings can be set directly using::

    viz.liveSettings.variableName = value

.. list-table:: Vizard Simulation Parameters Read Live
    :widths: 10 10 80
    :header-rows: 1

    * - Variable
      - Type
      - Description
    * - ``targetLineList``
      - ``std::vector<PointLine>``
      - vector of lines between 2 scenario targets.  This list is redrawn on each update step,
        thus the line properties can change with time.
    * - ``relativeOrbitChief``
      - string
      - If valid spacecraft name provided, the relative orbit chief spacecraft will be set to that spacecraft
        object. Setting the string to ``AUTO`` or leaving this field empty will select the camera target
        spacecraft as the chief.
    * - ``terminateVizard``
      - bool
      - If true, Vizard application will immediately shut down and exit
    * - ``playbackPaused``
      - bool
      - If true, Vizard application will immediately shut down and exit
    * - ``playbackInRealTime``
      - int
      - If +1, Vizard will playback in real time, if -1 then playback will be at frame rate, 0 is Vizard default
    * - ``playbackMultiplier``
      - int
      - Sets playback speed (either frame rate or real time) to 2^playbackMultiplier

.. _vizardCenterOfMass:

Tracking the Center of Mass
~~~~~~~~~~~~~~~~~~~~~~~~~~~

In Vizard 2.5, use **Cameras → Tracking Point** to keep either the body origin B
or the aggregate center of mass C centered as a spacecraft rotates or deploys an
arm. To start with the desktop main camera following C and the marker visible,
set these options after calling ``enableUnityVisualization()``.

.. code-block:: python

    viz.settings.mainCameraTrackingPoint = "C"
    viz.settings.showCenterOfMass = 1
    viz.settings.spacecraftCSon = 1  # Optional, shows the axes at B and a dashed line to C.

Use **Cameras → Show CM Marker** or **View → Show Center of Mass** to toggle
the symbol, its C label and the dashed line. The line appears when the body axes
are on. Vizard remembers a separate choice for each tracking point. For example,
switch to B and enable the marker to see C move relative to the body.
Script settings apply at launch. Your changes during playback survive pauses,
time jumps and spacecraft switches.

**Which point do the orbits follow?** Both the osculating orbit and the actual
trajectory follow C, whichever point the camera tracks. The osculating orbit
uses the position and velocity of C at the displayed instant. The actual
trajectory uses the recorded positions of C. The Hill and velocity frames also
use the motion of C relative to the parent body.

The model, body axes and instrument mounts stay referenced to B. When a
spacecraft defines a **Body-Fixed Frame**, its origin stays at B as its mass
distribution changes. Use **Spacecraft Relative** to measure motion relative
to the chief spacecraft's C.

For a standard Basilisk spacecraft, ``vizSupport`` connects ``scMassOutMsg``
automatically. Each synchronized sample provides the body-frame displacement
``c_B`` in meters. Basilisk supplies the inertial velocity ``v_CN_N`` from
``scStateOutMsg`` when it differs from the velocity of B. If mass data is
unavailable, including in older recordings, Vizard uses B and hides the marker.
A zero displacement is valid, even if the two points have different velocities.

Try ``useCMOffset=True`` in :ref:`scenarioBasicOrbit` for a fixed offset, then
:ref:`scenarioRoboticArm` to see C move as two 150 kg links deploy.

.. _vizardPlanetshine:

Planet Glow
~~~~~~~~~~~

When the main camera tracks a spacecraft or an attached part in a local view,
Vizard estimates how much sunlight nearby planets and moons reflect onto the
spacecraft. The light depends on each body's color, apparent size and illuminated
phase. For example, Earth adds a cool tint to surfaces facing its sunlit side.
The simulation must supply the reflecting body. If the recording omits the
Sun, Vizard uses the direction and intensity of the scene's fallback light
to estimate the reflected sunlight. Include the Sun to use its simulated
position. Planet glow is inactive in heliocentric view.

To start with half the usual reflected light, set the multiplier after calling
``enableUnityVisualization()`` and before initializing the simulation.

.. code-block:: python

    viz.settings.planetshineMultiplier = 0.5  # [-]

The multiplier accepts any finite value from ``0.0`` to ``2.0``, inclusive.
At ``0.0``, Vizard skips the planet glow calculation. At ``1.0``, it uses the
normal intensity. At ``2.0``, it doubles only the reflected light. Direct sunlight,
ambient lighting and :ref:`vizardSpacecraftReflections` remain independent.

Omit the option or set it to ``-1.0`` to keep the saved preference, which defaults
to ``1.0``. Other values outside the range and non-finite values raise a
``BasiliskError`` and stop the simulation. The recording sets the initial value
without changing the saved preference. During playback, use **File > Settings >
General > Planet Glow** to adjust the multiplier. Your choice takes precedence
and is saved for future recordings.

.. _vizardSpacecraftReflections:

Spacecraft Reflections
~~~~~~~~~~~~~~~~~~~~~~

To start a recording at Medium even if the user previously selected another
quality, set this option after calling ``enableUnityVisualization()``.

.. code-block:: python

    viz.settings.spacecraftReflectionQuality = 2

This setting applies to the main camera as it follows different spacecraft.
In close-up view, Vizard captures the surrounding planets and rings for reflective
surfaces such as solar panels. Low, Medium and High use 256, 512 and 1024 pixels
per side of each cubemap face, respectively. Off disables the capture. The model's
material still determines how shiny the surface looks.

Omit the setting or use ``-1`` to keep the saved preference. With no saved preference,
Vizard uses Medium. Unsupported values raise a ``BasiliskError`` and stop the simulation.
The script applies only at launch and leaves the saved preference unchanged.
To override it during playback, choose **File > Settings > Main Camera > Spacecraft
Reflections**. This control is disabled when the Unity graphics quality level
disables real-time reflection probes.

.. _vizardHeliocentricShadowLimit:

Heliocentric Shadow Limit
~~~~~~~~~~~~~~~~~~~~~~~~~

For example, to start a recording with detailed self-shadows on up to four
spacecraft, set the limit after calling ``enableUnityVisualization()``.

.. code-block:: python

    viz.settings.heliocentricShadowLimit = 4

Vizard gives the tracked spacecraft priority, then assigns the remaining slots
to the largest visible spacecraft models on screen. Sprites do not use slots.
Setting the limit to ``0`` disables self-shadows while preserving the independent
Sun direction for each model.

Omit the setting or use ``-1`` to keep the saved preference. The Vizard factory
default is ``10``. Unsupported values raise a ``BasiliskError`` and stop the simulation.
The recording overrides the limit only at launch and leaves the saved preference unchanged.
To change the limit during playback, choose **File > Settings > Main Camera >
Heliocentric Shadow Limit**.

.. _vizardSizeMultipliers:

Model Size Factors
~~~~~~~~~~~~~~~~~~

To make spacecraft twice as large in Planet View, set
``viz.settings.spacecraftPlanetViewSizeFactor = 2.0``. At the same zoom,
``0.5`` halves the factory size and ``1.0`` selects the factory size.
Each control applies to one view and object type. ``Helio`` means Solar
System View. Spacecraft View and sprite sizes stay unchanged.

.. code-block:: python

    viz.settings.spacecraftPlanetViewSizeFactor = 2.0  # [-] Double the spacecraft in Planet View
    viz.settings.spacecraftHelioViewSizeFactor = 1.0  # [-] Factory size in Solar System View
    viz.settings.celestialBodyHelioViewSizeFactor = 0.5  # [-] Half-size bodies in Solar System View

**Saved preferences.** Omit a factor or assign ``None`` to use the viewer's
saved preference. For example, if someone saved ``1.5``, omitting the factor
keeps that size. An explicit ``1.0`` shows the factory size for this scenario
and leaves the saved ``1.5`` intact. Without a saved preference Vizard uses
the factory size. A factor must be a positive, finite number in Vizard's
display range. Invalid values raise ``ValueError``.

Try :ref:`scenarioOrbitLineVisibility` and change **Spacecraft in Planet View**
under **File > Settings > General > Model Size**. Compare the two 3D imagers
with the gray markers.

**Existing scripts and recordings.** The older fields store absolute
scales. Both names read and write the same value, so use one name per
setting. To convert an old value to a factor, divide it by the factory scale.

.. list-table::
    :header-rows: 1

    * - Absolute field on ``viz.settings``
      - Factory scale
      - Relative property on ``viz.settings``
    * - ``spacecraftSizeMultiplier``
      - ``5.0``
      - ``spacecraftPlanetViewSizeFactor``
    * - ``spacecraftHelioViewSizeMultiplier``
      - ``5.0``
      - ``spacecraftHelioViewSizeFactor``
    * - ``celestialBodyHelioViewSizeMultiplier``
      - ``10.0``
      - ``celestialBodyHelioViewSizeFactor``

For example, ``spacecraftSizeMultiplier = 2.0`` still means ``2.0 / 5.0``,
or 40% of the factory size. The new factor ``2.0`` sends an absolute scale
of ``10.0``. Assigning ``None`` to a factor sends ``-1``. If a legacy
scale is zero, negative, nonfinite or outside Vizard's display range,
the factor reads as ``None`` and Vizard keeps the saved preference.

Setting Actuator GUI Options
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

To specify the actuator GUI settings use the ``setActuatorGuiSetting``
helper method in Python. An example is::

   vizSupport.setActuatorGuiSetting(viz, viewRWPanel=True, viewRWHUD=True)

The following table includes the keyword options for this method.

.. list-table:: GUI Parameter Options
    :widths: 10 10 20 100
    :header-rows: 1

    * - Variable
      - Type
      - Required
      - Description
    * - ``viewThrusterPanel``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the thruster panel. Value of 0 (protobuffer default) to use viz default.
    * - ``viewThrusterHUD``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the thruster particle streams. Value of 0 (protobuffer default) to use viz default.
    * - ``showThrusterLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the thruster labels. Value of 0 (protobuffer default) to use viz default.
    * - ``viewRWPanel``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the reaction wheel panel. Value of 0 (protobuffer default) to use viz default.
    * - ``viewRWHUD``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the reaction wheel disks configuration outside the spacecraft. Value of 0 (protobuffer default) to use viz default.
    * - ``showRWLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the reaction wheel labels. Value of 0 (protobuffer default) to use viz default.
    * - ``spacecraftName``
      - string
      - No, sc name default
      - Specify which spacecraft should show actuator information. If not provided then
        the ``viz.spacecraftName`` is used.

Setting Instrument GUI Options
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

To specify the instrument GUI settings use the ``setInstrumentGuiSetting``
helper method in Python. An example is::

   vizSupport.setInstrumentGuiSetting(viz, viewCSSPanel=True, viewCSSCoverage=True)

The following table includes the keyword options for this method.

.. list-table:: GUI Parameter Options
    :widths: 10 10 20 100
    :header-rows: 1

    * - Variable
      - Type
      - Required
      - Description
    * - ``viewCSSPanel``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the CSS panel. Value of 0 (protobuffer default) to use viz default.
    * - ``viewCSSCoverage``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the CSS coverage spheres. Value of 0 (protobuffer default) to use viz default.
    * - ``viewCSSBoresight``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the CSS boresight axes. Value of 0 (protobuffer default) to use viz default.
    * - ``showCSSLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) the CSS labels. Value of 0 (protobuffer default) to use viz default.
    * - ``spacecraftName``
      - string
      - No, sc name default
      - Specify which spacecraft should show actuator information. If not provided then
        the ``viz.spacecraftName`` is used.
    * - ``showGenericSensorLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) generic sensor labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showTransceiverLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) transceiver labels. Value of 0 (protobuffer default) to use viz default.
    * - ``showTransceiverFrustum``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) transceiver frustums. Value of 0 (protobuffer default) to use viz default.
    * - ``showGenericStoragePanel``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) generic storage panels. Value of 0 (protobuffer default) to use viz default.
    * - ``showMultiShapeLabels``
      - (-1,0,1)
      - No
      - Show (1) or hide (-1) MultiShape labels. Value of 0 (protobuffer default) to use viz default.


Defining a Pointing Line
~~~~~~~~~~~~~~~~~~~~~~~~

Vizard can create a heading line from one object to another. For
example, it might be handy to create a line from the spacecraft pointing
towards the sun direction, or from the spacecraft towards Earth to know
how the antennas should point. These pointing lines can be scripted from
Basilisk as well using using a helper function ``createPointLine()``:

.. code-block::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject, saveFile=fileName)
    vizSupport.createPointLine(viz, toBodyName='earth_planet_data', lineColor=[0, 0, 255, 255])
    vizSupport.createPointLine(viz, toBodyName=“sun_planet_data”, lineColor=“yellow”)]

The ``createPointLine`` support macro requires the parameters ``toBodyName`` and ``lineColor`` to be
defined. The parameter ``fromBodyName`` is optional. If it is not
specified, then the ``viz.spacecraftName`` is used as a default origin.
The ``lineColor`` state can be either a string containing the color
name, or a list containing RGBA values. The support macro converts this
into the required set of numerical values.

Each pointing line message contains the three variables listed in the
next table.

.. list-table:: Pointing Line Parameter Options
    :widths: 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Required
      - Description
    * - ``fromBodyName``
      - string
      - No, sc name default
      - contains the name of the originating body
    * - ``toBodyName``
      - string
      - Yes
      - contains the name of the body to point towards
    * - ``lineColor``
      - int(4)
      - Yes
      - color name or array on integer values specifying the RGBA values between 0 to 255


Defining Keep In/Out Cones
~~~~~~~~~~~~~~~~~~~~~~~~~~

Vizard can create cones relative to the spacecraft which illustrated if
a body axis is within some angle to the sun (i.e. keep in cone), or if a
sensor axis is outside some angle to the sun (i.e. keep out cone). These
cones can be setup in Vizard, but can also be scripted from Basilisk
using the helper function ``createConeInOut``:

.. code-block::

	viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject, saveFile=fileName)
	vizSupport.createConeInOut(viz, toBodyName='earth', coneColor='teal',
                               normalVector_B=[1, 0, 0], incidenceAngle=30\ macros.D2R, isKeepIn=True,
                               coneHeight=5.0, coneName=‘sensorCone’)
	vizSupport.createConeInOut(viz,toBodyName='earth', coneColor='blue', normalVector_B=[0, 1, 0],
                               incidenceAngle=30\ macros.D2R, isKeepIn=False, coneHeight=5.0, coneName=‘comCone’)]

The following table illustrates the
arguments for the ``createConeInOut`` method:

.. list-table:: Keep In/Out Cones Parameter Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``isKeepIn``
      - bool
      -
      - Yes
      - make cone keep in (True) or keep out (False)
    * - ``fromBodyName``
      - string
      -
      - No, sc name default
      - contains the name of the originating body
    * - ``toBodyName``
      - string
      -
      - Yes
      - contains the name of the body to point towards
    * - ``lineColor``
      - int(4)
      -
      - Yes
      - color name or array on integer values specifying the RGBA  values between 0 to 255
    * - ``position_B``
      - float(3)
      - m
      - No, (0,0,0) default
      - position of the cone vertex
    * - ``normalVector_B``
      - float(3)
      - m
      - Yes
      - normal axis of the cone in body frame components
    * - ``incidenceAngle``
      - float
      - rad
      - Yes
      - angle of the cone
    * - ``incidenceAngle``
      - float
      - rad
      - Yes
      - height of the cone
    * - ``coneName``
      - string
      -
      - No
      - cone label name, if unspecified viz will autogenerate name


Defining the Vizard Camera View Panels
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Vizard can create a spacecraft relative camera panel. This functionality can be
controlled by using the ``createStandardCamera`` helper method.  The camera can
point in a body-fixed direction (``setMode=1``), or be aimed at a celestial target
(``setMode=0``).  Multiple camera panels can be setup at the same time, and
they can be attached to different spacecraft through the ``spacecraftName`` argument.

.. code-block:: python

	viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject, saveFile=fileName)
	vizSupport.createStandardCamera(viz, setMode=0, bodyTarget='earth', setView=0)
	vizSupport.createStandardCamera(viz, setMode=1, fieldOfView=60.*macros.D2R, pointingVector_B=[0.0, -1.0, 0.0])


The following table illustrates
the arguments for the ``createStandardCamera`` method.

.. list-table:: Standard Camera View Panel Parameter Options
    :widths: 15 10 10 15 50
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``spacecraftName``
      - string
      -
      - No, sc name default
      - name of the spacecraft with respect to which the camera is shown
    * - ``setMode``
      - int
      -
      - No, default is 1
      - 0 -> body targeting, 1 -> pointing vector
    * - ``showHUDElementsInImage``
      - int
      -
      - No
      - Shows HUD elements within image frame. Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true
    * - ``setView``
      - int
      -
      - No, default is 0
      - 0 -> Nadir, 1 -> Orbit Normal, 2 -> Along Track (default to nadir). This is a setting for body targeting mode.
    * - ``bodyTarget``
      - string
      -
      - No, default to first celestial body in messages
      - Name of body camera should point to. This is a setting for body targeting mode.
    * - ``fieldOfView``
      - float
      - rad
      - No, default is -1
      - camera edge-to-edge field of view in the camera vertical ``y`` axis, to use the Vizard default set it to -1
    * - ``pointingVector_B``
      - float(3)
      -
      - No, default is (0,0,0) for auto placement
      - Name of body camera should point to. This is a setting for pointing vector mode
    * - ``position_B``
      - float(3)
      - m
      - No, default is (0,0,0) for auto placement
      - If populated, ets camera  position relative to parent body coordinate frame in meters using B frame
        components.  If unpopulated camera is positioned automatically along camera view direction outside
        of parent body's mesh to prevent obstruction of view.
    * - ``displayName``
      - string
      -
      - No, Default is ``Standard Camera``
      - (optional) name that is used to label the camera window

.. image:: /_images/static/vizard-ImgCustomCam.jpg
   :align: center
   :width: 90 %

An instrument camera can point in any direction relative to its parent spacecraft.
Given a :ref:`vizInterface` instance ``viz`` returned by ``enableUnityVisualization``,
register an existing camera configuration message ``camMsg`` with::

    viz.addCamMsgToModule(camMsg)

Alternatively, ``vizSupport.createCameraConfigMsg`` creates and registers the
message in one call. Use a distinct ``cameraID`` for each instrument camera.
The helper accepts ``renderRate`` in seconds and stores it in nanoseconds in
the :ref:`CameraConfigMsgPayload`. For a ten-second interval, use::

    cameraConfig, cameraMsg = vizSupport.createCameraConfigMsg(
        viz, cameraID=1,
        fieldOfView=10.0 * macros.D2R,  # [rad]
        resolution=[1024, 1024],  # [pixel]
        renderRate=10.0,  # [s]
        cameraPos_B=[0.2, 0.1, 0.3],  # [m]
        sigma_CB=[-1.0 / 3.0, 1.0 / 3.0, -1.0 / 3.0],  # [-]
    )

To request images from Vizard over DirectComm, create ``viz`` with
``liveStream=True`` or ``noDisplay=True``. The helper leaves requests off.
Enable them before initializing the simulation by updating the message::

    cameraConfig.isOn = 1
    cameraMsg.write(cameraConfig)

Periodic screenshots are independent of DirectComm requests. To have Vizard
save them, set ``viz.saveCameraImagesInVizard = True`` before initializing
the simulation. This option defaults to ``False`` and applies to all instrument
cameras on that interface, including broadcasts and newly saved replays.
Each camera uses its own positive interval. See :ref:`vizardCameraCadence` for details.

The camera frame is illustrated in the following image.  It uses classical image image coordinates where ``x`` points
to the right, ``y`` point downwards and ``z`` points outward.  More information is availabe in section 2.4.1 of
Dr. Teil's `dissertation <http://hanspeterschaub.info/Papers/grads/ThibaudTeil.pdf>`_.

.. image:: /_images/static/imageFrame.jpg
   :align: center
   :width: 600px

The following table illustrates the possible variables for the
``createCameraConfigMsg()`` method.

.. list-table:: ``createCameraConfigMsg`` Parameter Options
    :widths: 15 10 10 15 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``cameraID``
      - int
      -
      - Yes
      - ID of the Vizard camera
    * - ``parentName``
      - string
      -
      - No, sc name default
      - name of the spacecraft with respect to which the camera is shown
    * - ``fieldOfView``
      - float
      - rad
      - yes
      - edge-to-edge field of view in the camera vertical ``y`` axis
    * - ``resolution``
      - int(2)
      -
      - yes
      - image sensor pixels
    * - ``renderRate``
      - float
      - s
      - No
      - Interval between captures. Zero (default) disables periodic screenshots and image requests.
    * - ``cameraPos_B``
      - float(3)
      - m
      - yes
      - camera  location relative to body frame in B frame components
    * - ``sigma_CB``
      - float(3)
      -
      - yes
      - camera orientation relative to the body frame in MRPs
    * - ``skyBox``
      - string
      -
      - No
      - Used to determine what star background should be shown. The empty string "" provides default NASA
        SVS Starmap, “ESO”  shows the ESO Milky Way skybox, “black” provides a black background, or the
        user can provide a filepath to custom  background image file.
    * - ``postProcessingOn``
      - int
      -
      - needed for any ``ppXXX`` parameters to work
      - flag to turn on any post-processing features of the camera.  Values are 0 (default) or 1.
    * - ``ppFocusDistance``
      - double
      -
      - No
      - Distance to the point of focus
    * - ``ppAperture``
      - double
      -
      - No
      - Ratio of the aperture (known as f-stop or f-number). The smaller the value is, the shallower the depth of field is.
    * - ``ppFocalLength``
      - double
      - m
      - No
      - Valid setting range: 0.001m to 0.300m.
    * - ``ppMaxBlurSize``
      - int
      -
      - No
      - Convolution kernel size of the bokeh filter, which determines the maximum radius of bokeh.
    * - ``updateCameraParameters``
      - int
      -
      - No
      - If true, commands camera to update Instrument Camera to current message's parameters
    * - ``renderMode``
      - int
      -
      - No
      - Value of 0 to render visual image (default), value of 1 to render depth buffer to image
    * - ``depthMapClippingPlanes``
      - double(2)
      - m
      - No
      - Set the bounds of rendered depth map by setting the near and far clipping planes when
        in renderMode=1 (depthMap mode). Default values of 0.1 and 100.
    * - ``showHUDElementsInImage``
      - int
      -
      - No
      - Shows HUD elements within image frame. Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true


If the ``renderMode`` is set to 1 the camera outputs a depth map.
Depth maps rendered by an Instrument Camera utilize Unity’s ``Linear01Depth`` shader helper macro
inside Vizard’s DepthMap shader. The macro linearizes the non-linear internal depth texture
whose precision is configuration and platform dependent to return a value between 0 and 1 where
1 is the maximum depth. Vizard’s DepthMap shader takes the value returned and encodes it as an
RGB color. The far clipping plane of the Instrument Camera determines the maximum depth of the
rendered texture and can be set as part of the camera configuration.

.. warning::

    The internal depth texture values are more accurate for objects closer to the camera. Error in
    the calculated depth increases with distance from the camera.


To decode the depth for a specific pixel, sample its color. If your color sampler returns float RGB
channel values between 0 and 1.0, calculate the depth as:

.. math::

	depth = (farClippingPlane)*\left[(pixelColor.r)+\left(\frac{pixelColor.g}{255}\right)+\left(\frac{pixelColor.b}{255^2}\right)\right]

If your color sampler returns an integer red channel value between 0 and 255, calculate the depth as:

.. math::

	depth = (farClippingPlane)*\left[\left(\frac{pixelColor.r}{255}\right)+\left(\frac{pixelColor.g}{255^2}\right)+\left(\frac{pixelColor.b}{255^3}\right)\right]


If the depth is equal to or greater than the far clipping plane of the instrument camera, the
pixel color will be white (255, 255, 255).

.. note::

    The color output shown on screen is dependent on the specific display used and may appear different, but the encoded values are accurate.



.. _vizardCreateCustomModel:

Assigning a Custom Model
~~~~~~~~~~~~~~~~~~~~~~~~

Call ``vizSupport.createCustomModel()`` after ``enableUnityVisualization()``
and before initializing the simulation. See :ref:`vizardCustomModels` for a
downloadable example, a comparison of GLB and OBJ materials and advice on
reflections.

To give two spacecraft the same model, pass their names in a list.

.. code-block:: python

    vizSupport.createCustomModel(
        viz, modelPath="./Assembly.glb", simBodiesToModify=["A", "B"]
    )

For playback, put ``Assembly.glb`` beside the saved ``.bin`` file. Start a
relative path with ``./`` or ``../`` to resolve it from that file's directory.
For live streaming, use absolute paths on the computer running Vizard.
The same rules apply to replacement textures and normal maps.

.. list-table:: Parameters for ``createCustomModel()``
    :widths: 26 21 53
    :header-rows: 1

    * - Parameter
      - Type
      - Meaning
    * - ``viz``
      - VizInterface
      - Required. The object returned by ``enableUnityVisualization()``.
    * - ``modelPath``
      - String
      - Required. Path to a ``.glb`` or ``.obj`` file, or a primitive name such as
        ``CUBE``, ``CYLINDER``, ``CAPSULE`` or ``SPHERE``.
    * - ``simBodiesToModify``
      - List of strings
      - Defaults to the first spacecraft. Use ``["ALL_SPACECRAFT"]`` for
        every spacecraft. Pass separate names for :ref:`moving parts <vizardMovingComponents>`.
    * - ``offset``
      - Three floats
      - Model origin offset along the body axes in meters. Defaults to ``[0, 0, 0]``.
    * - ``rotation``
      - Three floats
      - 3-2-1 Euler angles about the z, y and x axes in radians. Defaults to ``[0, 0, 0]``.
    * - ``scale``
      - Three floats
      - Scale factors along the body x, y and z axes. Defaults to ``[1, 1, 1]``.
    * - ``customTexturePath``
      - String
      - Optional path to a replacement texture, such as a PNG or JPEG.
        Use images up to 16,384 pixels on each side.
    * - ``normalMapPath``
      - String
      - Optional normal map used with ``customTexturePath``.
    * - ``shader``
      - Integer
      - OBJ materials only. Use ``-1`` (default) or ``0`` for Unity Standard
        (Specular setup), or ``1`` for Unity Standard.
    * - ``color``
      - String or four integers
      - Optional color name or RGBA values from 0 to 255 that override the material's base color.
    * - ``outlineColor``
      - String or four integers
      - Optional color name or RGBA values for the :ref:`3D outline <vizardModelOutlines>`.
    * - ``outlineWidth``
      - Float
      - Width from 0 to 8 display-scaled pixels. Defaults to 2 when an outline color is supplied.
    * - ``outlineBlinkHz``
      - Float
      - Blink rate in cycles per second of display time. Defaults to 0 for a steady outline.

.. tip::

    Omit ``customTexturePath``, ``normalMapPath`` and ``color`` to keep the
    model's own materials. A custom texture replaces imported materials and
    can change the appearance of reflective surfaces. Vizard loads an OBJ's
    referenced ``.mtl`` file and textures automatically.


.. _vizardModelOutlines:

Highlighting a 3D spacecraft
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

In Vizard 2.5, use an outline to highlight a spacecraft while keeping its
original colors, textures and reflections. Outlines are off by default.
Give each spacecraft a ``modelOutline`` or ``None``. This example highlights
only the target, even when both spacecraft use the built-in bskSat model.

.. code-block:: python

    targetOutline = vizSupport.modelOutline("springgreen", width=2)
    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, [observer, target],
        modelOutlineList=[None, targetOutline])

.. figure:: /_images/static/vizard-bskSat-outline.png
   :alt: Gold bskSat and its three solar panels with a thin green silhouette.
   :align: center
   :width: 75%

   A two-pixel outline follows the visible edges of bskSat.

For an imported model you can also set the outline when assigning the model.
The following call sets the initial outline on the named spacecraft.

.. code-block:: python

    vizSupport.createCustomModel(
        viz, modelPath="./Aura_27.obj", simBodiesToModify=[target.ModelTag],
        outlineColor="orange",
        outlineWidth=2,  # [px]
        outlineBlinkHz=1.0,  # [Hz]
    )

Widths are measured outward in display-scaled pixels from 0 to 8. Start
with 2. A width of 0 turns the outline off. A blink rate of 1 Hz gives
one pulse per second, even in accelerated playback. Pausing or clearing
**Allow blinking** under **File > Settings > Sprites** makes outlines steady.

**Changing the outline during a simulation**

Connect a message once and write a complete outline whenever the status changes.
Each write replaces the previous outline, including one set by ``createCustomModel``.

.. code-block:: python

    from Basilisk.architecture import messaging

    alert = messaging.VizModelOutlineMsg()
    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, [observer, target],
        modelOutlineInMsgList=[None, alert.addSubscriber()])

    # When a target is detected
    alert.write(vizSupport.modelOutline(
        "orange",
        width=4,  # [px]
        blinkHz=1.0,  # [Hz]
    ))

    # At a later simulation step, when the alert ends
    alert.write(vizSupport.modelOutline())

To carry the same status from a distant :ref:`sprite <vizardSpriteStyles>`
to a close-up model, use ``vizSupport.modelOutline(useSpriteEdge=True)``.
This follows the current edge color, width (up to 8 pixels) and blink rate.
Without a sprite edge the model has no outline.

The desktop main camera outlines visible, depth-writing spacecraft surfaces
and attached parts. Openings in the mesh can have their own edges. A planet
or a nearer spacecraft can hide the outline. Overlays, reflections, instrument
images and depth images do not receive outlines. Older players ignore this option.

In the default :ref:`scenarioSpriteObservation` recording, double-click any
sprite to see its edge on the bskSat model. Double-click another visible
sprite to switch targets directly from the close-up view.

For a width comparison, record ``run(showModels=True)``. The observer and
Target 1 cycle through 1, 2 and 4 pixels, then off, at 15-second intervals.


.. _vizardDynamicLabels:

Showing Live Labels on Selected Objects
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

In Vizard 2.5 you can keep a large scene quiet and label only the objects
that need attention. Set the group defaults once, then update individual
objects before the next simulation step. For example, to flag the fourth
spacecraft during a fault, use::

    viz.settings.showSpacecraftLabels = -1
    viz.settings.showLocationLabels = -1
    sc = viz.scData[3]
    sc.showLabel = 1
    sc.statusText = "RW friction"
    sc.statusColor = vizSupport.toRGBA255("orange")

After the fault clears, remove the second line and return to the group setting::

    sc.statusText = ""
    sc.showLabel = 0

**Which labels appear?**

Use ``showLabel`` on a spacecraft, a location or a generic sensor.

* ``0`` (default) follows the corresponding group in Vizard's Labels panel.
* ``1`` shows this label even when its group is off.
* ``-1`` hides this label even when its group is on.

The object must still be visible. For example, a station on the far side of
Earth stays hidden. A sensor label follows its HUD and disappears when the
spacecraft becomes a sprite.

**What text appears?**

* A spacecraft shows ``spacecraftName`` unless you set ``sc.displayLabel`` to
  another title. Use ``sc.displayLabel = ""`` to restore the name. The camera,
  menus and links always use the original name. ``statusText`` adds a second
  line under the title in both sprite and model views. Its default color is
  white. For a battery reading, use ``sc.statusText = f"Battery {percent:.0f}%"``.
* For a location, use ``showLabel`` and ``label`` in ``vizSupport.addLocation``
  or ``vizSupport.changeLocation``. Omitting an argument to ``changeLocation``
  retains its current value. For example, ``vizSupport.changeLocation(viz,
  "Site 17", label="Tracking", showLabel=1)`` changes one station.
  Use ``label=""`` to return to its station name.
* On a generic sensor, set ``sensor.showLabel = 1`` and change ``sensor.label``
  during the simulation. An empty string restores the generated sensor name.

Text is plain text. Recordings preserve changes when you seek or rewind.
See :ref:`scenarioDynamicLabels` for a six-spacecraft example with 6,000 ground targets.

**Changing labels during playback**

On the desktop, hover over a spacecraft sprite to see the name used in its
context menu. Right-click the marker or spacecraft model, or Control-click
on macOS. Choose **Label** if the menu
also lists orbit lines. If the spacecraft has generic
sensors, click the menu heading to cycle through them. Choose **Always show**,
**Always hide** or **Follow group** to override scripted visibility for that
object. **Use script** resumes the rule at the current playback time.
A viewer override affects visibility only. The script can still update the text.
The temporary sprite name is independent of the label settings. It never
reveals hidden captions or status text.


.. _vizardSpriteStyles:

Specifying the Spacecraft Sprite Representation
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Enable ``viz.settings.showSpacecraftAsSprites = 1`` and zoom out to see spacecraft
as markers. Use ``CIRCLE``, ``SQUARE``, ``TRIANGLE`` or ``STAR`` for colored markers.
The ``bskSat`` icon and logo textures keep their own artwork.

.. _vizardAlwaysShowAsSprite:

**Keeping one spacecraft visible as a sprite**

In Vizard 2.5, set ``alwaysShowAsSprite`` on a spacecraft to keep it as a
marker at every zoom level in the desktop view. For example, to draw the
first spacecraft as a 3D model and the second as a small gray circle, use
the following settings after calling ``enableUnityVisualization()``.

.. code-block:: python

    viz.settings.showSpacecraftAsSprites = -1
    target = viz.scData[1]
    target.spacecraftSprite = vizSupport.setSprite("CIRCLE", "gray", size=1)
    target.alwaysShowAsSprite = True

Set ``target.alwaysShowAsSprite = False`` to follow the fleet setting again.
This is the default. You can change the flag during a run. Each sample
records the choice, so seeking back restores the earlier view.

You can still focus the camera on the sprite, hover to see its name, or
right-click to change its :ref:`orbit lines and ground tracks <vizardLineVisibility>`.
Labels and lines have independent settings. Attached parts follow the parent
spacecraft. Instrument cameras still use the 3D model.
See :ref:`scenarioOrbitLineVisibility` for a fleet of 100 markers and two imagers.

**Choosing a size**

In Vizard 2.5, choose an integer from 1 to 20. The default is 5. Each step adds
3 display-scaled pixels to the marker diameter, before the outline. Size 10 is
twice as wide as size 5. Resizing the window or zooming keeps the same marker
size while the spacecraft is shown as a sprite.

Set ``viz.settings.spacecraftSpriteSize`` for the fleet. Use ``size`` in
``setSprite`` for an individual spacecraft. Here the blue circle is size 10
and the two green stars are size 6.

.. code-block:: python

    marker = vizSupport.setSprite(
        "CIRCLE", color="dodgerblue", size=10, edgeColor="orange",
        edgeWidth=2,  # [px]
        edgeBlinkHz=1.0,  # [Hz]
    )
    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, [scObject, scObject2, scObject3],
        spriteList=[None, marker, None])
    viz.settings.spacecraftSpriteSize = 6
    viz.settings.defaultSpacecraftSprite = vizSupport.setSprite("STAR", color="green")
    viz.settings.showSpacecraftAsSprites = 1

Use one entry per spacecraft or a single sprite for a single spacecraft.
Pass the result of ``setSprite`` directly. Converting it to plain text retains
only the shape and fill that older players understand.

* ``color`` and ``edgeColor`` accept color names or lists of four RGBA integers
  from 0 through 255. Omitting the outline color disables the outline.
* ``edgeWidth`` is measured outward in display-scaled pixels. It defaults to 2 when
  an outline color is supplied. Zero disables the outline.
* ``fillBlinkHz`` and ``edgeBlinkHz`` independently control brightness in cycles
  per second of display time. Both default to zero. At 1 Hz the alert pulses
  once per second even during accelerated playback. Pausing shows steady colors.

**Changing size during a run**

Connect a ``VizSpriteStyleMsg`` once. Write a new style whenever the size or
color should change. In :ref:`scenarioSpriteObservation`, the white square
alternates between sizes 10 and 20 every 15 seconds.

.. code-block:: python

    from Basilisk.architecture import messaging

    status = messaging.VizSpriteStyleMsg()
    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, scObject,
        spriteList=vizSupport.setSprite("SQUARE", "white", size=10),
        spriteStyleInMsgList=status.addSubscriber())
    viz.settings.showSpacecraftAsSprites = 1

    # Before running the first interval
    status.write(vizSupport.spriteStyle("white", size=10))

    # After advancing the simulation, before running the next interval
    status.write(vizSupport.spriteStyle("white", size=20))

The shape stays fixed. Each write replaces the fill, outline, blink rates and
size. Repeat the colors and rates you want to keep. Omit ``size`` in a new
style to return to the fleet size. Between writes the last style stays active.

With multiple spacecraft, use a list of subscribers and ``None`` entries just
as for ``spriteList``. Vizard restores the appropriate appearance when seeking
or restarting. Older players use the initial shape and fill.

.. _vizardPlainSprite:

**Returning to a plain sprite**

To turn the blue circle in the size example into a steady yellow circle
at the fleet size, assign a plain sprite between simulation steps. Keep
the same shape for the entire run.

.. code-block:: python

    viz.scData[1].spacecraftSprite = vizSupport.setSprite("CIRCLE", "yellow")

The next sample clears the outline, blinking and custom size. This
requires a Basilisk build with the sprite reset fix added after the
``support/vizard-2.5.0-b8`` tag. It works with the Vizard 2.5.0-b8 player.

A connected ``VizSpriteStyleMsg`` takes precedence after its first write.
If you use the ``status`` message from the previous example, call
``status.write(vizSupport.spriteStyle("yellow"))`` instead. This also
works with the tagged Basilisk code.

**Changing size in Vizard**

Open **File > Settings > Sprites**. Move **Spacecraft size** to resize all
spacecraft immediately, including those with scripted sizes. To resume
scripted updates, select one or more spacecraft and click **Use script**.
Turn off **Allow blinking** to suppress blinking across the fleet.


Specifying the Simulation Epoch Date and Time Information
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Vizard can show the both the simulation time that has elapsed, or the mission time.  If now epoch message has been
set then Basilisk assumes a default January 1, 2019, 00:00:00 epoch time and date.  The simulation time elapsed is
thus the time since epoch.  To specify a different simulation epoch data and time the :ref:`EpochMsgPayload` can be
setup as discussed in :ref:`scenarioMagneticFieldWMM`.  To tell :ref:`vizInterface` what epoch message to read use::

	viz.epochInMsg.subscribeTo(epochMsg)

An example of the use of this epoch message is shown in :ref:`scenarioMagneticFieldWMM`.


Specifying Reaction Wheel (RW) Information
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The simplest method to include the RW states of a one more spacecraft in the Vizard data file is to
call ``vizSupport.enableUnityVisualization()`` with the additional argument::

    rwEffectorList=rwStateEffector

Here ``rwStateEffector`` is an instance of a single :ref:`ReactionWheelStateEffector` which already has all
the spacecraft's RW devices added to it.  If you have multiple spacecraft, then use a list of RW effectors,
one effector per spacecraft::

    rwEffectorList=[rwStateEffector1, rwStateEffector2]

This method is illustrated in the :ref:`scenarioAttitudeFeedbackRW` script.  Note that this list must contain
one entry per spacecraft.  If a spacecraft has no RW devices, then add ``None`` instead of an effector instance.

If custom RW state output messages are used, then the ``scData.rwInMsgs`` can be specified directly.  This case
is employed in the test script :ref:`test_dataFileToViz`.

Specifying CSS Information
~~~~~~~~~~~~~~~~~~~~~~~~~~
To include a cluster clusters of CSS sensors to the spacecraft,
call ``vizSupport.enableUnityVisualization()`` with the additional argument::

    cssList=[cssDeviceList]

Here ``cssDeviceList`` is a list of :ref:`CoarseSunSensor` objects.  The length of ``cssDeviceList``
must match the number of spacecraft being modeled.  If a spacecraft has no CSS devices, then use
the ``None`` label.  See :ref:`scenarioCSS` for an example of CSS devices being visualized in Vizard.


Specifying Thruster Information
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The simplest method to include the clusters of thrusters of a one more spacecraft in the Vizard data file is to
call ``vizSupport.enableUnityVisualization()`` with the additional argument::

    thrEffectorList=thrusterSet

Here ``thrusterSet`` is an instance of a single :ref:`ThrusterDynamicEffector` which already has all
the spacecraft's THR devices added to this one THR cluster.  If you have multiple spacecraft, or a spacecraft
has multiple clusters of THR devices such as ACS and DV thrusters, then use a double list of THR effectors.
The outer list has one entry per spacecraft, and the inner list has one entry per spacecraft THR cluster::

    thrEffectorList=[[thrusterSet1Sc1, thrusterSet2Sc1], [thrusterSet1Sc2]]

The outer list must have one THR cluster list per spacecraft.  If a spacecraft has no THR devices, then
add ``None`` instead of this cluster list.
The illustration of thrusters is shown in the example script :ref:`scenarioAttitudeFeedback2T_TH`.

Note that if the maximum force of a thruster is less than 0.01N (i.e. a micro-thruster),
then the plume length is held the same as with a 0.01N thruster.
Otherwise the micro-thruster plumes would not be visible.

If you want to change the thruster plume illustration color, then you can use the optional argument::

    thrColors=vizSupport.toRGBA255("red")

This example is for a single spacecraft.  If you have multiple spacecraft this must again be wrapped in a list
of lists as above.  The inner list is the color you want to for each cluster.  Thus, its dimension must match the
``thrEffectorList`` double list dimension.  If you want to keep the default color for a spacecraft then
add ``None`` as the cluster color.

The thruster information for each spacecraft can also be set directly by specifying ``sc.thrInMsgs`` and
``sc.thrInfo`` directly as demonstrated in :ref:`test_dataFileToViz`.

Adding Location or Communication Stations
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Use ``vizSupport.addLocation`` to place a station on a planet or spacecraft.
Give each location a unique name. For example, if ``groundStation`` is a
:ref:`groundLocation` on Earth, use its planet-fixed coordinates::

    vizSupport.addLocation(
        viz, stationName="Boulder Station", parentBodyName=earth.displayName,
        r_GP_P=groundStation.r_LP_P_Init,  # [m]
        fieldOfView=np.radians(160.0),  # [rad]
        color="pink",
    )

See :ref:`scenarioAttLocPoint` for an example using the gravity factory.

The following table lists all required and optional arguments that can be provided to ``addLocation``:

.. list-table:: Location Parameter Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``stationName``
      - string
      -
      - Yes
      - Label of the ground location
    * - ``parentBodyName``
      - string
      -
      - Yes
      - name of the planet object
    * - ``r_GP_P``
      - float(3)
      - m
      - Yes
      - position vector of the location G relative to parent body (planet or spacecraft) frame P in P frame components
    * - ``lla_GP``
      - float(3)
      - [rad, rad, m]
      - No
      - position vector of the location G in latitude/longitude/altitude components. Required if ``r_GP_P`` is not specified.
    * - ``gHat_P``
      - float(3)
      -
      - No
      - normal vector of the location station boresight, default is unit vector of ``r_GP_P``
    * - ``fieldOfView``
      - float
      - rad
      - No
      - edge-to-edge location station field of view, default is :math:`\pi`
    * - ``color``
      - int(4)
      -
      - No
      - specify the location station color using RGBA value of 0-255
    * - ``range``
      - double
      - m
      - No
      - range of the location station, use 0 or negative value (protobuffer default) to use viz default
    * - ``markerScale``
      - double
      -
      - No
      - Value will be multiplied by default marker scale, value less than 1.0 will decrease size, greater will increase size
    * - ``isHidden``
      - bool
      -
      - No
      - True to hide Location, false to show (vizDefault)
    * - ``label``
      - string
      -
      - No
      - Display text. Empty restores ``stationName``. Legacy ``"NOLABEL"`` suppresses text.
    * - ``showLabel``
      - (-1,0,1)
      -
      - No
      - Hide, follow the group or show this label. See :ref:`vizardDynamicLabels`.

To change the location information on the fly use the ``changeLocation()`` method also defined in ``vizSupport.py``.
This method accepts the same arguments as ``addLocation()`` shown in the table above.


.. _vizardLocationLinks:

Showing station access and activity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

A line normally means the spacecraft is within the station’s field of view
and range with a clear line of sight. Vizard 2.5 can also show which station
is exchanging data with each spacecraft. Activity never bypasses the geometry
checks.

To hide the fleet’s lines and show only active transfers for the first
spacecraft, add the station as above, then configure its link before
``InitializeSimulation()``::

    viz.settings.showLocationCommLines = -1
    viz.scData[0].showLocationCommLines = 2
    link = vizSupport.addLocationLink(
        viz, spacecraftIndex=0, stationName="Boulder Station",
        dataNodeInMsg=transmitter.nodeDataOutMsg,
    )

Choose a mode for each spacecraft with ``viz.scData[i].showLocationCommLines``.
You can also change the mode between simulation steps. If the fleet starts
with lines disabled, the first spacecraft set to mode 1 or 2 enables just
the selected spacecraft. The Locations panel can then hide and restore
these lines during playback.

.. list-table::
   :header-rows: 1
   :widths: 12 88

   * - Mode
     - What appears
   * - ``-1``
     - No communication lines to this spacecraft.
   * - ``0``
     - Inherit the fleet setting. Existing recordings keep their station colors.
   * - ``1``
     - Show geometric access in a dimmer station color and highlight active transfers.
   * - ``2``
     - Show only active transfers. An idle or unregistered pair has no line.

Use the exact station name and register each pair once. Both ``DataNodeUsageMsg``
and ``DataNodeUsageMsg_C`` are supported. A negative rate means downlink (green), a positive rate means
uplink (cyan), and zero means idle. Pass a list of messages for the same
pair to show simultaneous sending and receiving (yellow). A transmitter
that reports activity at *any* accessible station cannot identify the peer.
For overlapping stations use a separate rate for each pair or set the state
from your schedule.

For manual control, omit ``dataNodeInMsg``. Update the returned object
before the next simulation step. For example::

    link = vizSupport.addLocationLink(viz, 0, "Boulder Station", downlinkColor="lime")
    link.state = 1  # 0 idle, 1 downlink, 2 uplink, 3 both

Set ``downlinkColor``, ``uplinkColor`` or ``duplexColor`` to a color name or
four RGBA integers in [0, 255]. Lines stay opaque. For more than 100
**locations**, set ``viz.settings.useSimpleLocationMarkers = -1`` to enable
full station geometry. The spacecraft count does not affect this threshold.

See :ref:`scenarioLocationLinks` for a two-station example with both control methods.


Adding Generic Sensor Visualization
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Vizard can illustrate generic sensors in the 3d environments which have either a conical or rectangular field of
view.  For example, these sensors could be a camera, a star tracker or a fine sun sensor.   Instead of making a
specific visualization of such sensors, the generic sensor message allows a series of messages to be tied
to a spacecraft and be configured to look like either sensor type.  Further, an optional :ref:`DeviceCmdMsgPayload`
message can be provided for each sensor such that the sensor state (active, inactive, etc.) can be
visualized as well.

.. image:: /_images/static/vizard-ImgGenSensor.jpg
   :align: center
   :scale: 80 %

First, let's discuss how to setup a generic sensor.  The associated sensor structure and the required
parameters are set using::

    genericSensor = vizInterface.GenericSensor()
    genericSensor.r_SB_B = [1., 1.0, 1.0]
    genericSensor.fieldOfView = [20.0 * macros.D2R, -1]
    genericSensor.normalVector = [0., 0., 1.]

.. caution::
    As a pointer to the ``GenericSensor`` structure is connected to :ref:`vizInterface`, it is
    important that the python structure is retained in memory.  If the instance is
    created inside a function or method, keep a reference that outlives the simulation
    run, for example by appending it to a list stored at the script level.
    Alternatively, ``genericSensor.this.disown()`` transfers ownership to C++; note this
    memory is never freed, which matters if many simulations are created in one
    python process (e.g. parameterized tests).

The sensor location relative to the spacecraft B frame is given by ``r_SB_B``.  The sensor view axis is
set through ``normalVector``.  The ``fieldOfView`` is a vector with up to 2 floats.  If a single positive value is provided,
then the sensor shape is a cone with this edge-to-edge field of view.  If 2 positive floats are provided
then the sensor shape is a rectangle.
The full list of required and optional generic sensor parameters are provided in the following table.

.. list-table:: Generic Sensor Configuration Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``r_SB_B``
      - double[3]
      - m
      - Yes
      - sensor location relative to body frame in body frame components
    * - ``normalVector``
      - double[3]
      -
      - Yes
      - sensor view axis
    * - ``fieldOfView``
      - vector<float>
      - rad
      - Yes
      - edge-to-edge field of view of cone (single positive float) or rectangle (two positive floats)
    * - ``isHidden``
      - bool
      -
      - No
      - argument to hide the sensor visualization.  Default value is ``False``
    * - ``size``
      - double
      - m
      - No
      - Value of 0 (protobuffer default) to show HUD at viz default size
    * - ``label``
      - string
      -
      - No
      - Live sensor text. Empty restores the generated name.
    * - ``showLabel``
      - (-1,0,1)
      -
      - No
      - Hide, follow the group or show this label. See :ref:`vizardDynamicLabels`.
    * - ``color``
      - vector<int>
      -
      - No
      - Send desired RGBA as values between 0 and 255, multiple colors can be populated in this
        field and will be assigned to the additional mode (Modes 0 and 1 will use the 0th color, Mode 2
        will use the color indexed to 1, etc.  If the mode number exceeds the number of colors provided
        then the default color is used again.
    * - ``genericSensorCmd``
      - int
      -
      - No
      - set the sensor command state from python.  Note that this value is replaced with the value from
        the sensor cmd input message if such an input message is provided.
    * - ``genericSensorCmdInMsg``
      - ReadFunctor<:ref:`DeviceCmdMsgPayload`>
      -
      - No
      - sensor cmd input message

Thus, to setup a sensor that uses red to display the location, orientation and status, you could use::

    genericSensor = vizInterface.GenericSensor()
    genericSensor.r_SB_B = [1., 1.0, 1.0]
    genericSensor.fieldOfView.push_back(20.0 * macros.D2R)
    genericSensor.fieldOfView.push_back(25.0 * macros.D2R)
    genericSensor.normalVector = [0., 0., 1.]
    genericSensor.color = vizInterface.IntVector(vizSupport.toRGBA255("red"))
    genericSensor.label = "genSen1"

Note that here a rectangular 20x25 degree field of view is specified.  To add a conical 20 degree field of view,
then a single angle should be provided.

Next, each sensor can be connected to the optional device status message of type :ref:`DeviceCmdMsgPayload`::

    cmdInMsg = messaging.DeviceCmdMsgReader()
    cmdInMsg.subscribeTo(simpleInsControlConfig.deviceCmdOutMsg)
    genericSensor.genericSensorCmdInMsg = cmdInMsg

The sensor command state can also be set directly from python using::

    genericSensor.genericSensorCmd = 1

However, if the input message is specified then this value is replaced with the content of the input message.

Multiple generic sensors can be created for each spacecraft, and multiple spacecraft are supported.  Using
the ``vizSupport.py`` file, the sensors are sent to :ref:`vizInterface` using they keyword ``genericSensorList``::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , saveFile=fileName
                                              , genericSensorList=genericSensor
                                              )

Note that here a single sensor and spacecraft is setup.  If you have multiple sensors, or multiple spacecraft,
then lists of lists are required::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , saveFile=fileName
                                              , genericSensorList=[ [genericSensor1], [genericSensor2, genericSensor3] ]
                                              )

If the sensor has multiple activity types, such as taking a red, green, and blue color image, the :ref:`DeviceCmdMsgPayload`
message can have several positive command states.  These distinct activity states can be visualized using multiple colors.
For example, to use ``red`` for state 1, ``green`` for state 2, you could use::

    genericSensor.color = vizInterface.IntVector(vizSupport.toRGBA255("red") + vizSupport.toRGBA255("green"))

See :ref:`scenarioGroundLocationImaging` for an example of using the generic sensor visualization.



Adding Transceiver Visualization
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Vizard can illustrate the state of an antenna in the 3d environments.  The state can be either off (default),
transmitting, receiving, or transmitting and receiving. The antenna communication state is dynamically
set through an optional :ref:`DataNodeUsageMsgPayload`
message.  Note that this message contains a baud rate variable which dictactes if the module is transmitting
data (negative baud rate) or receiving data (positive baud rate).  Thus, a single transceiver HUD element
can connect to a vector of :ref:`DataNodeUsageMsgPayload` input messages.  These messages are scaned if they are
transmitting, receiving or doing mix, and the transceiver state is set accordingly.

.. image:: /_images/static/vizard-ImgTransceiver.jpg
   :align: center
   :scale: 80 %

First, let's discuss how to setup a transceiver HUD element.  The associated structure and the required
parameters are set using::

    transceiverHUD = vizInterface.Transceiver()
    transceiverHUD.r_SB_B = [0., 0., 1.]
    transceiverHUD.fieldOfView = 40.0 * macros.D2R
    transceiverHUD.normalVector = [0., 0., 1.]

.. caution::
    As a pointer to the ``Transceiver`` structure is connected to :ref:`vizInterface`, it is
    important that the python structure is retained in memory.  If the instance is
    created inside a function or method, keep a reference that outlives the simulation
    run, for example by appending it to a list stored at the script level.
    Alternatively, ``transceiverHUD.this.disown()`` transfers ownership to C++; note this
    memory is never freed, which matters if many simulations are created in one
    python process (e.g. parameterized tests).

The transceiver location relative to the spacecraft B frame is given by ``r_SB_B``.  The transceiver
bore sight axis is
set through ``normalVector``.  The ``fieldOfView`` sets the edge-to-edge field of view of this antenna communication
process.
The full list of required and optional transceiver parameters are provided in the following table.

.. list-table:: Transceiver Configuration Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``r_SB_B``
      - double[3]
      - m
      - Yes
      - transceiver location relative to body frame in body frame components
    * - ``normalVector``
      - double[3]
      -
      - Yes
      - transceiver center axis
    * - ``fieldOfView``
      - float
      - rad
      - Yes
      - edge-to-edge field of the antenna communication access cone
    * - ``isHidden``
      - bool
      -
      - No
      - argument to hide the transceiver visualization.  Default value is ``False``
    * - ``animationSpeed``
      - int
      -
      - No
      - Set transmission animation speed to a value between 1(slowest) to 10 (fastest), or 0 to use viz default
    * - ``label``
      - string
      -
      - No
      - string to display on transceiver label
    * - ``color``
      - vector<int>
      -
      - No
      - Send desired RGBA as values between 0 and 255.
    * - ``transceiverState``
      - int
      -
      - No
      - set the transceiver state from python.  This can be 0 (off), 1 (sending), 2 (receiving) and
        3 (sending and receiving).  Note that this value is replaced with the value from
        the transceiver state input message if such an input message is provided.
    * - ``transceiverStateInMsgs``
      - vector<ReadFunctor<:ref:`DataNodeUsageMsgPayload`>>
      -
      - No
      - vector of transceiver communication state message(s)

Thus, to setup a sensor that uses yellow to display the location, orientation and status, you could use::

    transceiverHUD = vizInterface.Transceiver()
    transceiverHUD.r_SB_B = [0., 0., 1.]
    transceiverHUD.fieldOfView = 40.0 * macros.D2R
    transceiverHUD.normalVector = [0., 0., 1.]
    transceiverHUD.color = vizInterface.IntVector(vizSupport.toRGBA255("yellow", alpha=0.5))
    transceiverHUD.label = "antenna"

Next, each sensor can be connected to the optional device status message of type :ref:`DataNodeUsageMsgPayload`::

    trInMsg = messaging.DataNodeUsageMsgReader()
    trInMsg.subscribeTo(transmitter.nodeDataOutMsg)
    transceiverHUD.transceiverStateInMsgs.push_back(trInMsg)

The transceiver state can also be set directly from python using::

    transceiverHUD.transceiverState = 1

However, if the input message is specified then this value is replaced with the content of the input message.

Multiple transceiver HUD elements can be setup for each spacecraft, and multiple spacecraft are supported.  Using
the ``vizSupport.py`` file, the sensors are sent to :ref:`vizInterface` using they keyword ``genericSensorList``::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , saveFile=fileName
                                              , transceiverList=transceiverHUD
                                              )

Note that here a single transceiver and spacecraft is setup.  If you have multiple sensors, or multiple spacecraft,
then lists of lists are required::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , saveFile=fileName
                                              , genericSensorList=[ None, [genericSensor2, genericSensor3] ]
                                              )

Here the first spacecraft has no transceiver, and the 2nd spacecraft has 2 transceivers.

See :ref:`scenarioGroundLocationImaging` for an example of using the generic sensor visualization.



Adding Storage Device Panel
~~~~~~~~~~~~~~~~~~~~~~~~~~~
Vizard can illustrate the state of storage devices (battery, data storage, fuel tank) in a 2D panel.  A
panel is create for each spacecraft, and the storage devices types are ordered with the panel.  Each
storage device state is illustrated on a horizontal bar chart.  Hovering over the bar yields a
popup with the current number.  Thus, it is possible to have a spacecraft with multiple data storage devices,
a large and small battery, as well as a single tank.

First, let's discuss how to setup a generic storage element.  The associated structure and the required
parameters are set using::

    hdDevicePanel = vizInterface.GenericStorage()
    hdDevicePanel.label = "Main Disk"

The full list of required and optional generic storage parameters are provided in the following table.

.. list-table:: Transceiver Configuration Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``label``
      - string
      -
      - Yes
      - Name of storage device
    * - ``currentValue``
      - float
      - variable
      - No
      - Current value of the storage device.  If this is not set, then a storage status message must
        be connected to set this value.
    * - ``maxValue``
      - float
      -
      - No
      - maximum absolute value of the storage device.  If this is not set, then a storage status message must
        be connected to set this value.
    * - ``units``
      - string
      -
      - No
      - Units of stored quantity, i.e. "bytes", "TB", "kg", etc.
    * - ``color``
      - vector<int>
      -
      - No
      - Send desired RGBA as values between 0 and 255, multiple colors can be populated in this field
        and will be used to color the bar graph between thresholds (i.e. the first color will be used
        between values of 0 and threshold 1, the second color will be used between threshold 1 and 2,...,
        the last color will be used between threshold n and the maxValue
    * - ``thresholds``
      - vector<int>
      -
      - No
      - set the transceiver state from python.  This can be 0 (off), 1 (sending), 2 (receiving) and
        3 (sending and receiving).  Note that this value is replaced with the value from
        the transceiver state input message if such an input message is provided.
    * - ``batteryStateInMsg``
      - ReadFunctor<:ref:`PowerStorageStatusMsgPayload`>
      -
      - No
      - incoming battery state msg, only connect one input message
    * - ``dataStorageStateInMsg``
      - ReadFunctor<:ref:`DataStorageStatusMsgPayload`>
      -
      - No
      - incoming data storage state msg, only connect one input message
    * - ``fuelTankStateInMsg``
      - ReadFunctor<:ref:`FuelTankMsgPayload`>
      -
      - No
      - incoming fuel tank state msg, only connect one input message


Thus, to setup a data storage device that uses blue if the storage state is less than 80%, and
orange if the storage is more than 80% full, you could use::

    hdDevicePanel = vizInterface.GenericStorage()
    hdDevicePanel.label = "Main Disk"
    hdDevicePanel.units = "bytes"
    hdDevicePanel.color = vizInterface.IntVector(vizSupport.toRGBA255("blue") + vizSupport.toRGBA255("orange"))
    hdDevicePanel.thresholds = vizInterface.IntVector([80])
    hdInMsg = messaging.DataStorageStatusMsgReader()
    hdInMsg.subscribeTo(dataMonitor.storageUnitDataOutMsg)
    hdDevicePanel.dataStorageStateInMsg = hdInMsg

.. caution::
    As a pointer to the ``GenericStorage`` structure is connected to :ref:`vizInterface`, it is
    important that the python structure is retained in memory.  If the instance is
    created inside a function or method, keep a reference that outlives the simulation
    run, for example by appending it to a list stored at the script level.
    Alternatively, ``hdDevicePanel.this.disown()`` transfers ownership to C++; note this
    memory is never freed, which matters if many simulations are created in one
    python process (e.g. parameterized tests).

Multiple storage panel elements can be setup for each spacecraft, and multiple spacecraft are supported.  Using
the ``vizSupport.py`` file, the generic storage structures list is sent to :ref:`vizInterface` using they keyword ``genericStorageList``::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , saveFile=fileName
                                              , genericStorageList=hdDevicePanel
                                              )

Note that here a single storage device and spacecraft is setup.  If you have multiple storage devices,
or multiple spacecraft, then lists of lists are required::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , saveFile=fileName
                                              , genericStorageList=[ None, [hdDevicePanel2, hdDevicePanel3] ]
                                              )

Here the first spacecraft has no transceiver, and the 2nd spacecraft has 2 transceivers.

See :ref:`scenarioGroundLocationImaging` for an example of using a data storage visualization.
The example :ref:`scenario_BasicOrbitMultiSat` illustrates how to show a battery or fuel tank storage device.



Adding Spacecraft Light Devices
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Vizard can add light emitting devices, i.e. spotlights, to a spacecraft object. First, let's discuss how to
setup a light device.  The associated light structure and the required
parameters are set using::

    scLight = vizInterface.Light()
    scLight.label = "Main Light"
    scLight.position = [0.2, -1.0, 1.01]
    scLight.fieldOfView = 3.0 * macros.D2R
    scLight.normalVector = [0, 0, 1]
    scLight.range = 50.0
    scLight.intensity = 6.0
    scLight.markerDiameter = 0.02
    scLight.color = vizInterface.IntVector(vizSupport.toRGBA255("red"))
    scLight.showLensFlare = 1
    scLight.lensFlareFadeSpeed = 2.0
    scLight.lensFlareBrightness = 0.5

.. caution::
    As a pointer to the ``Light`` structure is connected to :ref:`vizInterface`, it is
    important that the python structure is retained in memory.  If the instance is
    created inside a function or method, keep a reference that outlives the simulation
    run, for example by appending it to a list stored at the script level.
    Alternatively, ``scLight.this.disown()`` transfers ownership to C++; note this
    memory is never freed, which matters if many simulations are created in one
    python process (e.g. parameterized tests).

The light location relative to the spacecraft B frame is given by ``position``.  The light normalaxis is
set through ``normalVector``.  The edge-to-edge ``fieldOfView`` is set in radians.
The full list of required and optional generic sensor parameters are provided in the following table.

.. list-table:: Light Object Configuration Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``label``
      - string
      -
      - No
      - Label to use to identify light
    * - ``position``
      - double[3]
      - m
      - Yes
      - position of the light in body frame
    * - ``normalVector``
      - double[3]
      -
      - Yes
      - normal vector of the light in the body frame
    * - ``fieldOfView``
      - double
      - rad
      - Yes
      - edge-to-edge light cone angle
    * - ``lightOn``
      - double
      -
      - No
      - Turn the light element on or off.  Value of 0 (protobuffer default) to use viz default,
        -1 for false, 1 for true
    * - ``onOffCmdInMsg``
      - ReadFunctor<:ref:`DeviceCmdMsgPayload`>
      -
      - No
      - incoming light on/off cmd state msg.  If this input message is connected, then the ``lightOn``
        variable is overwritten with the value from this input message.
    * - ``range``
      - double
      - m
      - Yes
      - Distance light will act over
    * - ``intensity``
      - double
      -
      - No
      - Intensity of light at light origin, default is 1.0
    * - ``showLightMarker``
      - int
      -
      - No
      - flag to turn on the light marker,  Value of 0 (protobuffer default) to use viz default,
        -1 for false, 1 for true
    * - ``markerDiameter``
      - double
      - m
      - No
      - Size to draw the visible lens of the light, default is 0.01 m
    * - ``color``
      - vector<int>
      -
      - No
      - Send desired RGBA as values between 0 and 255, default is pure white
    * - ``showLensFlare``
      - int
      -
      - No
      - Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true
    * - ``lensFlareBrightness``
      - double
      -
      - No
      - Simulates refraction of light in camera lens, this value controls the size and brightness
        of the lens flare, default is 0.3
    * - ``lensFlareFadeSpeed``
      - double
      -
      - No
      - Speed with which the lens flare fades, default is 4.0


Multiple light devices can be created for each spacecraft, and multiple spacecraft are supported.  Using
the ``vizSupport.py`` file, the sensors are sent to :ref:`vizInterface` using they keyword ``lightList``::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , saveFile=fileName
                                              , lightList=scLight
                                              )

Note that here a single light and spacecraft is setup.  If you have multiple sensors, or multiple spacecraft,
then lists of lists are required::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , saveFile=fileName
                                              , lightList=[ [scLight], None ]
                                              )

Next, each light can be connected to the optional device status message of type :ref:`DeviceCmdMsgPayload`::

        lightCmdMsgData = messaging.DeviceCmdMsgPayload(deviceCmd = 1)
        lightCmdMsg = messaging.DeviceCmdMsg().write(lightCmdMsgData)

        cmdInMsg = messaging.DeviceCmdMsgReader()
        cmdInMsg.subscribeTo(lightCmdMsg)
        scLight.onOffCmdInMsg = cmdInMsg

The light command state can also be set directly from python using::

    scLight.onLight = 1

However, if the input message is specified then this value is replaced with the content of the input message.


.. _specifySpacecraftCAD_label:

Specifying the Spacecraft CAD Model to use
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The spacecraft Vizard data supports the use of ``modelDictionaryKey`` to override the default spacecraft shape
and is selected by the name, and specify a CAD model to use.  Assume a Vizard spacecraft CAD model is
labeled with ``cadString``, then you use::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , modelDictionaryKeyList="cadString")

If you have multiple spacecraft, then this argument must be a list with the length being the number of
spacecraft::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , modelDictionaryKeyList=["cadString", None])

The argument None is used to specify the Vizard default shape to be used.

The following table provides the keywords for the built-in spacecraft shape models.

.. list-table:: Built-In Spacecraft Models
    :widths: 10 30 60
    :header-rows: 1

    * - Key Name
      - Description
      - Dimensions
    * - ``bskSat``
      - Default hexagonal spacecraft model with 3 solar panels.
      - Vertically oriented hexagonal prism with each hexagonal Side = 1.15458 m, Height = 2 m (z). Panels are 1.1547 x 2 x 0.05 m. Origin is at center of hexagonal prism.
    * - ``3USat``
      - 3U cube-sat model
      - Length = 0.1 m (x), Width = 0.1 m (y), Height = 0.3 m (z). Origin at center of box.
    * - ``6USat``
      - 6U cube-sat model
      - Length = 0.2 m (x), Width = 0.1 m (y), Height = 0.3 m (z). Origin at center of box.

If you want to customize the log on the built-in spacecraft models, this can be done using
``logoTexture`` spacecraft structure string::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , logoTextureList=["pathToTexture", None])

In this example the first spacecraft logo is overwritten from the default logo, while the 2nd
spacecraft model retains the default logo.  If just a single spacecraft is simulated then the
user can also just provide a simple string path value instead of a list of string path values.

The image can be a ``jpg`` or ``png`` image and should have square dimensions, such as being 256x256
in size.

.. _specifyCelestialCAD_label:

Specifying the Celestial Object CAD Model to Use
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The gravity body data structure
contains a ``modelDictionaryKey`` string which can specify what CAD model to use.  By default Vizard uses
the ``planetName`` variable to determine if the celestial object matches an available model.  If ``displayName``
is specified then this overrules the ``planetName`` info.  Lastly, the ``modelDictionaryKey`` overrules the prior
two names.  This is done to provide fine control over what ``planetName`` is used, such as a
Spice name, the ``displayName`` could be ``TestAsteroid`` if desired, and the object shown could be a custom shape
called ``custom_test_asteroid``.

The ``createCustomGravObject()`` method in the gravity factory class has an optional ``modelDictionaryKey``
argument to specify this string if desired.  By default Vizard will read in the CAD model assuming the dimensions are
in kilometers unless ``radEquator`` is specified.
To scale the CAD model differently, specify the ``radEquator`` argument.  For a celestial object
with a general shape, Vizard finds the largest dimension along the x, y and z axes and scales the body
uniformly for this largest dimension to be ``radEquator``.  Note that the ``createCustomGravObject()`` method
requires ``radEquator`` to be given in meters.


.. _vizardLineVisibility:

Selecting Orbit Lines and Ground Tracks
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Suppose you want to see an imaging satellite's orbit among hundreds of
targets. In Vizard 2.5, put the imager first in your spacecraft list and
add two lines after ``enableUnityVisualization()``::

    viz.settings.orbitLinesOn = -1            # Start with all osculating orbits hidden.
    viz.scData[0].showOsculatingOrbitLine = 1  # Show only the imager's orbit.

All targets remain visible. You can select additional spacecraft by setting
the same property on their entries in ``viz.scData``. The first entry has
index ``0``. Only independent spacecraft with a celestial body in the scene
have orbit lines. Attached parts share their parent spacecraft's motion.

An **osculating orbit** uses the current position and velocity to compute
an ideal orbit. A **true trajectory** connects positions from the simulation.
A **ground track** projects either path onto a body's surface. Each of the
four lines has its own switch. On irregular bodies, Vizard uses the
loaded shape for both :ref:`ground tracks <vizardGroundTracks>` and their
markers. No additional shape data is needed in the recording.
In :ref:`scenarioAsteroidArrival`, ``viz.scData[0].groundTrackBodyName``
selects ``"bennu"`` for the recorded ground track. The osculating ground
track uses the spacecraft's orbital parent.

.. list-table::
   :header-rows: 1

   * - Spacecraft property
     - Fleet setting
   * - ``showOsculatingOrbitLine``
     - ``orbitLinesOn``
   * - ``showTrueTrajectoryLine``
     - ``trueTrajectoryLinesOn``
   * - ``showOsculatingGroundTrack``
     - ``showOsculatingGroundTrackLines``
   * - ``showTrueTrajectoryGroundTrack``
     - ``showTruePathGroundTrackLines``

On ``viz.scData[i]``, use ``0`` (default) to follow the fleet, ``-1`` to hide
a line, or ``1`` to show it. You can change a value between simulation steps.
Set it back to ``0`` to follow the fleet again. The settings on ``viz.settings``
choose the initial view and reference frames for the entire fleet.

For example, to draw only the first spacecraft's osculating orbit and
the second spacecraft's recorded ground track, start with all four
categories off and select the two lines::

    viz.settings.orbitLinesOn = -1
    viz.settings.trueTrajectoryLinesOn = -1
    viz.settings.showOsculatingGroundTrackLines = -1
    viz.settings.showTruePathGroundTrackLines = -1
    viz.scData[0].showOsculatingOrbitLine = 1
    viz.scData[1].showTrueTrajectoryGroundTrack = 1

When a category starts off, the first ``1`` on a spacecraft turns on the
**View** switch for selected spacecraft only. Toggling that switch hides
and restores the selection. The script cannot turn the switch back on
after you turn it off.

When a category starts on, you can hide exceptions. For example, show
trajectories relative to a reference spacecraft (the *chief*) and hide the
third trajectory. The chief can still define the frame even if its own line
is hidden::

    viz.settings.trueTrajectoryLinesOn = 2
    viz.scData[2].showTrueTrajectoryLine = -1

Right-click a spacecraft or sprite to override a selection. **Follow fleet**
uses the fleet setting even when the script names this spacecraft. **Use
script** restores the script's choice at the current playback time.
See :ref:`scenarioOrbitLineVisibility` for a mixed fleet and a timed change.


Specifying the Osculating or True Orbit Line Colors
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The spacecraft Vizard data supports the use of ``oscOrbitColorList`` to override the default spacecraft osculating
orbit line color and specify a custom color.  This is done using::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , oscOrbitColorList=vizSupport.toRGBA255("red"))

If you have multiple spacecraft, then this argument must be a list with the length being the number of
spacecraft::

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, [scObject, scObject2]
                                              , oscOrbitColorList=[vizSupport.toRGBA255("red"), None])

The argument None is used to specify the Vizard default shape to be used.

Similarly, to set the actual or true trajectory color, use the keyword ``trueOrbitColorList`` with the same behavior
as ``oscOrbitColorList``.  Note that if the color is set through this variable it remains the same
throughout the simulation.  By reading in the line color through an input message it is possible
to change the color of the local true orbit line segment to a new color.  This is useful to denote
during what parts of the orbit an ion engine is active, or we are in sun pointing mode, etc.  To connect
a color message of type :ref:`ColorMsgPayload`, you use the argument ``trueOrbitColorInMsgList``
and provide it the color message.  This could be the output of a BSK module, or a stand alone message.
Here is sample code using a stand-alone message::

    colorMsgContent = messaging.ColorMsgPayload(colorRGBA = vizSupport.toRGBA255("Yellow"))
    colorMsg = messaging.ColorMsg().write(colorMsgContent)

    viz = vizSupport.enableUnityVisualization(scSim, simTaskName, scObject
                                              , trueOrbitColorInMsgList=colorMsg.addSubscriber()
                                              , saveFile=__file__
                                              )

See :ref:`scenarioHelioTransSpice` for an example where the true trajectory line color is
changed during the simulation.


.. _vizardEllipsoids:

Drawing ellipsoids around a spacecraft
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Use an ellipsoid to display a keep-out region, position uncertainty or
spacecraft status. Each ellipsoid can have its own color, opacity and grid.

By default, sunlight affects the appearance of an ellipsoid. In Vizard 2.5,
set ``unlit = True`` when the color conveys a value such as a fault state.
This removes lighting and specular highlights. The optional grid remains
visible in darkness. A transparent fill still blends with whatever is
behind it.

This example draws a red ellipsoid at 35% opacity with a visible grid::

    shape = vizInterface.Ellipsoid()
    shape.isOn = 1
    shape.useBodyFrame = -1  # Hill frame
    shape.position = [0, 0, 0]  # [m]
    shape.semiMajorAxes = [10, 20, 10]  # [m]
    shape.color = vizInterface.IntVector(vizSupport.toRGBA255("#D50032", alpha=0.35))
    shape.unlit = True
    shape.showGridLines = 1

    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, scObject,
        # saveFile=__file__,
        ellipsoidList=shape,
    )

Keep a Python reference to each ellipsoid until the simulation finishes.
If you create ellipsoids inside a helper function, return them to the caller
and keep them in a variable or list.

To switch back to lit rendering, set ``shape.unlit = False`` before the
next simulation step. You can change ``shape.color`` or ``shape.showGridLines``
independently. Older Vizard players ignore the lighting flag and display
the existing lit materials.

.. list-table:: Ellipsoid Configuration Options
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``isOn``
      - int
      -
      - No
      - Set to 1 to display the ellipsoid. Both 0 (default) and -1 hide it.
    * - ``useBodyFrame``
      - int
      -
      - No
      - Use body axes (1) or the Hill frame (0 or -1). Hill components are radial, along-track and orbit-normal.
    * - ``position``
      - double[3]
      - m
      - No
      - Center of the ellipsoid location in either body or Hill frame depending on ``useBodyFrame``
    * - ``semiMajorAxes``
      - double[3]
      - m
      - Yes
      - The three semi-major axes of the ellipsoid object
    * - ``color``
      - vector<int>
      -
      - No
      - RGBA channels from 0 to 255. The default is translucent gold.
    * - ``showGridLines``
      - int
      -
      - No
      - Show the grid (1) or hide it (0 or -1).
    * - ``unlit``
      - bool
      -
      - No
      - Use a flat color (``True``) or the default lit material (``False``). Requires Vizard 2.5 or later.

For multiple spacecraft, supply one entry per spacecraft. Each entry is
a list of ellipsoids or ``None``. For example, to draw the ellipsoid only
on the second spacecraft::

    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, [scObject, scObject2],
        # saveFile=__file__,
        ellipsoidList=[None, [shape]],
    )

See :ref:`scenarioEllipsoidLighting` for all four lighting and grid combinations.

.. _vizardMovingComponents:

Displaying Time-Varying Components of a Spacecraft
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Basilisk can send the position and attitude of each moving part to Vizard.
For a spacecraft with two hinged panels, list the spacecraft first, then
supply each panel's name and state message as a pair. Each name must be
unique. Here, ``panel1`` and ``panel2`` are instances of
:ref:`hingedRigidBodyStateEffector` attached to ``scObject``.

.. code-block:: python

    bodies = [
        scObject,
        [panel1.ModelTag, panel1.hingedRigidBodyConfigLogOutMsg],
        [panel2.ModelTag, panel2.hingedRigidBodyConfigLogOutMsg],
    ]
    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, bodies, saveFile=fileName
    )

Vizard treats these as three objects. Any device lists, such as lists of
lights or coarse Sun sensors, must also have three entries. Each object
initially uses the default ``bskSat`` model. Use
:ref:`createCustomModel() <vizardCreateCustomModel>` to assign the bus and
panel models by name. Each model's origin must match its state message.
See :ref:`scenarioDeployingPanel` for a complete example.

The same approach works with :ref:`spinningBodyOneDOFStateEffector` and
:ref:`dualHingedRigidBodyStateEffector`. The :ref:`MeshSat example <vizardCustomModels>`
shows a bus and a single moving wing.


Displaying Multi-Sphere-Model (MSM) Charging Information
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
In the paper entitled "Multi-Sphere Method
for Modeling Electrostatic Forces and Torques", see http://dx.doi.org/10.1016/j.asr.2012.08.014,
a method is introduced to
approximate the electrostatic charging on a spacecraft through a series of spheres.  Each
sphere has a spacecraft-fixed location and radius.  Vizard can display such spheres
and color them using the current sphere charge value.  See :ref:`scenarioDebrisReorbitET`
for an example of this visualization tool being used.

There are also applications where it could be useful to display other shape primitives, such as cuboids, cylinders, capsules, or ellipsoids for visualizing electrostatically-charged pads and surfaces. To generalize different shape primitive use cases, the BSK/Vizard support structure is named ``MultiShape``. The MSM information is added using the ``enableUnityVisualization()`` method with the
keyword ``msmInfoList``.  This information must be provided for each spacecraft in the
simulation as a list of ``vizInterface.MultiShapeInfo()`` structures.
Each craft can use a different MSM setup.  If the spacecraft has no MSM model then
use ``None`` in the list for that spacecraft.

The ``MultiShapeInfo`` structure contains the input message ``msmChargeInMsg``
where the spacecraft sphere charge values are read in from.  It also
contains a vector of MSM configuration information structures of
type ``MultiShape``.  The following list show all ``MultiShape`` structure
variables.

.. list-table:: ``MultiShape`` variables
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``isOn``
      - int
      -
      - No
      - Flag indicating if the MSM is on (1) or off (-1).  0 is the default value
        with the object shown.
    * - ``position``
      - double(3)
      - meters
      - Yes
      - MSM sphere position in the body frame
    * - ``radius``
      - double
      - meters
      - No
      - Deprecated. Use ``dimensions`` for new shapes. Vizard still reads the
        radius from older recordings when dimensions are missing or all zero.
    * - ``currentValue``
      - double
      - Coulomb
      - No
      - (optional) Current charge value of the MSM sphere.  If the ``msmChargeInMsg``
        is connected, then the content of the message overrides the value set
        in python.
    * - ``maxValue``
      - double
      - Coulomb
      - Yes
      - maximum sphere charge value
    * - ``positiveColor``
      - int(4)
      -
      - No
      - desired RGBA as values between 0 and 255, default is green
    * - ``negativeColor``
      - int(4)
      -
      - No
      - desired RGBA as values between 0 and 255, default is red
    * - ``neutralOpacity``
      - int
      -
      - No
      - desired opacity value between 0 and 255 for when charge is neutral.  Default
        is -1 which yield the Vizard default opacity value.
    * - ``shape``
      - string
      -
      - No
      - Set shape to use "CUBE", "CYLINDER", "CAPSULE", or "SPHERE" (default)
    * - ``dimensions``
      - double(3)
      - meters
      - Yes
      - Shape dimensions along the body x, y and z axes. For a sphere, use
        its diameter for all three components. For a cylinder, the z component
        controls the height. A nonzero dimensions vector takes precedence
        over the legacy radius.
    * - ``rotation``
      - double(3)
      - MRP
      - Yes
      - Desired orientation of the MultiShape in the spacecraft body frame


The following code illustrates how to add support for visualizing
MSM charge values in Vizard.  Here a single spacecraft is simulated with
an :ref:`msmForceTorque` to emulate the charging.  The charge values are read in from an input
message.  The MSM body-fixed positions are stored in the list ``spPosListDebris``, while
the MSM radii are stored in the list ``rListDebris``.  The sample code is::

    msmInfoDebris = vizInterface.MultiShapeInfo()
    msmInfoDebris.msmChargeInMsg.subscribeTo(MSMmodule.chargeMsmOutMsgs[0])
    msmDebrisList = []
    for (pos, rad) in zip(spPosListDebris, rListDebris):
        msmDebris = vizInterface.MultiShape()
        msmDebris.position = pos
        diameter = 2 * rad  # [m]
        msmDebris.dimensions = [diameter] * 3  # [m]
        msmDebris.maxValue = 30e-6  # Coulomb
        msmDebrisList.append(msmDebris)
    msmInfoDebris.msmList = vizInterface.MultiShapeVector(msmDebrisList)

    viz = vizSupport.enableUnityVisualization(scSim, dynTaskName, [scObjectDebris]
                                              , saveFile=fileName
                                              , msmInfoList=[msmInfoDebris]
                                              )

Adding Surface Highlighting using QuadMaps
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
QuadMaps are meshes composed of quadrilaterals, which highlight regions for visualization. QuadMaps can be created on both celestial bodies and spacecraft, with potential use cases including visualizing imaging swaths, flood regions, regions of interest, etc. The following list shows all QuadMap settings.

.. list-table:: ``QuadMap`` variables
    :widths: 20 10 10 10 100
    :header-rows: 1

    * - Variable
      - Type
      - Units
      - Required
      - Description
    * - ``ID``
      - int
      -
      - Yes
      - ID of QuadMap to be used for updates.
    * - ``parentBodyName``
      - string
      -
      - Yes
      - Name of the parent body P (spacecraft or planet) on which the QuadMap is positioned.
    * - ``vertices``
      - double(12n)
      - m
      - Yes
      - Four vertices (x,y,z) required per quad, ordered clockwise about perimeter of quad in parent body frame P.
    * - ``color``
      - int(4)
      -
      - Yes
      - Send desired RGBA as values between 0 and 255.
    * - ``isHidden``
      - bool
      -
      - No
      - True to hide QuadMap, false to show (vizDefault).
    * - ``label``
      - string
      -
      - No
      - Send string to display in center of QuadMap region, send "NOLABEL" to delete label.


In order to create a QuadMap, the helper function in :ref:`vizSupport` can be used. The ``ID`` for each QuadMap must be a unique integer, sending a message with an existing ``ID`` edits the existing QuadMap.

The vertices list must be provided as a series of quads. Several helper functions have been developed to build these meshes. The :ref:`quadMapSupport` file is imported with :ref:`vizSupport`, and provides functions for defining polar regions (using latitude/longitude bounds), as well as projecting camera field-of-view bounding boxes onto a reference ellipsoid. Note that these functions take inputs for mesh resolution, which is useful when wrapping QuadMaps on convex surfaces (i.e. planet surfaces). See :ref:`scenarioQuadMaps` for detailed implementation and usage of defining QuadMaps and modifying their settings.
