
Executive Summary
-----------------
The eclipse module is responsible for determining whether or not a spacecraft is experiencing a solar eclipse and
how much of it is occluded. The module works on a list of spacecraft state messages, as well as a list of planets.

Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg variable name is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.


.. bsk-module-io:: eclipse
    :caption: Module I/O Messages

    input sunInMsg SpicePlanetStateMsgPayload
        sun ephemeris input message name.
    input planetInMsgs SpicePlanetStateMsgPayload
        A vector of planet incoming state message names ordered by the sequence in which planet are added to the module.
    input positionInMsgs SCStatesMsgPayload
        vector of msgs for each spacecraft position state for which to evaluate eclipse conditions.
    output eclipseOutMsgs EclipseMsgPayload
        vector of eclipse output msg names.


Detailed Module Description
---------------------------
For each spacecraft, the module computes the fraction of the solar disk visible past each occulting body
and reports the smallest fraction as ``illuminationFactor``. A value of 0.0 indicates a total eclipse and
1.0 indicates full sunlight. For example, Earth can fully eclipse a lunar orbiter even when the nearby
Moon leaves the entire Sun visible.

The figure below illustrates the shadow geometry described by Montenbruck and Gill in
`Satellite Orbits Models, Methods and Applications <http://doi.org/10.1007/978-3-642-58351-3>`__.
The module evaluates this geometry directly from the apparent disks of the Sun and each body.

.. _ConShad:
.. figure:: /../../src/simulation/environment/eclipse/_Documentation/Images/conical_shadow.svg
    :align: center

    Figure 1: Illustration of the Planet's Umbra and Penumbra Regions



Determining States
~~~~~~~~~~~~~~~~~~
The initial step in the eclipse module is to obtain the celestial bodies' state data and transform them into usable terms. The relationships shown below remove the dependency on relating position to the inertial frame :math:`N` and instead utilize the planet :math:`P`, spacecraft body :math:`B`, and helio :math:`H` frames.

.. math:: \mathbf{s}_{P/H} = \mathbf{r}_{N/H} - \mathbf{r}_{N/P}
    :label: eq:elipse:1

.. math:: \mathbf{r}_{B/H} = \mathbf{r}_{N/H} - \mathbf{r}_{N/B}
    :label: eq:elipse:2

.. math:: \mathbf{s}_{P/B} = \mathbf{r}_{N/B} - \mathbf{r}_{N/P}
    :label: eq:elipse:3

The previous three equations provide coordinates for the sun with respect to both the occulting planet and occulted spacecraft as well as the spacecraft's position with respect to the planet, respectively. The parameters on the right side of these equations come from the input state data where :math:`\mathbf{r}_{N/H}`, :math:`\mathbf{r}_{N/P}`, and :math:`\mathbf{r}_{N/B}` are the sun, planet, and spacecraft positions in the inertial frame.

The module checks the radius of every configured body. Only bodies closer to the spacecraft than the Sun
(:math:`|\mathbf{s}_{P/B}| < |\mathbf{r}_{B/H}|`) can occult it. Near the horizon, a body's limb can
cover part of the solar disk even when its center is farther from the Sun than the spacecraft.

Eclipse Conditions
~~~~~~~~~~~~~~~~~~

When analyzing the conical shadow model, there are critical distances and conical dimensions that must be considered. These parameters are determined by first knowing the planet's equatorial radius :math:`r_P`, which is used to solve for the angles of the shadow cones. Angles :math:`f_1` and :math:`f_2` are computed as shown below, where the subscript 1 relates to the cone of the penumbra and 2 relates to the umbra.

.. math:: f_1 = \arcsin\left(\frac{r_H + r_P}{| \mathbf{s}_{P/H}|} \right)
    :label: eq:elipse:7

.. math:: f_2 = \arcsin\left(\frac{r_H - r_P}{| \mathbf{s}_{P/H}|} \right)
    :label: eq:elipse:8

Here :math:`r_H` indicates the equatorial radius of the sun, which is 695000 km. Both the sun and planet radii must be input in terms of meters.

As shown by :ref:`ConShad`, the fundamental plane is perpendicular to the shadow axis and coincident with the spacecraft body. The distance between the plane-axis intersection and the center of the planet is given by :math:`s_0` as shown by Eq. :eq:`eq:elipse:9`.

.. math:: s_0 = \frac{-\mathbf{s}_{P/B} \cdot \mathbf{s}_{P/H}}{| \mathbf{s}_{P/H}|}
    :label: eq:elipse:9



This distance and the shadow cone angles can now be used to determine the distances, :math:`c_1` and :math:`c_2`, between the fundamental plane and the cones' vertices :math:`V_1` and :math:`V_2`. These are calculated as follows:

.. math:: c_1 = s_0 + \frac{r_P}{\sin(f_1)}
    :label: eq:elipse:10

.. math:: c_2 = s_0 - \frac{r_P}{\sin(f_2)}
    :label: eq:elipse:11

As shown in Eq. :eq:`eq:elipse:12` and :eq:`eq:elipse:13`, these are then used to find the radii, :math:`l_1` and :math:`l_2`, of the shadow cones in the fundamental plane.

.. math:: l_1 = c_1 \tan(f_1)
    :label: eq:elipse:12

.. math:: l_2 = c_2 \tan(f_2)
    :label: eq:elipse:13

Finding these parameters provides insight into the type of eclipse that the spacecraft is experiencing. To determine the type, it is useful to compare the cone radii to the distance between the spacecraft and the shadow axis, which is given by :math:`l`.

.. math:: l = \sqrt{|\mathbf{s}_{P/B}|^2 - s^2_0}
    :label: eq:elipse:14

Total and annular eclipses both require the spacecraft to be relatively close to the shadow axis, where :math:`|l|<| l_2|`. The difference between these two types is that the planet is closer to the spacecraft for a total eclipse (:math:`c_2 < 0`) than during an annular eclipse (:math:`c_2 > 0`). If the spacecraft is further from the shadow axis but still within a cone radius (:math:`|l|<| l_1|`), it is experiencing a partial eclipse.

Percent Shadow
~~~~~~~~~~~~~~

With the eclipse type determined, the illumination fraction can now be found. To find the illumination fraction, the apparent radii of the sun and planet and the apparent separation of both bodies are needed. These are given, respectively, by :math:`a`, :math:`b`, and :math:`c` in the equations below.

.. math:: a = \arcsin(\frac{r_H}{| \mathbf{r}_{B/H}|})
    :label: eq:elipse:15

.. math:: b = \arcsin(\frac{r_P}{| \mathbf{s}_{P/B}|})
    :label: eq:elipse:16

.. math:: c = \arccos(\frac{-\mathbf{s}_{P/B} \cdot \mathbf{r}_{B/H}}{| \mathbf{s}_{P/B}| | \mathbf{r}_{B/H}|})
    :label: eq:elipse:17

:ref:`FigDisk` below illustrates the overlapping disk model that represents the occultation, where the solid orange line indicates the sun and the dotted blue line indicates the planet.

.. _FigDisk:
.. figure:: /../../src/simulation/environment/eclipse/_Documentation/Images/diskModel.svg
    :align: center

    Figure 2: Occultation Disk Model

Total Eclipse (:math:`c < b-a`)
"""""""""""""""""""""""""""""""

This type assumes that the apparent radius of the planet is larger than that of the sun (:math:`b>a`). A total eclipse produces a total shadow, so the illumination fraction is 0.0.


Annular Eclipse (:math:`c < a-b`)
"""""""""""""""""""""""""""""""""

This type assumes the apparent radius of the sun is larger than that of the planet (:math:`a>b`),
so the disk of the planet lies entirely inside the solar disk. Use the equation for a circular
area, :math:`A = \pi r^2`, to find the area of the sun and planet faces, replacing :math:`r`
with the corresponding apparent radius. The occulted area of the solar disk is the planet's
area :math:`A_P = \pi b^2`, and the illumination fraction is the visible fraction of the solar
disk of area :math:`A_H = \pi a^2`.

.. math:: \text{Illumination Fraction} = 1 - \frac{A_P}{A_H} = 1 - \frac{b^2}{a^2}
    :label: eq:18

Partial Eclipse (:math:`c < a+ b`)
""""""""""""""""""""""""""""""""""

For a partial eclipse, the occulted area is given by Eq. :eq:`eq:elipse:19`.

.. math:: A = a^2 \arccos(\frac{x}{a}) + b^2 \arccos(\frac{c-x}{b}) - cy
    :label: eq:elipse:19

Parameters :math:`a`, :math:`b`, and :math:`c` are those calculated previously in Eq. :eq:`eq:elipse:15`, :eq:`eq:elipse:16`, and :eq:`eq:elipse:17`. The values :math:`x` and :math:`y` are given by the following equations.

.. math:: x = \frac{c^2 + a^2 - b^2}{2c}
    :label: eq:elipse:20

.. math:: y = \sqrt{a^2 - x^2}
    :label: eq:elipse:21

Like with the annular eclipse, the illumination factor for this type is one minus the ratio between the occulted area and the sun's apparent area. This is given by the equation below.

.. math:: \text{Illumination Fraction} = 1 - \frac{A}{\pi a^2}
    :label: eq:elipse:22


Module Assumptions and Limitations
----------------------------------

- **Occultation Model:** Since the apparent radius of the sun is relatively small, the occultation can be modeled as
  overlapping disks.
- **Multiple bodies:** If several bodies cover different parts of the Sun at the same time, the module
  uses the largest individual occulted area. This can overestimate the visible fraction of the Sun.
- **Planets:** The module recognizes the Sun's eight planets, the Moon and a
  ``custom`` body. For Mars, Jupiter, Saturn, Uranus and Neptune it also accepts
  system barycenter names such as ``jupiter barycenter``. Use the planet center
  for accurate occultation geometry.
- **Custom Body:** This module allows for the use of a single custom body, defined by the name ``custom``. The name of
  the :ref:`SpicePlanetStateMsgPayload` must be set to ``custom``, and the variable ``rEqCustom`` must be set to
  a finite, positive value in meters.
- **Sun and Planet States:** The data defining the sun and planet states is obtained through an external Spice package.
  Errors may be derived from this package but will be small.
- **Spacecraft States:** Spacecraft states must be input as Cartesian vectors. In the test, a conversion from orbital
  elements is performed.
- **Apparent Radii:** When determining the type of eclipse, assume that the apparent separation :math:`c \geq 0`.

  - **Total Eclipse** (:math:`c<b-a`): Assume the apparent radius of the planet is greater than that of
    the sun (:math:`b>a`).
  - **Annular Eclipse** (:math:`c<a-b`): Assume the apparent radius of the sun is greater than that of the
    planet (:math:`a>b`).

User Guide
----------

Connect the Sun, at least one spacecraft and at least one occulting body. Each input must be written
before the first eclipse update. A write at simulation time zero is valid. If a message is unwritten,
the error names ``sunInMsg`` or gives the zero-based index in ``positionInMsgs`` or ``planetInMsgs``.
If the spacecraft :ref:`defers its initial state <spacecraft-ephemeris-timing>` until its first update,
schedule ``eclipse`` after the spacecraft.

Setting The Spacecraft State Input Messages
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The spacecraft state messages are read in by the ``eclipse`` module to determine where the spacecraft is relative to the sun and the planet(s).  The module can handle a list of input messages, however, these are not set directly.  Rather, use the method::

    addSpacecraftToModel(scObject.scStateOutMsg)

The spacecraft state message is of type :ref:`SCStatesMsgPayload`.

Setting The Planet State Input Messages
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The planet state input message is of type :ref:`SpicePlanetStateMsgPayload`.  To add this as an input connection to ``eclipse``, use the method::

    addPlanetToModel(gravFactory.spiceObject.planetStateOutMsgs[0])

For a lunar orbiter, call ``addPlanetToModel()`` once for Earth and once for the Moon.
The order of the calls does not affect the illumination factor.

Setting the Sun State Input Message
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Connect the required Sun ephemeris message of type :ref:`SpicePlanetStateMsgPayload` using::

    eclipseObject.sunInMsg.subscribeTo(sunMsg)

Eclipse Output Messages
~~~~~~~~~~~~~~~~~~~~~~~
The ``eclipse`` module will output a series of messages of type :ref:`EclipseMsgPayload` corresponding to the number of spacecraft provided.  The names of these output messages are auto-generated as follows::

    eclipseObject.eclipseOutMsgs[0]
    eclipseObject.eclipseOutMsgs[1]
    eclipseObject.eclipseOutMsgs[2]

where ``0`` indicates the first spacecraft illumination factor messages, etc.

Spacecraft State Timing
-----------------------
The module is normally executed before the spacecraft within a task, so the spacecraft state message it reads was written
at the end of the previous step. By default the message is used as written. To avoid an output that lags the interval it is applied
to, the extrapolation can be enabled with ``setExtrapolateScStateToStepMidpoint(True)``. The spacecraft position is
then advanced with the message velocity by half of the message age, which is the middle of the interval that the next
spacecraft update integrates. It is skipped for a message that was written at the current time and for a stale
message that was written before the previous update of the module, for example a state written once at the start of
the simulation.

.. warning::

    The extrapolation requires that the module is updated with the same task period as the spacecraft, so that the
    state message written by the spacecraft at the previous module update is exactly one module interval old. If the
    task periods differ, whether the spacecraft is faster or slower than the module, half of the message age is not the
    middle of the module interval. The state is then not extrapolated to the midpoint: the spacecraft stay at the epoch
    of their messages, and the planets are moved to that epoch if all the spacecraft messages were written at the
    previous module update (they are left as written otherwise), so that every spacecraft is evaluated against the same
    planet epoch. A warning is logged once when a spacecraft message is found not to have been written at the previous
    module update. A task period mismatch is not always detectable this way: a message written at the current module
    update, for example by a faster spacecraft that runs before the module, is used as written and gives no warning. No
    message that is not the output of the previous module update is ever extrapolated. A task period that changes
    during the simulation has the same effect. The extrapolation only starts once two write times of the spacecraft
    state message have been observed and their interval equals the module update interval, so the first updates are not
    extrapolated. Until then the spacecraft state is used as written and the sun and the planets are moved back to the
    epoch of that state, so the relative geometry stays consistent. Run the module in the same task as the spacecraft,
    or at the same period.

When the extrapolation is enabled the position and the orientation of the planet (or of the sun and the planets for
the eclipse) are advanced, or moved back, with their message velocity and angular rate to the same middle of the
interval as the spacecraft, so that the relative geometry is evaluated at a single epoch. Other time-dependent inputs,
such as the epoch used for solar time or a space weather sample, are not shifted and are evaluated at the current
time.
As in the gravity effector, the planet is advanced by the time since its message was written, whatever the age of the
message, so a planet message written once with a non-zero velocity is projected forward over the whole simulation.
