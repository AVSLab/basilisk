.. Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

Executive Summary
-----------------

``GroundOpticalVisibility`` is a C++ ``SysModel`` that evaluates optical observing
conditions for one ground station and its connected spacecraft. It publishes a
``DeviceStatusMsg`` with ``deviceStatus = 1`` when the station is dark enough,
the target is sufficiently separated from the Sun, and the target has sufficient
sunlight. Missing, unwritten, stale, future-dated, or geometrically invalid inputs
publish zero. Native readers support ``subscribeTo()`` and ``unsubscribe()``.

Message Connection Descriptions
-------------------------------

.. bsk-module-io:: groundOpticalVisibility
    :caption: Ground optical visibility message interfaces

    input groundStateInMsg GroundStateMsgPayload
        Station inertial position and local upward normal.

    input targetStateInMsg SCStatesMsgPayload
        Connected target inertial position.

    input sunInMsg SpicePlanetStateMsgPayload
        Sun inertial position.

    input eclipseInMsg EclipseMsgPayload
        Fraction of the solar disk unocculted at the connected target.

    output visibilityOutMsg DeviceStatusMsgPayload
        Optical conditions pass when deviceStatus equals one.

The four required inputs are ``groundStateInMsg`` (``GroundStateMsg``),
``targetStateInMsg`` (``SCStatesMsg``), ``sunInMsg`` (``SpicePlanetStateMsg``),
and ``eclipseInMsg`` (``EclipseMsg``). The output is ``visibilityOutMsg``
(``DeviceStatusMsg``). Ground state comes from ``groundLocation`` and the
illumination fraction from ``eclipse`` for the same spacecraft as the target input.

User Guide
----------

Configure the gate with setters before initialization. Each setter has a
matching getter, such as ``setMaxSunElevation()`` and ``getMaxSunElevation()``.
Later changes take effect on the next update. The gate checks all settings
at reset and on each update. Invalid settings raise ``BasiliskError`` in
both direct Python calls and scheduled simulations.

The gate uses the following defaults.

* ``getMaxSunElevation()`` returns the maximum solar center elevation in
  radians, initially equivalent to -12 degrees.
* ``getMinSunSeparation()`` returns the minimum station-centered angle
  between target and Sun in radians, initially equivalent to 30 degrees.
* ``getMinIlluminationFraction()`` returns the minimum unocculted fraction
  of the solar disk as seen from the target, initially 0.99 [-].
  Calling ``setMinIlluminationFraction(0.0)`` disables this threshold.
* ``getMaxInputAge()`` returns the inclusive maximum age of each input, initially 1.0 s.

The gate checks each input independently. A future timestamp or an age
even one nanosecond past the configured limit closes the gate. As in
:ref:`groundTelescope`, the gate subtracts integer nanosecond timestamps.
For ages of :math:`2^{23}` s or more, it compares whole seconds and the
remaining nanoseconds separately because double-precision seconds can
no longer distinguish every nanosecond.

The -12 degree criterion follows the optical satellite observing window used by
`OWL-Net <https://doi.org/10.3390/s18061868>`_. The 30 degree separation and
0.99 sunlight fraction are configurable simulation assumptions, not universal
telescope specifications. Input age is a software freshness policy.

For example, after building Basilisk with the new module::

    from Basilisk.simulation import groundOpticalVisibility
    import math

    visibility = groundOpticalVisibility.GroundOpticalVisibility()
    visibility.setMaxSunElevation(math.radians(-18.0))  # [rad]
    visibility.setMinSunSeparation(math.radians(40.0))  # [rad]
    visibility.setMinIlluminationFraction(0.999)  # [-]
    visibility.setMaxInputAge(2.0)  # [s]
    visibility.groundStateInMsg.subscribeTo(station.currentGroundStateOutMsg)
    visibility.targetStateInMsg.subscribeTo(target.scStateOutMsg)
    visibility.sunInMsg.subscribeTo(sun_message)
    visibility.eclipseInMsg.subscribeTo(eclipse_model.eclipseOutMsgs[target_index])
    telescope.visibilityInMsg.subscribeTo(visibility.visibilityOutMsg)

Schedule state producers first, then ``groundLocation`` and ``eclipse``, then
this module, then the telescope. When switching targets, reconnect both the
spacecraft state and corresponding eclipse output; connect the telescope access
reader to the same target's access output. All inputs must share an inertial
frame, origin, and consistent epoch. Inputs are not propagated between samples.

Detailed Module Description
---------------------------

Let :math:`g,t,s` be the inertial station, target, and Sun positions. Normalize
the supplied station normal to obtain the local up direction :math:`\hat{u}`. A hat
over a parenthesized difference means to subtract the positions, then normalize.
For unit directions :math:`a` and :math:`b`, define their angular separation as

.. math::

    \theta(a,b) = \operatorname{atan2}\left(\lVert a \times b \rVert, a \cdot b\right).

The cross product preserves small angular offsets near alignment and opposition
even when the dot product rounds to :math:`+1` or :math:`-1`. The gate computes
the solar elevation, Sun separation, and phase angle as follows.

.. math::

    h_\odot &= \operatorname{atan2}\left(\hat{u}\cdot\widehat{(s-g)},
        \lVert\hat{u}\times\widehat{(s-g)}\rVert\right),\\
    \epsilon &= \theta(\widehat{(s-g)},\widehat{(t-g)}),\\
    \alpha &= \theta(\widehat{(s-t)},\widehat{(g-t)}).

For solar elevation, the dot product gives the signed vertical component
of the Sun direction. The cross product magnitude gives its horizontal
component, preserving small offsets from zenith and nadir.
The gate passes when solar elevation :math:`h_\odot` is at or below the maximum,
separation :math:`\epsilon` is at or above the minimum, and illumination fraction
is at or above its minimum.

The phase angle :math:`\alpha` (``getPhaseAngle()``) is measured at the spacecraft
between the directions to the Sun and to the station. It indicates which side
of the spacecraft the station sees relative to the Sun. Near 0 degrees, the
station sees the Sun-facing side. Near 180 degrees, it sees the side facing
away from the Sun. This angle is reported for diagnostics only and does not
affect the visibility flag.

The diagnostics are read-only. Call ``getSunElevation()``, ``getSunSeparation()``,
and ``getPhaseAngle()`` for the angles [rad] and ``getIlluminationFraction()``
for the unocculted fraction. Use ``getInputsValid()``, ``getDarkEnough()``,
``getSunSeparated()``, and ``getIlluminatedEnough()`` to inspect the individual
conditions. ``getVisible()`` reports the combined result and ``getReason()``
identifies any failed conditions.

Invalid inputs clear all angles and the fraction to NaN and all flags to false.
Valid inputs that fail a threshold retain the geometry. Reset preserves
connections and publishes zero until an update evaluates the inputs.

Module Assumptions and Limitations
----------------------------------

This is an observing-conditions gate, not a detection probability or brightness
model. Illumination is the visible solar disk fraction at the target, not the
illuminated fraction of spacecraft surfaces. Weather, atmospheric extinction,
refraction, lunar background, target shape, attitude, reflectivity, and instrument
sensitivity are not modeled. Horizon access remains a separate ``groundLocation``
calculation. The Sun separation applies to the requested target direction; it
does not enforce Sun avoidance along a mount slew trajectory. No exposure or
imaging action is implemented here.

Verification
------------

The unit tests cover analytic geometry, translation invariance, threshold
boundaries and runtime configuration, invalid input handling, native message
link changes, independent horizon access, and gating a ``GroundTelescope``.
For each input, the tests verify that the gate accepts a message at the age
limit and closes one nanosecond later, including for ages above :math:`2^{53}` ns.
They also check the Sun separation, phase angle, and published gate for exact
alignment and opposition and for small offsets from both directions.
Solar elevation tests verify the darkness flag and published gate at
zenith and nadir and for small offsets from both directions.
