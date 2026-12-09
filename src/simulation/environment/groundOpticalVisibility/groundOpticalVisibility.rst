.. Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

Executive Summary
-----------------

``GroundOpticalVisibility`` is a Python SysModel that evaluates optical observing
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

Set attributes directly before initialization; valid changes also take effect on
the next update. Invalid settings raise ``ValueError``. Defaults are:

* ``maxSunElevation = radians(-12)`` [rad]: maximum solar center elevation.
* ``minSunSeparation = radians(30)`` [rad]: minimum station-centered angle
  between target and Sun.
* ``minIlluminationFraction = 0.99`` [-]: minimum unocculted fraction of the
  solar disk as seen from the target. Setting zero disables this threshold.
* ``maxInputAge = 1.0`` [s]: maximum age of each input independently.

The -12 degree criterion follows the optical satellite observing window used by
`OWL-Net <https://doi.org/10.3390/s18061868>`_. The 30 degree separation and
0.99 sunlight fraction are configurable simulation assumptions, not universal
telescope specifications. Input age is a software freshness policy.

For example, after building Basilisk with the new module::

    from Basilisk.simulation import groundOpticalVisibility
    import math

    visibility = groundOpticalVisibility.GroundOpticalVisibility()
    visibility.maxSunElevation = math.radians(-18.0)  # [rad]
    visibility.minSunSeparation = math.radians(40.0)  # [rad]
    visibility.minIlluminationFraction = 0.999  # [-]
    visibility.maxInputAge = 2.0  # [s]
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

.. math::

    h_\odot &= \arcsin(\hat{u}\cdot\widehat{(s-g)}),\\
    \epsilon &= \arccos(\widehat{(s-g)}\cdot\widehat{(t-g)}),\\
    \alpha &= \arccos(\widehat{(s-t)}\cdot\widehat{(g-t)}).

The gate passes when solar elevation :math:`h_\odot` is at or below the maximum,
separation :math:`\epsilon` is at or above the minimum, and illumination fraction
is at or above its minimum. Dot products are clamped before inverse trigonometry.
The phase angle :math:`\alpha` (``phaseAngle``) is measured at the spacecraft
between the directions to the Sun and to the station. It indicates which side
of the spacecraft the station sees relative to the Sun. Near 0 degrees, the
station sees the Sun-facing side. Near 180 degrees, it sees the side facing
away from the Sun. This angle is reported for diagnostics only and does not
affect the visibility flag.

Public diagnostics are ``sunElevation``, ``sunSeparation``, ``phaseAngle`` [rad],
``illuminationFraction`` [-], ``inputsValid``, ``darkEnough``, ``sunSeparated``,
``illuminatedEnough``, ``visible``, and ``reason``. Invalid input sets clear all
angles and the fraction to NaN and all flags to false. Valid but rejected input
sets retain geometry and report the failed conditions in ``reason``. Reset
preserves connections and publishes zero until an update evaluates the inputs.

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
