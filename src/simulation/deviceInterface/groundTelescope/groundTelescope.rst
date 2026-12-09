.. Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

Executive Summary
-----------------

``GroundTelescope`` is a Python ``SysModel`` that slews to and tracks a connected
spacecraft. The mount holds position while access or visibility is lost and
resumes automatically when both return.

Module Assumptions and Limitations
----------------------------------

* This is a kinematic model. It updates the mount's azimuth and elevation
  from angular rate commands without modeling motor torque.
* Mount angles are clamped to physical travel limits at each update. At either
  limit, the axis can move back into its allowed range but cannot move farther
  past the limit.
* Axis speeds are limited by ``maxRate``. A saturated proportional controller
  reduces the rate correction near the target. Starts, stops, and command
  changes may still be instantaneous. There is no acceleration limit.
* For horizon-only access, set ``groundLocation.minimumElevation`` to zero and
  disable its range limit. Optical visibility comes from a separate input.
* Both inputs must be linked, written, and timestamped within ``maxInputAge``
  of the current simulation time. Future timestamps cause the mount to wait.
* The mount extrapolates target angles from the geometry timestamp, assuming
  constant target rates over each update. The first usable sample after a
  connection change or interruption starts a new motion interval.
* Azimuth is measured from north toward east. The mount selects the nearest
  equivalent angle within its travel limits and waits if the requested angles
  or rates exceed its capabilities.

Message Connection Descriptions
-------------------------------

.. bsk-module-io:: groundTelescope
    :caption: Ground telescope message interfaces

    input accessInMsg AccessMsgPayload
        Connected target geometry, rates, and geometric access from groundLocation.

    input visibilityInMsg DeviceStatusMsgPayload
        Connected target optical gate; deviceStatus equal to one means visible.

    output azimuthOutMsg HingedRigidBodyMsgPayload
        Actual unwrapped azimuth theta [rad] and angular rate thetaDot [rad/s].

    output elevationOutMsg HingedRigidBodyMsgPayload
        Actual elevation theta [rad] and angular rate thetaDot [rad/s].

Detailed Module Description
---------------------------

Azimuth and elevation are controlled independently. Each axis requests the target
rate plus a correction proportional to the difference between target and mount angles:

.. math::

    v_{\mathrm{cmd}} = v_t + k(\theta_t - \theta_m).

Here :math:`k` is the axis's ``trackingGain``. The mount limits the command to
``maxRate`` in either direction. As the pointing error closes, the mount rate
approaches the target rate.

The mount holds position in ``IDLE`` (both inputs disconnected) or ``WAITING``
(a connection is incomplete or the target cannot be tracked). With a usable
target, it reports ``TRACKING`` when the angular separation on the sky is within
``pointingTolerance`` and the rate error on each axis is within ``rateTolerance``.
Otherwise it reports ``SLEWING``.

``slew_duration(distance, max_rate)`` gives a lower bound on slew time for a
stationary target. The proportional approach can take longer.

User Guide
----------

Connect access and visibility messages for the same station and target::

    from Basilisk.simulation import groundTelescope

    mount = groundTelescope.GroundTelescope()
    mount.accessInMsg.subscribeTo(station.accessOutMsgs[0])
    mount.visibilityInMsg.subscribeTo(optical_visibility_msg)
    simulation.AddModelToTask(task_name, mount)
    simulation.InitializeSimulation()

Between simulation execution calls, switch directly to another target's writers::

    mount.accessInMsg.subscribeTo(other_access_msg)
    mount.visibilityInMsg.subscribeTo(other_visibility_msg)

To stop tracking and remove both links::

    mount.accessInMsg.unsubscribe()
    mount.visibilityInMsg.unsubscribe()

Change subscriptions between simulation execution calls. Each reader follows
one writer at a time. Keep the writers alive while connected. The mount retains
copies of its input readers and their storage owners, including native producer
modules, until the next update or reset. This prevents a new writer from reusing
a previous writer's address before a switch is detected.
Reset restores the initial angles and zero rates while preserving subscriptions.

Set mount properties before initialization. For ``maxRate`` [rad/s],
``trackingGain`` [1/s], and ``initialAngles`` [rad], specify azimuth first and
elevation second. Each of ``azimuthLimits`` and ``elevationLimits`` takes a
lower and upper bound [rad]. Set ``pointingTolerance`` [rad] and
``rateTolerance`` [rad/s] to define tracking accuracy, and ``maxInputAge`` [s]
to define how long an input remains usable.

``angular_separation(first_angles, second_angles)`` returns the sky separation
[rad] between two azimuth/elevation pairs [rad]. Both the mount's pointing-error
diagnostic and the example use this calculation, which retains accuracy for
small angular separations.

Schedule spacecraft and ephemeris updates first, then ground geometry and
eclipse, optical visibility, the telescope, and finally any output recorders.
Read ``mount.status`` to see the current state. When it is ``WAITING``,
``mount.reason`` identifies the cause.

Example
~~~~~~~

Run ``examples/scenarioGroundTelescope.py`` to see a 1200 s pass of a synthetic
LEO target over a fixed station near Boulder, Colorado. The scenario uses
SPICE for Earth orientation and Sun position. In the default run, the target
rises at about 173 s. The telescope waits until the target is far enough from
the Sun at 292 s, begins tracking at 316 s, and holds position when the target
enters eclipse at about 622 s.

The plots show mount motion alongside access, visibility, and illumination.
Call ``run(show_plots=False)`` to obtain the telescope, log, and figure without
opening a plot window. To explore a different observing window, change the
start epoch, station location, initial orbital phase, or illumination threshold.

Validation
----------

Unit tests cover connecting and switching targets, holding and resuming,
message freshness, and tracking tolerance boundaries. They verify that standalone
writers and native producers remain alive until a source switch is observed,
that updates and resets release unlinked producers, and that pointing errors
remain accurate near alignment and zenith. They compare mount motion with the
analytical controller response and check independent axis settings, azimuth
wrapping, and all four travel stops.

Scenario tests exercise the complete tracking chain during target rise,
acquisition, eclipse, and setting. They also check daylight rejection and
the effect of changing the illumination threshold.
