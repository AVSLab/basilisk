.. Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

Executive Summary
-----------------

``GroundTelescope`` is a C++ ``SysModel`` that slews to and tracks a connected
spacecraft. The mount holds position while access or visibility is lost and
resumes automatically when both return.

Module Assumptions and Limitations
----------------------------------

* This is a kinematic model. It updates the mount's azimuth and elevation
  from angular rate commands without modeling motor torque.
* Physical travel limits constrain the motion of each axis. At either limit,
  the axis can move back into its allowed range but cannot move past the limit.
* Set axis speed limits with ``setMaxRate()``. A saturated proportional controller
  reduces the rate correction near the target. Starts, stops, and command
  changes may still be instantaneous. There is no acceleration limit.
* For horizon-only access, set ``groundLocation.minimumElevation`` to zero and
  disable its range limit. Optical visibility comes from a separate input.
* Both inputs must be linked and written. The mount accepts messages up to
  the age specified by ``setMaxInputAge()``, inclusive. A future timestamp or
  an age even one nanosecond beyond the limit causes the mount to wait.
* The mount extrapolates target angles from the geometry timestamp, assuming
  constant target rates over each update. The first usable sample after a
  connection change or interruption starts a new motion interval.
* Azimuth is measured from north toward east. The mount selects the nearest
  equivalent angle within its travel limits. A wrapped target at a stop is
  reachable, even when adding a whole turn introduces roundoff. The mount
  waits if no equivalent angle is reachable or a target rate is too high.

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

Here :math:`k` is the axis gain supplied to ``setTrackingGain()``. The mount
limits the command to the configured speed in either direction. As the
pointing error closes, the mount rate approaches the target rate.

The mount holds position in ``IDLE`` (both inputs disconnected) or ``WAITING``
(a connection is incomplete or the target cannot be tracked). With a usable
target, it reports ``TRACKING`` when the angular separation on the sky and
the rate error on each axis are within their respective tolerances.
Otherwise it reports ``SLEWING``.

``GroundTelescope.slewDuration(distance, maxRate)`` divides the
absolute angular displacement [rad] by the maximum rate [rad/s] to give a
lower bound on slew time [s] for a stationary target. The proportional
approach can take longer.

User Guide
----------

Connect access and visibility messages for the same station and target::

    from Basilisk.simulation import groundTelescope

    mount = groundTelescope.GroundTelescope()
    mount.setMaxRate([0.1, 0.1])  # [rad/s]
    mount.setTrackingGain([0.5, 0.5])  # [1/s]
    mount.setInitialAngles([0.0, 0.2])  # [rad]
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
one writer at a time. The mount keeps a copy of each sampled reader until the
next update or reset. For Python subscriptions, the reader retains the message
storage owner, including the producing module for a borrowed output. This
prevents a replacement writer from reusing an address before the mount detects
the switch. In C++, keep the writers alive through the update or reset that
observes the change.

Reset restores the initial angles and zero rates while preserving subscriptions.

Configure the mount before initialization. In Python and C++, each setter
has a matching getter, such as ``setMaxRate()`` and ``getMaxRate()``.
For ``setMaxRate()`` [rad/s], ``setTrackingGain()`` [1/s], and
``setInitialAngles()`` [rad], specify azimuth first and elevation second.
``setAzimuthLimits()`` and ``setElevationLimits()`` each take a pair of
lower and upper bounds [rad]. Use ``setPointingTolerance()`` [rad] and
``setRateTolerance()`` [rad/s] to define tracking accuracy and
``setMaxInputAge()`` [s] to limit the age of either input.

The mount subtracts integer nanosecond timestamps before checking each age.
At and above :math:`2^{23}` s, it compares whole seconds and the remaining
nanoseconds separately. This preserves one-nanosecond differences between
message ages even when the configured limit in double-precision seconds
cannot represent every nanosecond.

Each axis pair is a ``std::array<double, 2>`` in C++. Python setters accept
two-element sequences and raise ``TypeError`` for other lengths. Getters
return tuples. To change just the initial elevation before reset, pass the
updated pair back to the setter::

    azimuth, _ = mount.getInitialAngles()  # [rad]
    mount.setInitialAngles([azimuth, 0.3])  # [rad]

The mount checks configuration values at reset and on every update.
Invalid values raise ``BasiliskError``, as do decreasing simulation times
and invalid arguments to ``slewDuration()``.

Travel limits must include the initial angles. If you change the limits
during a run, they must also include the current unwrapped azimuth and
elevation, even while the mount is holding position. An angle exactly at
a stop is valid. If a new limit excludes the current position, the next
``UpdateState()`` raises ``BasiliskError`` before moving the mount or writing
outputs. Correct the limits and retry the update, or call ``Reset()`` to
return to the initial angles under the new limits.

``GroundTelescope.angularSeparation(firstAngles, secondAngles)`` returns
the sky separation [rad] between two azimuth/elevation pairs [rad]. Both the
mount's pointing-error diagnostic and the example use this calculation, which
retains accuracy for small angular separations. Call ``getAngles()`` and
``getRates()`` for snapshots of the current axis angles [rad] and rates
[rad/s]. ``getPointingError()`` returns the current sky separation [rad]
or NaN when the target is unavailable.

Schedule spacecraft and ephemeris updates first, then ground geometry and
eclipse, optical visibility, the telescope, and finally any output recorders.
Read ``mount.getStatus()`` to see the current state. When it is ``WAITING``,
``mount.getReason()`` identifies the cause. The mount state and diagnostics
are read-only.

Example
~~~~~~~

Run :ref:`scenarioGroundTelescope` to see a 1200 s pass of a synthetic
LEO target over a fixed station near Boulder, Colorado. The scenario uses
SPICE for Earth orientation and Sun position. In the default run, the target
rises at about 173 s. The telescope waits until the target is far enough from
the Sun at 292 s, begins tracking at 316 s, and holds position when the target
enters eclipse at about 622 s.

The plots show mount motion alongside access, visibility, and illumination.
Call ``run(show_plots=False)`` to obtain the figure dictionary without opening
a plot window. Use ``run_with_diagnostics(show_plots=False)`` to obtain the
telescope, log and figure for further analysis. To explore a different
observing window, change the start epoch, station location, initial orbital
phase or illumination threshold.

Validation
----------

Unit tests cover fixed-size axis settings, configuration errors, connecting
and switching targets, holding and resuming, message freshness, and tracking
tolerance boundaries. For each input, they verify uninterrupted motion at
the age limit and a hold one nanosecond later, including for ages above
:math:`2^{53}` ns.

The tests verify that standalone writers and native producers remain alive
until a source switch is observed,
that updates and resets release unlinked producers, and that pointing errors
remain accurate near alignment and zenith. They compare mount motion with the
analytical controller response and check independent axis settings, azimuth
wrapping, and all four travel stops. Wrapped targets at either azimuth stop
must leave an aligned mount stationary. Targets beyond a stop require another
reachable direction or a hold. Tests also change each stop during a
run and verify that a rejected update preserves the mount state and output
timestamp, that a corrected update respects the rate limit, and that reset
accepts limits containing the initial angles.

The shared scenario test runs the default pass and saves the figure shown
in :ref:`scenarioGroundTelescope`.
