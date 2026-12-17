
Executive Summary
-----------------

Each nozzle has a thrust factor that rises toward 1 when commanded on and
decays toward 0 after shutdown. The effector solves this response analytically
over each scheduled spacecraft step, including pulses shorter than the step.
The average factor drives the loads and fuel consumption. Telemetry reports
the instantaneous factor at the accepted spacecraft time.
For prescribed ramps with a fixed-step integrator, use :ref:`thrusterDynamicEffector`.

Message Connection Descriptions
-------------------------------

.. bsk-module-io:: thrusterStateEffector
    :caption: Module I/O Messages

    input cmdsInMsg THRArrayOnTimeCmdMsgPayload
        Optional on-time requests [s] in nozzle order. An unlinked input supplies zero commands at the actuator tick.
    output thrusterOutMsgs THROutputMsgPayload
        One message per nozzle with the thrust factor, force, torque and configured geometry.

Model Assumptions and Limitations
---------------------------------

The nozzle points along its configured axis in the mounting frame. The specific
impulse :math:`I_{sp}` is constant. With a valid mount and positive specific
impulse, the propellant mass flow rate scales with the thrust factor.

The first-order response has a time constant :math:`1/\omega` and cannot reproduce
instantaneous switching or overshoot. The :ref:`simIncludeThruster` factory defaults
to ``cutoffFrequency = 10.0`` rad/s. Ramp settings have no effect on
``thrusterStateEffector``. For instantaneous switching, use
:ref:`thrusterDynamicEffector` with both ramps disabled. That module requires
a **fixed-step integrator**.

The flight software can issue commands more slowly than the spacecraft
updates. Schedule the thruster set to read each command. The thrust factor
continues to evolve between reads.

The analytical average preserves each nozzle's nominal scalar impulse over a
spacecraft step. Applying that impulse uniformly can change displacement,
attitude, the direction of the inertial velocity change and the excitation
of flexible or slosh modes. Choose the spacecraft task period to resolve
the fastest response of interest, including mount motion and changes in
mass properties. See :ref:`thrusterAveragingLimits` for examples and a
convergence check.

User Guide
----------

Mounting a Thruster on the Hub
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Place a nozzle 1 m along the hub's +X axis from the hub origin :math:`B`
and point its thrust along +Y. The following three blocks form one example.
First, set up a :ref:`spacecraft` with a 10 ms task period.

.. code-block:: python

    from Basilisk.architecture import messaging
    from Basilisk.simulation import spacecraft, thrusterStateEffector
    from Basilisk.utilities import SimulationBaseClass, macros, simIncludeThruster

    scSim = SimulationBaseClass.SimBaseClass()
    period = 0.01  # [s]
    process = scSim.CreateNewProcess("process")
    process.addTask(scSim.CreateNewTask("dynamics", macros.sec2nano(period)))
    scObject = spacecraft.Spacecraft()
    scSim.AddModelToTask("dynamics", scObject, 3)

Specify both the position and the unit thrust direction in hub axes.
The factory attaches the thruster set to the spacecraft. In this example the
set runs after the spacecraft and publishes the load at the current tick.

.. code-block:: python

    factory = simIncludeThruster.thrusterFactory()
    nozzle = factory.create("MOOG_Monarc_1",
                            [1.0, 0.0, 0.0],  # [m] location
                            [0.0, 1.0, 0.0])  # [-] thrust direction
    thrusterSet = thrusterStateEffector.ThrusterStateEffector()
    factory.addToSpacecraft("Thrusters", thrusterSet, scObject)
    thrusterSet.kappaInit = messaging.DoubleVector([0.0])  # [-] initially off
    scSim.AddModelToTask("dynamics", thrusterSet, 1)

Request a 1 s firing at time zero. Record the first nozzle's output after
the thruster set runs and inspect it 0.1 s into the burn.

.. code-block:: python

    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0]  # [s]
    commandMsg = messaging.THRArrayOnTimeCmdMsg().write(command)
    thrusterSet.cmdsInMsg.subscribeTo(commandMsg)
    log = thrusterSet.thrusterOutMsgs[0].recorder()
    scSim.AddModelToTask("dynamics", log, 0)

    scSim.InitializeSimulation()
    sampleTime = 0.1  # [s] one time constant
    scSim.ConfigureStopTime(macros.sec2nano(sampleTime))
    scSim.ExecuteSimulation()
    print(log.thrustFactor[-1])  # [-] about 0.632
    print(log.thrustForce_B[-1])  # [N] about [0, 0.569, 0]
    print(log.thrustTorquePntB_B[-1])  # [N m] about [0, 0, 0.569]

The Monarc-1 produces 0.9 N at full thrust. After one time constant, the
factor is :math:`1-e^{-1}`, so the force is about 0.569 N. The cross product
of the 1 m lever arm along +X and the force along +Y gives a torque of
0.569 N m along +Z. With zero swirl, the full-thrust torque is 0.9 N m.

Reading Nozzle Telemetry
~~~~~~~~~~~~~~~~~~~~~~~~

Each ``thrusterOutMsgs[i]`` corresponds to the nozzle added at index ``i``.
The output uses the spacecraft's last accepted timestamp. If the thruster runs
before the spacecraft advances, its scheduled write still carries the previous
accepted time.

- ``thrustFactor`` is the analytical endpoint :math:`\kappa_i` at the accepted time.
- ``thrusterLocation`` and ``thrusterDirection`` retain the configured frame,
  :math:`F` for a platform or :math:`B` for the hub.
- ``thrustForce_B`` and ``thrustTorquePntB_B`` give the instantaneous nozzle
  force and torque about :math:`B` in hub axes. The torque includes the
  moment of the force and any configured swirl torque.

Use the spacecraft motion to check the impulse delivered over a burn.
The message gives the instantaneous load at the sample time.

Adding Thrusters to Auxiliary Bodies
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For a nozzle on a moving platform :math:`F`, express ``thrLoc_B`` and ``thrDir_B``
in platform axes. Measure the location from the point reported in the platform
message's ``r_BN_N``. For example, :ref:`prescribedMotionStateEffector` reports
the center of mass :math:`P_c`. A nozzle at the platform origin :math:`P`
therefore has offset :math:`-\mathbf{r}_{P_c/P}` in platform axes.

To reproduce the hub example with a platform, start a fresh simulation
using the first block. Replace the second block with the one below and run
the same firing command and recorder from the third block. The platform
axes stay aligned with the hub. Its origin is 1 m along hub +X, and its
center of mass is another 0.5 m along +X.

.. code-block:: python

    import numpy as np
    from Basilisk.simulation import prescribedMotionStateEffector

    platform = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    platform.setMass(1.0)  # [kg]
    platform.setR_MB_B([1.0, 0.0, 0.0])  # [m] platform mount relative to B
    platform.setR_PcP_P([0.5, 0.0, 0.0])  # [m] center of mass relative to P
    scObject.addStateEffector(platform)

    factory = simIncludeThruster.thrusterFactory()
    offset = -np.ravel(platform.getR_PcP_P())  # [m] from the center of mass to P
    nozzle = factory.create("MOOG_Monarc_1", offset, [0.0, 1.0, 0.0])  # [-] platform +Y
    thrusterSet = thrusterStateEffector.ThrusterStateEffector()
    thrusterSet.addThruster(nozzle, platform.prescribedMotionConfigLogOutMsg)
    scObject.addStateEffector(thrusterSet)
    scSim.AddModelToTask("dynamics", platform, 2)
    scSim.AddModelToTask("dynamics", thrusterSet, 1)

The configured nozzle location is now −0.5 m along platform X. The nozzle
is still 1 m along +X from :math:`B`, so the reported hub force and torque
match the first example. The load acts on the hub and does not drive the
platform's joints.

Register the platform before the thruster set. Run both at the spacecraft
rate. For same-tick telemetry, schedule the motion command publisher before
the platform, then run the thruster set and finally the recorders.
Supply the initial platform pose before the first burn. Until its timestamp
matches the accepted hub time, the external nozzle produces no load or mass
flow and its output remains unwritten. See :ref:`scenarioSepMomentumManagement`
for a nozzle mounted on the upper joint of a two-axis gimbal.

Advanced Usage and Implementation Details
-----------------------------------------

Thruster Modeling
~~~~~~~~~~~~~~~~~

Each call to ``addThruster()`` adds one component to the thrust-factor state
:math:`\boldsymbol{\kappa}`. For nozzle :math:`i`, the output ``thrustFactor``
is the fraction :math:`\kappa_i` of steady thrust. The ``cutoffFrequency``
field of :ref:`THRSimConfig` sets the response rate :math:`\omega` in rad/s.

For an on-time request, the differential equation and its solution are

.. math::

    \dot{\kappa}_i = \omega(1-\kappa_i), \qquad
    \kappa_i(t) = 1 + (\kappa_{0,i}-1)e^{-\omega t}.

After the request expires, the response is

.. math::

    \dot{\kappa}_i = -\omega\kappa_i, \qquad
    \kappa_i(t) = \kappa_{0,i}e^{-\omega t}.

Here :math:`t` is the time since the start of the corresponding phase and
:math:`\kappa_{0,i}` is the factor at that instant.

Command Timing and Applied Loads
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Only the thruster set's ``UpdateState()`` reads ``cmdsInMsg`` during a
simulation. Attaching the set to the spacecraft enables its dynamics.
Add the set to a task to receive commands. Disabling that task stops new
reads. Previously observed requests retain their original cutoff times and
the spacecraft continues to propagate the response and publish telemetry.
To stop a burn early, let the set read a zero request before disabling it.

If ``cmdsInMsg`` is unlinked, the next actuator update supplies a zero
request for each nozzle at that update's time. A firing already underway
retains its impulse up to that tick and then enters shutdown. For example,
if the set observes a firing at 20 ms and detects disconnection at 60 ms,
it commands 40 ms of firing even if the spacecraft advances from 0 to
100 ms in one step. The set discards any future-dated requests from the
disconnected source. A new publisher can write a request at that same
tick. Reconnecting a publisher with an older message leaves the nozzle
in shutdown. Disabling the task prevents detection of a disconnect until
the task resumes.

The effector queues observed commands with increasing write times.
It distinguishes writes one nanosecond apart and ignores repeated or
older timestamps, so a retained command cannot restart a burn.
The thruster task defers a future write until its timestamp arrives.
A command that is already due can remain queued while the spacecraft
catches up. For manual reads, pass the current time in nanoseconds to
``ReadInputs()`` to apply the same cutoff. Omitting the argument removes
only the upper time limit.

Each accepted request replaces the remaining on-time for its nozzle. Its
duration is rounded to the nearest nanosecond. A request below ``MinOnTime``
can continue an active response when the factor exceeds :math:`10^{-5}`.
A zero request starts shutdown.

The C++ counter ``ThrustOps.fireCounter`` counts firings from idle. A new
firing counts when the preceding command has ended, the thrust factor is
at or below :math:`10^{-5}` and at least one nanosecond of accepted
on-time remains. Extending an ongoing command adds no firing, even
during a slow startup. The threshold leaves the exponential tail in the
thrust response. ``Reset()`` clears the counter.

Schedule the command publisher before the thruster set. For several commands
between spacecraft updates, run the set often enough to observe every write.
For example, a pulse from 40 to 60 ms must be read before the spacecraft
advances from 0 to 100 ms. Running the set on the publisher's task after
the publisher achieves this. A set running only after the spacecraft at
100 ms would miss the pulse.

Only the latest message is available to each read. On resuming a task, a
late request can affect only the remaining time before its original cutoff.
A request that has already expired delivers no impulse.
In Python, ``write(command)`` defaults to time zero. For later firings between
simulation runs, use ``commandMsg.write(command, scSim.TotalSim.CurrentNanos)``.

A request read at the spacecraft tick when it was written first affects
the interval beginning at that tick, regardless of whether the thruster
set runs before or after the spacecraft. For example, a command issued at
100 ms cannot impart impulse during the first 100 ms of the simulation.

Analytical Average over a Spacecraft Step
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For each nozzle, let :math:`h>0` be the duration of the scheduled spacecraft
step and :math:`u` the command, either zero or one. The effector advances the
factor through each firing or shutdown phase of duration :math:`\Delta t`
using the phase's initial factor :math:`\kappa_a`,

.. math::

    \kappa_b = u + (\kappa_a - u)e^{-\omega\Delta t}.

Let :math:`T_{\mathrm{on}}` be the total time commanded on during the step.
Integrating :math:`\dot{\kappa}=\omega(u-\kappa)` gives the average factor
for the step from the initial and final factors :math:`\kappa_0,\kappa_f`,

.. math::

    \bar{\kappa} = \frac{1}{h}\left(T_{\mathrm{on}} +
        \frac{\kappa_0 - \kappa_f}{\omega}\right).

The implementation sums the phase integrals and uses a series for short
startups to avoid cancellation. A zero cutoff frequency holds the initial
factor constant. Negative or nonfinite rates raise ``BasiliskError``.

Each integration stage uses the same :math:`\bar{\kappa}` for thrust, swirl
torque and nominal propellant flow. For positive specific impulse, the
nominal scalar impulse and propellant use of a mounted nozzle are

.. math::

    J = F_{\max} h\bar{\kappa}, \qquad
    \Delta m_{\mathrm{used}} = \frac{J}{g_0 I_{sp}}.

Here :math:`F_{\max}` is the nominal maximum thrust before magnitude
dispersion. The mass expression assumes sufficient propellant. The relative
mount geometry stays fixed over the step. The spacecraft still evaluates
its attitude and angular velocity at each stage, including the rate used in
the exhaust reaction.

For example, consider an initially idle 1 N nozzle with a 0.1 s time
constant and an accepted 15 ms pulse at the start of a 100 ms step. The
average force is 0.090465 N and the endpoint force is 0.059535 N. The
first step delivers 0.009046 N s. The remaining impulse arrives during
shutdown, giving 0.015 N s after complete decay.

The registered state advances at the equivalent rate
:math:`(\kappa_f-\kappa_0)/h`. Intermediate state values represent a linear
interpolation or extrapolation. Loads use the analytical mean even for
extrapolated SOSRI stages. A pulse boundary requests no additional solver
steps or stochastic increments. The accepted state, output loads and
endpoint mass flow use :math:`\kappa_f`.

Both the spacecraft and the scheduled thruster set can publish the nozzle
message. Each write uses the accepted spacecraft time, thrust factor and
available mount pose. The message omits the expelled-momentum contributions.

.. _thrusterAveragingLimits:

Accuracy of the Coupled Spacecraft Motion
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For a fixed inertial thrust direction and constant mass :math:`m`, the
velocity change depends on the scalar impulse :math:`J`. The displacement
due to thrust also depends on when the impulse is delivered. With time
measured from the start of the step, the continuous and averaged models give

.. math::

    \Delta v &= J/m, \\
    \Delta r_{\mathrm{continuous}} &=
        \frac{F_{\max}}{m}\int_0^h (h-t)\kappa(t)\,dt, \\
    \Delta r_{\mathrm{average}} &= \frac{hJ}{2m}.

The average places the impulse at the midpoint for this displacement
calculation. It overestimates displacement for a step entirely in startup
and underestimates it for a step entirely in shutdown. Similar timing
effects occur in rotation. Two opposing
nozzles can deliver equal angular impulses at different times, rotating a
spacecraft that starts and ends at rest. Averaging the two torques over one
step can cancel the entire maneuver. On a rotating spacecraft, the thrust
direction in inertial axes also changes during the step.

An undamped spring driven by a constant force for one natural period returns
to its initial rest state. A short pulse with the same impulse can leave
the spring oscillating. Averaging over a full period can therefore miss
the vibration even when the center-of-mass momentum change is accurate.
The same concern applies to flexible appendages and propellant slosh.

To check convergence, keep the command times and durations fixed and
halve the spacecraft task period repeatedly. Compare the quantities that
matter for the simulation, such as pointing error, residual vibration or
inertial velocity change. Sample moving mounts at the finer rate as well.
For the fixed-mount opposing torques in the unit test, halving the period
reduces the resolved attitude error by about a factor of four, even with
RK4. An adaptive integrator uses the same mean on every internal substep.
Tightening solver tolerances alone cannot recover the timing within a step.

.. _thrusterExpelledMomentum:

Momentum Carried by the Exhaust
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Setting ``updateOnly = False`` on a nozzle enables the following additional
loads in both :ref:`thrusterStateEffector` and :ref:`thrusterDynamicEffector`.
For a body-fixed, circular nozzle with uniform flow, let :math:`q` be the
propellant consumption rate (positive outward), :math:`\mathbf r` the
position of the exit center relative to point :math:`B`, :math:`\hat{\mathbf d}`
the unit thrust direction, :math:`A` the exit area and :math:`\boldsymbol\omega`
the inertial angular velocity of the nozzle frame. All vectors are expressed
in body components. The additional force and torque about :math:`B` are

.. math::

    \mathbf F_{\mathrm{flux}} &=
      -2q\,\boldsymbol\omega\times\mathbf r, \\
    \mathbf L_{B,\mathrm{flux}} &=
      -q\left[\mathbf r\times(\boldsymbol\omega\times\mathbf r)
      +\frac{A}{4\pi}\left(\boldsymbol\omega
      +\hat{\mathbf d}(\hat{\mathbf d}\cdot\boldsymbol\omega)\right)\right].

The first torque term comes from the nozzle offset. The second comes from
the circular exit disk and is independent of the choice of transverse axes.
These expressions use :math:`q=-\dot m_{\mathrm{noz}}` in Eqs. (29) and
(48)–(50) of `Panicucci, Allard and Schaub (2018)
<https://doi.org/10.1007/s40295-018-0133-0>`__.

The tank's ``setUpdateOnly(False)`` separately enables contributions from
the changing tank mass properties. The nozzle model omits terms involving
the time derivative of the flow rate.

For an external mount, supply the inertial velocity ``v_BN_N`` of the point
reported in ``r_BN_N`` as well as the attitude and angular rate. The
effector samples the mount origin's position :math:`\mathbf r_{F/B}` and
its derivative :math:`\mathbf r'_{F/B}` in the rotating hub frame. It uses
the current hub rate and these sampled quantities to compute the exit
center velocity relative to point :math:`B`,

.. math::

    \mathbf v_{\mathrm{exit}/B} =
        \boldsymbol\omega_{B/N}\times\mathbf r + \mathbf r'_{F/B}
        + \boldsymbol\omega_{F/B}\times(\mathbf r-\mathbf r_{F/B}).

This velocity replaces :math:`\boldsymbol\omega\times\mathbf r` in the
force and offset torque above. The disk term uses the full inertial nozzle
rate. A nozzle spinning about its own stationary center therefore contributes
only the disk term to the exhaust reaction.

Moving and Nested Mounts
~~~~~~~~~~~~~~~~~~~~~~~~

For a gimbal, pass the pose message of the segment carrying the nozzle to
``addThruster()``. The hub and segment must use the same inertial origin. The effector
subtracts the hub position from the segment position at the same accepted
time and rotates the difference into hub axes. This gives the lever arm to
the segment reference point. The rotated nozzle offset completes the lever
arm to the nozzle.

- **First sample.** The command clock and thrust factor advance even while
  waiting for the first matching pose. If the central ephemeris arrives
  after the initial update, the spacecraft publishes the deferred poses
  before sampling the first interval.
  When the first pose matches at the end of a step, the reported load,
  ``mDotTotal`` and connected tank flow reflect the instantaneous thrust
  factor at that time. The completed step gains no impulse or fuel
  consumption from this nozzle. Schedule the tank after the thruster set
  to include a pose supplied later in the same tick in ``fuelTankOutMsg``.
- **Skipped or mismatched sample.** The thruster holds the last relative
  transform. A fixed mount 2 m from the hub retains that lever arm as the
  spacecraft travels.
- **Late sample.** A pose written after the thruster runs, or a motion command
  received after the platform runs, can still set the geometry at the start
  of the next interval. The earlier telemetry sample retains its original geometry.

Initialization and Reset
~~~~~~~~~~~~~~~~~~~~~~~~

Add all nozzles before ``InitializeSimulation()``. Each ``addThruster()`` appends
a zero to ``kappaInit``. If you replace the vector, supply one finite value in
``[0, 1]`` per nozzle, including zeros for inactive nozzles. Invalid dimensions
or values raise ``BasiliskError``.

- **State registration** validates ``kappaInit``, allocates command storage
  and initializes the thrust factors from the vector. It fixes
  the nozzle count. Subsequent calls to ``addThruster()`` raise ``BasiliskError``.
  Each spacecraft reset discards cached external mount geometry and
  invalidates the previous output from each external nozzle. Existing
  subscribers remain connected and report ``isWritten() == False`` until
  the first matching pose. Hub-mounted nozzles remain available immediately.
- **Initial flow.** Supply the external pose at the exact reset time
  before initialization if the initial thrust factor is nonzero.
  When the inertial origin is available, the spacecraft includes this
  nozzle's flow in the initial tank mass rate before converting the
  specified center-of-mass velocity to the hub velocity. This matters
  when the tank is offset from the center of mass. A future-dated pose
  cannot enable flow at reset.
- **Actuator reset.** Resetting just the thruster task cancels remaining
  on-time at the reset tick and clears the firing counters. The registered
  factors continue to decay. When the spacecraft runs more slowly than
  the actuator, it still integrates the earlier part of the firing. For
  example, a 20 ms pulse starting at 20 ms still delivers its impulse
  when the actuator resets at 60 ms and the spacecraft next runs at
  100 ms. A new command stamped at 60 ms can start another firing.
  Older messages are ignored. Calling ``Reset()`` before registration
  does not freeze the count.
- **Changing the count** requires a new effector and simulation. Changing the
  length of ``thrusterData`` after registration raises an error on reset,
  command processing, publication or dynamics access, even for an unscheduled
  effector.

A linked ``cmdsInMsg`` supports at most `MAX_EFF_CNT
<https://github.com/AVSLab/basilisk/blob/develop/src/architecture/utilities/macroDefinitions.h>`__
nozzles. Registration, reset and command reading enforce this limit, including
for inputs connected after initialization. An unlinked input supplies zero
commands without indexing the payload, so larger sets are supported. Direct
calls to ``ConfigureThrustRequests()`` accept a partial ``NewThrustCmds`` vector
up to the nozzle count.
