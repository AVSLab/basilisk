
Executive Summary
-----------------

Each nozzle has a thrust factor that rises toward 1 when commanded on and
decays toward 0 after shutdown. The spacecraft integrates these factors
alongside its motion, so the model supports variable-step integrators.
For prescribed ramps with a fixed-step integrator, use :ref:`thrusterDynamicEffector`.

Message Connection Descriptions
-------------------------------

.. bsk-module-io:: thrusterStateEffector
    :caption: Module I/O Messages

    input cmdsInMsg THRArrayOnTimeCmdMsgPayload
        Optional on-time requests [s] in nozzle order. An unlinked input supplies zero commands.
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

During startup and shutdown the applied force and torque are held between
spacecraft updates while the thrust factor evolves. Choose a dynamics task
period short compared with the time constant. Reduce the period until the
delivered impulse and propellant use converge. Tightening the integrator
tolerances alone can still leave a large impulse error.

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
The factory attaches the thruster set to the spacecraft. Schedule the set
after the spacecraft so it can read commands and publish the current load.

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

- ``thrustFactor`` is the integrated :math:`\kappa_i` at the accepted time.
  An integrator's last intermediate evaluation can have a different value.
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

The scheduled effector reads ``cmdsInMsg`` and ignores repeated write times.
For an accepted on-time request, the end time is the message write time
plus the requested duration. Schedule the publisher before the thruster set
so it reads each new command on the tick when it is written. In Python,
``write(command)`` defaults to time zero. For later firings between simulation
runs, use ``commandMsg.write(command, scSim.TotalSim.CurrentNanos)``.

The spacecraft integrates the thrust factor while holding the nozzle load
in hub axes over the integration interval. Both the spacecraft and the
scheduled thruster set can publish the nozzle message. Each write uses the
accepted spacecraft time and recomputes the instantaneous load from the
accepted factor and available mount pose. With ``updateOnly = False``, the
dynamics also include expelled-momentum terms that the nozzle message omits.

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
  and initializes the integrated thrust factors from the vector. It fixes
  the nozzle count. Subsequent calls to ``addThruster()`` raise ``BasiliskError``.
- **Reset** validates the configuration again and zeros command storage
  and total mass flow. It leaves the integrated factors unchanged. Calling
  ``Reset()`` before registration does not freeze the count.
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
