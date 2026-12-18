
Executive Summary
-----------------

The spacecraft integrates the translation and rotation of a rigid hub and
its attached devices. A :ref:`stateEffector` such as a :ref:`reactionWheelStateEffector`
adds states that evolve with the hub. A :ref:`dynamicEffector` such as a
:ref:`thrusterDynamicEffector` supplies forces and torques. For simple orbit
propagation, the spacecraft can also integrate translation alone.

See the
:download:`PDF Description </../../src/simulation/dynamics/spacecraft/_Documentation/Spacecraft/Basilisk-SPACECRAFT-20170808.pdf>`
for the equations and validation tests, and
`Dr. Cody Allard's dissertation <http://hanspeterschaub.info/Papers/grads/CodyAllard.pdf>`__
for the coupled dynamics formulation.


Message Connection Descriptions
-------------------------------
.. bsk-module-io:: spacecraft
    :caption: Module I/O Messages

    output scStateOutMsg SCStatesMsgPayload
        Inertial state of the hub and spacecraft center of mass.
    output scMassOutMsg SCMassPropsMsgPayload
        Spacecraft mass, center of mass offset and inertia about the hub origin.
    input attRefInMsg AttRefMsgPayload
        (Optional) Prescribed hub attitude and angular velocity.
    input transRefInMsg TransRefMsgPayload
        (Optional) Hub position and velocity relative to the integration origin, in inertial axes.

User Guide
----------

Setting Up the Hub
~~~~~~~~~~~~~~~~~~

The hub origin :math:`B`, the hub center of mass :math:`B_c` and the center of mass
of the entire spacecraft :math:`C` can be different points. Set the hub inertia
about :math:`B_c` and specify the initial position and velocity of :math:`C`.
The hub starts at rest with its body axes aligned with the inertial axes.

.. code-block:: python

    from Basilisk.simulation import spacecraft
    from Basilisk.utilities import SimulationBaseClass, macros

    scSim = SimulationBaseClass.SimBaseClass()
    period = 0.01  # [s]
    process = scSim.CreateNewProcess("process")
    process.addTask(scSim.CreateNewTask("dynamics", macros.sec2nano(period)))
    scObject = spacecraft.Spacecraft()
    scObject.hub.mHub = 100.0  # [kg]
    scObject.hub.IHubPntBc_B = [[80.0, 0.0, 0.0],  # [kg m^2]
                                [0.0, 60.0, 0.0],
                                [0.0, 0.0, 50.0]]
    scObject.hub.r_BcB_B = [0.1, 0.0, 0.0]  # [m]
    scObject.hub.r_CN_NInit = [7000000.0, 0.0, 0.0]  # [m]
    scObject.hub.v_CN_NInit = [0.0, 0.0, 0.0]  # [m/s]
    scSim.AddModelToTask("dynamics", scObject, 3)

    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(0)  # [ns] inspect the initial state
    scSim.ExecuteSimulation()
    state = scObject.scStateOutMsg.read()
    print(state.r_BN_N[0], state.r_CN_N[0])  # [m] hub origin and center of mass

With no other bodies attached, the hub origin starts at X = 6,999,999.9 m and
the center of mass at X = 7,000,000 m. The positive offset places the center
of mass 0.1 m ahead of the hub origin.

Prescribing Hub Motion
~~~~~~~~~~~~~~~~~~~~~~

To prescribe hub motion, connect either or both optional references before
initialization using ``scObject.attRefInMsg.subscribeTo(attitudeMsg)`` and
``scObject.transRefInMsg.subscribeTo(translationMsg)``.
The attitude reference gives the hub attitude in ``sigma_RN`` and its angular
velocity in inertial axes in ``omega_RN_N``. At reset, the spacecraft applies
any written ``attRefInMsg`` and initial
:ref:`prescribed-motion commands <prescribedMotionStateEffector>` before converting
the center-of-mass state to the hub state. A written ``transRefInMsg`` specifies
point :math:`B` directly and takes precedence over that conversion. Until a reference
is written, the spacecraft keeps the corresponding configured or integrated state.

With a central gravity body, express both the initial state of :math:`C` and
the ``transRefInMsg`` fields ``r_RN_N`` and ``v_RN_N`` for :math:`B` **relative to
the central body**, in inertial axes. The spacecraft adds the central body's
position and velocity when publishing ``scStateOutMsg``. For example, if the
body moves at 100 m/s along +Y and the reference specifies 7,300 m/s along
+Y, the published hub velocity is 7,400 m/s along +Y.

.. _spacecraft-initial-mount-flow:

Initial Flow from an Offset Tank
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

As an offset tank drains, the center of mass :math:`C` moves relative to
the hub origin :math:`B`. If a nozzle is already firing at reset, supply
its mount pose with the reset timestamp before the first step advances
time. An attached :ref:`prescribedMotionStateEffector` can publish this
pose during spacecraft initialization.

When the first matching pose enables flow at the reset epoch, the spacecraft
adjusts the hub velocity to preserve ``hub.v_CN_NInit`` without accumulating
delta-v. The correction includes the share of the nozzle flow drawn from
slosh particles. An independent change in the tank leak rate at the same
tick still changes the motion of :math:`C` relative to :math:`B`.
A written ``transRefInMsg`` still sets the velocity of :math:`B`
directly. If the first match occurs after time advances, the new flow
changes the velocity of :math:`C` relative to :math:`B` without changing the
hub velocity or consuming propellant for the elapsed interval.

Configuration Parameters
~~~~~~~~~~~~~~~~~~~~~~~~

Set the mass, inertia, offset and initial states on ``scObject.hub``.
For translation alone, set ``scObject.pointMassTranslationalOnly = True`` and
use a zero hub offset. This mode requires positive hub mass and supports dynamic
effectors that apply forces. It excludes state effectors and attitude references.

.. list-table:: Spacecraft Parameters
    :widths: 25 20 55
    :header-rows: 1

    * - Variable
      - Type
      - Description
    * - ``r_CN_NInit``
      - double[3]
      - Initial position of :math:`C` in inertial axes [m]
    * - ``v_CN_NInit``
      - double[3]
      - Initial velocity of :math:`C` in inertial axes [m/s]
    * - ``sigma_BNInit``
      - double[3]
      - Initial hub attitude relative to the inertial frame, expressed as MRPs
    * - ``omega_BN_BInit``
      - double[3]
      - Initial hub angular velocity relative to the inertial frame, in body axes [rad/s]
    * - ``mHub``
      - double
      - Hub mass [kg]
    * - ``IHubPntBc_B``
      - double[3][3]
      - Hub inertia about :math:`B_c` in body axes [kg m²]
    * - ``r_BcB_B``
      - double[3]
      - Vector from :math:`B` to :math:`B_c` in body axes [m]
    * - ``pointMassTranslationalOnly``
      - bool
      - Spacecraft flag for translation-only propagation

.. _spacecraft-ephemeris-timing:

Integration Time and Output Time
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

During one spacecraft update, an integrator can evaluate the equations of motion
several times, even out of chronological order. For example, in the first 1 s
step from time zero, SOSRI evaluates gravity at about −0.042 s. Gravity uses the
planet positions and orientations at that stage time. When the step succeeds,
the spacecraft publishes the state at 1 s. This is the **accepted time**.

Initializing Planet Ephemerides
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Write every linked planet ephemeris before the first step that advances time.
Scheduling the ephemeris publisher before the spacecraft lets both run at time
zero. If a sample is missing at reset, the spacecraft defers its initial
derivatives. A zero-duration update applies written hub references and refreshes
the derivatives once all samples are available, including replacements with the
same timestamp.

- While the central body's position is unknown, the spacecraft defers ``scStateOutMsg``
  and articulated inertial states. You can still read ``scMassOutMsg`` and relative
  joint states.
- If only a perturbing body's sample is missing, the spacecraft can publish its
  inertial state. Advancing time with any required sample missing raises ``BasiliskError``.

Scheduling Synchronized Spacecraft and Effectors
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For coupled spacecraft, call ``primary.syncDynamicsIntegration(secondary)``.
The primary advances both spacecraft. If the secondary runs between primary
steps, it republishes its last accepted state and mass properties with their
original timestamp, even if a shared gravity body has since been updated.

Schedule articulated effectors at the parent spacecraft's rate. Their inertial
outputs follow the accepted pose and timestamp, including prescribed motion.
For a :ref:`constraintDynamicEffector`, run both spacecraft before the effector
so its output reflects both accepted endpoints. The synchronized group refreshes
both endpoints before evaluating initial loads and at each integration stage.

Advanced Usage and Implementation Details
-----------------------------------------

Hub Dynamics and Validation
~~~~~~~~~~~~~~~~~~~~~~~~~~~

The spacecraft implements :ref:`dynamicObject`. In six-degree-of-freedom mode,
a hub with no state effectors and zero center-of-mass offset uses the rigid-body
equations directly, including gravity and dynamic-effector loads. Adding a state
effector or offsetting :math:`B` from :math:`B_c` invokes the general
backsubstitution formulation for coupled translation and rotation.

Before registering states, the spacecraft checks for finite initial states,
hub offset and inertia entries, and a finite positive mass. Invalid settings
raise ``BasiliskError``. Six-degree-of-freedom dynamics require a valid inertia
tensor. Translation-only mode accepts a zero or singular inertia tensor and
still publishes it in ``scMassOutMsg``. Every component of ``r_BcB_B`` must then
be exactly zero. Dynamic effectors see the fixed initial attitude and angular
rate from ``sigma_BNInit`` and ``omega_BN_BInit``. Only their forces contribute
to the motion.

Time and Loads at an Integration Stage
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Effectors can read two representations of the evaluation time from ``systemTime``.

- ``systemTime[1]`` holds signed stage time in seconds, including negative stages.
- ``systemTime[0]`` holds nanoseconds as a double. At reset and on zero-duration
  updates the source is the current integer scheduler tick. Fixed Runge–Kutta
  stages use the tick at or immediately before the stage when representable,
  including for custom coefficients. Otherwise the spacecraft rounds signed
  stage seconds to the nearest nanosecond.

At long mission times a double cannot distinguish adjacent nanoseconds.
Gravity uses the integer tick directly at reset, on zero-duration updates and
at fixed Runge–Kutta stages when available. It subtracts the ephemeris write
tick before converting the interval to seconds. Otherwise it uses signed
stage seconds. Output timestamps retain the accepted integer tick.

State-effector reaction loads start at zero until the spacecraft has evaluated
derivatives with a complete gravity sample. Hinge reactions use the accepted
hub angular velocity, including any attitude reference, and the hinge
acceleration from the last dynamics evaluation.

.. _spacecraft-energy-queries:

Computing Energy and Momentum
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

In six-degree-of-freedom mode the spacecraft computes energy and momentum after
applying prescribed motion. The orbital energy ``totOrbEnergy`` includes the
spacecraft mass times the specific gravitational potential. Both the spacecraft
state and the gravity field correspond to the accepted time.

A direct call to ``scObject.computeEnergyMomentum(time)`` recomputes these values
using the accepted configuration and rates, including any prescribed-motion
commands already read at that tick. The ``time`` argument in seconds is retained
for compatibility and ignored.

On a zero-duration update with a missing ephemeris, ``totOrbEnergy`` and
``orbPotentialEnergyContr`` are ``NaN``. An advance rejected for a missing ephemeris
leaves stored diagnostics intact. Direct queries raise ``BasiliskError`` when an ephemeris is
missing or ``pointMassTranslationalOnly`` is enabled.

In C++ subclasses, override ``runAcceptedStateCallbacks()`` for per-step
diagnostics. All members of a synchronized group publish their accepted
states before the first callback runs. An override of
``computeEnergyMomentum(double)`` runs only for direct calls.
