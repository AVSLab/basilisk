
Executive Summary
-----------------
This state effector connects a component with prescribed motion to the spacecraft hub.
It extrapolates the component's relative position and angular velocity from the prescribed
rates and accelerations and integrates its relative attitude from the angular velocity.

The body frame for the prescribed body is designated by the frame :math:`\mathcal{P}`. The prescribed body is attached
to the hub through a hub-fixed mount interface described by the mount frame :math:`\mathcal{M}`. The prescribed body
hub-relative motion is profiled with respect to the mount frame :math:`\mathcal{M}`. The prescribed states are:
``r_PM_M``, ``rPrime_PM_M``, ``rPrimePrime_PM_M``, ``omega_PM_P``, ``omegaPrime_PM_P``, and ``sigma_PM``.

Translation and rotation can be configured independently. Without input messages the component
propagates from its configured initial state. With the default zero rates and accelerations it
remains fixed relative to the hub. One or more kinematic profilers can supply updated states
through the :ref:`PrescribedTranslationMsgPayload` and :ref:`PrescribedRotationMsgPayload` inputs.
See the example script :ref:`scenarioDeployingSolarArrays` for more information about how to set up hub-relative
multi-body prescribed motion using this state effector module and the associated kinematic profiler modules.


Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg variable name is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.


.. bsk-module-io:: prescribedMotionStateEffector
    :caption: Module I/O Messages

    input prescribedTranslationInMsg PrescribedTranslationMsgPayload
        Input message for the effector's translational prescribed states.
    input prescribedRotationInMsg PrescribedRotationMsgPayload
        Input message for the effector's rotational prescribed states.
    output prescribedTranslationOutMsg PrescribedTranslationMsgPayload
        Output message for the effector's translational prescribed states.
    output prescribedRotationOutMsg PrescribedRotationMsgPayload
        Output message for the effector's rotational prescribed states.
    output prescribedMotionConfigLogOutMsg SCStatesMsgPayload
        Output message containing the effector's inertial position and attitude states.


Initialization and Reset
------------------------
``setMass()`` requires a finite, non-negative mass. Invalid input raises ``BasiliskError``
before replacing the previous mass. Zero mass remains supported for a massless prescribed
reference frame.

Mass is also validated before state registration during spacecraft initialization and from
``Reset()``. Thus validation does not depend on adding the effector to a task. ``Reset()``
does not restore initial states or clear prescribed motion values, and it does not access
parent states. See :ref:`effectorInitialization`.

At spacecraft reset, each written command stamped at or before the reset tick supplies that
component's initial motion. Other components use their configured initial values. The spacecraft
uses this motion and the hub's initial attitude and angular rate (from ``attRefInMsg`` when written)
to convert its initial center-of-mass position and velocity to the hub state. A written
``transRefInMsg`` supplies the hub position and velocity directly.

The effector tracks the last applied timestamp separately for translation and rotation.
On either input, it ignores a command with the same timestamp as the last one applied,
even if the payload or message source changes. The effector extrapolates position and rates
from the corresponding write time using the commanded accelerations. Motion continues between
writes, so the publisher can run more slowly than the dynamics task.

In Python, ``write(payload)`` defaults to time zero. When updating a command between
``ExecuteSimulation()`` calls, stamp it with the current simulation time in nanoseconds,
as in :ref:`scenarioDeployingSolarArrays`::

    payload.r_PM_M = [4.0, 0.0, 0.0]  # [m]
    translationMsg.write(payload, scSim.TotalSim.CurrentNanos)

At the start of each integration interval, the spacecraft reads commands stamped at or before
the start tick. After accepting the step, it also reads commands through the end tick before
publishing telemetry. A command stamped at the end therefore sets the attitude (``sigma_PM``)
for the following interval. A command stamped between dynamics ticks takes effect at the first
eligible boundary at which it is available. Position and rates still use the message write time.
If the effector runs before the spacecraft reaches the task tick, its relative and inertial
messages retain their previous values and timestamps.


Module Overview
---------------

Module Basic Capability
^^^^^^^^^^^^^^^^^^^^^^^
The basic capability of this module is to connect a prescribed motion component to the spacecraft hub. An in-depth
discussion of the functionality of this module and the dynamics derivation required to simulate this type of component
motion is provided in the following journal paper

.. note::

    `"Spacecraft Backsubstitution Dynamics with General Multibody Prescribed Subcomponents" <https://www.researchgate.net/publication/392662137_Spacecraft_Backsubstitution_Dynamics_with_General_Multibody_Prescribed_Subcomponents>`_,
    Leah Kiner, Hanspeter Schaub, and Cody Allard
    Journal of Aerospace Information Systems 2025 22:8, 703-715

.. _prescribedMotionBranching:

Branching Capability
^^^^^^^^^^^^^^^^^^^^
An additional feature of this module is the ability to attach other state effectors to the prescribed motion component.
Doing so creates a chain, where the prescribed component is wedged between the hub and its attached state effector.
This capability enables select component branching relative to the spacecraft hub. A detailed discussion of this
capability is provided in the following conference paper

.. note::

    L. Kiner, and H. Schaub, `“Backsubstitution Method For Prescribed Motion Actuators With Attached Dynamic Sub-Components”  <https://www.researchgate.net/publication/394150919_Backsubstitution_Method_for_Prescribed_Motion_Actuators_with_Attached_Dynamic_Sub-Components>`_,
    AAS Astrodynamics Specialist Conference, Boston, Massachusetts, August 10–14, 2025

This branching capability supports :ref:`spinningBodyOneDOFStateEffector`,
:ref:`spinningBodyTwoDOFStateEffector`, :ref:`linearTranslationOneDOFStateEffector`, and
:ref:`linearSpringMassDamper`. See the User Guide section for attachment instructions. The scenario
scripts :ref:`scenarioPrescribedMotionWithRotationBranching`
and :ref:`scenarioPrescribedMotionWithTranslationBranching` are more complex examples demonstrating how to connect
multiple state effectors to the prescribed motion effector. Nested
variable-mass state effectors are not supported and must instead be attached
directly to :ref:`spacecraft`.


Module Testing
--------------
There are two unit test scripts for this module. The first tests the basic functionality of the module, while
the second test checks the branching capability of the module. Both tests are integrated tests with the
:ref:`prescribedRotation1DOF` and :ref:`prescribedLinearTranslation` profiler modules.

Basic Test
^^^^^^^^^^
The basic test script for this module profiles simultaneous translation and rotation for the prescribed body relative
to the hub using the :ref:`prescribedRotation1DOF` and :ref:`prescribedLinearTranslation` profiler modules. The initial
and reference attitude and displacement of the prescribed body relative to the hub are varied in the test. The test
checks that the quantities of spacecraft orbital angular momentum, rotational angular momentum, and orbital energy
are conserved for the duration of the simulation to verify the module dynamics.

Branching Test
^^^^^^^^^^^^^^
The branching test script for this module has four separate test functions. All tests configure an identical spacecraft
hub an actuating prescribed motion component. The first test connects a free :ref:`spinningBodyOneDOFStateEffector`
to the prescribed component. The second test connects a free :ref:`spinningBodyTwoDOFStateEffector` to the
prescribed component. The third test connects a free :ref:`linearTranslationOneDOFStateEffector` to the prescribed
component. The fourth test connects a free :ref:`linearSpringMassDamper` to the prescribed component.
All tests check that the quantities of spacecraft orbital energy, orbital angular momentum, rotational
angular momentum are conserved for the duration of the simulation. The spacecraft rotational energy is not checked
for conservation because the prescribed component does work.

User Guide
----------
This section outlines how to set up the prescribed motion module in python using Basilisk.

#. Import the prescribedMotionStateEffector class::

    from Basilisk.simulation import prescribedMotionStateEffector

#. Create the prescribed motion state effector::

    prescribed_body = prescribedMotionStateEffector.PrescribedMotionStateEffector()

#. Set the prescribed motion module parameters::

    prescribed_body.setMass(100.0)
    prescribed_body.setIPntPc_P([[50.0, 0.0, 0.0], [0.0, 50.0, 0.0], [0.0, 0.0, 50.0]])
    prescribed_body.setR_MB_B(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setR_PcP_P(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setR_PM_M(np.array([1.0, 0.0, 0.0]))
    prescribed_body.setRPrime_PM_M(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setRPrimePrime_PM_M(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setOmega_PM_P(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setOmegaPrime_PM_P(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setSigma_PM(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setSigma_MB(np.array([0.0, 0.0, 0.0]))
    prescribed_body.ModelTag = "prescribedBody"


#. Add the prescribed state effector to your spacecraft::

    scObject.addStateEffector(prescribed_body)

   See :ref:`spacecraft` documentation on how to set up a spacecraft object.

#. Both motion inputs are optional. Connect ``prescribedTranslationInMsg`` for a translation profile and
   ``prescribedRotationInMsg`` for a rotation profile. Each unconnected component propagates from its initial state.

#. Attaching the effector is sufficient for the spacecraft to read commands and publish its outputs.
   A command published after the spacecraft runs is available at the start of its next interval.
   To see the correction in effector telemetry on the publication tick as well, add the effector
   to the spacecraft task after the publisher and before the recorder::

    unitTestSim.AddModelToTask(unitTaskName, prescribed_body)

See the example script :ref:`scenarioDeployingSolarArrays` for more information about how to set up hub-relative
multi-body prescribed motion using this state effector module and the associated kinematic profiler modules.

If you'd like to connect a state effector to the prescribed state effector instead of the spacecraft hub,
the states of the attached effector must be written with respect to the prescribed body frame instead of the hub
body frame. After creating the attached state effector, make sure to connect it to the prescribed motion effector
rather than the hub::

    prescribed_body.addStateEffector(attached_state_effector)

See the example scripts :ref:`scenarioPrescribedMotionWithRotationBranching`
and :ref:`scenarioPrescribedMotionWithTranslationBranching` for more information about how to connect
multiple state effectors to the prescribed motion effector.
