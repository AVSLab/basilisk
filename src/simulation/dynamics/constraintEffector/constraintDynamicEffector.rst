
Executive Summary
-----------------

The constraint effector class is used to define a physical connection between two separate
spacecraft. This class takes in the connection location on each spacecraft in their respective
body frames as well as a relative vector between these two connection points. It also takes in
two gain tuning parameters to tailor the stiffness and damping of the connection between the
two spacecraft.

The constraint effector class is an instantiation of the dynamic effector abstract class. The
included test is validating the interaction between two spacecraft rigid body hubs that are
attached through a constraint effector. In this case, two identical spacecraft are connected
by a 0.1 meter long arm which is enforced with high stiffness and damping to be virtually rigid.

Message Connection Descriptions
-------------------------------
The following table lists the module input and output messages. The module message connections are set by the
user from Python. The message type links to the corresponding message structure definition, while the description
explains how the message is used.

.. bsk-module-io:: constraintDynamicEffector
    :caption: Module I/O Messages

    input effectorStatusInMsg DeviceStatusMsgPayload
        (Optional) Device status input; a zero status disables the constraint force and torque but not the reported violation. The effector is active when this message is not linked.
    output constraintElements ConstDynEffectorMsgPayload
        Constraint force, torque, violation, and filtered force and torque magnitude output message.

Detailed Module Description
---------------------------

A constraint effector is a combination of two separate 3-degree-of-freedom holonomic constraints: a
direction constraint which enforces the position of the connection point on each spacecraft
relative to the other, and an attitude constraint which enforces the attitude of each spacecraft
relative to the other. The constraint effector works by correcting violations of these constraints
as well as their derivatives.

Mathematical Modeling
^^^^^^^^^^^^^^^^^^^^^
See the following conference paper for a detailed description of the mathematical model.

.. note::

    J. Vaz Carneiro, A. Morell and H. Schaub, `"Post-Docking Complex
    Spacecraft Dynamics Using Baumgarte Stabilization" <https://hanspeterschaub.info/Papers/VazCarneiro2023b.pdf>`_,
    AAS/AIAA Astrodynamics Specialist Conference, Big Sky, Montana, Aug. 13-17, 2023

User Guide
----------
This section outlines the steps needed to setup a Constraint Dynamic Effector in Python using Basilisk.

#. Import the constraintDynamicEffector class::

    from Basilisk.simulation import constraintDynamicEffector

#. Create an instantiation of a holonomic constraint::

    constraintEffector = constraintDynamicEffector.ConstraintDynamicEffector()

#. Define all physical parameters for the constraint::

    constraintEffector.setR_P1B1_B1(r_P1B1_B1)
    constraintEffector.setR_P2B2_B2(r_P2B2_B2)
    constraintEffector.setR_P2P1_B1Init(r_P2P1_B1Init)

#. Define the stiffness and damping of the connection. See the recommended starting gains here::

    constraintEffector.setAlpha(1E2)
    constraintEffector.setBeta(1e3)

#. (Optional) Define exact gains for the direction and attitude constraints separately. These explicit gains are preserved during attachment initialization and reset; gains without an explicit override are derived from alpha and beta::

    constraintEffector.setK_d(alpha**2)
    constraintEffector.setC_d(2*beta)
    constraintEffector.setK_a(alpha**2)
    constraintEffector.setC_a(2*beta)

#. Add the effector to both spacecraft::

    scObject1.addDynamicEffector(constraintEffector)
    scObject2.addDynamicEffector(constraintEffector)

   See :ref:`spacecraft` documentation on how to set up a spacecraft object.

#. If the constraint effector runs before the spacecraft, its telemetry lags by one dynamics step.
   To publish ``constraintElements`` for the current tick, schedule the effector after both
   spacecraft on the same dynamics task::

        Sim.AddModelToTask(TaskName, scObject1)
        Sim.AddModelToTask(TaskName, scObject2)
        Sim.AddModelToTask(TaskName, constraintEffector)

   .. important::

      The order in which the spacecraft are solved in the task **MUST** compute
      spacecraft 1 first and spacecraft 2 second. Regardless of what your spacecraft objects are
      named, the spacecraft considered "1" and "2" are dictated when setting ``R_P1B1_B1``, ``R_P2B2_B2``,
      and ``R_P2P1_B1Init`` where spacecraft 1 hosts connection point P1 and parent frame B1, and
      spacecraft 2 hosts connection point P2 and parent frame B2.

      When using the :ref:`SimulationBaseClass` ``AddModelToTask()`` model priority to set the order of execution, ensure that spacecraft 1 is
      set to be solved before spacecraft 2. Note that model priority execution is from highest
      value to lowest value, with the default being -1 when unspecified. When using the model
      priority, the setup could look like::

         Sim.AddModelToTask(TaskName, scObject2, ModelPriority=5) # spacecraft 2 solved second
         Sim.AddModelToTask(TaskName, scObject1, ModelPriority=10) # spacecraft 1 solved first
         Sim.AddModelToTask(TaskName, constraintEffector, ModelPriority=0) # publish after both spacecraft

      When not setting any model priority, and therefore letting all models default to a -1
      model priority, models of the same priority are computed in the order that they are added.
      So if not setting a model priority, the setup MUST look like::

         Sim.AddModelToTask(TaskName, scObject1) # spacecraft 1 solved first
         Sim.AddModelToTask(TaskName, scObject2) # spacecraft 2 solved second
         Sim.AddModelToTask(TaskName, constraintEffector) # publish after both spacecraft

#. Ensure that the dynamics integration is synced between the connected spacecraft. For best results use a variable timestep integrator::

    integratorObject1 = svIntegrators.svIntegratorRKF45(scObject1)
    scObject1.setIntegrator(integratorObject1)
    scObject1.syncDynamicsIntegration(scObject2)

#. (Optional) Retrieve the constraint effector's physical parameters, gain tuning parameters, or exact gains for the direction and attitude constraints::

    constraintEffector.getR_P1B1_B1(r_P1B1_B1)
    constraintEffector.getR_P2B2_B2(r_P2B2_B2)
    constraintEffector.getR_P2P1_B1Init(r_P2P1_B1Init)
    constraintEffector.getAlpha(1E2)
    constraintEffector.getBeta(1e3)
    constraintEffector.getK_d(alpha**2)
    constraintEffector.getC_d(2*beta)
    constraintEffector.getK_a(alpha**2)
    constraintEffector.getC_a(2*beta)

#. (Optional) Define a input device status message.(1 means constraintEffector is connected.0 means constraintEffector is disconnected). If not set, it defaults to being connected::

    effectorStatusMsgPayload = messaging.DeviceStatusMsgPayload()
    effectorStatusMsgPayload.deviceStatus = 1
    effectorStatusMsg = messaging.DeviceStatusMsg().write(effectorStatusMsgPayload)
    constraintEffector.effectorStatusInMsg.subscribeTo(effectorStatusMsg)

#. To filter the constraint force and torque magnitudes, specify the positive cutoff frequency
   ``wc`` in rad/s and the damping coefficient ``k`` in 1/s. Set the sampling interval ``h`` to the
   spacecraft dynamics task period in seconds. The filter advances once per accepted spacecraft
   timestamp, including when the integrator takes multiple internal steps::

    constraintEffector.setFilter_Data(wc, h, k)

#. The constraintEffector output message records the raw and filtered constraint forces and torques acting on the two spacecraft using the variable ``constraintElements``.

Gain Units
----------
The direction gains multiply position error and its rate to produce force. The attitude gains
multiply the dimensionless MRP error and its rate to produce torque. Their SI units are:

.. list-table:: Constraint gain units
    :header-rows: 1

    * - Gain
      - Units
    * - ``k_d``
      - N/m
    * - ``c_d``
      - N s/m
    * - ``k_a``
      - N m
    * - ``c_a``
      - N m s

``alpha`` and ``beta`` are dimensionless numerical tuning parameters. Squaring ``alpha`` or
doubling ``beta`` supplies the numerical value of each derived gain in its respective SI units.
For example, ``alpha = 3`` gives ``k_d = 9`` N/m and ``k_a = 9`` N m, while ``beta = 2`` gives
``c_d = 4`` N s/m and ``c_a = 4`` N m s. Use the individual gain setters to choose the direction
and attitude stiffness or damping independently.


Initialization and Reset
------------------------
The effector can be attached to spacecraft hubs or to state-effector branches. Both attachment paths
require positive ``alpha`` and ``beta`` tuning parameters when no individual gain has been explicitly set.
Each gain without an explicit override is derived as ``k_d = k_a = alpha**2`` or ``c_d = c_a = 2*beta``.
This setup occurs while the parent states or properties are linked, so it does not depend on separately
scheduling the effector.

For endpoints on different synchronized spacecraft, each vehicle receives the force and torque
for its own endpoint, including when a delayed gravity input defers the other vehicle's initial derivatives.
For two hubs with the same integration-origin position and velocity, the constraint subtracts
their integrated states directly. A distant central body's inertial position therefore does
not reduce the precision of the hub separation.
For distinct origins or articulated endpoints, the separation is limited by the precision of
the inertial parent positions and velocities. In both cases the constraint adds the attachment
offsets after subtracting the parent states.
Time-zero reference updates and subsequent integrator stages refresh both endpoints before evaluating either load.
While either central-body ephemeris is unwritten, the constraint applies zero load and defers its output
message. Once both origins are known, the next dynamics evaluation uses both updated endpoints.
The output uses the two accepted poses and their common spacecraft timestamp. If a load changes at that
same tick, its filtered magnitude is recomputed using the preceding samples. The filter history advances
once per accepted timestamp.
When scheduling the constraint for telemetry or status commands, use the spacecraft module's rate.
Between accepted dynamics steps, its output retains the force, torques, violation, filtered values,
and timestamp. A status command takes effect at the next dynamics evaluation.
``Fc_N`` reports the force on the second attachment in inertial frame components, regardless of which
parent the integrator evaluates last. The first attachment receives the equal and opposite force.
The torques ``L1_B1`` and ``L2_B2`` are expressed in their respective endpoint frames.

The effector records which individual gain setters have been called. Changing ``alpha`` or ``beta``
and then calling ``Reset()`` refreshes every derived gain while preserving explicit overrides, even
when an override equals a previously derived value. Individual gain setters take effect immediately;
tuning-parameter setters affect the derived gains at the next reset or attachment initialization.
Repeated resets with unchanged inputs produce the same gains.

All gain and tuning-parameter setters require finite, strictly positive values and reject invalid
inputs without replacing the prior value or changing whether a gain is explicit. Derived gains must
also remain finite; overflow raises ``BasiliskError`` before any derived gain is replaced. Existing
partial explicit configurations remain supported: unset tuning parameters retain their zero defaults,
which can leave the corresponding unspecified gains at zero.

Constraint force and torque evaluation is driven by the parent dynamics.  Add the effector to a task to process
its optional status input and to update its filtered-force and filtered-torque output message.

When the effector is scheduled, its ``Reset()`` repeats the gain validation and derivation.
It does not clear the constraint filter history or change the parent attachments.

Attaching to a State Effector
-----------------------------
This effector supports the branching described in :ref:`bskPrinciples-11`. A constraint needs two
endpoints, and either or both of them may be a state effector rather than a hub::

    stateEff.addDynamicEffector(constraintEffector, segment)
    scObject2.addDynamicEffector(constraintEffector)

The endpoint added first becomes body 1 of the constraint and the one added second becomes body 2,
so ``r_P1B1_B1`` and ``r_P2B2_B2`` are each measured in the frame their own endpoint belongs to, the
parent segment's frame for a state effector and the hub body frame for a spacecraft. This also
applies when a hub and its own articulated branch form the two endpoints. Adding two
state effectors connects two appendages directly, with no hub as an endpoint. The ``segment``
argument is omitted for a parent with a single degree of freedom.

Both the parent and the child are still added to the task in the usual way, the same as when the
child is attached to the hub.

Custom C++ parents that support dynamic effectors assign the parent property names and then store
the pointer returned by ``forAttachment(false)`` for linking and force evaluation.
