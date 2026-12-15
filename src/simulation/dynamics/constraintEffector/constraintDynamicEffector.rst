
Executive Summary
-----------------

The constraint effector applies forces and torques to maintain the separation
and relative attitude of two attached bodies. Each endpoint can be a spacecraft
hub or an articulated segment. Stiffness and damping gains control how the
connection responds to disturbances.

Message Connection Descriptions
-------------------------------

.. bsk-module-io:: constraintDynamicEffector
    :caption: Module I/O Messages

    input effectorStatusInMsg DeviceStatusMsgPayload
        Optional command to enable or disable the constraint. The effector is active by default.
    output constraintElements ConstDynEffectorMsgPayload
        Force on endpoint 2, both endpoint torques, position error and filtered load magnitudes.

Detailed Module Description
---------------------------

Two three-degree-of-freedom holonomic constraints govern the connection. The
direction constraint specifies the vector between the attachment points in the
first body's frame. The attitude constraint aligns the two body frames by
default. Use ``setSigma_B2B1Init()`` to specify a different relative attitude.
The restoring loads depend on both errors and their rates of change.

Mathematical Modeling
~~~~~~~~~~~~~~~~~~~~~
See the following conference paper for a detailed description of the mathematical model.

.. note::

    J. Vaz Carneiro, A. Morell and H. Schaub, `"Post-Docking Complex
    Spacecraft Dynamics Using Baumgarte Stabilization" <https://hanspeterschaub.info/Papers/VazCarneiro2023b.pdf>`_,
    AAS/AIAA Astrodynamics Specialist Conference, Big Sky, Montana, Aug. 13-17, 2023

User Guide
----------

Use one constraint effector for both endpoints. Their attachment order determines
the geometry and the sign of the reported force. The integrator can evaluate
either spacecraft first.

Attachment Geometry and Force Convention
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Consider two aligned, stationary :ref:`spacecraft` with their hub origins 1.1 m
apart on the inertial X axis. Attach the constraint at each hub origin and
request a separation of 1 m along the first hub's X axis.

.. code-block:: python

    from Basilisk.simulation import constraintDynamicEffector, spacecraft, svIntegrators
    from Basilisk.utilities import SimulationBaseClass, macros

    scObject1 = spacecraft.Spacecraft()
    scObject2 = spacecraft.Spacecraft()
    scObject1.hub.mHub = scObject2.hub.mHub = 10.0  # [kg]
    scObject2.hub.r_CN_NInit = [1.1, 0.0, 0.0]  # [m]

    constraint = constraintDynamicEffector.ConstraintDynamicEffector()
    constraint.setR_P1B1_B1([0.0, 0.0, 0.0])  # [m] from B1 to P1 in B1
    constraint.setR_P2B2_B2([0.0, 0.0, 0.0])  # [m] from B2 to P2 in B2
    constraint.setR_P2P1_B1Init([1.0, 0.0, 0.0])  # [m] desired P1 to P2 in B1
    scObject1.addDynamicEffector(constraint)  # endpoint 1
    scObject2.addDynamicEffector(constraint)  # endpoint 2

The position error ``psi_N`` is the actual separation vector minus the desired
one, expressed in inertial axes. Here the connection is stretched by 0.1 m.
The restoring force pulls endpoint 2 toward endpoint 1, so the X component of
``Fc_N`` in the ``constraintElements`` message is **negative**. Endpoint 1 receives
the opposite force. The torques ``L1_B1`` and ``L2_B2`` use their respective
endpoint frames.

Initialization and Gain Selection
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Set the dimensionless tuning parameters ``alpha`` and ``beta`` before initialization.
The effector squares ``alpha`` to obtain the numerical stiffness gains and doubles
``beta`` to obtain the damping gains. Synchronize the spacecraft so both endpoints
advance through the same integration stages.

.. code-block:: python

    alpha = 10.0  # [-]
    beta = 2.0  # [-]
    constraint.setAlpha(alpha)
    constraint.setBeta(beta)
    scObject1.setIntegrator(svIntegrators.svIntegratorRKF45(scObject1))
    scObject1.syncDynamicsIntegration(scObject2)

Scheduling and Output Filtering
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The parents evaluate the constraint loads during integration. Schedule the effector
at the spacecraft rate **after both spacecraft** to read status commands and
publish ``constraintElements``. Schedule recorders last. Higher task priorities
run first.

The optional low-pass filter acts on the reported force and torque magnitudes.
Set ``h`` to the dynamics task period in seconds, since the filter samples once
per accepted spacecraft timestamp, even when RKF45 takes internal steps.

.. code-block:: python

    scSim = SimulationBaseClass.SimBaseClass()
    h = 0.01  # [s]
    task = "dynamics"
    scSim.CreateNewProcess("process").addTask(scSim.CreateNewTask(task, macros.sec2nano(h)))
    wc = 1.0  # [rad/s] positive cutoff frequency
    k = 0.7  # [1/s] damping coefficient
    constraint.setFilter_Data(wc, h, k)
    scSim.AddModelToTask(task, scObject1, 3)
    scSim.AddModelToTask(task, scObject2, 2)
    scSim.AddModelToTask(task, constraint, 1)
    loads = constraint.constraintElements.recorder()
    scSim.AddModelToTask(task, loads, 0)

    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(0)  # [ns] inspect the initial load
    scSim.ExecuteSimulation()
    print(loads.Fc_N[0])  # [N] force on endpoint 2

At rest the damping term is zero. Multiplying the 0.1 m stretch by 100 N/m
gives the 10 N restoring force. Expect ``[-10, 0, 0]`` N on endpoint 2.
Compare the raw vector ``Fc_N`` with the filtered
magnitude ``Fc_mag_filtered``. The torque magnitudes are ``L1_mag_filtered``
and ``L2_mag_filtered``. The filter starts with zero history, so the first
filtered magnitude is much smaller than 10 N. Filtering leaves the applied
loads unchanged.

Starting with the Constraint Disabled
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The constraint is active by default. In the task order above, both spacecraft
evaluate the initial load before the constraint reads its first status message.
A prewritten disable command alone therefore leaves the initial 10 N sample
in the filter history.

To start with zero load, insert this block before ``scSim.InitializeSimulation()``
in the example. Set the initial status and the first command to the same value.

.. code-block:: python

    from Basilisk.architecture import messaging

    status = messaging.DeviceStatusMsgPayload()
    status.deviceStatus = 0
    constraint.effectorStatus = status.deviceStatus
    statusMsg = messaging.DeviceStatusMsg().write(status)
    constraint.effectorStatusInMsg.subscribeTo(statusMsg)

Now the initial ``Fc_N`` is zero and ``psi_N`` still reports the 0.1 m stretch.
Subsequent commands take effect at the next dynamics evaluation after the
effector reads them. Use 1 to enable the constraint and 0 to disable it.
An unlinked input restores the active status when the effector runs.

See :ref:`scenarioConstrainedDynamics` for an example with two moving spacecraft.

Attaching to a State Effector
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Either endpoint can be an articulated segment. To attach endpoint 1 to the
inner segment of a two-axis spinning body, replace the two ``addDynamicEffector``
calls in the original example with this block. Keep the gains, synchronization
and task schedule unchanged.

.. code-block:: python

    from Basilisk.simulation import spinningBodyTwoDOFStateEffector

    stateEff = spinningBodyTwoDOFStateEffector.SpinningBodyTwoDOFStateEffector()
    stateEff.s2Hat_S2 = [0.0, 1.0, 0.0]  # [-] second spin axis
    scObject1.addStateEffector(stateEff)
    stateEff.addDynamicEffector(constraint, 1)  # inner segment is 1, outer is 2
    scObject2.addDynamicEffector(constraint)

Measure each connection offset in its own segment or hub frame. Specify the
desired separation in the first endpoint's frame. Omit the segment argument
for a single-degree-of-freedom parent. To read motor or lock commands, also
schedule the spinning body at the spacecraft rate. You can connect a hub
to its own branch or two branches directly. See :ref:`bskPrinciples-11` for
the attachment and scheduling conventions.

Advanced Usage and Implementation Details
-----------------------------------------

Gain Derivation and Overrides
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Use ``getAlpha()`` and ``getBeta()`` to inspect the tuning parameters.
The following table shows how the example's parameters set the numerical
values of all four gains in SI units.

.. list-table:: Gains for the example
    :header-rows: 1

    * - Gain
      - Multiplies
      - Default calculation
      - Example value
    * - ``k_d``
      - Position error
      - ``alpha**2``
      - 100 N/m
    * - ``c_d``
      - Rate of position error
      - ``2 * beta``
      - 4 N s/m
    * - ``k_a``
      - Attitude error (MRPs)
      - ``alpha**2``
      - 100 N m
    * - ``c_a``
      - Rate of MRP error
      - ``2 * beta``
      - 4 N m s

To tune individual gains, call ``setK_d``, ``setC_d``, ``setK_a`` or ``setC_a``.
For example, setting ``constraint.setC_a(8.0)`` doubles the attitude damping to 8 N m s
without changing the direction damping. Use the corresponding getters, such as
``constraint.getK_d()``, to inspect the gains after initialization.

Individual gain setters take effect immediately. Changes to ``alpha`` and
``beta`` take effect when the effector links to its parents or on the next
``Reset()``. Linking initializes the gains even if the effector has no task.
Reset preserves explicit overrides, including values equal to the old derived
gains, as well as the attachments and filter history.

All setters for gains and tuning parameters require finite, positive values. Invalid
inputs raise ``BasiliskError`` and leave the previous settings intact. Overflow
during derivation raises the same error and leaves all gains unchanged.
Both tuning parameters are required if you have set no individual gains.
With partial overrides, an omitted tuning parameter defaults to zero and
can leave other gains at zero. Set both parameters unless you intend to
specify every gain independently.

Endpoint Frames and Attachment Order
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For hubs sharing the same integration-origin position and velocity, the effector
subtracts the integrated hub states directly. This preserves small separations
far from the inertial origin. For different origins or articulated endpoints,
precision depends on the inertial parent states. In both cases the effector adds
the local attachment offsets after subtracting the parent states.

Each attachment receives its own endpoint object. Attachment order fixes
the endpoint number, so reversing the order of dynamics evaluations leaves
the force convention unchanged. Inspect the configured offsets with
``getR_P1B1_B1()`` and ``getR_P2B2_B2()``, and the requested separation with
``getR_P2P1_B1Init()``.

Custom C++ parents that support dynamic effectors assign the parent property names
and store the pointer returned by ``forAttachment(false)`` for linking and force
evaluation.

Sampling Loads and Filter History
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The spacecraft refresh both endpoints after applying time-zero references
and at each integration stage. If either central-body origin is unknown,
the constraint applies zero load. Publication waits for both origins and
a common accepted timestamp. The message uses
the status from the last dynamics evaluation, even when the scheduled
effector has just read a new command.

Without a call to ``setFilter_Data()`` the filtered fields stay zero. Once
configured, the second-order filter advances its history once per accepted
timestamp. A revised load at the same tick replaces the current sample.
Between accepted steps the output and timestamp stay unchanged. Disabling
the constraint zeros the raw loads, but earlier samples can still contribute
to the filtered magnitudes.
