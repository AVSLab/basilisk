Executive Summary
-----------------
This module maps a body-frame force and torque request to nonnegative thruster commands for on-pulsing.
It accounts for the spacecraft center of mass (CoM) and ignores axes with no control authority. A single
minimum-norm solve and a null-space correction determine the thrusts. The :ref:`thrForceMapping` module
also supports off-pulsing and an optional second allocation pass for torque control.

The commanded force and torque input messages are optional, and the associated vectors are zeroed if no
input message is connected.  This provides a general capability to map control torques, forces or torques and forces
onto a set of thrusters.


Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: forceTorqueThrForceMapping
    :caption: Module I/O Messages

    input cmdTorqueInMsg CmdTorqueBodyMsgPayload
        (optional) The name of the vehicle control torque (Lr) input message
    input cmdForceInMsg CmdForceBodyMsgPayload
        (optional) The name of the vehicle control force input message
    input thrConfigInMsg THRArrayConfigMsgPayload
        The name of the thruster cluster input message
    input vehConfigInMsg VehicleConfigMsgPayload
        The name of the vehicle config input message
    output thrForceCmdOutMsg THRArrayCmdForceMsgPayload
        The name of the output thruster force message

Detailed Module Description
---------------------------
Force and Torque Mapping
^^^^^^^^^^^^^^^^^^^^^^^^
The required force and torque are :math:`\mathbf{F}_{\mathrm{req}}` and
:math:`\boldsymbol{\tau}_{\mathrm{req}}`, respectively. The module stacks them in a single vector.

.. math::
    :label: eq:augmented_ft

    \begin{bmatrix}
    \boldsymbol{\tau}_{\mathrm{req}} \\
    \mathbf{F}_{\mathrm{req}}
    \end{bmatrix}

For thruster :math:`i`, :math:`\mathbf{r}_i` is its position in the body frame and
:math:`\hat{\mathbf{g}}_{t_i}` is the unit vector along its thrust direction. Its force is

.. math::
    :label: eq:force_direction

    \mathbf{F}_i = F_i\hat{\mathbf{g}}_{t_i}

The torque produced by each thruster about the body-fixed CoM is:

.. math::
    :label: eq:torques

    \boldsymbol{\tau}_i = ((\mathbf{r}_i - \mathbf{r}_{\text{COM}}) \times \hat{\mathbf{g}}_{t_i})F_i = \mathbf{d}_iF_i

The total force and torque on the spacecraft may be represented as:

.. math::
    :label: eq:sys_eqs

    \begin{bmatrix}
        \boldsymbol{\tau}_{\mathrm{req}} \\
        \mathbf{F}_{\mathrm{req}}
    \end{bmatrix} =
    \begin{bmatrix}
        \mathbf{d}_1 & \ldots & \mathbf{d}_N \\
        \hat{\mathbf{g}}_{t_1} & \ldots & \hat{\mathbf{g}}_{t_N}
    \end{bmatrix}
    \begin{bmatrix}
        F_1 \\
        \vdots \\
        F_N
    \end{bmatrix} = [D]\mathbf{F}

Before solving for the thruster forces, the module removes each zero row of :math:`[D]` and the matching
component of the stacked torque and force request. For example, if the thrusters can produce force only
along the body Y and Z axes, the module ignores the X force request and retains the Y and Z force requests.
Let :math:`[A]` and :math:`\mathbf{b}` denote the remaining rows and request components. The signed
minimum-norm solution is

.. math::
    :label: eq:soln

    \mathbf{F}_0 = [A]^+\mathbf{b}, \qquad
    [A]^+ = [A]^T\left([A][A]^T\right)^{-1}.

Nonnegative Thrust Commands
^^^^^^^^^^^^^^^^^^^^^^^^^^^
If :math:`\mathbf{F}_0` is nonnegative, the module needs no offset. Otherwise, adding the same
thrust to every jet can change the net force or torque. The module projects the vector of ones
onto the null space of :math:`[A]` using the inverse already computed for the signed solution.

.. math::

    \mathbf{z} = \mathbf{1} - [A]^+([A]\mathbf{1}), \qquad [A]\mathbf{z} = \mathbf{0}.

Nearly dependent rows can amplify roundoff when computing :math:`\mathbf{F}_0` or :math:`\mathbf{z}`.
If a row residual exceeds roundoff, the module uses the same inverse for one refinement step
:math:`\mathbf{x} \leftarrow \mathbf{x} + [A]^+(\mathbf{y} - [A]\mathbf{x})`.
Here :math:`\mathbf{y}=\mathbf{b}` for the signed thrusts and :math:`\mathbf{y}=\mathbf{0}` for the
null-space direction.

For each negative command, :math:`z_i` must be positive and large enough to avoid division by a
near-zero value. The smallest nonnegative shift along this direction that raises those commands
to zero or above is

.. math::
    :label: eq:F_min

    \alpha = \max_{i:\,F_{0,i}<0}\left(-\frac{F_{0,i}}{z_i}\right), \qquad
    \mathbf{F} = \mathbf{F}_0 + \alpha\mathbf{z}.

For a balanced layout, :math:`[A]\mathbf{1}=\mathbf{0}`, so :math:`\mathbf{z}=\mathbf{1}` and this
reduces to subtracting the minimum signed thrust.

For an unbalanced example, consider three jets through the CoM with
:math:`[A]=[1,1,-1]` along the X axis. For a 1 N request, the signed thrusts are
:math:`(1,1,-1)^T/3` N. A uniform offset would produce :math:`4/3` N. The projected direction
:math:`(2,2,4)^T/3` gives commands :math:`(0.5,0.5,0)^T` N and the requested 1 N.

User's Guide
------------
To set up this module users must create the config data and module wrap::

    module = forceTorqueThrForceMapping.forceTorqueThrForceMapping()
    module.ModelTag = "forceTorqueThrForceMappingTag"
    unitTestSim.AddModelToTask(unitTaskName, module)

The ``cmdForceInMsg`` and ``cmdTorqueInMsg`` are optional. However, the ``thrConfigInMsg`` and ``vehConfigInMsg`` are not. These
can both be set up as follows, where ``rcsLocationData`` is a list of the thruster positions and ``rcsDirectionData`` is a
list of thruster directions. ``CoM_B`` is the center of mass of the spacecraft in the body frame.::

    fswSetupThrusters.clearSetup()
    for i in range(numThrusters):
        fswSetupThrusters.create(rcsLocationData[i], rcsDirectionData[i], maxThrust)
    thrConfigInMsg = fswSetupThrusters.writeConfigMessage()
    vehConfigInMsgData = messaging.VehicleConfigMsgPayload()
    vehConfigInMsgData.CoM_B = CoM_B
    vehConfigInMsg = messaging.VehicleConfigMsg().write(vehConfigInMsgData)

Then, the relevant messages must be subscribed to by the module::

    module.cmdTorqueInMsg.subscribeTo(cmdTorqueInMsg)
    module.cmdForceInMsg.subscribeTo(cmdForceInMsg)
    module.thrConfigInMsg.subscribeTo(thrConfigInMsg)
    module.vehConfigInMsg.subscribeTo(vehConfigInMsg)

See :ref:`scenarioPlanarThrusterMapping` for a four-thruster example with force-only,
torque-only and combined requests. It shows how shortening the moment arms of one
thruster pair changes the thrust needed to keep the average yaw torque at zero.
The unit test covers additional thruster configurations.

Module Assumptions and Limitations
----------------------------------
The retained rows must be linearly independent. The module checks all command signs and the
residual of each retained force and torque component. The tolerance accounts for roundoff when
large opposing thrusts nearly cancel. If the projected direction cannot produce a valid allocation,
the module logs ``BSK_WARNING`` and commands zero thrust.
A different null-space direction may still work. This single projection does not search for one or
enforce individual thrust limits.

The module ``Reset()`` function zeros the output message to ensure safe management of effector states when the algorithm is disabled.
