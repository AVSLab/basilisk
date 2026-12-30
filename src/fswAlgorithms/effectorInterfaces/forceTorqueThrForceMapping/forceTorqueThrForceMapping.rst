Executive Summary
-----------------
This module maps commanded forces and torques defined in the body frame of the spacecraft to a set of thrusters. It is
capable of handling Center of Mass (CoM) offsets and non-controllable axis.  In contrast to :ref:`thrForceMapping`, this module
only handles on-pulsing, but not off-pulsing.  Further, it provides a single force/torque projection onto the thrusters and
thus lacks some of the robustness features of :ref:`thrForceMapping`.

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
The following equation uses the reduced matrix and request.

.. math::
    :label: eq:soln

    \mathbf{F} = [D]^T([D][D]^T)^{-1}\begin{bmatrix}
                                         \boldsymbol{\tau}_{\mathrm{req}} \\
                                         \mathbf{F}_{\mathrm{req}}
                                         \end{bmatrix}

The module subtracts the minimum thrust from each command to make all commands nonnegative.
Here :math:`\mathbf{1}` is a vector of ones with one entry per thruster.

.. math::
    :label: eq:F_min

    \mathbf{F} \leftarrow \mathbf{F} - \min(\mathbf{F})\mathbf{1}

These thrust commands are then written to the output message.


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

For more information on how to set up and use this module, see the unit test.

Module Assumptions and Limitations
----------------------------------
The remaining rows of :math:`[D]` must be linearly independent. Subtracting the minimum thrust from
every command preserves the resulting torque and force for any request only if equal thrust on all
thrusters produces zero net torque and force, i.e., :math:`[D]\mathbf{1} = \mathbf{0}`.

The module ``Reset()`` function zeros the output message to ensure safe management of effector states when the algorithm is disabled.
