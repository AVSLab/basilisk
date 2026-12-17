Executive Summary
-----------------

This module reads in the desired impulse that each thruster must produce to create inertial momentum change to despin the RWs.

The output of the module is a setup of thruster firing times.  Each thruster can only fire for a maximum time that matches a single control period.  After this the thrusters are off for an integer number of control periods to let the RW re-stabilize the attitude about an inertial pointing scenario. The module
:download:`PDF Description </../../src/fswAlgorithms/effectorInterfaces/thrMomentumDumping/_Documentation/Basilisk-thrMomentumDumping-20160820.pdf>` contains further information on this module's function, how to run it, as well as testing.


A momentum request due at or before reset is treated as already processed.
A future request remains pending. If the input was unwritten at reset,
the first request can have a write time of zero. A changed request starts
a dump once both the request and the impulse input have been written
and their write times have arrived.
A retained request allows the current dump to continue without restarting it.
The first update after reset publishes zero on-time and starts the control
clock. Even if that update runs at time zero, a request can fire on the next
update. A repeated call at the same epoch preserves the current output
and the number of control periods left to wait.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: thrMomentumDumping
    :caption: Module I/O Messages

    output thrusterOnTimeOutMsg THRArrayOnTimeCmdMsgPayload
        thruster on time output message
    input thrusterImpulseInMsg THRArrayCmdForceMsgPayload
        commanded thruster impulse input message
    input thrusterConfInMsg THRArrayConfigMsgPayload
        Thruster array configuration input message
    input deltaHInMsg CmdTorqueBodyMsgPayload
        requested momentum change input message
