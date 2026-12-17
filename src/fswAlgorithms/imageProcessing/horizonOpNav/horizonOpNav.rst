Executive Summary
-----------------

Converter that takes a limb message and camera information and outputs a relative position to the object. This algorithm was developed by J. Christian.

The module
:download:`PDF Description </../../src/fswAlgorithms/imageProcessing/horizonOpNav/_Documentation/Basilisk-horizonOpNav-20190918.pdf>`
contains further information on this module's function,
how to run it, as well as testing.

Measurement Freshness
---------------------

The module defers a limb message with a future header write time until
that time is reached. A deferred write leaves the output and the input
history unchanged. If another write replaces it, the module evaluates the
replacement against the last consumed write.

The first eligible write is consumed once. Subsequent write times must
increase strictly, including after an invalid measurement.
Unwritten, retained, or older inputs leave the output and its write
time unchanged, allowing slower consumers to read the last result. A new invalid
input produces a zero output with ``valid = 0``. Consumers must check the output
write time to detect new results. Updating camera or attitude data alone does not
trigger another conversion. ``Reset`` clears the timestamp history, allowing a
write at time zero.
Producers must timestamp new measurements when writing them; republishing an old
image with a newer write time is treated as a new measurement.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: horizonOpNav
    :caption: Module I/O Messages

    output opNavOutMsg OpNavMsgPayload
        Output navigation message for relative position
    input cameraConfigInMsg CameraConfigMsgPayload
        camera config input message
    input attInMsg NavAttMsgPayload
        attitude input message
    input limbInMsg OpNavLimbMsgPayload
        limb input message

Planet Selection
----------------

Set ``planetTarget`` to 1 (Earth), 2 (Mars), or 3 (Jupiter). For a valid limb
measurement, a nonzero ``planetIds`` in ``limbInMsg`` replaces ``planetTarget``
before the navigation calculation. A zero ID leaves the current target unchanged.
Unsupported IDs raise ``BasiliskError`` in Python.
