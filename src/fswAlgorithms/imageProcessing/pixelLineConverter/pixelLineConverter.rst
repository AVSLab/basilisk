Executive Summary
-----------------

Converter that takes a image processing message and camera information and outputs a relative position to the object.

The module
:download:`PDF Description </../../src/fswAlgorithms/imageProcessing/pixelLineConverter/_Documentation/Basilisk-pixelLineConverter-20190524.pdf>`
contains further information on this module's function,
how to run it, as well as testing.

Measurement Freshness
---------------------

The module defers a circles message with a future header write time until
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

.. _ModuleIO_pixelLineConverter:

.. bsk-module-io:: pixelLineConverter
    :caption: Module I/O Messages

    output opNavOutMsg OpNavMsgPayload
        optical navigation output message
    input cameraConfigInMsg CameraConfigMsgPayload
        camera config input message
    input attInMsg NavAttMsgPayload
        attitude input message
    input circlesInMsg OpNavCirclesMsgPayload
        circles input message
