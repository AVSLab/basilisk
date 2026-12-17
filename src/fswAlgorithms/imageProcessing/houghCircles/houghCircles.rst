Executive Summary
-----------------

Module reads in a message containing a pointer to an image and writes out the circles that are found in the image by OpenCV's HoughCricle Transform.

The module
:download:`PDF Description </../../src/fswAlgorithms/imageProcessing/houghCircles/_Documentation/Basilisk-houghCircles-20190213.pdf>`
contains further information on this module's function,
how to run it, as well as testing.


Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

The module decodes an image from ``imageInMsg`` only when its write time
has arrived and its capture time (``timeTag``) matches the current update.
It defers future images without publishing a new measurement.
An old capture produces an invalid output. A file selected with
``filename`` is independent of the input message timing.

.. bsk-module-io:: houghCircles
    :caption: Module I/O Messages

    output opnavCirclesOutMsg OpNavCirclesMsgPayload
        Output navigation message for relative position
    input imageInMsg CameraImageMsgPayload
        camera image input message
