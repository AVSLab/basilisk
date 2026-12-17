Executive Summary
-----------------
This module implements any convolutional neural for image processing. More precisely, the module uploads a trained model
and reads it using the OpenCV library. This module is then used on an image in order to extract a radius and center.


Module Assumptions and Limitations
----------------------------------
The module's assumptions are limited to the model it uploads. The training and performance of this module is not
protected by this implementation. This assumption is seen in the pixelNoise variable where the user sets the
performance of the net.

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

.. bsk-module-io:: centerRadiusCNN
    :caption: Module I/O Messages

    input imageInMsg CameraImageMsgPayload
        (optional) Input image message. This message either comes from the camera module or the viz interface if no noise is added.
    output opnavCirclesOutMsg OpNavCirclesMsgPayload
        Circle found in the image.

User Guide
----------

The module is set easily using the path to the module and message names:

.. code-block:: python
    :linenos:

    moduleConfig.pathToNetwork = path + "/../position_net2_trained_11-14.onnx"
    moduleConfig.pixelNoise = [5,5,5]
