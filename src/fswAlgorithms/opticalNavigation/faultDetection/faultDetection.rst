Executive Summary
-----------------
This module is a fault detection module for optical navigation. It uses a scenario in which two image processing methods
are implemented, and then can be compared in different ways.

Module Assumptions and Limitations
----------------------------------
Each input is consumed once per strictly increasing message-header write time,
including invalid measurements. The module defers a future write until its
timestamp is reached, leaving that source's history unchanged. The other
source remains eligible independently. Unwritten, retained, and older inputs
are unavailable. The module imposes no age limit.

Mode 0 accepts either valid source, mode 1
accepts a valid primary alone, and mode 2 requires both sources to supply
new valid measurements in the same update. Inputs are not buffered for
pairing on a later update.

If neither input has a new write, the output and its write time remain unchanged,
allowing slower consumers to read the last result. When a new input arrives but
the fault mode finds no usable measurement, the output is zero with ``valid = 0``.
Consumers must check the output write time to detect new results.

``Reset`` clears both timestamp histories, allowing writes at time zero. Producers
must timestamp new measurements when writing them; republishing an old image with
a newer write time is treated as a new measurement. Other performance limitations
depend on the two input methods.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: faultDetection
    :caption: Module I/O Messages

    input navMeasPrimaryInMsg OpNavMsgPayload
        Input primary nav message
    input navMeasSecondaryInMsg OpNavMsgPayload
        Input secondary nav message
    input cameraConfigInMsg CameraConfigMsgPayload
        Input camera message
    input attInMsg NavAttMsgPayload
        Input attitude message
    output opNavOutMsg OpNavMsgPayload
        Ouput navigation message given the two inputs

Detailed Module Description
---------------------------

The document provides details that are reminded here:
Three fault modes are possible:

- ``FaultMode`` = 0: is the less restrictive: it uses either of the measurements available and merges them if they are both available

- ``FaultMode`` = 1: is more restrictive: only the primary is used if both are available and the secondary is only used for a dissimilar check

- ``FaultMode`` = 2: is most restrictive: the primary is not used in the absence of the secondary measurement

Equations
^^^^^^^^^
The important merging equations for the state and covariance of the two inputs are given here

.. math::
    P = (P1^{-1} + P2^{-1})^{-1}
    x = P (P1^{-1}x1 + P2^{-1}x2)

The rest of the module is logic driven as explained in the doxygen documentation.

User Guide
----------
An example setup is provided here:

.. code-block:: python
    :linenos:

    faults = faultDetection.FaultDetectionData()
    faults.sigmaFault = 3
    faults.faultMode = 1

The sigmaFault parameter is the multiplier on the covariances that needs to be passed for the faults to be triggered
