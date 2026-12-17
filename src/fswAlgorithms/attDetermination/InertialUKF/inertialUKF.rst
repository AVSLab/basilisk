Executive Summary
-----------------

This module filters incoming star tracker measurements and reaction wheel data in order to get the best possible inertial attitude estimate. The filter used is an unscented Kalman filter using the Modified Rodrigues Parameters (MRPs) as a non-singular attitude measure.  Measurements can be coming in from several camera heads.

More information on can be found in the
:download:`PDF Description </../../src/fswAlgorithms/attDetermination/InertialUKF/_Documentation/Basilisk-inertialUKF-20190402.pdf>`

The filter tracks the last write time separately for each star tracker.
At reset and during scheduled updates, both the header write time and
the payload ``timeTag`` must be at or before the current simulation time.
A sample already due at reset establishes that tracker's initial write time.
A future sample remains eligible for a later update if the publisher leaves
it in place. Calling ``Read_STMessages()`` directly reads without a time cutoff.

For a previously unwritten input, a first write at zero counts as new.
Subsequent changes in either direction count as new writes. The filter
initializes at the latest payload ``timeTag`` among new tracker samples,
including a measurement at time zero. It processes all new samples at
that epoch once. The payload time determines propagation even when the
tracker writes the measurement later.

The filter compares tracker epochs and computes elapsed time in integer
nanoseconds. This preserves one-nanosecond differences even when two epochs
round to the same output ``timeTag`` in seconds. A positive ``maxTimeJump``
limits the propagation interval in seconds. The accepted measurement
epoch ``timeTagNanos`` still advances to the full tracker timestamp.
The direct ``inertialUKFTimeUpdate()`` function takes seconds and returns
``-1`` for a nonfinite time or a time outside the simulation clock range.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: inertialUKF
    :caption: Module I/O Messages

    output navStateOutMsg NavAttMsgPayload
        navigation output message
    output filtDataOutMsg InertialFilterMsgPayload
        name of the output filter data message
    input massPropsInMsg VehicleConfigMsgPayload
        spacecraft vehicle configuration input message
    input rwParamsInMsg RWArrayConfigMsgPayload
        reaction wheel parameter input message. Can be an empty message if no RW are included.
    input rwSpeedsInMsg RWSpeedMsgPayload
        reaction wheel speed input message. Can be an empty message if no RW are included.
    input gyrBuffInMsg AccDataMsgPayload
        rate gyro input message
