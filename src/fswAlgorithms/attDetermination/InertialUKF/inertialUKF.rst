Executive Summary
-----------------

This module filters incoming star tracker measurements and reaction wheel data in order to get the best possible inertial attitude estimate. The filter used is an unscented Kalman filter using the Modified Rodrigues Parameters (MRPs) as a non-singular attitude measure.  Measurements can be coming in from several camera heads.

More information on can be found in the
:download:`PDF Description </../../src/fswAlgorithms/attDetermination/InertialUKF/_Documentation/Basilisk-inertialUKF-20190402.pdf>`

The filter tracks the last write time separately for each star tracker.
A sample present at reset establishes that tracker's initial write time.
For a previously unwritten input, a first write at zero counts as new.
Subsequent changes in either direction count as new writes. The filter
initializes at the latest payload ``timeTag`` among new tracker samples,
including a measurement at time zero. It processes all new samples at
that epoch once. The payload time determines propagation even when the
tracker writes the measurement later.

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
