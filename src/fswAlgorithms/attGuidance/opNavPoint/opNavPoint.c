/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

#include "fswAlgorithms/attGuidance/opNavPoint/opNavPoint.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/messageAge.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/*! This method initializes the configData for the opNav attitude guidance.
 It checks to ensure that the inputs are sane and then creates the
 output message

 @param configData The configuration data associated with the opNav guidance
 @param moduleID The Basilisk module identifier
 */
void SelfInit_opNavPoint(OpNavPointConfig* configData, int64_t moduleID)
{
    (void)moduleID;
    AttGuidMsg_C_init(&configData->attGuidanceOutMsg);
}

/*! This method performs a complete reset of the module.  Local module variables that retain
 time varying states between function calls are reset to their default values.

 @param configData The configuration data associated with the guidance module
 @param callTime The clock time at which the function was called (nanoseconds)
 @param moduleID The Basilisk module identifier
 */
void Reset_opNavPoint(OpNavPointConfig* configData, uint64_t callTime, int64_t moduleID)
{
    (void)callTime;
    (void)moduleID;
    double v1[3];

    // check if the required input messages are included
    if (!OpNavMsg_C_isLinked(&configData->opnavDataInMsg)) {
        _bskError(configData->bskLogger, "Error: opNavPoint.opnavDataInMsg wasn't connected.");
    }
    if (!NavAttMsg_C_isLinked(&configData->imuInMsg)) {
        _bskError(configData->bskLogger, "Error: opNavPoint.imuInMsg wasn't connected.");
    }
    if (!CameraConfigMsg_C_isLinked(&configData->cameraConfigInMsg)) {
        _bskError(configData->bskLogger, "Error: opNavPoint.cameraConfigInMsg wasn't connected.");
    }

    /* compute an Eigen axis orthogonal to alignAxis_C, in camera frame components */
    if (v3Norm(configData->alignAxis_C) < 0.1) {
        char info[MAX_LOGGING_LENGTH];
        snprintf(info,
                 sizeof(info),
                 "The module vector alignAxis_C is not setup as a unit vector [%f, %f %f]",
                 configData->alignAxis_C[0],
                 configData->alignAxis_C[1],
                 configData->alignAxis_C[2]);
        _bskError(configData->bskLogger, info);
    } else {
        v3Set(1., 0., 0., v1);
        v3Normalize(configData->alignAxis_C, configData->alignAxis_C); /* ensure that this vector is a unit vector */
        v3Cross(configData->alignAxis_C, v1, configData->eHat180_C);
        if (v3Norm(configData->eHat180_C) < 0.1) {
            v3Set(0., 1., 0., v1);
            v3Cross(configData->alignAxis_C, v1, configData->eHat180_C);
        }
        v3Normalize(configData->eHat180_C, configData->eHat180_C);
    }
    configData->lastTime = 0;
    configData->hasReceivedMeasurement = 0;
    v3SetZero(configData->savedR_BN_N);
    configData->attGuidanceOutBuffer = AttGuidMsg_C_zeroMsgPayload();

    return;
}

/*! This method takes the estimated camera-observed target vector and computes the
 current attitude/attitude rate errors to pass on to control.

 @param configData The configuration data associated with the opNav attitude guidance
 @param callTime The clock time at which the function was called (nanoseconds)
 @param moduleID The Basilisk module identifier
 */
void Update_opNavPoint(OpNavPointConfig* configData, uint64_t callTime, int64_t moduleID)
{
    OpNavMsgPayload opNavMsg = OpNavMsg_C_zeroMsgPayload();
    double cthNormalized;
    double currentHeading_C[3], alignAxis_B[3];
    double hNorm;         /* Norm of measured direction vector */
    double e_hat_C[3];    /* Principal rotation axis in camera frame components */
    double e_hat_B[3];    /* Principal rotation axis in body frame components */
    double omega_BN_B[3]; /* r/s inertial body angular velocity vector in B frame components */
    double omega_RN_B[3]; /* r/s local copy of the desired reference frame rate */
    double dcm_BN[3][3], dcm_CB[3][3], dcm_CN[3][3];
    NavAttMsgPayload localImuDataInBuffer;
    CameraConfigMsgPayload cameraSpecs;
    uint64_t writeTime = 0; // [ns]
    bool newValidMeasurement = false;

    /*! - Read the current target vector estimate*/
    if (OpNavMsg_C_isWritten(&configData->opnavDataInMsg)) {
        writeTime = OpNavMsg_C_timeWritten(&configData->opnavDataInMsg);
        // A positive timeout applies on the first read too. Zero allows one update per valid write.
        if (writeTime <= callTime &&
            isMessageNew(writeTime, configData->lastTime, configData->hasReceivedMeasurement) &&
            (configData->timeOut <= 0.0 || !isMessageExpired(callTime, writeTime, configData->timeOut))) {
            opNavMsg = OpNavMsg_C_read(&configData->opnavDataInMsg);
            newValidMeasurement = opNavMsg.valid == 1;
        }
    }
    localImuDataInBuffer = NavAttMsg_C_read(&configData->imuInMsg);
    cameraSpecs = CameraConfigMsg_C_read(&configData->cameraConfigInMsg);

    v3Copy(localImuDataInBuffer.omega_BN_B, omega_BN_B);
    MRP2C(localImuDataInBuffer.sigma_BN, dcm_BN);
    MRP2C(cameraSpecs.sigma_CB, dcm_CB);
    m33MultM33(dcm_CB, dcm_BN, dcm_CN);

    /*! - A new valid measurement replaces the saved heading. Retained messages do not restart the timeout. */
    if (newValidMeasurement) {
        configData->lastTime = writeTime;
        configData->hasReceivedMeasurement = 1;
        m33tMultV3(dcm_CN, opNavMsg.r_BN_C, configData->savedR_BN_N);
    } else if (configData->hasReceivedMeasurement &&
               isMessageExpired(callTime, configData->lastTime, configData->timeOut)) {
        v3SetZero(configData->savedR_BN_N);
    }

    /*! Compute the current error vector if it is valid. This checks for a new fresh measurement or a valid,
     * non-stale, previous message.*/
    if (v3IsZero(configData->savedR_BN_N, 1E-10) == 0) {
        /*! - Use a new measurement's camera frame heading directly */
        if (newValidMeasurement) {
            v3Copy(opNavMsg.r_BN_C, currentHeading_C);
            v3Scale(-1, currentHeading_C, currentHeading_C);
            hNorm = v3Norm(currentHeading_C);
            v3Scale(1 / hNorm, currentHeading_C, currentHeading_C);
        } else {
            /*! - Else use the previous direction in order to continue guidance */
            m33MultV3(dcm_CN, configData->savedR_BN_N, currentHeading_C);
            v3Scale(-1, currentHeading_C, currentHeading_C);
            hNorm = v3Norm(currentHeading_C);
            v3Scale(1 / hNorm, currentHeading_C, currentHeading_C);
        }
        cthNormalized = v3Dot(configData->alignAxis_C, currentHeading_C);
        cthNormalized = fabs(cthNormalized) > 1.0 ? cthNormalized / fabs(cthNormalized) : cthNormalized;
        configData->opNavAngleErr = safeAcos(cthNormalized);

        /*
            Compute the opNav error relative to the opNav direction vector
         */
        if (configData->opNavAngleErr < configData->smallAngle) {
            /* opNav heading and desired camera axis are essentially aligned.  Set attitude error to zero. */
            v3SetZero(configData->attGuidanceOutBuffer.sigma_BR);
        } else {
            if (M_PI - configData->opNavAngleErr < configData->smallAngle) {
                /* the commanded camera vector nearly is opposite the opNav heading */
                v3Copy(configData->eHat180_C, e_hat_C);
            } else {
                /* normal case where opNav and commanded camera vectors are not aligned */
                v3Cross(currentHeading_C, configData->alignAxis_C, e_hat_C);
            }
            /* sigma_BR requires the principal rotation axis in body frame components */
            m33tMultV3(dcm_CB, e_hat_C, e_hat_B);
            v3Normalize(e_hat_B, configData->opNavMnvrVec);
            v3Scale(tan(configData->opNavAngleErr * 0.25),
                    configData->opNavMnvrVec,
                    configData->attGuidanceOutBuffer.sigma_BR);
            MRPswitch(configData->attGuidanceOutBuffer.sigma_BR, 1.0, configData->attGuidanceOutBuffer.sigma_BR);
        }

        /* rate tracking error are the body rates to bring spacecraft to rest */
        m33tMultV3(dcm_CB, configData->alignAxis_C, alignAxis_B);
        v3Scale(configData->opNavAxisSpinRate, alignAxis_B, omega_RN_B);
        v3Subtract(omega_BN_B, omega_RN_B, configData->attGuidanceOutBuffer.omega_BR_B);
        v3Copy(omega_RN_B, configData->attGuidanceOutBuffer.omega_RN_B);

    } else {
        /* no proper opNav direction vector is available */
        v3SetZero(configData->attGuidanceOutBuffer.sigma_BR);

        /* specify a body-fixed constant search rotation rate */
        v3Subtract(omega_BN_B, configData->omega_RN_B, configData->attGuidanceOutBuffer.omega_BR_B);
        v3Copy(configData->omega_RN_B, configData->attGuidanceOutBuffer.omega_RN_B);
    }

    /* write the Guidance output message */
    AttGuidMsg_C_write(&configData->attGuidanceOutBuffer, &configData->attGuidanceOutMsg, moduleID, callTime);

    return;
}
