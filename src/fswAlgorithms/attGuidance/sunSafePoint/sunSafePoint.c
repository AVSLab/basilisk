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

#include "fswAlgorithms/attGuidance/sunSafePoint/sunSafePoint.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/*! This method initializes the configData for the sun safe attitude guidance.
 It checks to ensure that the inputs are sane and then creates the
 output message

 @param configData The configuration data associated with the sun safe guidance
 @param moduleID The Basilisk module identifier
 */
void SelfInit_sunSafePoint(sunSafePointConfig* configData, int64_t moduleID)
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
void Reset_sunSafePoint(sunSafePointConfig* configData, uint64_t callTime, int64_t moduleID)
{
    (void)callTime;
    (void)moduleID;
    double v1[3];

    // check if the required input messages are included
    if (!NavAttMsg_C_isLinked(&configData->sunDirectionInMsg)) {
        _bskError(configData->bskLogger, "Error: sunSafePoint.sunDirectionInMsg wasn't connected.");
    }
    if (!NavAttMsg_C_isLinked(&configData->imuInMsg)) {
        _bskError(configData->bskLogger, "Error: sunSafePoint.imuInMsg wasn't connected.");
    }

    /* compute an Eigen axis orthogonal to sHatBdyCmd */
    if (v3Norm(configData->sHatBdyCmd) < 0.1) {
        char info[MAX_LOGGING_LENGTH];
        snprintf(info,
                 sizeof(info),
                 "The module vector sHatBdyCmd is not setup as a unit vector [%f, %f %f]",
                 configData->sHatBdyCmd[0],
                 configData->sHatBdyCmd[1],
                 configData->sHatBdyCmd[2]);
        _bskError(configData->bskLogger, info);
    } else {
        v3Set(1., 0., 0., v1);
        v3Normalize(configData->sHatBdyCmd, configData->sHatBdyCmd); /* ensure that this vector is a unit vector */
        v3Cross(configData->sHatBdyCmd, v1, configData->eHat180_B);
        if (v3Norm(configData->eHat180_B) < 0.1) {
            v3Set(0., 1., 0., v1);
            v3Cross(configData->sHatBdyCmd, v1, configData->eHat180_B);
        }
        v3Normalize(configData->eHat180_B, configData->eHat180_B);
    }

    configData->attGuidanceOutBuffer = AttGuidMsg_C_zeroMsgPayload();

    return;
}

/*! This method takes the estimated body-observed sun vector and computes the
 current attitude/attitude rate errors to pass on to control.

 @param configData The configuration data associated with the sun safe attitude guidance
 @param callTime The clock time at which the function was called (nanoseconds)
 @param moduleID The Basilisk module identifier
*/
void Update_sunSafePoint(sunSafePointConfig* configData, uint64_t callTime, int64_t moduleID)
{
    NavAttMsgPayload sunInBuffer = NavAttMsg_C_read(&configData->sunDirectionInMsg);
    NavAttMsgPayload imuInBuffer = NavAttMsg_C_read(&configData->imuInMsg);
    AttGuidMsgPayload* guidOutBuffer = &configData->attGuidanceOutBuffer;
    *guidOutBuffer = AttGuidMsg_C_zeroMsgPayload();

    /* The minimum is inclusive, but a zero vector has no direction. */
    const double sNorm = v3Norm(sunInBuffer.vehSunPntBdy);
    if (isfinite(sNorm) && sNorm > 0.0 && sNorm >= configData->minUnitMag) {
        /* The cross and dot products share the same scale, even for a non-unit Sun vector. */
        double rotationAxis_B[3];
        v3Cross(sunInBuffer.vehSunPntBdy, configData->sHatBdyCmd, rotationAxis_B);
        const double axisNorm = v3Norm(rotationAxis_B);
        configData->sunAngleErr = atan2(axisNorm, v3Dot(sunInBuffer.vehSunPntBdy, configData->sHatBdyCmd));

        const double smallAngle = fmax(0.0, configData->smallAngle);
        if (configData->sunAngleErr <= smallAngle) {
            v3SetZero(guidOutBuffer->sigma_BR);
        } else {
            if (M_PI - configData->sunAngleErr <= smallAngle) {
                /* Opposite directions have no unique rotation axis. */
                v3Copy(configData->eHat180_B, configData->sunMnvrVec);
            } else {
                v3Scale(1.0 / axisNorm, rotationAxis_B, configData->sunMnvrVec);
            }
            v3Scale(tan(configData->sunAngleErr * 0.25), configData->sunMnvrVec, guidOutBuffer->sigma_BR);
            MRPswitch(guidOutBuffer->sigma_BR, 1.0, guidOutBuffer->sigma_BR);
        }

        v3Scale(configData->sunAxisSpinRate / sNorm, sunInBuffer.vehSunPntBdy, guidOutBuffer->omega_RN_B);
    } else {
        /* Search at the configured body-fixed rate. */
        v3Copy(configData->omega_RN_B, guidOutBuffer->omega_RN_B);
    }

    v3Subtract(imuInBuffer.omega_BN_B, guidOutBuffer->omega_RN_B, guidOutBuffer->omega_BR_B);
    AttGuidMsg_C_write(guidOutBuffer, &configData->attGuidanceOutMsg, moduleID, callTime);
}
