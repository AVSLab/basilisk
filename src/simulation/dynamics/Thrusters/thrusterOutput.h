/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license. See LICENSE.
 */

#ifndef BSK_THRUSTER_OUTPUT_H
#define BSK_THRUSTER_OUTPUT_H

#include "architecture/messaging/messaging.h"
#include "architecture/messaging/msgHeader.h"
#include "architecture/msgPayloadDefCpp/THROutputMsgPayload.h"
#include "simulation/dynamics/_GeneralModuleFiles/BodyToHubInfo.h"
#include "simulation/dynamics/_GeneralModuleFiles/THRSimConfig.h"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace thrusterOutput {
/** @brief Nozzle geometry and loads in parent axes, excluding expelled momentum. */
struct NozzleLoad
{
    Eigen::Vector3d direction_B;  //!< Unit thrust direction.
    Eigen::Vector3d location_B;   //!< [m] Exit center relative to point B.
    Eigen::Vector3d force_B;      //!< [N] Thrust force.
    Eigen::Vector3d torquePntB_B; //!< [N*m] Thrust and swirl torque about point B.
};

/** @brief Evaluate a nozzle at a given pose without advancing the firing or ramp clocks.
 * @param nozzle Configuration of the nozzle.
 * @param mount Relative pose of the nozzle frame.
 * @param factor Thrust fraction from the response model.
 * @param blowDownFactor Thrust multiplier due to tank blowdown.
 * @return Nozzle geometry and loads in parent axes.
 */
inline NozzleLoad nozzleLoad(const THRSimConfig& nozzle,
                             const BodyToHubInfo& mount,
                             double factor,
                             double blowDownFactor = 1.0)
{
    NozzleLoad load;
    load.direction_B = mount.dcm_BF * nozzle.thrDir_B;
    load.location_B = mount.r_FB_B + mount.dcm_BF * nozzle.thrLoc_B;
    load.force_B = nozzle.MaxThrust * factor * blowDownFactor * (1.0 + nozzle.thrusterMagDisp) * load.direction_B;
    load.torquePntB_B =
        load.location_B.cross(load.force_B) + factor * blowDownFactor * nozzle.MaxSwirlTorque * load.direction_B;
    return load;
}

/** @brief Invalidate a previous external nozzle sample without disconnecting readers.
 * @param output Existing nozzle message, possibly redirected to a shared gateway.
 * @param moduleID Identifier of the effector starting a new run.
 */
inline void invalidate(Message<THROutputMsgPayload>& output, int64_t moduleID)
{
    MsgHeader* header = nullptr;
    auto* payload = output.getMsgPointers(&header);
    if (header->isWritten && header->moduleID == moduleID) {
        *payload = {};
        header->isWritten = 0;
        header->timeWritten = 0; // [ns]
        header->moduleID = 0;
    }
}
}

#endif
