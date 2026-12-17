/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef THRUSTER_MOMENTUM_H
#define THRUSTER_MOMENTUM_H

#include "architecture/utilities/astroConstants.h"
#include "simulation/dynamics/_GeneralModuleFiles/BodyToHubInfo.h"
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace thruster {
/** @brief Add the reaction to momentum carried out through a uniformly flowing circular nozzle.
 * @param[in] massFlow [kg/s] Propellant consumption, positive outward.
 * @param[in] area [m^2] Nozzle exit area.
 * @param[in] location_B [m] Position of the exit center relative to point B, expressed in B.
 * @param[in] direction_B Unit thrust direction expressed in B.
 * @param[in] mount Sampled pose and motion of the nozzle frame relative to the hub.
 * @param[in] omega_BN_B [rad/s] Current inertial angular velocity of the hub, expressed in B.
 * @param[in,out] force_B [N] Applied force expressed in B.
 * @param[in,out] torquePntB_B [N*m] Applied torque about point B, expressed in B.
 * @note Panicucci, Allard and Schaub (2018), Eqs. (4), (29) and (48)-(50), use negative mass rates for outflow.
 */
inline void addExpelledMomentum(double massFlow,
                                double area,
                                const Eigen::Vector3d& location_B,
                                const Eigen::Vector3d& direction_B,
                                const BodyToHubInfo& mount,
                                const Eigen::Vector3d& omega_BN_B,
                                Eigen::Vector3d& force_B,
                                Eigen::Vector3d& torquePntB_B)
{
    // Relative spin sweeps only the arm from the mount origin to the exit.
    const Eigen::Vector3d velocity_B =
        omega_BN_B.cross(location_B) + mount.rPrime_FB_B + mount.omega_FB_B.cross(location_B - mount.r_FB_B);
    force_B -= 2.0 * massFlow * velocity_B;

    // The circular disk has equal transverse moments, so its rotated weight matrix is I + d d^T.
    const Eigen::Vector3d omega_FN_B = omega_BN_B + mount.omega_FB_B;
    const Eigen::Vector3d diskSpecificMomentum_B =
        area / (4.0 * MPI) * (omega_FN_B + direction_B.dot(omega_FN_B) * direction_B);
    torquePntB_B -= massFlow * (location_B.cross(velocity_B) + diskSpecificMomentum_B);
}
}

#endif
