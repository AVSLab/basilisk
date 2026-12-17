/*
 ISC License

 Copyright (c) 2022, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef SIM_THRUSTER_BODYTOHUBINFO_H
#define SIM_THRUSTER_BODYTOHUBINFO_H
#include <Eigen/Dense>
#include <stdint.h>

/*! attached body to hub information structure*/
typedef struct
    //@cond DOXYGEN_IGNORE
    BodyToHubInfo
//@endcond
{
    Eigen::Vector3d r_FB_B;     //!< position vector of the frame F relative to frame B
    Eigen::Vector3d omega_FB_B; //!< angular velocity of F relative to B
    Eigen::Matrix3d dcm_BF;     //!< DCM of B relative to F

    Eigen::Vector3d rPrime_FB_B = Eigen::Vector3d::Zero(); //!< [m/s] Derivative of r_FB_B in the rotating hub frame.
} BodyToHubInfo;

#endif
