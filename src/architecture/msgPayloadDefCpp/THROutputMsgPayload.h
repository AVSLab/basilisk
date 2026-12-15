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

#ifndef SIM_THRUSTER_OUTPUT_MSG_H
#define SIM_THRUSTER_OUTPUT_MSG_H

/*! @brief Thrust, loads and configured mounting geometry of one nozzle. */
typedef struct
    //@cond DOXYGEN_IGNORE
    THROutputMsgPayload
//@endcond
{
    double maxThrust;                     //!< [N] Steady state thrust of thruster
    double thrustFactor;                  //!< [-] Thrust fraction during startup and shutdown (1 at steady thrust)
    double thrustBlowDownFactor;          //!< [-] Thrust multiplier for tank blowdown (dynamic effector)
    double ispBlowDownFactor;             //!< [-] Specific impulse multiplier for tank blowdown (dynamic effector)
    double thrustForce = 0;               //!< [N] Thrust force magnitude
    double thrustForce_B[3] = { 0 };      //!< [N] Thrust force vector in body frame components
    double thrustTorquePntB_B[3] = { 0 }; //!< [N-m] Thrust torque about point B in body frame components
    double thrusterLocation[3] = { 0 };   //!< [m] Vector from the mount reference point to the nozzle in mount axes
    double thrusterDirection[3] = { 0 };  //!< [-] Unit thrust direction in mount axes
} THROutputMsgPayload;

#endif
