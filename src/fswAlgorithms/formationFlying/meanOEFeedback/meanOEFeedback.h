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

#ifndef _MEAN_OE_FEEDBACK_H_
#define _MEAN_OE_FEEDBACK_H_

#include <stdint.h>

#include "cMsgCInterface/CmdForceInertialMsg_C.h"
#include "cMsgCInterface/NavTransMsg_C.h"

#include "architecture/utilities/bskLogging.h"

/*! @brief Top level structure for the sub-module routines. */
typedef struct
{
    NavTransMsg_C chiefTransInMsg;     //!< chief orbit input message
    NavTransMsg_C deputyTransInMsg;    //!< deputy orbit input message
    CmdForceInertialMsg_C forceOutMsg; //!< deputy control force output message

    double K[36];               //!< [N*m/s] Row-major 6 by 6 Lyapunov gain matrix
    double targetDiffOeMean[6]; //!< Target mean element differences (deputy minus chief), starting with (a_d - a_c)/a_c
    uint8_t oeType;             //!< 0 for classical elements (default), 1 for equinoctial elements
    double mu;                  //!< [m^3/s^2] Central body's gravitational parameter
    double req;                 //!< [m] Central body's equatorial radius
    double J2;                  //!< [-] Second zonal harmonic coefficient, zero for two-body elements
    BSKLogger* bskLogger;       //!< BSK Logging
} meanOEFeedbackConfig;

#ifdef __cplusplus
extern "C"
{
#endif
    void SelfInit_meanOEFeedback(meanOEFeedbackConfig* configData, int64_t moduleID);
    void Update_meanOEFeedback(meanOEFeedbackConfig* configData, uint64_t callTime, int64_t moduleID);
    void Reset_meanOEFeedback(meanOEFeedbackConfig* configData, uint64_t callTime, int64_t moduleID);
#ifdef __cplusplus
}
#endif

#endif
