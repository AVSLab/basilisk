/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado Boulder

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

#ifndef THRUSTER_FORCE_OFFSET_H
#define THRUSTER_FORCE_OFFSET_H

#include "architecture/utilities/macroDefinitions.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /*! @brief Make a signed allocation nonnegative while preserving the controlled outputs.
     * @param numRows Number of controlled rows, at most six.
     * @param numThrusters Number of active columns, at most MAX_EFF_CNT.
     * @param map Mapping from active thruster forces to controlled torque or force components.
     * @param inverse Minimum-norm inverse of the map, with numRows entries per row.
     * @param request Controlled torque [N m] or force [N] components in map row order.
     * @param[in,out] forces Signed forces [N] on input and nonnegative forces [N] on success.
     * @return One on success or zero if the caller must discard the allocation.
     */
    int applyThrusterForceOffset(size_t numRows,
                                 size_t numThrusters,
                                 const double map[][MAX_EFF_CNT],
                                 const double* inverse,
                                 const double* request,
                                 double* forces);

#ifdef __cplusplus
}
#endif

#endif
