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

#include "thrusterForceOffset.h"
#include <float.h>
#include <math.h>

#define OFFSET_TOL (64.0 * DBL_EPSILON) /* [-] relative tolerance for roundoff in a row or force */
#define MAX_CONTROL_ROWS 6

/* A poorly conditioned map can lose precision in the inverse product. Use one step of iterative
   refinement, x += A^+ (b - A x), only when the residual exceeds roundoff in the row products. */
static void refineProjection(size_t numRows,
                             size_t numThrusters,
                             const double map[][MAX_EFF_CNT],
                             const double* inverse,
                             const double* target,
                             double* vector)
{
    double residual[MAX_CONTROL_ROWS];
    int needsCorrection = 0;
    for (size_t j = 0; j < numRows; j++) {
        residual[j] = target[j];
        double magnitude = 0.0; /* [N m] or [N] for thrust, [m] or [-] for the null direction */
        for (size_t i = 0; i < numThrusters; i++) {
            double term = map[j][i] * vector[i];
            residual[j] -= term;
            magnitude += fabs(term);
        }
        if (fabs(residual[j]) > OFFSET_TOL * magnitude) {
            needsCorrection = 1;
        }
    }
    if (needsCorrection) {
        for (size_t i = 0; i < numThrusters; i++) {
            double correction = 0.0; /* [N] for thrust or [-] for the null direction */
            for (size_t j = 0; j < numRows; j++) {
                correction += inverse[i * numRows + j] * residual[j];
            }
            vector[i] += correction;
        }
    }
}

int applyThrusterForceOffset(size_t numRows,
                             size_t numThrusters,
                             const double map[][MAX_EFF_CNT],
                             const double* inverse,
                             const double* request,
                             double* forces)
{
    if (numRows > MAX_CONTROL_ROWS || numThrusters > MAX_EFF_CNT) {
        return 0;
    }

    refineProjection(numRows, numThrusters, map, inverse, request, forces);
    double scale = 0.0;   /* [N] */
    double minimum = 0.0; /* [N] */
    for (size_t i = 0; i < numThrusters; i++) {
        if (!isfinite(forces[i])) {
            return 0;
        }
        scale = fmax(scale, fabs(forces[i]));
        minimum = fmin(minimum, forces[i]);
    }

    /* Project equal thrust onto the null space without forming an N by N projector. */
    double rowSum[MAX_CONTROL_ROWS] = { 0 };
    double rowNorm[MAX_CONTROL_ROWS] = { 0 };
    int balanced = 1;
    for (size_t j = 0; j < numRows; j++) {
        for (size_t i = 0; i < numThrusters; i++) {
            rowSum[j] += map[j][i];
            rowNorm[j] += fabs(map[j][i]);
        }
        if (fabs(rowSum[j]) > OFFSET_TOL * rowNorm[j]) {
            balanced = 0;
        }
    }

    if (minimum < -OFFSET_TOL * scale) {
        double direction[MAX_EFF_CNT];
        for (size_t i = 0; i < numThrusters; i++) {
            direction[i] = 1.0; /* [-] */
            if (!balanced) {
                for (size_t j = 0; j < numRows; j++) {
                    direction[i] -= inverse[i * numRows + j] * rowSum[j];
                }
            }
        }
        if (!balanced) {
            const double zero[MAX_CONTROL_ROWS] = { 0 };
            refineProjection(numRows, numThrusters, map, inverse, zero, direction);
        }

        /* Only negative commands need a positive direction. Check all signs after the shift. */
        double alpha = 0.0; /* [N] */
        for (size_t i = 0; i < numThrusters; i++) {
            if (forces[i] < -OFFSET_TOL * scale) {
                if (direction[i] <= sqrt(DBL_EPSILON)) {
                    return 0;
                }
                alpha = fmax(alpha, -forces[i] / direction[i]);
            }
        }
        for (size_t i = 0; i < numThrusters; i++) {
            forces[i] += alpha * direction[i];
        }
    }

    /* Keep roundoff at tied minima out of the optional second pass. */
    for (size_t i = 0; i < numThrusters; i++) {
        if (!isfinite(forces[i]) || forces[i] < -OFFSET_TOL * scale) {
            return 0;
        }
        if (minimum < 0.0 && fabs(forces[i]) <= OFFSET_TOL * scale) {
            forces[i] = 0.0; /* [N] */
        }
    }

    /* The signed force scale bounds the solve and sign cleanup errors. The final dot product
       also incurs roundoff on each shifted contribution, even when opposing jets nearly cancel. */
    for (size_t j = 0; j < numRows; j++) {
        double residual = -request[j]; /* [N m] or [N] */
        double magnitude = 0.0;        /* [N m] or [N] */
        for (size_t i = 0; i < numThrusters; i++) {
            double term = map[j][i] * forces[i];
            residual += term;
            magnitude += fabs(term);
        }
        double tolerance = OFFSET_TOL * (4.0 * rowNorm[j] * scale + magnitude); /* [N m] or [N] */
        if (!isfinite(residual) || !isfinite(tolerance) || fabs(residual) > tolerance) {
            return 0;
        }
    }
    return 1;
}
