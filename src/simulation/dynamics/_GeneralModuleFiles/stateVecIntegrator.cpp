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

#include "stateVecIntegrator.h"
#include "dynamicObject.h"
#include <cmath>
#include <limits>

namespace {
std::optional<uint64_t> stageTick(uint64_t start, uint64_t end, double fraction, double& subTickSeconds)
{
    subTickSeconds = 0.0; // [s]
    if (fraction == 0.0 || fraction == 1.0) {
        return fraction == 0.0 ? start : end;
    }
    // Direct updates can step backward. Subtract integer epochs before converting the interval.
    const bool backward = end < start;
    const auto span = backward ? start - end : end - start; // [ns]
    if (fraction == 0.5) {
        subTickSeconds = (span % 2) * 0.5e-9; // [s] preserve an odd midpoint even for a large integer span
        return (backward ? end : start) + span / 2;
    }
    const double offset = (backward ? -fraction : fraction) * static_cast<double>(span); // [ns]
    const double whole = std::floor(offset); // [ns] timestamp at or before the stage
    // Custom nodes may extrapolate outside the unsigned clock. Keep the signed-seconds fallback there.
    if (!(std::abs(whole) < 0x1p64)) {
        return std::nullopt;
    }
    const auto ticks = static_cast<uint64_t>(std::abs(whole));
    if (ticks > (whole < 0.0 ? start : std::numeric_limits<uint64_t>::max() - start)) {
        return std::nullopt;
    }
    subTickSeconds = (offset - whole) * 1e-9; // [s]
    return whole < 0.0 ? start - ticks : start + ticks;
}
} // namespace

StateVecIntegrator::StateVecIntegrator(DynamicObject* dynIn)
    : dynPtrs{ dynIn }
{
}

void StateVecIntegrator::integrate(double currentTime, double timeStep, std::optional<uint64_t> endTick)
{
    this->scheduledEndTick = endTick;
    this->ensureIntegrationBinding();
    // Stochastic methods skip their numerical stages and rollback buffers on zero-duration steps.
    if (timeStep == 0.0) {
        this->validateFinalStates();
    }
    this->integrateImpl(currentTime, timeStep);
}

void StateVecIntegrator::validateFinalStates() const
{
    for (DynamicObject* object : this->dynPtrs) {
        object->validateIntegratedState();
    }
}

void StateVecIntegrator::ensureIntegrationBinding()
{
    if (!this->bindingPrepared) {
        this->prepareIntegrationBinding();
        this->bindingPrepared = true;
    } else {
        this->validateIntegrationBinding();
    }
}

void StateVecIntegrator::prepareConstraintEndpoints(double time)
{
    for (DynamicObject* object : this->dynPtrs) {
        object->prepareConstraintEndpoints(time);
    }
}

void StateVecIntegrator::evaluateDerivatives(double time, double timeStep)
{
    this->prepareConstraintEndpoints(time);
    for (DynamicObject* object : this->dynPtrs) {
        object->equationsOfMotion(time, timeStep);
    }
}

void StateVecIntegrator::evaluateFixedStepDerivatives(double startTime, double timeStep, double fraction)
{
    if (this->scheduledEndTick) {
        this->fixedStageTick =
            stageTick(this->dynPtrs.front()->timeBeforeNanos, *this->scheduledEndTick, fraction, this->subTickSeconds);
    }
    struct ClearStageTick
    {
        std::optional<uint64_t>& tick;
        ~ClearStageTick() { tick.reset(); }
    } clear{ this->fixedStageTick };
    this->evaluateDerivatives(startTime + fraction * timeStep, timeStep);
}

void StateVecIntegrator::evaluateDiffusions(double time, double timeStep)
{
    this->prepareConstraintEndpoints(time);
    for (DynamicObject* object : this->dynPtrs) {
        object->equationsOfMotionDiffusion(time, timeStep);
    }
}
