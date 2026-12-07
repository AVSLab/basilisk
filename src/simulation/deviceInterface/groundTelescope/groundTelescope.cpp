/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#include "groundTelescope.h"

#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

namespace {
bool positiveFinite(double value)
{
    return std::isfinite(value) && value > 0.0;
}

bool withinLimits(const std::array<double, 2>& limits, double angle)
{
    return limits[0] <= angle && angle <= limits[1];
}

bool validLimits(const std::array<double, 2>& limits, double initial)
{
    return std::isfinite(limits[0]) && std::isfinite(limits[1]) && limits[0] < limits[1] &&
           withinLimits(limits, initial);
}

std::optional<double> nearestAzimuth(double azimuth, double current, const std::array<double, 2>& limits)
{
    constexpr double turn = 2.0 * MPI; // [rad]
    double turns = std::nearbyint((current - azimuth) / turn);
    // The mount is inside its stops. Only the nearest equivalent and its neighbor
    // on the other side of the mount can be the closest reachable direction.
    for (int i = 0; i < 2; ++i) {
        const double offset = turns * turn; // [rad]
        const double angle = azimuth + offset;
        // Both the wrapped angle and the independently configured stop can round.
        // Allow for both errors only when converting between whole-turn equivalents.
        const double roundoff = 2.0 * std::numeric_limits<double>::epsilon() * std::abs(offset);
        for (double stop : limits) {
            if (std::abs(angle - stop) <= roundoff) {
                return stop;
            }
        }
        if (withinLimits(limits, angle)) {
            return angle;
        }
        turns += angle < limits[0] ? 1.0 : -1.0;
    }
    return std::nullopt;
}

Eigen::Vector3d skyDirection(const std::array<double, 2>& angles)
{
    const double cosElevation = std::cos(angles[1]);
    return { cosElevation * std::cos(angles[0]), cosElevation * std::sin(angles[0]), std::sin(angles[1]) };
}
}

GroundTelescope::GroundTelescope()
{
    this->ModelTag = "groundTelescope";
}

double GroundTelescope::slewDuration(double distance, double maxRate)
{
    if (!std::isfinite(distance) || !positiveFinite(maxRate)) {
        BSKLogger{}.bskError(
            "GroundTelescope.slewDuration requires a finite distance and a positive finite speed limit.");
    }
    return std::abs(distance) / maxRate;
}

double GroundTelescope::angularSeparation(std::array<double, 2> firstAngles, std::array<double, 2> secondAngles)
{
    const Eigen::Vector3d first = skyDirection(firstAngles);
    const Eigen::Vector3d second = skyDirection(secondAngles);
    // Unlike acos(dot), the cross product resolves small offsets even when the dot product rounds to one.
    const Eigen::Vector3d cross = first.cross(second);
    return std::atan2(std::hypot(cross.x(), cross.y(), cross.z()), first.dot(second));
}

void GroundTelescope::validateConfiguration()
{
    if (!positiveFinite(this->maxRate[0]) || !positiveFinite(this->maxRate[1])) {
        this->bskLogger.bskError("GroundTelescope.maxRate values must be positive and finite");
    }
    if (!positiveFinite(this->trackingGain[0]) || !positiveFinite(this->trackingGain[1])) {
        this->bskLogger.bskError("GroundTelescope.trackingGain values must be positive and finite");
    }
    if (!validLimits(this->azimuthLimits, this->initialAngles[0]) ||
        !validLimits(this->elevationLimits, this->initialAngles[1])) {
        this->bskLogger.bskError("GroundTelescope requires ordered finite travel limits containing the initial angles");
    }
    if (!positiveFinite(this->pointingTolerance) || !positiveFinite(this->rateTolerance) ||
        !positiveFinite(this->maxInputAge)) {
        this->bskLogger.bskError(
            "GroundTelescope requires positive finite pointingTolerance, rateTolerance and maxInputAge");
    }
}

bool GroundTelescope::sampleSources()
{
    // Keep the previous readers alive through the comparison. Their source handles pin Python-owned storage
    // until we can distinguish a new writer from another proxy for the same payload.
    const bool changed =
        this->accessInMsg.GetPointers()->payload != this->previousAccess.GetPointers()->payload ||
        this->visibilityInMsg.GetPointers()->payload != this->previousVisibility.GetPointers()->payload;
    if (changed) {
        this->previousAccess = this->accessInMsg;
        this->previousVisibility = this->visibilityInMsg;
    }
    return changed;
}

void GroundTelescope::Reset(uint64_t CurrentSimNanos)
{
    this->validateConfiguration();
    this->angles = { this->initialAngles[0], this->initialAngles[1] };
    this->rates = {};
    this->lastTime = CurrentSimNanos;
    this->sampleSources();
    this->wasAvailable = false;
    const bool connected = this->accessInMsg.isLinked() || this->visibilityInMsg.isLinked();
    this->status = connected ? "WAITING" : "IDLE";
    this->reason = connected ? "awaiting_update" : "";
    this->pointingError = std::numeric_limits<double>::quiet_NaN();
    this->writeOutputs(CurrentSimNanos);
}

bool GroundTelescope::readTarget(uint64_t currentSimNanos, Target& target)
{
    this->reason.clear();
    if (!this->accessInMsg.isLinked()) {
        if (this->visibilityInMsg.isLinked()) {
            this->reason = "missing_access";
        }
        return false;
    }
    if (!this->visibilityInMsg.isLinked()) {
        this->reason = "missing_visibility";
        return false;
    }
    if (!this->accessInMsg.isWritten() || !this->visibilityInMsg.isWritten() ||
        !isMessageFresh(currentSimNanos, this->accessInMsg.timeWritten(), this->maxInputAge) ||
        !isMessageFresh(currentSimNanos, this->visibilityInMsg.timeWritten(), this->maxInputAge)) {
        this->reason = "stale_input";
        return false;
    }

    const auto& accessInBuffer = this->accessInMsg();
    if (!accessInBuffer.hasAccess) {
        this->reason = "inaccessible";
        return false;
    }
    if (this->visibilityInMsg().deviceStatus != On) {
        this->reason = "invisible";
        return false;
    }
    const double age = static_cast<double>(currentSimNanos - this->accessInMsg.timeWritten()) / SEC2NANO; // [s]
    const double azimuth = accessInBuffer.azimuth + accessInBuffer.az_dot * age;                          // [rad]
    const double elevation = accessInBuffer.elevation + accessInBuffer.el_dot * age;                      // [rad]
    if (!std::isfinite(azimuth) || !std::isfinite(elevation) || !std::isfinite(accessInBuffer.az_dot) ||
        !std::isfinite(accessInBuffer.el_dot)) {
        this->reason = "invalid_geometry";
        return false;
    }

    const auto mountAzimuth = nearestAzimuth(azimuth, this->angles[0], this->azimuthLimits);
    if (!mountAzimuth || !withinLimits(this->elevationLimits, elevation)) {
        this->reason = "travel_limit";
        return false;
    }
    target.angles = { *mountAzimuth, elevation };
    target.rates = { accessInBuffer.az_dot, accessInBuffer.el_dot };
    if (std::abs(target.rates[0]) > this->maxRate[0] || std::abs(target.rates[1]) > this->maxRate[1]) {
        this->reason = "tracking_rate_limit";
        return false;
    }
    return true;
}

void GroundTelescope::move(double duration, const Target& target)
{
    for (std::size_t axis = 0; axis < this->angles.size(); ++axis) {
        const double angle = target.angles[axis];     // [rad]
        const double rate = target.rates[axis];       // [rad/s]
        const double gain = this->trackingGain[axis]; // [1/s]
        const double limit = this->maxRate[axis];     // [rad/s]
        const auto& limits = axis == 0 ? this->azimuthLimits : this->elevationLimits;

        // Reconstruct the initial tracking error assuming constant target rate over the interval.
        double error = angle - rate * duration - this->angles[axis]; // [rad]
        const double command = rate + gain * error;                  // [rad/s]
        if (std::abs(command) <= limit) {
            error *= std::exp(-gain * duration);
        } else {
            // Integrate the saturated segment, then the remaining exponential approach.
            // A target moving at the same speed as the saturated mount leaves a constant error.
            const double closingRate = std::copysign(limit, command) - rate; // [rad/s]
            if (closingRate != 0.0) {
                const double boundary = closingRate / gain;                     // [rad]
                const double transitionTime = (error - boundary) / closingRate; // [s]
                if (duration <= transitionTime) {
                    error -= closingRate * duration;
                } else {
                    error = boundary * std::exp(-gain * (duration - transitionTime));
                }
            }
        }
        if (duration > 0.0) {
            this->angles[axis] = std::clamp(angle - error, limits[0], limits[1]);
        }
        error = angle - this->angles[axis];
        this->rates[axis] = std::clamp(rate + gain * error, -limit, limit);
        if ((this->angles[axis] == limits[0] && this->rates[axis] < 0.0) ||
            (this->angles[axis] == limits[1] && this->rates[axis] > 0.0)) {
            this->rates[axis] = 0.0; // [rad/s] Stop outward motion at either travel limit.
        }
    }
}

void GroundTelescope::UpdateState(uint64_t CurrentSimNanos)
{
    this->validateConfiguration();
    // Reset can reposition the mount, but a change to a travel stop cannot.
    if (!withinLimits(this->azimuthLimits, this->angles[0])) {
        this->bskLogger.bskError("GroundTelescope.azimuthLimits must include the current azimuth of %.17g rad",
                                 this->angles[0]);
    }
    if (!withinLimits(this->elevationLimits, this->angles[1])) {
        this->bskLogger.bskError("GroundTelescope.elevationLimits must include the current elevation of %.17g rad",
                                 this->angles[1]);
    }
    if (CurrentSimNanos < this->lastTime) {
        this->bskLogger.bskError("GroundTelescope simulation time must be monotonic");
    }
    const bool changed = this->sampleSources();
    // The first usable sample after a switch or interruption starts a new motion interval.
    const double duration =
        changed || !this->wasAvailable ? 0.0 : static_cast<double>(CurrentSimNanos - this->lastTime) / SEC2NANO; // [s]
    this->lastTime = CurrentSimNanos;
    Target target;
    this->wasAvailable = this->readTarget(CurrentSimNanos, target);
    if (this->wasAvailable) {
        this->move(duration, target);
        this->pointingError = angularSeparation(this->angles, target.angles);
        const bool tracking = this->pointingError <= this->pointingTolerance &&
                              std::abs(this->rates[0] - target.rates[0]) <= this->rateTolerance &&
                              std::abs(this->rates[1] - target.rates[1]) <= this->rateTolerance;
        this->status = tracking ? "TRACKING" : "SLEWING";
    } else {
        this->rates = {};
        this->pointingError = std::numeric_limits<double>::quiet_NaN();
        this->status = this->accessInMsg.isLinked() || this->visibilityInMsg.isLinked() ? "WAITING" : "IDLE";
    }
    this->writeOutputs(CurrentSimNanos);
}

void GroundTelescope::writeOutputs(uint64_t currentSimNanos)
{
    HingedRigidBodyMsgPayload azimuthOutBuffer{ this->angles[0], this->rates[0] };
    HingedRigidBodyMsgPayload elevationOutBuffer{ this->angles[1], this->rates[1] };
    this->azimuthOutMsg.write(&azimuthOutBuffer, this->moduleID, currentSimNanos);
    this->elevationOutMsg.write(&elevationOutBuffer, this->moduleID, currentSimNanos);
}
