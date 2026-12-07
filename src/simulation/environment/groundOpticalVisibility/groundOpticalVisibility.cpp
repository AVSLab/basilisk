/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#include "groundOpticalVisibility.h"

#include "architecture/utilities/messageAge.h"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <limits>

namespace {
template<typename Payload>
bool inputValid(ReadFunctor<Payload>& reader, const char* name, uint64_t now, double maxAge, std::string& reason)
{
    if (!reader.isLinked()) {
        reason = std::string("missing_") + name;
    } else if (!reader.isWritten()) {
        reason = std::string("unwritten_") + name;
    } else if (!isMessageFresh(now, reader.timeWritten(), maxAge)) {
        reason = std::string("stale_") + name;
    } else {
        return true;
    }
    return false;
}

bool normalizeDirection(Eigen::Vector3d& direction)
{
    const double length = std::hypot(direction.x(), direction.y(), direction.z());
    if (!std::isfinite(length) || length == 0.0) {
        return false;
    }
    direction /= length;
    return true;
}

double crossMagnitude(const Eigen::Vector3d& first, const Eigen::Vector3d& second)
{
    // The cross product resolves small offsets when the dot product rounds to +1 or -1.
    const Eigen::Vector3d cross = first.cross(second);
    return std::hypot(cross.x(), cross.y(), cross.z());
}

double angleBetween(const Eigen::Vector3d& first, const Eigen::Vector3d& second)
{
    return std::atan2(crossMagnitude(first, second), first.dot(second));
}
}

GroundOpticalVisibility::GroundOpticalVisibility()
{
    this->ModelTag = "groundOpticalVisibility";
}

void GroundOpticalVisibility::validateConfiguration()
{
    if (!std::isfinite(this->maxSunElevation) || std::abs(this->maxSunElevation) > MPI_2) {
        this->bskLogger.bskError("GroundOpticalVisibility.maxSunElevation must be finite and within [-pi/2, pi/2]");
    }
    if (!std::isfinite(this->minSunSeparation) || this->minSunSeparation < 0.0 || this->minSunSeparation > MPI) {
        this->bskLogger.bskError("GroundOpticalVisibility.minSunSeparation must be finite and within [0, pi]");
    }
    if (!std::isfinite(this->minIlluminationFraction) || this->minIlluminationFraction < 0.0 ||
        this->minIlluminationFraction > 1.0) {
        this->bskLogger.bskError("GroundOpticalVisibility.minIlluminationFraction must be finite and within [0, 1]");
    }
    if (!std::isfinite(this->maxInputAge) || this->maxInputAge <= 0.0) {
        this->bskLogger.bskError("GroundOpticalVisibility.maxInputAge must be positive and finite");
    }
}

void GroundOpticalVisibility::clearDiagnostics()
{
    this->sunElevation = this->sunSeparation = this->phaseAngle = this->illuminationFraction =
        std::numeric_limits<double>::quiet_NaN();
    this->inputsValid = this->darkEnough = this->sunSeparated = this->illuminatedEnough = this->visible = false;
    this->reason = "awaiting_update";
}

void GroundOpticalVisibility::Reset(uint64_t CurrentSimNanos)
{
    this->validateConfiguration();
    this->clearDiagnostics();
    this->writeOutput(CurrentSimNanos);
}

void GroundOpticalVisibility::UpdateState(uint64_t CurrentSimNanos)
{
    this->clearDiagnostics();
    this->validateConfiguration();
    if (inputValid(this->groundStateInMsg, "groundState", CurrentSimNanos, this->maxInputAge, this->reason) &&
        inputValid(this->targetStateInMsg, "targetState", CurrentSimNanos, this->maxInputAge, this->reason) &&
        inputValid(this->sunInMsg, "sun", CurrentSimNanos, this->maxInputAge, this->reason) &&
        inputValid(this->eclipseInMsg, "eclipse", CurrentSimNanos, this->maxInputAge, this->reason)) {
        this->evaluateGeometry();
    }
    this->writeOutput(CurrentSimNanos);
}

void GroundOpticalVisibility::evaluateGeometry()
{
    const double fraction = this->eclipseInMsg().illuminationFactor; // [-]
    if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0) {
        this->reason = "invalid_illumination";
        return;
    }

    const auto& groundStateInBuffer = this->groundStateInMsg();
    const Eigen::Map<const Eigen::Vector3d> station(groundStateInBuffer.r_LN_N);
    const Eigen::Map<const Eigen::Vector3d> target(this->targetStateInMsg().r_BN_N);
    const Eigen::Map<const Eigen::Vector3d> sun(this->sunInMsg().PositionVector);
    Eigen::Vector3d up = Eigen::Map<const Eigen::Vector3d>(groundStateInBuffer.rHat_LP_N);
    Eigen::Vector3d stationSun = sun - station;
    Eigen::Vector3d stationTarget = target - station;
    Eigen::Vector3d targetSun = sun - target;
    if (!normalizeDirection(up) || !normalizeDirection(stationSun) || !normalizeDirection(stationTarget) ||
        !normalizeDirection(targetSun)) {
        this->reason = "invalid_geometry";
        return;
    }

    this->inputsValid = true;
    // Elevation uses the signed vertical component and the horizontal magnitude.
    this->sunElevation = std::atan2(up.dot(stationSun), crossMagnitude(up, stationSun));
    this->sunSeparation = angleBetween(stationSun, stationTarget);
    this->phaseAngle = angleBetween(targetSun, -stationTarget);
    this->illuminationFraction = fraction;
    this->darkEnough = this->sunElevation <= this->maxSunElevation;
    this->sunSeparated = this->sunSeparation >= this->minSunSeparation;
    this->illuminatedEnough = fraction >= this->minIlluminationFraction;
    this->visible = this->darkEnough && this->sunSeparated && this->illuminatedEnough;

    this->reason.clear();
    if (!this->darkEnough) {
        this->reason = "daylight";
    }
    if (!this->sunSeparated) {
        this->reason += this->reason.empty() ? "sun_separation" : ",sun_separation";
    }
    if (!this->illuminatedEnough) {
        this->reason += this->reason.empty() ? "insufficient_illumination" : ",insufficient_illumination";
    }
}

void GroundOpticalVisibility::writeOutput(uint64_t currentSimNanos)
{
    DeviceStatusMsgPayload visibilityOutBuffer{};
    visibilityOutBuffer.deviceStatus = this->visible ? On : Off;
    this->visibilityOutMsg.write(&visibilityOutBuffer, this->moduleID, currentSimNanos);
}
