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

#include "eclipse.h"
#include "architecture/messaging/ownedMessage.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/stateExtrapolation.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>

namespace {
/*! @brief Evaluate the circular-segment area divided by its squared radius.
 * @param angle Half the segment's central angle [rad], in [0, pi].
 * @return Dimensionless segment factor, angle - sin(angle)*cos(angle).
 */
double circularSegmentFactor(double angle)
{
    const double smallAngle = 0.1; // [rad]
    if (angle >= smallAngle) {
        return angle - std::sin(angle) * std::cos(angle);
    }
    // Expand through angle^11 to avoid cancellation for a shallow segment.
    const double square = angle * angle;
    double term = (2.0 / 3.0) * angle * square;
    double factor = term;
    for (int index = 2; index <= 5; ++index) {
        term *= -4.0 * square / ((2 * index) * (2 * index + 1));
        factor += term;
    }
    return factor;
}
} // namespace

Eclipse::Eclipse()
{
    rEqCustom = -1.0;
    return;
}

Eclipse::~Eclipse() = default;

/*! Reset the module to origina configuration values.

 */
void Eclipse::Reset(uint64_t CurrenSimNanos)
{
    this->previousUpdateNanos = CurrenSimNanos;
    this->scStateExtrapolation.reset();

    if (!this->sunInMsg.isLinked()) {
        bskLogger.bskError("Eclipse: sunInMsg must be linked to sun Spice state message.");
    }

    if (this->positionInMsgs.size() == 0) {
        bskLogger.bskError(
            "Eclipse: positionInMsgs is empty.  Must use addSpacecraftToModel() to add at least one spacecraft.");
    }

    if (this->planetInMsgs.size() == 0) {
        bskLogger.bskError("Eclipse: planetInMsgs is empty.  Must use addPlanetToModel() to add at least one planet.");
    }
}

/*! Enables or disables the extrapolation of the spacecraft state to the middle of the interval the next spacecraft
 update integrates, see extrapolateScStateToStepMidpoint(). It is disabled by default, in which case the spacecraft
 state message is used as written. The extrapolation assumes that the module and the spacecraft run at the same task
 rate with a constant spacecraft step; a warning is logged once if a spacecraft message was not written at the
 previous module update, which is typically a task rate mismatch. A mismatch is not always detectable, but a message
 that is not the output of the previous module update is never extrapolated.
 @param enable [-] true to extrapolate the spacecraft state to the middle of the step
 */
void Eclipse::setExtrapolateScStateToStepMidpoint(bool enable)
{
    this->scStateExtrapolation.setEnabled(enable);
}

/*! Returns whether the spacecraft state extrapolation is enabled.
 @return [-] true if the spacecraft state is extrapolated
 */
bool Eclipse::getExtrapolateScStateToStepMidpoint() const
{
    return this->scStateExtrapolation.isEnabled();
}

/*! This method reads the spacecraft state, spice planet states and the sun position from the messaging system.
 If enabled with setExtrapolateScStateToStepMidpoint(), the spacecraft state is extrapolated to the
 middle of the interval the next spacecraft update integrates, see extrapolateScStateToStepMidpoint().
 @param CurrentSimNanos [ns] current simulation time

 */
void Eclipse::readInputMessages(uint64_t CurrentSimNanos)
{
    if (!this->sunInMsg.isWritten()) {
        bskLogger.bskError("Eclipse: sunInMsg has not been written.");
    }
    // Check every spacecraft before extrapolation reads its write time.
    for (size_t scIdx = 0; scIdx < this->positionInMsgs.size(); ++scIdx) {
        if (!this->positionInMsgs[scIdx].isWritten()) {
            bskLogger.bskError("Eclipse: positionInMsgs[%zu] has not been written.", scIdx);
        }
    }

    this->scStateExtrapolation.prepareFromMessages(
        CurrentSimNanos, this->previousUpdateNanos, this->positionInMsgs, this->bskLogger);

    for (long unsigned int c = 0; c < this->positionInMsgs.size(); c++) {
        this->scStateBuffer.at(c) = this->scStateExtrapolation.applyMessage(
            this->positionInMsgs.at(c), CurrentSimNanos, this->previousUpdateNanos);
    }

    this->sunInMsgState =
        this->scStateExtrapolation.applyPlanetMessage(this->sunInMsg, CurrentSimNanos, this->previousUpdateNanos);

    for (size_t planetIdx = 0; planetIdx < this->planetInMsgs.size(); ++planetIdx) {
        auto& planetInMsg = this->planetInMsgs[planetIdx];
        if (!planetInMsg.isWritten()) {
            bskLogger.bskError("Eclipse: planetInMsgs[%zu] has not been written.", planetIdx);
        }
        this->planetBuffer[planetIdx] =
            this->scStateExtrapolation.applyPlanetMessage(planetInMsg, CurrentSimNanos, this->previousUpdateNanos);
        // Reject the system state even when the current geometry rules out an eclipse.
        const auto& name = this->planetBuffer[planetIdx].PlanetName;
        if (std::strncmp(name, "earth barycenter", sizeof(name)) == 0 || std::strncmp(name, "3", sizeof(name)) == 0) {
            bskLogger.bskError("Eclipse requires Earth's center. Use 'earth' for the planet and reserve the "
                               "Earth-Moon barycenter for point-mass gravity.");
        }
    }
}

/*! This method takes the computed illumination factors and outputs them to the
 messaging system.
 @param CurrentClock The current simulation time (used for time stamping)

 */
void Eclipse::writeOutputMessages(uint64_t CurrentClock)
{
    for (long unsigned int c = 0; c < this->eclipseOutMsgs.size(); c++) {
        EclipseMsgPayload tmpEclipseMsg = {};
        tmpEclipseMsg.illuminationFactor = this->eclipseIlluminationFactors.at(c);
        this->eclipseOutMsgs.at(c)->write(&tmpEclipseMsg, this->moduleID, CurrentClock);
    }
}

/*! @brief Compute the minimum illumination across occulting bodies for each spacecraft.
 @param CurrentSimNanos [ns] current simulation time
 */
void Eclipse::UpdateState(uint64_t CurrentSimNanos)
{
    this->readInputMessages(CurrentSimNanos);

    const Eigen::Vector3d r_HN_N(this->sunInMsgState.PositionVector);
    for (size_t scIdx = 0; scIdx < this->scStateBuffer.size(); ++scIdx) {
        const Eigen::Vector3d r_BN_N(this->scStateBuffer[scIdx].r_BN_N);
        const Eigen::Vector3d r_HB_N = r_HN_N - r_BN_N;
        const double sunDistanceSquared = r_HB_N.squaredNorm();
        double illumination = 1.0; // [-] full sunlight

        for (const auto& planet : this->planetBuffer) {
            // Validate every body even if another already blocks the entire Sun.
            const double planetRadius = this->getPlanetEquatorialRadius(planet.PlanetName);
            const Eigen::Vector3d r_PN_N(planet.PositionVector);
            const Eigen::Vector3d s_BP_N = r_BN_N - r_PN_N;
            if (illumination > 0.0 && s_BP_N.squaredNorm() < sunDistanceSquared) {
                illumination = std::min(illumination, this->computePercentIllumination(planetRadius, r_HB_N, s_BP_N));
            }
        }
        this->eclipseIlluminationFactors.at(scIdx) = illumination;
    }
    this->writeOutputMessages(CurrentSimNanos);
    this->previousUpdateNanos = CurrentSimNanos;
}

/*! @brief Compute the visible fraction of the solar disk for one occulting body.
 @param planetRadius [m] equatorial radius of the occulting body
 @param r_HB_N [m] position of the sun relative to the spacecraft
 @param s_BP_N [m] position of the spacecraft relative to the occulting body
 @return [-] illumination fraction, 0.0 for a total eclipse and 1.0 for no eclipse
 */
double Eclipse::computePercentIllumination(double planetRadius, Eigen::Vector3d r_HB_N, Eigen::Vector3d s_BP_N)
{
    double area = 0.0;
    double illuminationFraction = 1.0; // Initialise to value for no eclipse
    double normR_HB_N = r_HB_N.norm();
    double normS_BP_N = s_BP_N.norm();
    double a = safeAsin(REQ_SUN * 1000 / normR_HB_N); // apparent radius of sun
    double b = safeAsin(planetRadius / normS_BP_N);   // apparent radius of occulting body
    const Eigen::Vector3d sunDirection = r_HB_N / normR_HB_N;
    const Eigen::Vector3d planetDirection = -s_BP_N / normS_BP_N;
    // atan2 retains the angular separation when the disk centers nearly align.
    double c = std::atan2(sunDirection.cross(planetDirection).norm(), sunDirection.dot(planetDirection));

    // The order of these conditionals is important.
    // In particular (c < a + b) must check last to avoid testing
    // with implausible a, b and c values
    if (c <= b - a) { // total eclipse, including internal tangency and coincident equal disks
        illuminationFraction = 0.0;
    } else if (c <= a - b) { // annular eclipse, including internal tangency
        area = M_PI * b * b; // occulted area of the solar disk
        illuminationFraction = 1 - area / (M_PI * a * a);
    } else if (c < a + b) { // partial eclipse
        const double small = std::min(a, b);
        const double large = std::max(a, b);
        // Measure the common chord from the smaller disk. Factor c^2-large^2
        // so a small solar disk does not lose precision against a large planet.
        const double x = std::clamp(((c - large) * (c + large) + small * small) / (2.0 * c), -small, small);
        const double y = std::sqrt(std::max(0.0, (small - x) * (small + x)));
        const double smallAngle = std::atan2(y, x);
        const double largeAngle = std::atan2(y, c - x);
        // Compute the crescent directly when the gap is resolved. Scale by cos(b)
        // for the sensitivity of asin. Allow 15 eps for the two radii, 10 for
        // the separation and 7 for evaluating the scaled gap.
        const double roundoff = 32.0 * std::numeric_limits<double>::epsilon(); // [-]
        if (a < b && x < 0.0 && (c - (b - a)) * std::cos(b) > roundoff) {
            const double solarCap = a * a * circularSegmentFactor(std::atan2(y, -x));
            const double planetCap = b * b * circularSegmentFactor(largeAngle);
            return std::clamp((solarCap - planetCap) / (M_PI * a * a), 0.0, 1.0);
        }
        // Add two segment areas without subtracting large sector/triangle terms.
        area = small * small * circularSegmentFactor(smallAngle) + large * large * circularSegmentFactor(largeAngle);
        illuminationFraction = 1 - area / (a * a * M_PI);
    }
    return std::clamp(illuminationFraction, 0.0, 1.0);
}

/*!
    This method adds spacecraft state data message names to a vector, creates
    a new unique output message for the eclipse data message.
    @param tmpScMsg The state output message for the spacecraft for which to compute the eclipse data.

 */
void Eclipse::addSpacecraftToModel(Message<SCStatesMsgPayload>* tmpScMsg)
{
    this->positionInMsgs.push_back(tmpScMsg->addSubscriber());

    /* create output message */
    addOwnedMessage(this->ownedEclipseOutMsgs, this->eclipseOutMsgs);

    /* expand the sc state buffer vector */
    SCStatesMsgPayload scMsg{};
    this->scStateBuffer.push_back(scMsg);

    // Now that we know the number of output messages we can size and zero
    // the eclipse data vector
    this->eclipseIlluminationFactors.resize(this->eclipseOutMsgs.size());
}

/*! This method adds planet state data message names to a vector.
 @param tmpSpMsg The planet name

 */
void Eclipse::addPlanetToModel(Message<SpicePlanetStateMsgPayload>* tmpSpMsg)
{
    this->planetInMsgs.push_back(tmpSpMsg->addSubscriber());

    SpicePlanetStateMsgPayload tmpMsg{};
    this->planetBuffer.push_back(tmpMsg);
    return;
}

/*! This method return planet radii.
 @param  planetSpiceName The planet name according to the spice NAIF Integer ID codes.
 @return double  The equatorial radius in metres associated with the given planet name.
 */
double Eclipse::getPlanetEquatorialRadius(std::string planetSpiceName)
{
    if (planetSpiceName == "mercury") {
        return REQ_MERCURY * 1000.0; // [meters]
    } else if (planetSpiceName == "venus") {
        return REQ_VENUS * 1000.0;
    } else if (planetSpiceName == "earth") {
        return REQ_EARTH * 1000.0;
    } else if (planetSpiceName == "moon") {
        return REQ_MOON * 1000.0;
    } else if (planetSpiceName == "mars barycenter") {
        return REQ_MARS * 1000.0;
    } else if (planetSpiceName == "mars") {
        return REQ_MARS * 1000.0;
    } else if (planetSpiceName == "jupiter" || planetSpiceName == "jupiter barycenter") {
        return REQ_JUPITER * 1000.0;
    } else if (planetSpiceName == "saturn" || planetSpiceName == "saturn barycenter") {
        return REQ_SATURN * 1000.0;
    } else if (planetSpiceName == "uranus" || planetSpiceName == "uranus barycenter") {
        return REQ_URANUS * 1000.0;
    } else if (planetSpiceName == "neptune" || planetSpiceName == "neptune barycenter") {
        return REQ_NEPTUNE * 1000.0;
    } else if (planetSpiceName == "custom") {
        if (!std::isfinite(rEqCustom) || rEqCustom <= 0.0) {
            bskLogger.bskError("Eclipse: Invalid rEqCustom. The radius must be finite and positive.");
        }
        return rEqCustom;
    } else {
        bskLogger.bskError("Eclipse: unrecognized planetSpiceName.");
    }
}
