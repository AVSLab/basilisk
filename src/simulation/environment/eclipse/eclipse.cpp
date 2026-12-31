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
#include "architecture/utilities/avsEigenSupport.h"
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
    this->scStateExtrapolation.prepareFromMessages(
        CurrentSimNanos, this->previousUpdateNanos, this->positionInMsgs, this->bskLogger);

    for (long unsigned int c = 0; c < this->positionInMsgs.size(); c++) {
        this->scStateBuffer.at(c) = this->scStateExtrapolation.applyMessage(
            this->positionInMsgs.at(c), CurrentSimNanos, this->previousUpdateNanos);
    }

    this->sunInMsgState =
        this->scStateExtrapolation.applyPlanetMessage(this->sunInMsg, CurrentSimNanos, this->previousUpdateNanos);

    for (long unsigned int c = 0; c < this->planetInMsgs.size(); c++) {
        this->planetBuffer[c] = this->scStateExtrapolation.applyPlanetMessage(
            this->planetInMsgs[c], CurrentSimNanos, this->previousUpdateNanos);
        // Reject the system state even when the current geometry rules out an eclipse.
        const auto& name = this->planetBuffer[c].PlanetName;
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

/*! This method governs the calculation and checking for eclipse
 conditions.
 @param CurrentSimNanos The current clock time for the simulation

 */
void Eclipse::UpdateState(uint64_t CurrentSimNanos)
{
    this->readInputMessages(CurrentSimNanos);

    // A lot of different vectors here. The below letters denote frames
    // P: planet frame
    // B: spacecraft body frame
    // N: inertial frame
    // H: sun (helio) frame
    Eigen::Vector3d r_PN_N(0.0, 0.0, 0.0);                      // r_planet
    Eigen::Vector3d r_HN_N(this->sunInMsgState.PositionVector); // r_sun
    Eigen::Vector3d r_BN_N(0.0, 0.0, 0.0);                      // r_sc
    Eigen::Vector3d s_BP_N(0.0, 0.0, 0.0);                      // s_sc wrt planet
    Eigen::Vector3d s_HP_N(0.0, 0.0, 0.0);                      // s_sun wrt planet
    Eigen::Vector3d r_HB_N(0.0, 0.0, 0.0);                      // r_sun wrt sc
    std::vector<SCStatesMsgPayload>::iterator scIt;
    std::vector<SpicePlanetStateMsgPayload>::iterator planetIt;

    // Index to assign the illuminationFactor for each body position (S/C)
    // being tracked
    size_t scIdx = 0;

    for (scIt = this->scStateBuffer.begin(); scIt != this->scStateBuffer.end(); scIt++) {
        double tmpIlluminationFactor = 1.0; // 1.0 means 100% illumination (no eclipse)
        double eclipsePlanetDistance = 0.0;
        int64_t eclipsePlanetKey = -1;
        r_BN_N = cArray2EigenVector3d(scIt->r_BN_N);

        // Find the closest planet if there is one
        int idx = 0;
        for (planetIt = this->planetBuffer.begin(); planetIt != this->planetBuffer.end(); planetIt++) {
            r_PN_N = cArray2EigenVector3d(planetIt->PositionVector);
            s_HP_N = r_HN_N - r_PN_N;
            r_HB_N = r_HN_N - r_BN_N;
            s_BP_N = r_BN_N - r_PN_N;

            // If spacecraft is closer to sun than planet
            // then eclipse not possible
            if (r_HB_N.norm() < s_HP_N.norm()) {
                idx++;
                continue;
            } else {
                // Find the closest planet and save its distance and vector index slot
                if (s_BP_N.norm() < eclipsePlanetDistance || eclipsePlanetKey < 0) {
                    eclipsePlanetDistance = s_BP_N.norm();
                    eclipsePlanetKey = idx;
                }
                idx++;
            }
        }

        // If planetkey is not -1 then we have a planet for which
        // we compute the eclipse conditions
        if (eclipsePlanetKey >= 0) {
            const size_t planetIndex = static_cast<size_t>(eclipsePlanetKey);
            r_PN_N = cArray2EigenVector3d(this->planetBuffer[planetIndex].PositionVector);
            s_BP_N = r_BN_N - r_PN_N;
            r_HB_N = r_HN_N - r_BN_N;
            s_HP_N = r_HN_N - r_PN_N;

            double s = s_BP_N.norm();
            std::string plName(this->planetBuffer[planetIndex].PlanetName);
            double planetRadius = this->getPlanetEquatorialRadius(plName);
            double f_1 = safeAsin((REQ_SUN * 1000 + planetRadius) / s_HP_N.norm());
            double f_2 = safeAsin((REQ_SUN * 1000 - planetRadius) / s_HP_N.norm());
            double s_0 = (-s_BP_N.dot(s_HP_N)) / s_HP_N.norm();
            double c_1 = s_0 + planetRadius / sin(f_1);
            double c_2 = s_0 - planetRadius / sin(f_2);
            double l = safeSqrt(s * s - s_0 * s_0);
            double l_1 = c_1 * tan(f_1);
            double l_2 = c_2 * tan(f_2);

            if (fabs(l) < fabs(l_2)) {
                if (c_2 < 0) { // total eclipse
                    tmpIlluminationFactor = this->computePercentIllumination(planetRadius, r_HB_N, s_BP_N);
                } else { // c_2 > 0 // annular
                    tmpIlluminationFactor = this->computePercentIllumination(planetRadius, r_HB_N, s_BP_N);
                }
            } else if (fabs(l) < fabs(l_1)) { // partial
                tmpIlluminationFactor = this->computePercentIllumination(planetRadius, r_HB_N, s_BP_N);
            }
        }
        this->eclipseIlluminationFactors.at(scIdx) = tmpIlluminationFactor;
        scIdx++;
    }
    this->writeOutputMessages(CurrentSimNanos);
    this->previousUpdateNanos = CurrentSimNanos;
}

/*! @brief Compute the visible fraction of the solar disk given an eclipse.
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
        if (rEqCustom <= 0.0) {
            bskLogger.bskError("Eclipse: Invalid rEqCustom set.");
        } else {
            return rEqCustom;
        }
    } else {
        bskLogger.bskError("Eclipse: unrecognized planetSpiceName.");
    }
}
