/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#ifndef BASILISK_GROUND_TELESCOPE_H
#define BASILISK_GROUND_TELESCOPE_H

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/AccessMsgPayload.h"
#include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
#include "architecture/msgPayloadDefC/HingedRigidBodyMsgPayload.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/bskLogging.h"

#include <array>
#include <limits>
#include <stdint.h>
#include <string>

/*! @brief Track a ground-based telescope's connected target with a rate-limited alt-az mount.
 *  @note Each pair of axis values is ordered azimuth, elevation.
 */
class GroundTelescope : public SysModel
{
  public:
    GroundTelescope();

    /*! @brief Validate settings, restore the initial angles and publish a stationary mount.
     *  @param CurrentSimNanos [ns] Simulation time at reset.
     *  @throws BasiliskError If a configuration value is invalid.
     */
    void Reset(uint64_t CurrentSimNanos) override;

    /*! @brief Track the connected target or hold position when either gate is closed.
     *  @param CurrentSimNanos [ns] Current simulation time.
     *  @throws BasiliskError If time goes backwards, the configuration is invalid or the current position
     *      lies outside the travel limits.
     */
    void UpdateState(uint64_t CurrentSimNanos) override;

    /*! @brief Compute a lower bound on the time to slew one axis to a stationary target.
     *  @param distance [rad] Signed angular displacement.
     *  @param maxRate [rad/s] Positive speed limit.
     *  @return [s] Minimum slew duration, excluding the proportional approach.
     *  @throws BasiliskError If either input is nonfinite or the speed limit is not positive.
     */
    static double slewDuration(double distance, double maxRate);

    /*! @brief Compute angular separation on the sky, including near alignment and zenith.
     *  @param firstAngles [rad] First azimuth and elevation.
     *  @param secondAngles [rad] Second azimuth and elevation.
     *  @return [rad] Separation in the range zero to pi.
     */
    static double angularSeparation(std::array<double, 2> firstAngles, std::array<double, 2> secondAngles);

    /*! @brief Set the speed limits for both axes.
     *  @param value [rad/s] Positive azimuth and elevation speed limits.
     */
    void setMaxRate(std::array<double, 2> value) { this->maxRate = value; }

    /*! @brief Read the speed limits for both axes.
     *  @return [rad/s] Positive azimuth and elevation speed limits.
     */
    std::array<double, 2> getMaxRate() const { return this->maxRate; }

    /*! @brief Set the proportional tracking gains.
     *  @param value [1/s] Positive azimuth and elevation gains.
     */
    void setTrackingGain(std::array<double, 2> value) { this->trackingGain = value; }

    /*! @brief Read the proportional tracking gains.
     *  @return [1/s] Positive azimuth and elevation gains.
     */
    std::array<double, 2> getTrackingGain() const { return this->trackingGain; }

    /*! @brief Set the azimuth travel limits.
     *  @param value [rad] Lower and upper unwrapped azimuth bounds.
     *  @note Reset checks the initial azimuth. UpdateState also checks the current unwrapped azimuth.
     */
    void setAzimuthLimits(std::array<double, 2> value) { this->azimuthLimits = value; }

    /*! @brief Read the azimuth travel limits.
     *  @return [rad] Lower and upper unwrapped azimuth bounds.
     */
    std::array<double, 2> getAzimuthLimits() const { return this->azimuthLimits; }

    /*! @brief Set the elevation travel limits.
     *  @param value [rad] Lower and upper elevation bounds.
     *  @note Reset checks the initial elevation. UpdateState also checks the current elevation.
     */
    void setElevationLimits(std::array<double, 2> value) { this->elevationLimits = value; }

    /*! @brief Read the elevation travel limits.
     *  @return [rad] Lower and upper elevation bounds.
     */
    std::array<double, 2> getElevationLimits() const { return this->elevationLimits; }

    /*! @brief Set the initial mount angles.
     *  @param value [rad] Azimuth and elevation to restore at reset.
     */
    void setInitialAngles(std::array<double, 2> value) { this->initialAngles = value; }

    /*! @brief Read the initial mount angles.
     *  @return [rad] Azimuth and elevation to restore at reset.
     */
    std::array<double, 2> getInitialAngles() const { return this->initialAngles; }

    /*! @brief Set the pointing tolerance.
     *  @param value [rad] Maximum sky separation for tracking.
     */
    void setPointingTolerance(double value) { this->pointingTolerance = value; }

    /*! @brief Read the pointing tolerance.
     *  @return [rad] Maximum sky separation for tracking.
     */
    double getPointingTolerance() const { return this->pointingTolerance; }

    /*! @brief Set the tracking rate tolerance.
     *  @param value [rad/s] Maximum rate error on each axis for tracking.
     */
    void setRateTolerance(double value) { this->rateTolerance = value; }

    /*! @brief Read the tracking rate tolerance.
     *  @return [rad/s] Maximum rate error on each axis for tracking.
     */
    double getRateTolerance() const { return this->rateTolerance; }

    /*! @brief Set the input freshness limit.
     *  @param value [s] Maximum age of either input, inclusive.
     */
    void setMaxInputAge(double value) { this->maxInputAge = value; }

    /*! @brief Read the input freshness limit.
     *  @return [s] Maximum age of either input, inclusive.
     */
    double getMaxInputAge() const { return this->maxInputAge; }

    /*! @brief Read the current pointing error.
     *  @return [rad] Sky separation from the target, or NaN without a usable target.
     */
    double getPointingError() const { return this->pointingError; }

    /*! @brief Read the current mount state.
     *  @return IDLE, WAITING, SLEWING or TRACKING.
     */
    std::string getStatus() const { return this->status; }

    /*! @brief Read the cause of a tracking interruption.
     *  @return Reason for waiting, or an empty string in other states.
     */
    std::string getReason() const { return this->reason; }

    /*! @brief Read the current mount angles.
     *  @return [rad] Actual unwrapped azimuth and elevation.
     */
    std::array<double, 2> getAngles() const { return this->angles; }

    /*! @brief Read the current mount rates.
     *  @return [rad/s] Actual azimuth and elevation rates.
     */
    std::array<double, 2> getRates() const { return this->rates; }

    ReadFunctor<AccessMsgPayload> accessInMsg;           //!< Geometric access, target angles and angular rates.
    ReadFunctor<DeviceStatusMsgPayload> visibilityInMsg; //!< Optical gate for the same target.
    Message<HingedRigidBodyMsgPayload> azimuthOutMsg;    //!< Actual azimuth and rate.
    Message<HingedRigidBodyMsgPayload> elevationOutMsg;  //!< Actual elevation and rate.

    BSKLogger bskLogger; //!< Basilisk logger.

  private:
    struct Target
    {
        std::array<double, 2> angles{};
        std::array<double, 2> rates{};
    };

    void validateConfiguration();
    bool sampleSources();
    bool readTarget(uint64_t currentSimNanos, Target& target);
    void move(double duration, const Target& target);
    void writeOutputs(uint64_t currentSimNanos);

    std::array<double, 2> maxRate = { 0.1, 0.1 };           //!< [rad/s] Positive speed limits for both axes.
    std::array<double, 2> trackingGain = { 0.5, 0.5 };      //!< [1/s] Proportional gains for both axes.
    std::array<double, 2> azimuthLimits = { -MPI, MPI };    //!< [rad] Lower and upper azimuth limits.
    std::array<double, 2> elevationLimits = { 0.0, MPI_2 }; //!< [rad] Lower and upper elevation limits.
    std::array<double, 2> initialAngles = { 0.0, 0.0 };     //!< [rad] Initial azimuth and elevation.
    double pointingTolerance = 0.002;                       //!< [rad] Maximum sky separation for tracking.
    double rateTolerance = 0.002;                           //!< [rad/s] Maximum rate error on each axis for tracking.
    double maxInputAge = 1.0;                               //!< [s] Maximum age of either input, inclusive.

    double pointingError = std::numeric_limits<double>::quiet_NaN(); //!< [rad] Sky separation or NaN when unavailable.
    std::string status = "IDLE";                                     //!< IDLE, WAITING, SLEWING or TRACKING.
    std::string reason; //!< Reason for waiting, empty when idle or following a target.

    std::array<double, 2> angles{}; //!< [rad] Current mount angles.
    std::array<double, 2> rates{};  //!< [rad/s] Current mount rates.
    uint64_t lastTime = 0;          //!< [ns] Previous sample time.
    bool wasAvailable = false;
    ReadFunctor<AccessMsgPayload> previousAccess;
    ReadFunctor<DeviceStatusMsgPayload> previousVisibility;
};

#endif
