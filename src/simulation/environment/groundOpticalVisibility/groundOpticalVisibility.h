/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#ifndef BASILISK_GROUND_OPTICAL_VISIBILITY_H
#define BASILISK_GROUND_OPTICAL_VISIBILITY_H

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
#include "architecture/msgPayloadDefC/EclipseMsgPayload.h"
#include "architecture/msgPayloadDefC/GroundStateMsgPayload.h"
#include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
#include "architecture/msgPayloadDefC/SpicePlanetStateMsgPayload.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/bskLogging.h"

#include <limits>
#include <stdint.h>
#include <string>

/*! @brief Evaluate optical observing conditions for one station and target.
 *  @note All positions must share an inertial frame and origin. Geometric access is a separate gate.
 */
class GroundOpticalVisibility : public SysModel
{
  public:
    GroundOpticalVisibility();

    /*! @brief Validate the thresholds, clear diagnostics and publish a closed gate.
     *  @param CurrentSimNanos [ns] Simulation time at reset.
     *  @throws BasiliskError If a threshold or the input age limit is invalid.
     */
    void Reset(uint64_t CurrentSimNanos) override;

    /*! @brief Evaluate the current geometry and publish the optical gate.
     *  @param CurrentSimNanos [ns] Current simulation time.
     *  @throws BasiliskError If a runtime configuration change is invalid.
     */
    void UpdateState(uint64_t CurrentSimNanos) override;

    /*! @brief Set the station darkness threshold.
     *  @param value [rad] Maximum Sun elevation at the station.
     */
    void setMaxSunElevation(double value) { this->maxSunElevation = value; }

    /*! @brief Read the station darkness threshold.
     *  @return [rad] Maximum Sun elevation at the station.
     */
    double getMaxSunElevation() const { return this->maxSunElevation; }

    /*! @brief Set the Sun separation threshold.
     *  @param value [rad] Minimum angular separation of the target and Sun at the station.
     */
    void setMinSunSeparation(double value) { this->minSunSeparation = value; }

    /*! @brief Read the Sun separation threshold.
     *  @return [rad] Minimum angular separation of the target and Sun at the station.
     */
    double getMinSunSeparation() const { return this->minSunSeparation; }

    /*! @brief Set the target illumination threshold.
     *  @param value [-] Minimum fraction of the solar disk visible at the target.
     */
    void setMinIlluminationFraction(double value) { this->minIlluminationFraction = value; }

    /*! @brief Read the target illumination threshold.
     *  @return [-] Minimum fraction of the solar disk visible at the target.
     */
    double getMinIlluminationFraction() const { return this->minIlluminationFraction; }

    /*! @brief Set the input freshness limit.
     *  @param value [s] Maximum age of each input, inclusive.
     */
    void setMaxInputAge(double value) { this->maxInputAge = value; }

    /*! @brief Read the input freshness limit.
     *  @return [s] Maximum age of each input, inclusive.
     */
    double getMaxInputAge() const { return this->maxInputAge; }

    /*! @brief Read the Sun elevation at the station.
     *  @return [rad] Solar elevation above the horizon, or NaN for invalid inputs.
     */
    double getSunElevation() const { return this->sunElevation; }

    /*! @brief Read the angular separation from the Sun.
     *  @return [rad] Target/Sun angle at the station, or NaN for invalid inputs.
     */
    double getSunSeparation() const { return this->sunSeparation; }

    /*! @brief Read the target phase angle.
     *  @return [rad] Sun/station angle at the target, or NaN for invalid inputs.
     */
    double getPhaseAngle() const { return this->phaseAngle; }

    /*! @brief Read the target illumination fraction.
     *  @return [-] Unocculted fraction of the solar disk, or NaN for invalid inputs.
     */
    double getIlluminationFraction() const { return this->illuminationFraction; }

    /*! @brief Read the input validity flag.
     *  @return True when all inputs are current and the geometry is defined.
     */
    bool getInputsValid() const { return this->inputsValid; }

    /*! @brief Read the station darkness flag.
     *  @return True when the Sun is at or below the maximum elevation.
     */
    bool getDarkEnough() const { return this->darkEnough; }

    /*! @brief Read the Sun separation flag.
     *  @return True when the target meets the Sun separation threshold.
     */
    bool getSunSeparated() const { return this->sunSeparated; }

    /*! @brief Read the illumination flag.
     *  @return True when the target meets the illumination threshold.
     */
    bool getIlluminatedEnough() const { return this->illuminatedEnough; }

    /*! @brief Read the optical visibility flag.
     *  @return True when the inputs are valid and all optical conditions pass.
     */
    bool getVisible() const { return this->visible; }

    /*! @brief Read the reason for a closed optical gate.
     *  @return Input problem or failed gate names, or an empty string on success.
     */
    std::string getReason() const { return this->reason; }

    ReadFunctor<GroundStateMsgPayload> groundStateInMsg; //!< Inertial station position and local up direction.
    ReadFunctor<SCStatesMsgPayload> targetStateInMsg;    //!< Inertial target position.
    ReadFunctor<SpicePlanetStateMsgPayload> sunInMsg;    //!< Inertial Sun position.
    ReadFunctor<EclipseMsgPayload> eclipseInMsg;         //!< Target illumination from the eclipse model.
    Message<DeviceStatusMsgPayload> visibilityOutMsg;    //!< On when all optical conditions pass.

    BSKLogger bskLogger; //!< Basilisk logger.

  private:
    void validateConfiguration();
    void clearDiagnostics();
    void evaluateGeometry();
    void writeOutput(uint64_t currentSimNanos);

    double maxSunElevation = -12.0 * D2R;  //!< [rad] Maximum Sun elevation at the station.
    double minSunSeparation = 30.0 * D2R;  //!< [rad] Minimum target/Sun angular separation.
    double minIlluminationFraction = 0.99; //!< [-] Minimum unocculted fraction of the solar disk.
    double maxInputAge = 1.0;              //!< [s] Maximum age of each input, inclusive.

    double sunElevation = std::numeric_limits<double>::quiet_NaN();  //!< [rad] Solar elevation above the horizon.
    double sunSeparation = std::numeric_limits<double>::quiet_NaN(); //!< [rad] Target/Sun angle at the station.
    double phaseAngle = std::numeric_limits<double>::quiet_NaN();    //!< [rad] Sun/station angle at the target.
    double illuminationFraction = std::numeric_limits<double>::quiet_NaN(); //!< [-] Unocculted solar disk fraction.
    bool inputsValid = false;               //!< All inputs are current and the geometry is defined.
    bool darkEnough = false;                //!< Station meets the darkness requirement.
    bool sunSeparated = false;              //!< Target meets the Sun separation requirement.
    bool illuminatedEnough = false;         //!< Target meets the illumination requirement.
    bool visible = false;                   //!< All optical gates pass.
    std::string reason = "awaiting_update"; //!< Missing input or failed gate names, empty on success.
};

#endif
