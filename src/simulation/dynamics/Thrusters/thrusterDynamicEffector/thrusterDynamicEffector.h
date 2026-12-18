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

#ifndef THRUSTER_DYNAMIC_EFFECTOR_H
#define THRUSTER_DYNAMIC_EFFECTOR_H

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "simulation/dynamics/Thrusters/thrusterCommand.h"
#include "simulation/dynamics/_GeneralModuleFiles/BodyToHubInfo.h"
#include "simulation/dynamics/_GeneralModuleFiles/THROperation.h"
#include "simulation/dynamics/_GeneralModuleFiles/THRSimConfig.h"
#include "simulation/dynamics/_GeneralModuleFiles/THRTimePair.h"
#include "simulation/dynamics/_GeneralModuleFiles/dynamicEffector.h"
#include "simulation/dynamics/_GeneralModuleFiles/stateData.h"

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
#include "architecture/msgPayloadDefC/THRArrayOnTimeCmdMsgPayload.h"
#include "architecture/msgPayloadDefCpp/THROutputMsgPayload.h"

#include "architecture/utilities/avsEigenMRP.h"
#include "architecture/utilities/bskLogging.h"
#include "simulation/dynamics/_GeneralModuleFiles/dynParamManager.h"
#include <Eigen/Dense>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

/*! @brief thruster dynamic effector class */
class ThrusterDynamicEffector final
    : public SysModel
    , public DynamicEffector
{
  public:
    ThrusterDynamicEffector();
    ~ThrusterDynamicEffector();
    void linkInStates(DynParamManager& states) override;
    void linkInProperties(DynParamManager& properties) override;
    void computeForceTorque(double integTime, double timeStep) override;
    void computeStateContribution(double integTime) override;
    void Reset(uint64_t CurrentSimNanos) override;
    void addThruster(std::shared_ptr<THRSimConfig> newThruster);
    void addThruster(std::shared_ptr<THRSimConfig> newThruster, Message<SCStatesMsgPayload>* bodyStateMsg);
    /** @brief Add a thruster with an attached-body reader, preserving source retention.
     * @param newThruster Thruster configuration to add
     * @param bodyStateReader State reader for the body carrying the thruster
     */
    void addThruster(std::shared_ptr<THRSimConfig> newThruster, ReadFunctor<SCStatesMsgPayload> bodyStateReader);
    void UpdateState(uint64_t CurrentSimNanos) override;
    void writeOutputMessages(uint64_t CurrentClock);
    bool ReadInputs(uint64_t currentSimNanos = UINT64_MAX);
    void ConfigureThrustRequests(double currentTime);
    void ComputeThrusterFire(const std::shared_ptr<THRSimConfig>& CurrentThruster, double currentTime);
    void ComputeThrusterShut(const std::shared_ptr<THRSimConfig>& CurrentThruster, double currentTime);
    void UpdateThrusterProperties();
    void computeBlowDownDecay(const std::shared_ptr<THRSimConfig>& CurrentThruster);

  public:
    ReadFunctor<THRArrayOnTimeCmdMsgPayload> cmdsInMsg;         //!< input message with thruster commands
    std::vector<Message<THROutputMsgPayload>*> thrusterOutMsgs; //!< output message vector for thruster data

    int stepsInRamp;                                         //!< class variable
    std::vector<std::shared_ptr<THRSimConfig>> thrusterData; //!< Thruster information
    std::vector<double> NewThrustCmds;                       //!< Incoming thrust commands
    double mDotTotal;                                        //!< kg/s Current mass flow rate of thrusters
    double fuelMass;                                         //!< kg Current total fuel mass of connected fuel tank
    double prevFireTime;                                     //!< s  Previous thruster firing time
    double thrFactorToTime(const std::shared_ptr<THRSimConfig>& thrData, std::vector<THRTimePair>* thrRamp);
    StateData* hubSigma;                       //!< pointer to the hub attitude states
    StateData* hubOmega;                       //!< pointer to the hub angular velocity states
    Eigen::MatrixXd* inertialPositionProperty; //!< [m] r_N inertial position relative to system spice zeroBase/refBase
    Eigen::MatrixXd* inertialAttitudeProperty; //!< attitude relative to inertial frame
    Eigen::MatrixXd* inertialAngVelocityProperty; //!< [rad/s] inertial angular velocity relative to inertial frame
    Eigen::Vector3d r_PcP_P; //!< [m] position vector of parent body CoM w.r.t. parent body frame origin (only used if
                             //!< thrusters attached to non-hub body)

    BSKLogger bskLogger; //!< BSK Logging

  private:
    void validateConfiguration(); //!< Validate dimensions before accessing thruster data or commands
    std::vector<THROutputMsgPayload> thrusterOutBuffer; //!< Message buffer for thruster data

    struct NozzleMount
    {
        ReadFunctor<SCStatesMsgPayload> pose;
        BodyToHubInfo geometry;
        std::optional<uint64_t> sampleTime; //!< [ns] Most recent pose matched to the parent.
        bool warned = false;
        bool ready() { return !this->pose.isLinked() || this->sampleTime.has_value(); }
    };
    std::vector<NozzleMount> mounts;
    friend class FuelTank;
    void prepareInitialFlow(const DynParamManager::InertialFrame& frame);
    bool previewInitialFlow = false; //!< Preview the initial command until the first accepted parent sample.
    std::vector<std::weak_ptr<std::function<void(double)>>> tankFlowCallbacks;
    double evaluateOperatingPoint(const std::shared_ptr<THRSimConfig>& nozzle, THROperation& ops, double time);
    void advanceOnRamp(const std::shared_ptr<THRSimConfig>& nozzle, THROperation& ops, double time);
    double advanceOffRamp(const std::shared_ptr<THRSimConfig>& nozzle, THROperation& ops, double time);
    void applyBlowdown(const std::shared_ptr<THRSimConfig>& nozzle, THROperation& ops) const;
    void linkMounts(DynParamManager& states);
    std::shared_ptr<DynParamManager::ExternalPoseReader> externalPoseReader;
    bool hasExternalMounts = false;
    const Eigen::MatrixXd* inertialVelocityProperty = nullptr;   //!< [m/s] Inertial velocity of the parent origin.
    const DynParamManager::InertialFrame* parentFrame = nullptr; //!< Parent epoch for sampling external mounts.

    struct Command
    {
        uint64_t epoch;               //!< [ns] Actuation time.
        std::vector<double> requests; //!< [s] Requested firing durations.
    };
    thrusterCommand::Input commandInput;
    std::vector<Command> pendingCommands; //!< Commands observed ahead of the parent spacecraft.
    void applyPendingCommands(double time);

    // Public output-message vectors are borrowed views; only these smart pointers own the messages.
    std::vector<std::unique_ptr<Message<THROutputMsgPayload>>> ownedThrusterOutMsgs; //!< Storage for thrusterOutMsgs.
};

#endif /* THRUSTER_DYNAMIC_EFFECTOR_H */
