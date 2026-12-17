/*
 ISC License

 Copyright (c) 2022, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef THRUSTER_STATE_EFFECTOR_H
#define THRUSTER_STATE_EFFECTOR_H

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "simulation/dynamics/Thrusters/thrusterCommand.h"
#include "simulation/dynamics/_GeneralModuleFiles/BodyToHubInfo.h"
#include "simulation/dynamics/_GeneralModuleFiles/THROperation.h"
#include "simulation/dynamics/_GeneralModuleFiles/THRSimConfig.h"
#include "simulation/dynamics/_GeneralModuleFiles/stateData.h"
#include "simulation/dynamics/_GeneralModuleFiles/stateEffector.h"

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
#include "architecture/msgPayloadDefC/THRArrayOnTimeCmdMsgPayload.h"
#include "architecture/msgPayloadDefCpp/THROutputMsgPayload.h"

#include "architecture/utilities/avsEigenMRP.h"
#include "architecture/utilities/bskLogging.h"
#include "simulation/dynamics/_GeneralModuleFiles/dynParamManager.h"
#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

/*! @brief thruster dynamic effector class */
class ThrusterStateEffector final
    : public StateEffector
    , public SysModel
{
  public:
    ThrusterStateEffector();
    ~ThrusterStateEffector();
    void Reset(uint64_t CurrentSimNanos);
    bool ReadInputs(uint64_t currentSimNanos = UINT64_MAX);
    void writeOutputStateMessages(uint64_t CurrentClock);
    void registerStates(DynParamManager& states); //!< Method for the effector to register its states
    void linkInStates(DynParamManager& states);   //!< Method for the effector to get access of other states
    void computeDerivatives(double integTime,
                            Eigen::Vector3d rDDot_BN_N,
                            Eigen::Vector3d omegaDot_BN_B,
                            Eigen::MRPd sigma_BN); //!< Method for each stateEffector to calculate derivatives
    void calcForceTorqueOnBody(double integTime, Eigen::Vector3d omega_BN_B);
    void updateContributions(double integTime,
                             BackSubMatrices& backSubContr,
                             Eigen::MRPd sigma_BN,
                             Eigen::Vector3d omega_BN_B,
                             Eigen::Vector3d g_N); //!< Method to pass the forces and torques onto the hub
    void updateEffectorMassProps(double integTime);
    void UpdateState(uint64_t CurrentSimNanos);

    void addThruster(std::shared_ptr<THRSimConfig> newThruster); //!< Add a new thruster to the thruster set
    void addThruster(std::shared_ptr<THRSimConfig> newThruster,
                     Message<SCStatesMsgPayload>* bodyStateMsg); //!< (overloaded) Add a new thruster to the thruster
                                                                 //!< set connect to a body different than the hub
    /** @brief Add a thruster with an attached-body reader, preserving source retention.
     * @param newThruster Thruster configuration to add
     * @param bodyStateReader State reader for the body carrying the thruster
     */
    void addThruster(std::shared_ptr<THRSimConfig> newThruster, ReadFunctor<SCStatesMsgPayload> bodyStateReader);
    void ConfigureThrustRequests();
    void UpdateThrusterProperties();
    /**
     * @brief Copy the thruster configuration collection.
     * @return A vector of shared pointers to the effector's live thruster configurations.
     * @note Changing the returned vector does not change the effector's collection;
     * the pointed-to configuration objects remain shared with the effector.
     */
    std::vector<std::shared_ptr<THRSimConfig>> getThrusterData() const { return this->thrusterData; }

    /**
     * @brief Get the number of configured thrusters.
     * @return Number of entries in the thruster collection.
     */
    size_t getThrusterCount() const { return this->thrusterData.size(); }

    /**
     * @brief Access a thruster configuration by index.
     * @param index Zero-based index of the thruster.
     * @return Shared pointer to the effector's live thruster configuration.
     * @throws std::out_of_range If the index is outside the collection.
     */
    std::shared_ptr<THRSimConfig> getThrusterAt(size_t index) const { return this->thrusterData.at(index); }

    /**
     * @brief Replace a thruster configuration before topology is frozen.
     * @param index Zero-based index of the thruster to replace.
     * @param thruster Shared configuration stored in the existing entry.
     * @throws std::logic_error If the effector topology is frozen.
     * @throws std::out_of_range If the index is outside the collection.
     */
    void setThrusterAt(size_t index, std::shared_ptr<THRSimConfig> thruster)
    {
        this->requireMutableTopology("ThrusterStateEffector::setThrusterAt");
        this->thrusterData.at(index) = std::move(thruster);
    }

  public:
    // Input and output messages
    ReadFunctor<THRArrayOnTimeCmdMsgPayload> cmdsInMsg;         //!< input message with thruster commands
    std::vector<Message<THROutputMsgPayload>*> thrusterOutMsgs; //!< output message vector for thruster data
    std::vector<double> NewThrustCmds;                          //!< Incoming thrust commands

    // State information
    std::vector<double> kappaInit; //!< [] Vector of initial thruster states
    std::string nameOfKappaState;  //!< Identifier for the kappa state data container

    // State structures
    StateData* hubSigma = nullptr;             //!< pointer to hub attitude states
    StateData* hubOmega;                       //!< pointer to hub angular velocity states
    StateData* kappaState = nullptr;           //!< Registered thrust-factor state, absent for an empty effector.
    Eigen::MatrixXd* inertialPositionProperty; //!< [m] r_N inertial position relative to system spice zeroBase/refBase
    Eigen::Vector3d r_PcP_P; //!< [m] position vector of parent body CoM w.r.t. parent body frame origin (only used if
                             //!< thrusters attached to non-hub body)

    BSKLogger bskLogger; //!< BSK Logging

    // Mass flow rate
    double mDotTotal = 0.0; //!< [kg/s] Current mass flow rate of thrusters

  private:
    std::vector<std::shared_ptr<THRSimConfig>> thrusterData; //!< Thruster information
    void validateConfiguration();   //!< Validate dimensions before accessing thruster data or commands
    void validateRegisteredCount(); //!< Reject changes to the number of registered thrust-factor states
    void applyPrescribedCommands(uint64_t epoch);
    void prepareStep(uint64_t start, uint64_t end);
    double thrustFactor(size_t index) const;
    double loadFactor(size_t index) const;
    enum class LoadEvaluation
    {
        Stage,
        Accepted
    };
    void evaluateThrusterLoads(const Eigen::Vector3d& omega_BN_B,
                               Eigen::Vector3d& force_B,
                               Eigen::Vector3d& torquePntB_B,
                               LoadEvaluation evaluation);
    void updateThrusterLoads(const Eigen::Vector3d& omega_BN_B);
    std::optional<std::size_t> registeredThrusterCount; //!< Thruster count after successful state registration

    std::vector<ReadFunctor<SCStatesMsgPayload>>
        attachedBodyInMsgs; //!< vector of body states message where the thrusters attach to
    // An external mount has no transform until the hub and platform poses share an epoch.
    std::vector<std::optional<BodyToHubInfo>> bodyToHubInfo;
    bool hasExternalMounts = false;
    std::optional<uint64_t> initialFlowEpoch; //!< [ns] Reset epoch for flow before hub kinematics are available.
    const Eigen::MatrixXd* inertialVelocityProperty = nullptr; //!< [m/s] Inertial velocity of the hub origin.
    // Tanks own their callbacks so destroying a tank cannot leave a dangling observer.
    friend class FuelTank;
    std::vector<std::weak_ptr<std::function<void(double)>>> tankFlowCallbacks;

    struct Firing
    {
        uint64_t cutoff = 0;   //!< [ns] Exclusive end of this firing.
        double duration = 0.0; //!< [s] Accepted on-time request.
        uint64_t count = 0;    //!< Number of firings from idle.
    };
    struct Command
    {
        uint64_t epoch;               //!< [ns] Message write time.
        std::vector<double> requests; //!< [s] Requested on-times.
        bool reset = false;           //!< Clear schedule and counters at this tick, preserving earlier impulse.
    };
    struct NozzleStep
    {
        Firing firing;
        double finalFactor;   //!< [-] Analytical endpoint of the thrust response.
        double averageFactor; //!< [-] Factor for loads and propellant use during the step.
        double rate;          //!< [1/s] Equivalent rate for the registered state.
    };
    void applyRequest(size_t index, uint64_t epoch, double request, double factor, Firing& firing) const;
    void acceptCommand(uint64_t epoch, const std::vector<double>& requests);
    void publishFirings();
    thrusterCommand::Input commandInput;
    std::vector<Command> pendingCommands; //!< Messages ahead of the accepted spacecraft time.
    std::vector<Firing> acceptedFirings;
    std::vector<NozzleStep> steps;
    std::optional<uint64_t> stepEnd; //!< [ns] Target for the prepared nozzle responses.
    static uint64_t effectorID;      //!< [] ID number of this panel

    // Public output-message vectors are borrowed views; only these smart pointers own the messages.
    std::vector<std::unique_ptr<Message<THROutputMsgPayload>>> ownedThrusterOutMsgs; //!< Storage for thrusterOutMsgs.
};

#endif /* THRUSTER_STATE_EFFECTOR_H */
