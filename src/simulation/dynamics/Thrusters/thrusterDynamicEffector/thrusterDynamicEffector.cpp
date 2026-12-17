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

#include <iostream>

#include "architecture/messaging/ownedMessage.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include "simulation/dynamics/Thrusters/thrusterMomentum.h"
#include "simulation/dynamics/Thrusters/thrusterOutput.h"
#include "thrusterDynamicEffector.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace {
// Allow for rounding when stage times and command or ramp boundaries are computed separately.
double timeTolerance(double time)
{
    return 4.0 * std::numeric_limits<double>::epsilon() * std::abs(time); // [s]
}

// Refresh only the nozzle's operating data. The aggregate loads belong to the dynamics evaluation.
thrusterOutput::NozzleLoad updateNozzleLoad(THRSimConfig& nozzle, const BodyToHubInfo& mount)
{
    auto& ops = nozzle.ThrustOps;
    const auto load = thrusterOutput::nozzleLoad(nozzle, mount, ops.ThrustFactor, ops.thrustBlowDownFactor);
    eigenVector3d2CArray(load.force_B, ops.opThrustForce_B);
    eigenVector3d2CArray(load.torquePntB_B, ops.opThrustTorquePntB_B);
    return load;
}

// The tank and the momentum flux use the same nominal thrust before magnitude dispersion.
double nozzleMassFlow(const THRSimConfig& nozzle, const THROperation& ops)
{
    if (nozzle.steadyIsp * ops.IspFactor * ops.ispBlowDownFactor > 0.0) {
        return nozzle.MaxThrust * ops.ThrustFactor * ops.thrustBlowDownFactor /
               (EARTH_GRAV * nozzle.steadyIsp * ops.IspFactor * ops.ispBlowDownFactor);
    }
    return 0.0; // [kg/s]
}
}

/*! The Constructor.*/
ThrusterDynamicEffector::ThrusterDynamicEffector()
    : stepsInRamp(30)
    , mDotTotal(0.0)
    , fuelMass(-1.0)
    , prevFireTime(0.0)
{
    CallCounts = 0;
    forceExternal_B.fill(0.0);
    torqueExternalPntB_B.fill(0.0);
    forceExternal_N.fill(0.0);
    this->r_PcP_P.setZero();
    this->stateDerivContribution.resize(1);
    this->stateDerivContribution.setZero();

    /* this effector can be attached onto a state effector */
    this->isAttachableToStateEffector = true;
    return;
}

/*! The destructor. */
ThrusterDynamicEffector::~ThrusterDynamicEffector() = default;

/*! This method is used to reset the module.
 *
 * @param[in] CurrentSimNanos [ns] Current simulation time.
 */
void ThrusterDynamicEffector::Reset(uint64_t CurrentSimNanos)
{
    this->validateConfiguration();
    this->NewThrustCmds.assign(this->thrusterData.size(), 0.0); // [s]
    // Retain observed commands from the elapsed part of a slower spacecraft step.
    while (!this->pendingCommands.empty() && this->pendingCommands.back().epoch >= CurrentSimNanos) {
        this->pendingCommands.pop_back();
    }
    this->commandInput.reset(CurrentSimNanos);
    mDotTotal = 0.0;

    return;
}

/*! This method is here to write the output message structure into the specified
 message.
 @param CurrentClock The current time used for time-stamping the message

 */
void ThrusterDynamicEffector::writeOutputMessages(uint64_t CurrentClock)
{
    size_t idx = 0;

    THROutputMsgPayload tmpThruster;
    for (const auto& it : this->thrusterData) {
        auto& mount = this->mounts.at(idx);
        if (!mount.ready()) {
            ++idx;
            continue;
        }
        // A pose, ramp or blowdown factor can change after the last force stage.
        if (this->parentFrame && this->parentFrame->acceptedTimeNanos) {
            updateNozzleLoad(*it, mount.geometry);
        }
        tmpThruster = this->thrusterOutMsgs[idx]->zeroMsgPayload;
        eigenVector3d2CArray(it->thrLoc_B, tmpThruster.thrusterLocation);
        eigenVector3d2CArray(it->thrDir_B, tmpThruster.thrusterDirection);
        tmpThruster.maxThrust = it->MaxThrust;
        tmpThruster.thrustFactor = it->ThrustOps.ThrustFactor;
        tmpThruster.thrustBlowDownFactor = it->ThrustOps.thrustBlowDownFactor;
        tmpThruster.ispBlowDownFactor = it->ThrustOps.ispBlowDownFactor;
        tmpThruster.thrustForce = v3Norm(it->ThrustOps.opThrustForce_B);
        v3Copy(it->ThrustOps.opThrustForce_B, tmpThruster.thrustForce_B);
        v3Copy(it->ThrustOps.opThrustTorquePntB_B, tmpThruster.thrustTorquePntB_B);

        this->thrusterOutMsgs[idx]->write(&tmpThruster, this->moduleID, CurrentClock);

        idx++;
    }
}

/*! @brief Validate configuration dimensions before initialization or command processing. */
void ThrusterDynamicEffector::validateConfiguration()
{
    if (this->cmdsInMsg.isLinked() && this->thrusterData.size() > MAX_EFF_CNT) {
        this->bskLogger.bskError(
            "ThrusterDynamicEffector: a linked cmdsInMsg supports at most MAX_EFF_CNT (%d) thrusters.", MAX_EFF_CNT);
    }
}

/*! @brief Read the incoming command message and populate the thruster command vector.
 * @param currentSimNanos [ns] Latest eligible write time. Omit for an untimed manual read.
 * @return Whether a new command is available, or zero commands were supplied for an unlinked input.
 */
bool ThrusterDynamicEffector::ReadInputs(uint64_t currentSimNanos)
{
    this->validateConfiguration();
    return this->commandInput.read(this->cmdsInMsg, this->thrusterData.size(), this->NewThrustCmds, currentSimNanos);
}

/*! This method is used to read the new commands vector and set the thruster
 firings appropriately.  It assumes that the ReadInputs method has already been
 run successfully.  It honors all previous thruster firings if they are still
 active.  Note that for unit testing purposes you can insert firings directly
 into NewThrustCmds.

 @param currentTime The current simulation time converted to a double
 */
void ThrusterDynamicEffector::ConfigureThrustRequests(double currentTime)
{
    if (this->NewThrustCmds.size() > this->thrusterData.size()) {
        this->bskLogger.bskError("ThrusterDynamicEffector: NewThrustCmds must not exceed the thruster count.");
    }
    std::vector<double>::iterator CmdIt;
    size_t THIter = 0;
    // Iterate through the list of thruster commands that we read in.
    for (CmdIt = NewThrustCmds.begin(); CmdIt != NewThrustCmds.end(); CmdIt++) {
        if (*CmdIt >= this->thrusterData[THIter]->MinOnTime) // Check to see if we have met minimum for each thruster
        {
            // For each case where we are above the minimum firing request, reset the thruster
            this->thrusterData[THIter]->ThrustOps.ThrustOnCmd = *CmdIt;
            this->thrusterData[THIter]->ThrustOps.fireCounter +=
                this->thrusterData[THIter]->ThrustOps.ThrustFactor > 0.0 ? 0u : 1u;
        } else {
            // Will ensure that thruster shuts down once this cmd expires
            this->thrusterData[THIter]->ThrustOps.ThrustOnCmd =
                this->thrusterData[THIter]->ThrustOps.ThrustFactor > 0.0 ? *CmdIt : 0.0;
        }
        this->thrusterData[THIter]->ThrustOps.ThrusterStartTime = currentTime;
        this->thrusterData[THIter]->ThrustOps.PreviousIterTime = currentTime;
        this->thrusterData[THIter]->ThrustOps.ThrustOnRampTime = 0.0;
        this->thrusterData[THIter]->ThrustOps.ThrustOnSteadyTime = 0.0;
        this->thrusterData[THIter]->ThrustOps.ThrustOffRampTime = 0.0;
        // After we have assigned the firing to the internal thruster, zero the command request.
        *CmdIt = 0.0;
        THIter++;
    }
}

/*! @brief Apply commands in time order before sampling either flow or force.
 * @param time [s] Stage or accepted parent time.
 * @note A command at the end of a step belongs to the following interval, including at the final RK stage.
 */
void ThrusterDynamicEffector::applyPendingCommands(double time)
{
    if (this->pendingCommands.empty()) {
        return;
    }
    const auto accepted = this->parentFrame->acceptedTimeNanos;
    const auto end = this->parentFrame->scheduledEndNanos;
    auto next = this->pendingCommands.begin();
    while (next != this->pendingCommands.end()) {
        const double start = epochSeconds(next->epoch); // [s]
        if (accepted ? next->epoch > *accepted : (!end || next->epoch >= *end || start > time)) {
            break;
        }
        this->NewThrustCmds.swap(next->requests);
        this->ConfigureThrustRequests(start);
        ++next;
    }
    this->pendingCommands.erase(this->pendingCommands.begin(), next);
}

/*! @brief Discard previous mount availability before converting initial center-of-mass velocity to hub velocity.
 * @param frame Parent frame at tank registration.
 */
void ThrusterDynamicEffector::prepareInitialFlow(const DynParamManager::InertialFrame& frame)
{
    this->initialFlowEpoch = frame.originReady ? frame.exactStageTimeNanos : std::nullopt;
    for (auto& mount : this->mounts) {
        mount.sampleTime.reset();
    }
}

/*! @brief Register external mounts for sampling at accepted parent poses, including articulated parents.
 * @param states Parameter manager shared with the parent.
 */
void ThrusterDynamicEffector::linkMounts(DynParamManager& states)
{
    // A dynamic set can receive its first external nozzle after the parent has linked.
    this->parentFrame = &states.inertialFrame;
    this->initialFlowEpoch.reset();
    for (size_t i = 0; i < this->mounts.size(); ++i) {
        auto& mount = this->mounts[i];
        mount.sampleTime.reset();
        mount.warned = false;
        if (mount.pose.isLinked()) {
            thrusterOutput::invalidate(*this->thrusterOutMsgs.at(i), this->moduleID);
        }
    }
    this->externalPoseReader = std::make_shared<DynParamManager::ExternalPoseReader>([this]() {
        if (this->parentFrame->acceptedTimeNanos && !this->parentFrame->scheduledEndNanos) {
            const double time = epochSeconds(*this->parentFrame->acceptedTimeNanos); // [s]
            // Euler has no endpoint stage. Finish the ramp before accepting commands at this tick.
            // The aggregate load remains the one used by the integrator.
            for (const auto& nozzle : this->thrusterData) {
                if (time > this->prevFireTime) {
                    this->evaluateOperatingPoint(nozzle, nozzle->ThrustOps, time);
                } else if (this->fuelMass >= 0.0) {
                    this->applyBlowdown(nozzle, nozzle->ThrustOps);
                }
            }
            this->prevFireTime = time;
            this->applyPendingCommands(time);
        }
        this->UpdateThrusterProperties();
    });
    states.externalPoseReaders.emplace_back(this->externalPoseReader);
}

/*! @brief Match each external nozzle pose with the parent at the same accepted time. */
void ThrusterDynamicEffector::UpdateThrusterProperties()
{
    if (!this->hasExternalMounts || !this->parentFrame || !this->parentFrame->originReady ||
        !this->parentFrame->acceptedTimeNanos) {
        return;
    }
    const uint64_t epoch = *this->parentFrame->acceptedTimeNanos;
    const Eigen::MRPd sigma_BN(this->stateNameOfSigma.empty() ? this->inertialAttitudeProperty->data()
                                                              : this->hubSigma->stateView().data());
    const Eigen::Vector3d omega_BN_B = this->stateNameOfSigma.empty()
                                           ? Eigen::Vector3d(*this->inertialAngVelocityProperty)
                                           : Eigen::Vector3d(this->hubOmega->stateView());
    const Eigen::Matrix3d dcm_BN = sigma_BN.toRotationMatrix().transpose();
    const Eigen::Vector3d r_BN_N = *this->inertialPositionProperty;
    bool firstMatch = false;
    for (size_t i = 0; i < this->mounts.size(); ++i) {
        auto& mount = this->mounts[i];
        if (!mount.pose.isLinked()) {
            continue;
        }
        if (!mount.pose.isWritten() || !isMessageTimeMatched(epoch, mount.pose.timeWritten())) {
            // A publisher may already be one tick ahead. A pose matched at the last endpoint is still current.
            if (this->parentFrame->scheduledEndNanos && !mount.warned && mount.sampleTime != epoch &&
                (!mount.sampleTime || mount.pose.timeWritten() != *mount.sampleTime)) {
                this->bskLogger.bskLog(BSK_WARNING,
                                       "ThrusterDynamicEffector: nozzle %zu has no pose matching the parent time. %s",
                                       i,
                                       mount.sampleTime ? "Holding the last relative pose."
                                                        : "Loads and flow are disabled.");
                mount.warned = true;
            }
            continue;
        }
        auto pose = mount.pose();
        const Eigen::MRPd sigma_FN = cArray2EigenMRPd(pose.sigma_BN);
        auto& geometry = mount.geometry;
        geometry.dcm_BF = dcm_BN * sigma_FN.toRotationMatrix();
        geometry.r_FB_B = dcm_BN * (cArray2EigenVector3d(pose.r_BN_N) - r_BN_N);
        geometry.omega_FB_B = geometry.dcm_BF * cArray2EigenVector3d(pose.omega_BN_B) - omega_BN_B;
        if (this->inertialVelocityProperty) {
            const Eigen::Vector3d v_FN_N = cArray2EigenVector3d(pose.v_BN_N);
            geometry.rPrime_FB_B =
                dcm_BN * (v_FN_N - *this->inertialVelocityProperty) - omega_BN_B.cross(geometry.r_FB_B);
        } else if (!this->thrusterData.at(i)->updateOnly) {
            this->bskLogger.bskError("ThrusterDynamicEffector: external nozzle momentum requires the parent velocity.");
        }
        firstMatch = firstMatch || !mount.sampleTime;
        mount.sampleTime = epoch;
        mount.warned = false;
    }
    if (firstMatch) {
        // The completed interval is unchanged. Only the instantaneous nozzle and tank rates become available.
        const double time = epochSeconds(epoch); // [s]
        this->computeStateContribution(time);
        for (const auto& callback : this->tankFlowCallbacks) {
            if (const auto refresh = callback.lock()) {
                (*refresh)(time);
            }
        }
    }
}

/*! This method is used to link the states to the thrusters

 @param states The states to link
 */
void ThrusterDynamicEffector::linkInStates(DynParamManager& states)
{
    this->validateConfiguration();
    this->NewThrustCmds.resize(this->thrusterData.size(), 0.0); // [s]
    this->hubSigma = states.getStateObject(this->stateNameOfSigma);
    this->hubOmega = states.getStateObject(this->stateNameOfOmega);

    this->inertialPositionProperty = states.getPropertyReference(this->propName_inertialPosition);
    this->linkMounts(states);
    // Standalone users can link just the attitude and position for body-fixed nozzles.
    this->inertialVelocityProperty = this->propName_inertialVelocity.empty()
                                         ? nullptr
                                         : states.getPropertyReference(this->propName_inertialVelocity);

    for (const auto& thrusterConfig : this->thrusterData) {
        if (this->fuelMass < 0.0 &&
            (!thrusterConfig->thrBlowDownCoeff.empty() || !thrusterConfig->ispBlowDownCoeff.empty())) {
            bskLogger.bskLog(BSK_WARNING,
                             "ThrusterDynamicEffector: blow down coefficients have been "
                             "specified, but no fuel tank is attached.");
        }
    }
}

/*! This method is used to link properties to the thrusters
 @param properties The parameter manager to collect from
 */
void ThrusterDynamicEffector::linkInProperties(DynParamManager& properties)
{
    this->validateConfiguration();
    this->NewThrustCmds.resize(this->thrusterData.size(), 0.0); // [s]
    this->inertialAttitudeProperty = properties.getPropertyReference(this->propName_inertialAttitude);
    this->inertialAngVelocityProperty = properties.getPropertyReference(this->propName_inertialAngVelocity);
    this->inertialPositionProperty = properties.getPropertyReference(this->propName_inertialPosition);
    this->inertialVelocityProperty = properties.getPropertyReference(this->propName_inertialVelocity);
    this->linkMounts(properties);
}

/*! This method computes the Forces on Torque on the Spacecraft Body.

 @param integTime Integration time
 @param timeStep Current integration time step used
 */
void ThrusterDynamicEffector::computeForceTorque(double integTime, double timeStep [[maybe_unused]])
{
    this->applyPendingCommands(integTime);
    // Save omega_BN_B
    Eigen::Vector3d omegaLocal_BN_B;
    if (!this->stateNameOfSigma.empty()) {
        omegaLocal_BN_B = this->hubOmega->stateView();
    } else {
        omegaLocal_BN_B = *this->inertialAngVelocityProperty;
    }

    // Zero out the structure force/torque for the thruster set
    this->forceExternal_B.setZero();
    this->forceExternal_N.setZero();
    this->torqueExternalPntB_B.setZero();
    for (size_t index = 0; index < this->thrusterData.size(); ++index) {
        const auto& it = this->thrusterData[index];
        auto& ops = it->ThrustOps;
        const double flow = this->evaluateOperatingPoint(it, ops, integTime); // [kg/s]

        // Firing and ramp clocks advance while waiting for the first valid external pose.
        auto& mount = this->mounts.at(index);
        if (!mount.ready()) {
            v3SetZero(ops.opThrustForce_B);
            v3SetZero(ops.opThrustTorquePntB_B);
            continue;
        }
        const auto load = updateNozzleLoad(*it, mount.geometry);
        this->forceExternal_B += load.force_B;
        this->torqueExternalPntB_B += load.torquePntB_B;

        if (!it->updateOnly) {
            thruster::addExpelledMomentum(flow,
                                          it->areaNozzle,
                                          load.location_B,
                                          load.direction_B,
                                          mount.geometry,
                                          omegaLocal_BN_B,
                                          this->forceExternal_B,
                                          this->torqueExternalPntB_B);
        }
    }
    // Once all thrusters have been checked, update time-related variables for next evaluation
    prevFireTime = integTime;
}

/*! This method adds new thruster(s) to the thruster set.

 @param newThruster thruster sim config(s)
 */
void ThrusterDynamicEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster)
{
    this->thrusterData.push_back(newThruster);

    // Create corresponding output message
    addOwnedMessage(this->ownedThrusterOutMsgs, this->thrusterOutMsgs);

    auto& mount = this->mounts.emplace_back();
    mount.geometry.dcm_BF.setIdentity();
    mount.geometry.r_FB_B.setZero();
    mount.geometry.omega_FB_B.setZero();
}

/*! This method adds new thruster(s) to the thruster set connected to a different body than the hub.

 @param newThruster thruster sim config(s)
 @param bodyStateMsg body states to which thruster(s) are attached
 */
void ThrusterDynamicEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster,
                                          Message<SCStatesMsgPayload>* bodyStateMsg)
{
    this->addThruster(newThruster, bodyStateMsg->addSubscriber());
}

void ThrusterDynamicEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster,
                                          ReadFunctor<SCStatesMsgPayload> bodyStateReader)
{
    if (!bodyStateReader.isLinked()) {
        this->bskLogger.bskError("ThrusterDynamicEffector: an external mount requires a linked pose reader.");
    }
    this->addThruster(std::move(newThruster));
    this->mounts.back().pose = std::move(bodyStateReader);
    this->hasExternalMounts = true;
}

/*! This method is used to update the blow down effects to the thrust and/or Isp
 * at every computeForceTorque call when the thrusters are attached to a fuel
 * tank subject to blow down effects.
 *
 * @param[in,out] CurrentThruster Thruster configuration whose blow-down properties are updated.
 */
void ThrusterDynamicEffector::computeBlowDownDecay(const std::shared_ptr<THRSimConfig>& CurrentThruster)
{
    this->applyBlowdown(CurrentThruster, CurrentThruster->ThrustOps);
}

void ThrusterDynamicEffector::applyBlowdown(const std::shared_ptr<THRSimConfig>& nozzle, THROperation& ops) const
{

    if (!nozzle->thrBlowDownCoeff.empty()) {
        double thrustBlowDown = 0.0;
        double thrOrder = 1.0;
        for (auto thrCoeff = nozzle->thrBlowDownCoeff.rbegin(); thrCoeff != nozzle->thrBlowDownCoeff.rend();
             thrCoeff++) {
            thrustBlowDown += *thrCoeff * thrOrder;
            thrOrder *= fuelMass; // Fuel mass assigned in fuel tank's updateEffectorMassProps method
        }
        ops.thrustBlowDownFactor = std::clamp(thrustBlowDown / nozzle->MaxThrust, double(0.0), double(1.0));
    }

    if (!nozzle->ispBlowDownCoeff.empty()) {
        double ispBlowDown = 0.0;
        double ispOrder = 1.0;
        for (auto ispCoeff = nozzle->ispBlowDownCoeff.rbegin(); ispCoeff != nozzle->ispBlowDownCoeff.rend();
             ispCoeff++) {
            ispBlowDown += *ispCoeff * ispOrder;
            ispOrder *= fuelMass; // Fuel mass assigned in fuel tank's updateEffectorMassProps method
        }
        ops.ispBlowDownFactor = std::clamp(ispBlowDown / nozzle->steadyIsp, double(0.0), double(1.0));
    }
}

/*! @brief Evaluate ramp and blowdown factors for both load and tank calculations.
 * @param nozzle Configured nozzle.
 * @param[in,out] ops Operating data or a private copy for a flow evaluation.
 * @param time [s] Integration stage time.
 * @return [kg/s] Outward mass flow for the tank and exhaust reaction at this stage.
 */
double ThrusterDynamicEffector::evaluateOperatingPoint(const std::shared_ptr<THRSimConfig>& nozzle,
                                                       THROperation& ops,
                                                       double time)
{
    if (this->fuelMass >= 0.0) {
        this->applyBlowdown(nozzle, ops);
    }
    const double dt = time - this->prevFireTime;                             // [s]
    const double remaining = ops.ThrusterStartTime + ops.ThrustOnCmd - time; // [s]
    bool firing = remaining >= -dt * 1e-9;
    if (this->parentFrame && this->parentFrame->originReady) {
        // At a step-aligned cutoff the last stage sees the burn, the next step starts in shutdown.
        const auto end = this->parentFrame->scheduledEndNanos;
        const double tolerance = timeTolerance(time); // [s]
        firing = remaining > tolerance ||
                 (remaining >= -tolerance && (!end || std::abs(epochSeconds(*end) - time) <= tolerance));
    }
    if (ops.ThrustOnCmd > 0.0 && firing) {
        this->advanceOnRamp(nozzle, ops, time);
    } else if (ops.ThrustFactor > 0.0) {
        return this->advanceOffRamp(nozzle, ops, time);
    }
    return nozzleMassFlow(*nozzle, ops);
}

/*! This method computes contributions to the fuel mass depletion.
 *
 * @param[in] integTime [s] Current integration time.
 */
void ThrusterDynamicEffector::computeStateContribution(double integTime)
{
    this->applyPendingCommands(integTime);
    this->mDotTotal = 0.0; // [kg/s]
    this->stateDerivContribution.setZero();
    // A first mount match can refresh flow after a command for the next interval was read.
    // Use the completed ramp for that sample, just as the nozzle output does.
    const bool acceptedSample = this->parentFrame && !this->parentFrame->scheduledEndNanos &&
                                this->parentFrame->acceptedTimeNanos &&
                                epochSeconds(*this->parentFrame->acceptedTimeNanos) == integTime;
    for (size_t i = 0; i < this->thrusterData.size(); ++i) {
        auto& mount = this->mounts.at(i);
        if (!mount.ready() && !(this->initialFlowEpoch && mount.pose.isWritten() &&
                                isMessageTimeMatched(*this->initialFlowEpoch, mount.pose.timeWritten()))) {
            continue;
        }
        // The tank evaluates flow before force. Preview the stage without advancing the live ramp clocks.
        const auto& nozzle = this->thrusterData[i];
        if (this->initialFlowEpoch || (this->parentFrame && this->parentFrame->originReady && !acceptedSample)) {
            auto sample = nozzle->ThrustOps;
            this->mDotTotal += this->evaluateOperatingPoint(nozzle, sample, integTime);
        } else {
            this->mDotTotal += nozzleMassFlow(*nozzle, nozzle->ThrustOps);
        }
    }
    this->stateDerivContribution(0) = this->mDotTotal;

    return;
}

/*! This method is used to get the current force for a thruster firing.  It uses
 the configuration data associated with a given thruster and the current clock
 time to determine what state and force the thruster should be in.

 @param CurrentThruster Pointer to the configuration data for a given thruster
 @param currentTime The current simulation clock time converted to a double
 */
void ThrusterDynamicEffector::ComputeThrusterFire(const std::shared_ptr<THRSimConfig>& CurrentThruster,
                                                  double currentTime)
{
    this->advanceOnRamp(CurrentThruster, CurrentThruster->ThrustOps, currentTime);
}

void ThrusterDynamicEffector::advanceOnRamp(const std::shared_ptr<THRSimConfig>& nozzle,
                                            THROperation& ops,
                                            double currentTime)
{
    std::vector<THRTimePair>::iterator it;
    // Set the current ramp time for the thruster firing
    if (ops.ThrustOnRampTime == 0.0 && nozzle->ThrusterOnRamp.size() > 0) {
        ops.ThrustOnRampTime = thrFactorToTime(nozzle, &(nozzle->ThrusterOnRamp));
    }
    double LocalOnRamp = (currentTime - ops.PreviousIterTime) + ops.ThrustOnRampTime;
    LocalOnRamp = LocalOnRamp >= 0.0 ? LocalOnRamp : 0.0;
    double prevValidThrFactor = 0.0;
    double prevValidIspFactor = 0.0;
    double prevValidDelta = 0.0;

    // Iterate through the on-ramp for the thruster data to find where we are in ramp
    for (it = nozzle->ThrusterOnRamp.begin(); it != nozzle->ThrusterOnRamp.end(); it++) {
        // If the current on-time is less than the ramp delta, set that ramp thrust factor
        if (LocalOnRamp < it->TimeDelta) {
            ops.ThrustFactor = (it->ThrustFactor - prevValidThrFactor) / (it->TimeDelta - prevValidDelta) *
                                   (LocalOnRamp - prevValidDelta) +
                               prevValidThrFactor;
            ops.IspFactor = (it->IspFactor - prevValidIspFactor) / (it->TimeDelta - prevValidDelta) *
                                (LocalOnRamp - prevValidDelta) +
                            prevValidIspFactor;
            ops.ThrustOnRampTime = LocalOnRamp;
            ops.totalOnTime += (currentTime - ops.PreviousIterTime);
            ops.PreviousIterTime = currentTime;
            return;
        }
        prevValidThrFactor = it->ThrustFactor;
        prevValidIspFactor = it->IspFactor;
        prevValidDelta = it->TimeDelta;
    }
    // If we did not find the current time in the on-ramp, then we are at steady-state

    ops.ThrustOnSteadyTime += (currentTime - ops.PreviousIterTime);
    ops.totalOnTime += (currentTime - ops.PreviousIterTime);
    ops.PreviousIterTime = currentTime;
    ops.ThrustFactor = ops.IspFactor = 1.0;
    ops.ThrustOffRampTime = 0.0;
}

/*! This method is used to go through the process of shutting down a thruster
 once it has been commanded off.  It uses the configuration data associated with
 a given thruster and the current clock time to turn off the thruster according
 to the ramp profile.

 @param CurrentThruster Pointer to the configuration data for a given thruster
 @param currentTime The current simulation clock time converted to a double
 */
void ThrusterDynamicEffector::ComputeThrusterShut(const std::shared_ptr<THRSimConfig>& CurrentThruster,
                                                  double currentTime)
{
    this->advanceOffRamp(CurrentThruster, CurrentThruster->ThrustOps, currentTime);
}

/*! @brief Advance the shutdown ramp and set both factors to zero at its end.
 * @param nozzle Configured nozzle.
 * @param[in,out] ops Operating data or a private copy for a flow evaluation.
 * @param currentTime [s] Time at which to evaluate the ramp.
 * @return [kg/s] Outward flow, using the left limit for the last stage of a step ending at shutdown.
 */
double ThrusterDynamicEffector::advanceOffRamp(const std::shared_ptr<THRSimConfig>& nozzle,
                                               THROperation& ops,
                                               double currentTime)
{
    std::vector<THRTimePair>::iterator it;

    // Set the current off-ramp time based on the previous clock time and now
    if (ops.ThrustOffRampTime == 0.0 && nozzle->ThrusterOffRamp.size() > 0) {
        ops.ThrustOffRampTime = thrFactorToTime(nozzle, &(nozzle->ThrusterOffRamp));
    }
    double LocalOffRamp = (currentTime - ops.PreviousIterTime) + ops.ThrustOffRampTime;
    LocalOffRamp = LocalOffRamp >= 0.0 ? LocalOffRamp : 0.0;
    double prevValidThrFactor = 1.0;
    double prevValidIspFactor = 1.0;
    double prevValidDelta = 0.0;
    double endFlow = 0.0;                                // [kg/s]
    const double tolerance = timeTolerance(currentTime); // [s]
    // Iterate through the off-ramp to find the place where we are in the shutdown ramp
    for (it = nozzle->ThrusterOffRamp.begin(); it != nozzle->ThrusterOffRamp.end(); it++) {
        if (it + 1 == nozzle->ThrusterOffRamp.end() && std::abs(LocalOffRamp - it->TimeDelta) <= tolerance) {
            // When both factors fall linearly to zero, their ratio is constant on the last segment.
            // Integrate that flow through the final stage, then publish zero flow at the accepted tick.
            if (it->ThrustFactor == 0.0 && it->IspFactor == 0.0 && this->parentFrame &&
                this->parentFrame->scheduledEndNanos &&
                std::abs(epochSeconds(*this->parentFrame->scheduledEndNanos) - currentTime) <= tolerance) {
                auto limit = ops;
                limit.ThrustFactor = prevValidThrFactor;
                limit.IspFactor = prevValidIspFactor;
                endFlow = nozzleMassFlow(*nozzle, limit);
            }
            break;
        }
        // Once we find the location in the off-ramp, set that thrust factor to current
        if (LocalOffRamp < it->TimeDelta) {
            ops.ThrustFactor = (it->ThrustFactor - prevValidThrFactor) / (it->TimeDelta - prevValidDelta) *
                                   (LocalOffRamp - prevValidDelta) +
                               prevValidThrFactor;
            ops.IspFactor = (it->IspFactor - prevValidIspFactor) / (it->TimeDelta - prevValidDelta) *
                                (LocalOffRamp - prevValidDelta) +
                            prevValidIspFactor;
            ops.ThrustOffRampTime = LocalOffRamp;
            ops.PreviousIterTime = currentTime;
            return nozzleMassFlow(*nozzle, ops);
        }
        prevValidThrFactor = it->ThrustFactor;
        prevValidIspFactor = it->IspFactor;
        prevValidDelta = it->TimeDelta;
    }
    // If we did not find the location in the off-ramp, we've reached the end state and zero thrust
    ops.ThrustFactor = ops.IspFactor = 0.0;
    ops.ThrustOnRampTime = 0.0;
    return endFlow;
}

/*! This method finds the location in the time in the specified ramp that
 corresponds to the current thruster thrust factor.  It is designed to
 initialize the ramp-up and ramp-down effects to the appropriate point in
 their respective ramps based on the initial force
 @return double The time in the ramp associated with the thrust factor
 @param thrData The data for the thruster that we are currently firing
 @param thrRamp This just allows us to avoid switching to figure out which ramp
 */
double ThrusterDynamicEffector::thrFactorToTime(const std::shared_ptr<THRSimConfig>& thrData,
                                                std::vector<THRTimePair>* thrRamp)
{
    std::vector<THRTimePair>::iterator it;
    // Grab the last element in the ramp and determine if it goes up or down
    it = thrRamp->end();
    it--;
    double rampTime = it->TimeDelta;
    double rampDirection = std::copysign(1.0, it->ThrustFactor - thrData->ThrustOps.ThrustFactor);

    // Initialize the time computation functions based on ramp direction
    double prevValidThrFactor = rampDirection < 0 ? 1.0 : 0.0;
    double prevValidDelta = 0.0;
    for (it = thrRamp->begin(); it != thrRamp->end(); it++) {
        // Determine if we haven't reached the right place in the ramp
        bool pointCheck = rampDirection > 0 ? it->ThrustFactor <= thrData->ThrustOps.ThrustFactor
                                            : it->ThrustFactor >= thrData->ThrustOps.ThrustFactor;
        // If we have not located the location in the ramp, continue
        if (pointCheck) {
            prevValidThrFactor = it->ThrustFactor;
            prevValidDelta = it->TimeDelta;
            continue;
        }

        // Linearly interpolate between the points, check for numerical garbage, and return clean interpolation
        rampTime = (it->TimeDelta - prevValidDelta) / (it->ThrustFactor - prevValidThrFactor) *
                       (thrData->ThrustOps.ThrustFactor - prevValidThrFactor) +
                   prevValidDelta;
        rampTime = rampTime < 0.0 ? 0.0 : rampTime;
        break;
    }

    return (rampTime);
}

/*! This method is the main cyclical call for the scheduled part of the thruster
 dynamics model.  It reads the current commands array and sets the thruster
 configuration data based on that incoming command set.  Note that the main
 dynamical method (ComputeDynamics()) is not called here and is intended to be
 called from the dynamics plant in the system

 @param CurrentSimNanos The current simulation time in nanoseconds
 */
void ThrusterDynamicEffector::UpdateState(uint64_t CurrentSimNanos)
{
    // Read the inputs and then call ConfigureThrustRequests to set up dynamics
    if (this->ReadInputs(CurrentSimNanos)) {
        const uint64_t epoch = this->commandInput.lastWrite.value_or(CurrentSimNanos);
        if (!this->commandInput.lastWrite) {
            this->commandInput.reset(CurrentSimNanos);
        }
        // A replacement or disconnect supersedes requests from this tick onward.
        while (!this->pendingCommands.empty() && this->pendingCommands.back().epoch >= epoch) {
            this->pendingCommands.pop_back();
        }
        if (this->parentFrame && this->parentFrame->acceptedTimeNanos &&
            epoch > *this->parentFrame->acceptedTimeNanos) {
            this->pendingCommands.push_back({ epoch, this->NewThrustCmds });
        } else {
            // Standalone callers use the original nanosecond conversion for their ramp clocks.
            const double start = this->parentFrame && this->parentFrame->acceptedTimeNanos
                                     ? epochSeconds(epoch)
                                     : static_cast<double>(epoch) * NANO2SEC; // [s]
            this->ConfigureThrustRequests(start);
        }
    }
    this->UpdateThrusterProperties();
    this->writeOutputMessages(CurrentSimNanos);
}
