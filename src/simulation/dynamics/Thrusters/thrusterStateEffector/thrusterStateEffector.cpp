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

#include "thrusterStateEffector.h"
#include "architecture/messaging/ownedMessage.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include "simulation/dynamics/Thrusters/thrusterMomentum.h"
#include "simulation/dynamics/Thrusters/thrusterOutput.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace {
// Both tank depletion and expelled momentum use nominal thrust, before magnitude dispersion.
double nozzleMassFlow(const THRSimConfig& nozzle, double factor)
{
    if (nozzle.steadyIsp > 0.0) {
        return nozzle.MaxThrust * factor / (EARTH_GRAV * nozzle.steadyIsp);
    }
    return 0.0; // [kg/s]
}

// Advance one constant-command phase and return its integrated thrust factor [s].
double integratePhase(double& factor, bool firing, double omega, double duration)
{
    const double x = omega * duration; // [-]
    if (x == 0.0) {
        return duration * factor;
    }
    const double rise = -std::expm1(-x); // [-]
    const double initial = factor;
    if (!firing) {
        factor = initial * std::exp(-x);
        return duration * initial * (rise / x);
    }
    factor = initial + (1.0 - initial) * rise;
    // For short pulses, subtracting two nearly equal terms loses the entire startup impulse.
    const double meanRise = x < 1.0e-3 ? x * (0.5 - x * (1.0 / 6.0 - x * (1.0 / 24.0 - x / 120.0))) : 1.0 - rise / x;
    return duration * (initial + (1.0 - initial) * meanRise);
}
}

/*! The Constructor.*/
ThrusterStateEffector::ThrusterStateEffector()
{
    // - zero the mass props and mass prop rates contributions
    this->effProps.mEff = 0.0;
    this->effProps.rEff_CB_B.fill(0.0);
    this->effProps.IEffPntB_B.fill(0.0);
    this->effProps.rEffPrime_CB_B.fill(0.0);
    this->effProps.IEffPrimePntB_B.fill(0.0);
    this->r_PcP_P.setZero();

    // initialize the state derivative contribution for mass rate
    this->stateDerivContribution.resize(1);
    this->stateDerivContribution.setZero();

    // initialize internal variables
    CallCounts = 0;
    this->mDotTotal = 0.0;
    this->nameOfKappaState = "kappaState" + std::to_string(this->effectorID);
    this->effectorID++;

    // clear all vectors
    this->thrusterData.clear();
    this->thrusterOutMsgs.clear();
    this->NewThrustCmds.clear();

    return;
}

uint64_t ThrusterStateEffector::effectorID = 1;

/*! The destructor. */
ThrusterStateEffector::~ThrusterStateEffector() = default;

/*! @brief Reset the firing schedule at the actuator tick.
 * @param[in] CurrentSimNanos [ns] Current simulation time.
 * @note A faster actuator can reset before the spacecraft has integrated the preceding commands.
 */
void ThrusterStateEffector::Reset(uint64_t CurrentSimNanos)
{
    this->validateConfiguration();
    this->NewThrustCmds.assign(this->thrusterData.size(), 0.0); // [s]
    this->commandInput.reset(CurrentSimNanos);
    if (this->inertialFrame && this->inertialFrame->acceptedTimeNanos &&
        CurrentSimNanos > *this->inertialFrame->acceptedTimeNanos) {
        while (!this->pendingCommands.empty() && this->pendingCommands.back().epoch >= CurrentSimNanos) {
            this->pendingCommands.pop_back();
        }
        this->pendingCommands.push_back({ CurrentSimNanos, {}, true });
        return;
    }
    this->pendingCommands.clear();
    this->stepEnd.reset();
    this->acceptedFirings.assign(this->thrusterData.size(), {});
    this->publishFirings();

    // Reset the mass flow value
    this->mDotTotal = 0.0;

    return;
}

/*! @brief Validate configuration dimensions before initialization or command processing. */
void ThrusterStateEffector::validateConfiguration()
{
    this->validateRegisteredCount();
    if (this->cmdsInMsg.isLinked() && this->thrusterData.size() > MAX_EFF_CNT) {
        this->bskLogger.bskError(
            "ThrusterStateEffector: a linked cmdsInMsg supports at most MAX_EFF_CNT (%d) thrusters.", MAX_EFF_CNT);
    }
    if (this->kappaInit.size() != this->thrusterData.size()) {
        this->bskLogger.bskError("ThrusterStateEffector: kappaInit must contain one entry per thruster.");
    }
    for (double kappa : this->kappaInit) {
        if (!std::isfinite(kappa) || kappa < 0.0 || kappa > 1.0) {
            this->bskLogger.bskError("ThrusterStateEffector: kappaInit entries must be finite and between 0 and 1.");
        }
    }
}

/*! @brief Reject device-count changes without relying on a live parent state pointer. */
void ThrusterStateEffector::validateRegisteredCount()
{
    if (this->registeredThrusterCount && this->thrusterData.size() != *this->registeredThrusterCount) {
        this->bskLogger.bskError("ThrusterStateEffector: thruster count cannot change after state registration. "
                                 "Configure all thrusters before InitializeSimulation().");
    }
}

/*! @brief Read the incoming command message and populate the thruster command vector.
 * @param currentSimNanos [ns] Latest eligible write time. Omit for an untimed manual read.
 * @return Whether a new command is available, or zero commands were supplied for an unlinked input.
 */
bool ThrusterStateEffector::ReadInputs(uint64_t currentSimNanos)
{
    this->validateConfiguration();
    return this->commandInput.read(this->cmdsInMsg, this->thrusterData.size(), this->NewThrustCmds, currentSimNanos);
}

/*! @brief Publish nozzle telemetry at the accepted spacecraft tick.
 * @param CurrentClock Scheduled publication tick for a standalone effector [ns].
 */
void ThrusterStateEffector::writeOutputStateMessages(uint64_t CurrentClock)
{
    this->validateRegisteredCount();
    // The effector can run before the spacecraft has advanced to the current task tick.
    if (this->inertialFrame && !this->inertialFrame->acceptedTimeNanos) {
        return;
    }
    const uint64_t outputTimeNanos = this->inertialFrame ? *this->inertialFrame->acceptedTimeNanos : CurrentClock;
    // A platform may have published since the spacecraft last evaluated the load.
    this->UpdateThrusterProperties();
    for (size_t idx = 0; idx < this->thrusterData.size(); ++idx) {
        const auto& mount = this->bodyToHubInfo[idx];
        if (!mount) {
            continue;
        }
        const auto& it = this->thrusterData[idx];
        THROutputMsgPayload tmpThruster = this->thrusterOutMsgs[idx]->zeroMsgPayload;
        eigenVector3d2CArray(it->thrLoc_B, tmpThruster.thrusterLocation);
        eigenVector3d2CArray(it->thrDir_B, tmpThruster.thrusterDirection);
        tmpThruster.maxThrust = it->MaxThrust;
        if (this->kappaState) {
            // The integrator may have accepted a state different from its last derivative sample.
            tmpThruster.thrustFactor = this->thrustFactor(idx);
            const auto load = thrusterOutput::nozzleLoad(*it, *mount, tmpThruster.thrustFactor);
            eigenVector3d2CArray(load.force_B, tmpThruster.thrustForce_B);
            eigenVector3d2CArray(load.torquePntB_B, tmpThruster.thrustTorquePntB_B);
        } else {
            tmpThruster.thrustFactor = it->ThrustOps.ThrustFactor;
            v3Copy(it->ThrustOps.opThrustForce_B, tmpThruster.thrustForce_B);
            v3Copy(it->ThrustOps.opThrustTorquePntB_B, tmpThruster.thrustTorquePntB_B);
        }
        tmpThruster.thrustForce = v3Norm(tmpThruster.thrustForce_B);

        this->thrusterOutMsgs[idx]->write(&tmpThruster, this->moduleID, outputTimeNanos);
    }
}

/*! @brief Retain a future command until the spacecraft reaches its write time. */
void ThrusterStateEffector::ConfigureThrustRequests()
{
    this->validateRegisteredCount();
    if (this->NewThrustCmds.size() > this->thrusterData.size()) {
        this->bskLogger.bskError("ThrusterStateEffector: NewThrustCmds must not exceed the thruster count.");
    }
    const uint64_t epoch = this->commandInput.lastWrite.value_or(this->commandInput.earliest);
    if (this->inertialFrame &&
        (!this->inertialFrame->acceptedTimeNanos || epoch > *this->inertialFrame->acceptedTimeNanos)) {
        this->pendingCommands.push_back({ epoch, this->NewThrustCmds });
    } else {
        this->acceptCommand(epoch, this->NewThrustCmds);
    }
    std::fill(this->NewThrustCmds.begin(), this->NewThrustCmds.end(), 0.0); // [s]
}

/*! @brief Evaluate one request at its write time.
 * @param index Nozzle index.
 * @param epoch [ns] Command write time.
 * @param request [s] Requested firing duration.
 * @param factor Thrust factor reached at this command.
 * @param[in,out] firing Firing schedule for the nozzle.
 */
void ThrusterStateEffector::applyRequest(size_t index,
                                         uint64_t epoch,
                                         double request,
                                         double factor,
                                         Firing& firing) const
{
    constexpr double activeThreshold = 1e-5; // [-]
    const bool active = factor > activeThreshold;
    // A late command can only fire for the time remaining after the last accepted spacecraft tick.
    const uint64_t start =
        this->inertialFrame ? std::max(epoch, this->inertialFrame->acceptedTimeNanos.value_or(epoch)) : epoch;
    const bool extending = firing.duration > 0.0 && start <= firing.cutoff;
    const bool meetsMinimum = request >= this->thrusterData[index]->MinOnTime;
    firing.duration = meetsMinimum || active ? request : 0.0; // [s]
    // Round the duration before adding it to the integer epoch, even on long missions.
    const auto remaining = std::numeric_limits<uint64_t>::max() - epoch;
    const double ticks = std::round(std::max(0.0, firing.duration) * SEC2NANO); // [ns]
    firing.cutoff = epoch + (ticks < static_cast<double>(remaining) ? static_cast<uint64_t>(ticks) : remaining);
    // Shutdown leaves a positive exponential tail. Use the same idle threshold as the minimum on-time rule.
    if (!active && !extending && firing.cutoff > start) {
        ++firing.count;
    }
}

void ThrusterStateEffector::acceptCommand(uint64_t epoch, const std::vector<double>& requests)
{
    for (size_t i = 0; i < requests.size(); ++i) {
        this->applyRequest(i, epoch, requests[i], this->thrustFactor(i), this->acceptedFirings[i]);
    }
    this->publishFirings();
}

/*! @brief Copy only accepted command data to the public nozzle configuration. */
void ThrusterStateEffector::publishFirings()
{
    for (size_t i = 0; i < this->thrusterData.size(); ++i) {
        const auto& firing = this->acceptedFirings[i];
        auto& ops = this->thrusterData[i]->ThrustOps;
        ops.ThrustOnCmd = firing.duration;
        ops.ThrusterEndTime = epochSeconds(firing.cutoff);
        ops.fireCounter = firing.count;
    }
}

/*! @brief Compute each nozzle's response once for the full scheduled step.
 * @param start [ns] Accepted spacecraft time.
 * @param end [ns] Requested spacecraft time, strictly later than start.
 */
void ThrusterStateEffector::prepareStep(uint64_t start, uint64_t end)
{
    const double duration = diffNanoToSec(end, start); // [s]
    for (size_t i = 0; i < this->thrusterData.size(); ++i) {
        const double omega = this->thrusterData[i]->cutoffFrequency;
        if (!std::isfinite(omega) || omega < 0.0) {
            this->bskLogger.bskError("ThrusterStateEffector: cutoffFrequency must be finite and nonnegative.");
        }
        auto& step = this->steps[i];
        step.firing = this->acceptedFirings[i];
        const double initial = this->thrustFactor(i);
        double factor = initial;
        double integral = 0.0; // [s]
        uint64_t cursor = start;
        const auto advanceTo = [&](uint64_t tick) {
            const uint64_t cutoff = std::clamp(step.firing.cutoff, cursor, tick);
            integral += integratePhase(factor, true, omega, diffNanoToSec(cutoff, cursor));
            integral += integratePhase(factor, false, omega, diffNanoToSec(tick, cutoff));
            cursor = tick;
        };
        for (const auto& command : this->pendingCommands) {
            if (command.epoch >= end) {
                break;
            }
            if (command.reset) {
                advanceTo(command.epoch);
                step.firing = {};
            } else if (i < command.requests.size()) {
                advanceTo(command.epoch);
                this->applyRequest(i, command.epoch, command.requests[i], factor, step.firing);
            }
        }
        advanceTo(end);
        step.finalFactor = factor;
        step.averageFactor = integral / duration;
        step.rate = (factor - initial) / duration;
    }
    this->stepEnd = end;
}

/*! @brief Commit completed firings and prepare the next scheduled response.
 * @param epoch [ns] Accepted spacecraft tick.
 */
void ThrusterStateEffector::applyPrescribedCommands(uint64_t epoch)
{
    this->validateRegisteredCount();
    const bool completed = this->stepEnd == epoch;
    if (completed) {
        // Retain the analytical endpoint even when an almost complete decay loses precision in the RK sum.
        for (size_t i = 0; i < this->steps.size(); ++i) {
            this->kappaState->stateView()(static_cast<Eigen::Index>(i), 0) = this->steps[i].finalFactor;
            this->acceptedFirings[i] = this->steps[i].firing;
        }
        this->publishFirings();
    }
    this->stepEnd.reset();
    const auto end = this->inertialFrame ? this->inertialFrame->scheduledEndNanos : std::nullopt;
    // Only the scheduled thruster task samples cmdsInMsg. Dynamics advances already observed requests.
    auto next = this->pendingCommands.begin();
    while (next != this->pendingCommands.end() && next->epoch <= epoch) {
        // Requests strictly inside a completed step were already applied at their analytical factors.
        if (!completed || next->epoch == epoch) {
            if (next->reset) {
                this->acceptedFirings.assign(this->thrusterData.size(), {});
                this->publishFirings();
            } else {
                this->acceptCommand(next->epoch, next->requests);
            }
        }
        ++next;
    }
    this->pendingCommands.erase(this->pendingCommands.begin(), next);
    if (this->inertialFrame && this->inertialFrame->acceptedTimeNanos == epoch) {
        this->UpdateThrusterProperties();
    }
    if (end) {
        this->prepareStep(epoch, *end);
    }
}

/*! @brief Sample each external mount relative to the hub at the accepted spacecraft tick. */
void ThrusterStateEffector::UpdateThrusterProperties()
{
    this->validateRegisteredCount();
    if (!this->hasExternalMounts || !this->inertialFrame || !this->inertialFrame->originReady ||
        !this->inertialFrame->acceptedTimeNanos) {
        return;
    }
    const uint64_t epoch = *this->inertialFrame->acceptedTimeNanos;
    this->initialFlowEpoch.reset();
    const Eigen::Vector3d r_BN_N = *this->inertialPositionProperty;
    const Eigen::Vector3d omega_BN_B = this->hubOmega->stateView();
    const Eigen::MRPd sigma_BN(this->hubSigma->stateView().data());
    const Eigen::Matrix3d dcm_BN = sigma_BN.toRotationMatrix().transpose();

    bool updated = false;
    bool firstMatch = false;
    for (size_t i = 0; i < this->attachedBodyInMsgs.size(); ++i) {
        auto& reader = this->attachedBodyInMsgs[i];
        // Subtracting inertial positions from different ticks creates a fictitious moment arm.
        if (!reader.isLinked() || !reader.isWritten() || !isMessageTimeMatched(epoch, reader.timeWritten())) {
            continue;
        }
        auto pose = reader();
        const Eigen::MRPd sigma_FN = cArray2EigenMRPd(pose.sigma_BN);
        firstMatch = firstMatch || !this->bodyToHubInfo[i];
        auto& mount = this->bodyToHubInfo[i].emplace();
        mount.dcm_BF = dcm_BN * sigma_FN.toRotationMatrix();
        mount.r_FB_B = dcm_BN * (cArray2EigenVector3d(pose.r_BN_N) - r_BN_N);
        mount.omega_FB_B = mount.dcm_BF * cArray2EigenVector3d(pose.omega_BN_B) - omega_BN_B;
        const Eigen::Vector3d v_FN_N = cArray2EigenVector3d(pose.v_BN_N);
        mount.rPrime_FB_B = dcm_BN * (v_FN_N - *this->inertialVelocityProperty) - omega_BN_B.cross(mount.r_FB_B);
        updated = true;
    }
    if (updated) {
        // A late platform sample can change the accepted load at the same spacecraft tick.
        this->updateThrusterLoads(omega_BN_B);
    }
    if (firstMatch) {
        // The completed interval used the old mount availability. Refresh only the instantaneous rates.
        const double time = epochSeconds(epoch); // [s]
        this->updateEffectorMassProps(time);
        for (const auto& callback : this->tankFlowCallbacks) {
            if (const auto refresh = callback.lock()) {
                (*refresh)(time);
            }
        }
    }
}

/*! @brief Add a thruster.
 *
 * @param[in] newThruster Thruster configuration to add.
 * @note Thrusters can only be added before state registration.
 */
void ThrusterStateEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster)
{
    this->requireMutableTopology("ThrusterStateEffector::addThruster");
    this->thrusterData.push_back(newThruster);
    this->acceptedFirings.emplace_back();

    // Create corresponding output message
    addOwnedMessage(this->ownedThrusterOutMsgs, this->thrusterOutMsgs);

    // Set the initial condition
    double state = 0.0;
    this->kappaInit.push_back(state);

    // Push back an empty message
    ReadFunctor<SCStatesMsgPayload> emptyReadFunctor;
    this->attachedBodyInMsgs.push_back(emptyReadFunctor);

    // Add space for the conversion from body to hub and populate it with default values
    BodyToHubInfo attachedBodyToHub;
    attachedBodyToHub.dcm_BF.setIdentity();
    attachedBodyToHub.r_FB_B.setZero();
    attachedBodyToHub.omega_FB_B.setZero();
    this->bodyToHubInfo.push_back(attachedBodyToHub);
}

/*! @brief Add a thruster.
 *
 * @param[in] newThruster Thruster configuration to add.
 * @param[in] bodyStateMsg State message for the body carrying the thruster.
 * @note Thrusters can only be added before state registration.
 */
void ThrusterStateEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster,
                                        Message<SCStatesMsgPayload>* bodyStateMsg)
{
    this->addThruster(newThruster, bodyStateMsg->addSubscriber());
}

void ThrusterStateEffector::addThruster(std::shared_ptr<THRSimConfig> newThruster,
                                        ReadFunctor<SCStatesMsgPayload> bodyStateReader)
{
    this->addThruster(std::move(newThruster));
    this->attachedBodyInMsgs.back() = std::move(bodyStateReader);
    // Discard the default hub transform until the external pose matches the spacecraft tick.
    this->bodyToHubInfo.back().reset();
    this->hasExternalMounts = true;
}

/*! This method is used to link the states to the thrusters

 @param states The states to link
 */
void ThrusterStateEffector::linkInStates(DynParamManager& states)
{
    this->hubSigma = states.getStateObject(this->stateNameOfSigma);
    this->hubOmega = states.getStateObject(this->stateNameOfOmega);
    if (!this->hubSigma || !this->hubOmega) {
        const auto& missingState = !this->hubSigma ? this->stateNameOfSigma : this->stateNameOfOmega;
        this->bskLogger.bskError("ThrusterStateEffector: could not link hub state '%s'.", missingState.c_str());
    }
    this->inertialPositionProperty = states.getPropertyReference(this->propName_inertialPosition);
    if (this->hasExternalMounts) {
        this->inertialVelocityProperty = states.getPropertyReference(this->propName_inertialVelocity);
    }

    // Gravity can defer the initial derivative evaluation. Hub nozzles already have a known mount.
    this->updateThrusterLoads(this->hubOmega->stateView());
}

/*! This method allows the thruster state effector to register its state kappa with the dyn param manager
 *
 * @param[in,out] states Dynamic parameter manager used to register states or properties.
 */
void ThrusterStateEffector::registerStates(DynParamManager& states)
{
    this->validateConfiguration();
    // A repeated registration starts a new run. Wait for the new accepted hub and mount poses.
    this->inertialFrame = nullptr;
    this->initialFlowEpoch = this->hasExternalMounts && states.inertialFrame.originReady
                                 ? states.inertialFrame.exactStageTimeNanos
                                 : std::nullopt;
    for (size_t i = 0; i < this->attachedBodyInMsgs.size(); ++i) {
        if (this->attachedBodyInMsgs[i].isLinked()) {
            this->bodyToHubInfo[i].reset();
            thrusterOutput::invalidate(*this->thrusterOutMsgs.at(i), this->moduleID);
        }
    }
    this->acceptedFirings.resize(this->thrusterData.size());
    this->stepEnd.reset();
    this->steps.resize(this->thrusterData.size());
    this->NewThrustCmds.resize(this->thrusterData.size(), 0.0); // [s]
    if (this->thrusterData.empty()) {
        this->registeredThrusterCount = 0;
        return;
    }
    // - Register the states associated with thruster - kappa
    this->kappaState = states.registerState((uint32_t)this->thrusterData.size(), 1, this->nameOfKappaState);
    Eigen::MatrixXd kappaInitMatrix(this->thrusterData.size(), 1);
    // Loop through all thrusters to initialize each state variable
    for (Eigen::Index i = 0; i < kappaInitMatrix.rows(); i++) {
        const size_t thrusterIndex = static_cast<size_t>(i);
        kappaInitMatrix(i, 0) = this->kappaInit[thrusterIndex];
        // A pending ephemeris can defer the first derivative evaluation until after the initial load is needed.
        this->thrusterData[thrusterIndex]->ThrustOps.ThrustFactor = kappaInitMatrix(i, 0);
    }
    this->kappaState->setState(kappaInitMatrix);
    this->registeredThrusterCount = this->thrusterData.size();

    return;
}

/*! @brief Read the current integration state or the standalone nozzle's operating value.
 * @param index Zero-based nozzle index.
 * @return Dimensionless thrust factor.
 */
double ThrusterStateEffector::thrustFactor(size_t index) const
{
    if (!this->kappaState) {
        return this->thrusterData[index]->ThrustOps.ThrustFactor;
    }
    return std::as_const(*this->kappaState).stateView()(static_cast<Eigen::Index>(index), 0);
}

// Accepted load and flow samples use the instantaneous factor. Trial stages share the same mean.
double ThrusterStateEffector::loadFactor(size_t index) const
{
    if (!this->stepEnd || this->inertialFrame->acceptedTimeNanos) {
        return this->thrustFactor(index);
    }
    // The spacecraft evaluates endpoint mass properties before committing prescribed commands.
    return this->inertialFrame->scheduledEndNanos ? this->steps[index].averageFactor : this->steps[index].finalFactor;
}

/*! @brief Advance the registered state at the equivalent constant rate during a scheduled step.
 *
 * @param[in] integTime [s] Current integration time.
 * @param[in] rDDot_BN_N [m/s^2] Hub translational acceleration expressed in inertial-frame components.
 * @param[in] omegaDot_BN_B [rad/s^2] Hub angular acceleration expressed in body-frame components.
 * @param[in] sigma_BN Hub attitude relative to the inertial frame.
 */
void ThrusterStateEffector::computeDerivatives(double integTime,
                                               Eigen::Vector3d rDDot_BN_N [[maybe_unused]],
                                               Eigen::Vector3d omegaDot_BN_B [[maybe_unused]],
                                               Eigen::MRPd sigma_BN [[maybe_unused]])
{
    this->validateRegisteredCount();
    if (this->thrusterData.empty()) {
        return;
    }
    const auto kappa = std::as_const(*this->kappaState).stateView();
    auto kappaDot = this->kappaState->derivativeView();
    for (Eigen::Index i = 0; i < kappa.rows(); ++i) {
        const size_t index = static_cast<size_t>(i);
        if (this->stepEnd) {
            kappaDot(i, 0) = this->steps[index].rate;
            continue;
        }
        // Initialization and standalone evaluations use the instantaneous filter equation.
        const auto& nozzle = *this->thrusterData[index];
        const auto& ops = nozzle.ThrustOps;
        const bool firing = ops.ThrustOnCmd > 0.0 && integTime < ops.ThrusterEndTime;
        kappaDot(i, 0) = ((firing ? 1.0 : 0.0) - kappa(i, 0)) * nozzle.cutoffFrequency;
    }
}

/*! @brief Calculate the force and torque exerted on the attached body.
 *
 * @param[in] integTime [s] Current integration time.
 * @param[in] omega_BN_B [rad/s] Hub angular velocity expressed in body-frame components.
 */
void ThrusterStateEffector::calcForceTorqueOnBody(double integTime [[maybe_unused]], Eigen::Vector3d omega_BN_B)
{
    this->updateThrusterLoads(omega_BN_B);
}

/*! @brief Refresh the accepted body and nozzle loads for logging and command processing.
 * @param omega_BN_B [rad/s] Accepted hub angular velocity in body components.
 */
void ThrusterStateEffector::updateThrusterLoads(const Eigen::Vector3d& omega_BN_B)
{
    this->torqueOnBodyPntC_B.setZero();
    this->evaluateThrusterLoads(omega_BN_B, this->forceOnBody_B, this->torqueOnBodyPntB_B, LoadEvaluation::Accepted);
}

/*! @brief Sum nozzle loads using the current thrust factors and sampled mount geometry.
 * @param[in] omega_BN_B [rad/s] Hub angular velocity in body components.
 * @param[out] force_B [N] Total force on the hub in body components.
 * @param[out] torquePntB_B [N*m] Total torque about point B in body components.
 * @param[in] evaluation Only accepted evaluations update nozzle operating data.
 */
void ThrusterStateEffector::evaluateThrusterLoads(const Eigen::Vector3d& omega_BN_B,
                                                  Eigen::Vector3d& force_B,
                                                  Eigen::Vector3d& torquePntB_B,
                                                  LoadEvaluation evaluation)
{
    this->validateRegisteredCount();
    force_B.setZero();
    torquePntB_B.setZero();
    for (size_t i = 0; i < this->thrusterData.size(); ++i) {
        auto& nozzle = *this->thrusterData[i];
        const double factor = evaluation == LoadEvaluation::Stage ? this->loadFactor(i) : this->thrustFactor(i);
        if (evaluation == LoadEvaluation::Accepted) {
            // Command processing also needs the accepted factor while awaiting the first mount pose.
            nozzle.ThrustOps.ThrustFactor = factor;
        }
        const auto& mount = this->bodyToHubInfo[i];
        if (!mount) {
            continue;
        }
        const auto load = thrusterOutput::nozzleLoad(nozzle, *mount, factor);
        force_B += load.force_B;
        torquePntB_B += load.torquePntB_B;
        if (evaluation == LoadEvaluation::Accepted) {
            eigenVector3d2CArray(load.force_B, nozzle.ThrustOps.opThrustForce_B);
            eigenVector3d2CArray(load.torquePntB_B, nozzle.ThrustOps.opThrustTorquePntB_B);
        }
        if (nozzle.updateOnly) {
            continue;
        }

        // Expelled momentum acts on the hub and is excluded from nozzle telemetry.
        thruster::addExpelledMomentum(nozzleMassFlow(nozzle, factor),
                                      nozzle.areaNozzle,
                                      load.location_B,
                                      load.direction_B,
                                      *mount,
                                      omega_BN_B,
                                      force_B,
                                      torquePntB_B);
    }
}

/*! @brief Evaluate the hub force and torque at the current integration stage.
 *
 * @param[in] integTime [s] Current integration time.
 * @param[in,out] backSubContr Backsubstitution contributions.
 * @param[in] sigma_BN Hub attitude relative to the inertial frame.
 * @param[in] omega_BN_B [rad/s] Hub angular velocity expressed in body-frame components.
 * @param[in] g_N [m/s^2] Gravitational acceleration expressed in inertial-frame components.
 */
void ThrusterStateEffector::updateContributions(double integTime [[maybe_unused]],
                                                BackSubMatrices& backSubContr,
                                                Eigen::MRPd sigma_BN [[maybe_unused]],
                                                Eigen::Vector3d omega_BN_B,
                                                Eigen::Vector3d g_N [[maybe_unused]])
{
    this->evaluateThrusterLoads(omega_BN_B, backSubContr.vecTrans, backSubContr.vecRot, LoadEvaluation::Stage);
}

/*! @brief Supply the current propellant flow to connected fuel tanks.
 *
 * @param[in] integTime [s] Current integration time.
 */
void ThrusterStateEffector::updateEffectorMassProps(double integTime [[maybe_unused]])
{
    this->validateRegisteredCount();

    // The tank can request flow before the hub asks for the loads at this stage.
    this->mDotTotal = 0.0; // [kg/s]
    for (size_t i = 0; i < this->thrusterData.size(); ++i) {
        // The initial center-of-mass velocity depends on flow. Only pose availability is
        // needed here. Compute the actual transform once the hub state has been initialized.
        auto& pose = this->attachedBodyInMsgs[i];
        if (this->bodyToHubInfo[i] || (this->initialFlowEpoch && pose.isLinked() && pose.isWritten() &&
                                       isMessageTimeMatched(*this->initialFlowEpoch, pose.timeWritten()))) {
            this->mDotTotal += nozzleMassFlow(*this->thrusterData[i], this->loadFactor(i));
        }
    }
    this->stateDerivContribution(0) = this->mDotTotal;
}

/*! This method is the main cyclical call for the scheduled part of the thruster
 dynamics model.  It reads the current commands array and sets the thruster
 configuration data based on that incoming command set.  Note that the main
 dynamical method (ComputeDynamics()) is not called here and is intended to be
 called from the dynamics plant in the system

 @param CurrentSimNanos The current simulation time in nanoseconds
 */
void ThrusterStateEffector::UpdateState(uint64_t CurrentSimNanos)
{
    //! - Read the inputs and then call ConfigureThrustRequests to set up dynamics
    if (this->ReadInputs(CurrentSimNanos)) {
        // An unlinked input supplies a zero request at the sampling tick, with no message timestamp.
        if (!this->commandInput.lastWrite) {
            // This is a synthetic shutdown. A publisher can still write at this exact tick.
            this->commandInput.reset(CurrentSimNanos);
            // A disconnected publisher can no longer supply a pending future-dated command.
            while (!this->pendingCommands.empty() && this->pendingCommands.back().epoch > CurrentSimNanos) {
                this->pendingCommands.pop_back();
            }
        }
        this->ConfigureThrustRequests();
    }
    this->writeOutputStateMessages(CurrentSimNanos);
}
