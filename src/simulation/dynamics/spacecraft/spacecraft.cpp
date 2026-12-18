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

#include "spacecraft.h"
#include "../_GeneralModuleFiles/svIntegratorRK4.h"
#include "architecture/utilities/avsEigenMRP.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/macroDefinitions.h"
#include <cmath>
#include <limits>
#include <optional>

namespace {
constexpr double unavailableEnergy = std::numeric_limits<double>::quiet_NaN();
constexpr double initialDerivativeTimeStep = 1.0; // [s] Nominal step supplied to effectors during initialization.

// Share the stage tick with gravity only for this evaluation. Reset and zero-duration
// updates can already have an exact epoch when the integrator supplies no tick.
struct ScopedStageTick
{
    ScopedStageTick(DynParamManager::InertialFrame& frame, std::optional<uint64_t> tick)
        : epoch(frame.exactStageTimeNanos)
        , previous(epoch)
    {
        if (tick) {
            epoch = tick;
        }
    }
    ~ScopedStageTick() { epoch = previous; }

    std::optional<uint64_t>& epoch;
    const std::optional<uint64_t> previous;
};
} // namespace

/*! This is the constructor, setting variables to default values */
Spacecraft::Spacecraft()
    : totOrbEnergy(unavailableEnergy)
    , orbPotentialEnergyContr(unavailableEnergy)
{
    // - Set default propery names
    this->sysTimePropertyName = "systemTime";
    this->propName_m_SC = "m_SC";
    this->propName_mDot_SC = "mDot_SC";
    this->propName_centerOfMassSC = "centerOfMassSC";
    this->propName_inertiaSC = "inertiaSC";
    this->propName_inertiaPrimeSC = "inertiaPrimeSC";
    this->propName_centerOfMassPrimeSC = "centerOfMassPrimeSC";
    this->propName_centerOfMassDotSC = "centerOfMassDotSC";

    // - Set values to either zero or default values
    this->dvAccum_CN_B.setZero();
    this->dvAccum_BN_B.setZero();
    this->dvAccum_CN_N.setZero();
    this->nonConservativeAccelpntB_B.setZero();
    this->omegaDot_BN_B.setZero();

    // - Set integrator as RK4 by default
    this->setIntegrator(new svIntegratorRK4(this));
}

/*! This is the destructor, nothing to report here */
Spacecraft::~Spacecraft() {}

/*! This method is used to reset the module.

 */
void Spacecraft::Reset(uint64_t CurrentSimNanos)
{
    // - Verify the user-supplied hub configuration before the dynamics are initialized
    this->hub.validateConfiguration(this->pointMassTranslationalOnly);
    if (this->pointMassTranslationalOnly && !this->states.empty()) {
        bskLogger.bskError("spacecraft: pointMassTranslationalOnly does not support attached state effectors.");
    }

    this->timeBefore = epochSeconds(CurrentSimNanos);
    this->timeBeforeNanos = CurrentSimNanos;
    this->dynManager.inertialFrame.scheduledEndNanos.reset();
    this->dynManager.inertialFrame.initialMountFlow.reset();
    this->initialVelocityChanged = false;
    this->dynManager.externalPoseReaders.clear();
    this->gravField.Reset(CurrentSimNanos);
    this->dynManager.inertialFrame.originReady = this->gravField.originReady;
    this->registerDynamics();

    this->updateAcceptedInertialState();
    this->writeAcceptedStateMessages();

    for (StateEffector* stateEffector : this->states) {
        stateEffector->freezeTopology();
    }
}

/*! This method attaches a stateEffector to the dynamicObject */
void Spacecraft::addStateEffector(StateEffector* newStateEffector)
{
    this->requireMutableTopology("Spacecraft::addStateEffector");
    this->assignStateParamNames<StateEffector*>(newStateEffector);

    this->states.push_back(newStateEffector);
}

/*! This method attaches a dynamicEffector to the dynamicObject */
void Spacecraft::addDynamicEffector(DynamicEffector* newDynamicEffector)
{
    this->assignStateParamNames<DynamicEffector*>(newDynamicEffector);

    this->dynEffectors.push_back(newDynamicEffector->forAttachment(true));
}

void Spacecraft::updateAcceptedInertialState()
{
    auto& frame = this->dynManager.inertialFrame;
    frame.originReady = this->gravField.originReady;
    frame.acceptedTimeNanos = this->timeBeforeNanos;
    if (frame.originReady) {
        this->gravField.updateInertialPosAndVel(
            this->hubR_N->stateView(), this->hubV_N->stateView(), this->timeBeforeNanos);
    }
    this->refreshArticulatedEndpoints(this->timeBefore);
    // Capture a pose published before the spacecraft, while the parent is at the same epoch.
    this->dynManager.sampleExternalPoses();
}

void Spacecraft::updateSystemTime(double stageTime)
{
    const auto& tick = this->dynManager.inertialFrame.exactStageTimeNanos;
    const double nanos = tick ? static_cast<double>(*tick) : std::round(stageTime * SEC2NANO); // [ns]
    *this->sysTime << nanos, stageTime;
}

void Spacecraft::prepareConstraintEndpoints(double time)
{
    this->dynManager.inertialFrame.acceptedTimeNanos.reset();
    if (!this->dynManager.hasConstraint) {
        return;
    }
    this->dynManager.inertialFrame.originReady = this->gravField.originReady;
    if (this->gravField.originReady) {
        const ScopedStageTick stage(this->dynManager.inertialFrame, this->getFixedStageTick());
        this->updateSystemTime(time);
        this->gravField.updateInertialPosAndVel(this->hubR_N->stateView(), this->hubV_N->stateView());
        this->refreshArticulatedEndpoints(time);
    }
}

void Spacecraft::refreshArticulatedEndpoints(double time)
{
    if (!this->states.empty()) {
        const Eigen::MRPd sigma_BN(this->hubSigma->stateView().data());
        const Eigen::Vector3d omega_BN_B = this->hubOmega_BN_B->stateView();
        for (StateEffector* effector : this->states) {
            effector->updateInertialState(time, this->dynManager.inertialFrame, sigma_BN, omega_BN_B);
        }
    }
}

/*! This is the method where the messages of the state of vehicle are written */
void Spacecraft::writeOutputStateMessages(uint64_t clockTime)
{
    if (!this->dynManager.inertialFrame.acceptedTimeNanos) {
        return;
    }
    // Translation-only mode publishes the fixed hub properties initialized at reset.
    if (!this->pointMassTranslationalOnly) {
        this->sumMassProps();
    }
    SCMassPropsMsgPayload massStateOut = this->scMassOutMsg.zeroMsgPayload;
    massStateOut.massSC = (*this->m_SC)(0, 0);
    eigenMatrixXd2CArray(*this->c_B, massStateOut.c_B);
    eigenMatrixXd2CArray(*this->ISCPntB_B, (double*)massStateOut.ISC_PntB_B);
    this->scMassOutMsg.write(&massStateOut, this->moduleID, clockTime);

    if (!this->dynManager.inertialFrame.originReady) {
        return;
    }

    // - Populate state output message
    SCStatesMsgPayload stateOut;
    stateOut = this->scStateOutMsg.zeroMsgPayload;
    eigenMatrixXd2CArray(*this->inertialPositionProperty, stateOut.r_BN_N);
    eigenMatrixXd2CArray(*this->inertialVelocityProperty, stateOut.v_BN_N);
    Eigen::MRPd sigmaLocal_BN;
    if (this->pointMassTranslationalOnly && this->hubSigma == nullptr) {
        sigmaLocal_BN = Eigen::MRPd(this->hub.sigma_BNInit);
    } else {
        sigmaLocal_BN = Eigen::MRPd(this->hubSigma->stateView().data());
    }
    Eigen::Matrix3d dcm_NB = sigmaLocal_BN.toRotationMatrix();
    Eigen::Vector3d rLocal_CN_N = (*this->inertialPositionProperty) + dcm_NB * (*this->c_B);
    Eigen::Vector3d vLocal_CN_N = (*this->inertialVelocityProperty) + dcm_NB * (*this->cDot_B);
    eigenVector3d2CArray(rLocal_CN_N, stateOut.r_CN_N);
    eigenVector3d2CArray(vLocal_CN_N, stateOut.v_CN_N);
    if (this->pointMassTranslationalOnly && this->hubSigma == nullptr) {
        eigenVector3d2CArray(this->hub.sigma_BNInit, stateOut.sigma_BN);
        eigenVector3d2CArray(this->hub.omega_BN_BInit, stateOut.omega_BN_B);
    } else {
        eigenMatrixXd2CArray(this->hubSigma->stateView(), stateOut.sigma_BN);
        eigenMatrixXd2CArray(this->hubOmega_BN_B->stateView(), stateOut.omega_BN_B);
    }
    eigenMatrixXd2CArray(this->dvAccum_CN_B, stateOut.TotalAccumDVBdy);
    stateOut.MRPSwitchCount = this->hub.MRPSwitchCount;
    eigenMatrixXd2CArray(this->dvAccum_BN_B, stateOut.TotalAccumDV_BN_B);
    eigenMatrixXd2CArray(this->dvAccum_CN_N, stateOut.TotalAccumDV_CN_N);
    eigenVector3d2CArray(this->nonConservativeAccelpntB_B, stateOut.nonConservativeAccelpntB_B);
    eigenVector3d2CArray(this->omegaDot_BN_B, stateOut.omegaDot_BN_B);
    this->scStateOutMsg.write(&stateOut, this->moduleID, clockTime);
}

void Spacecraft::validateAttitudeReference()
{
    if (this->pointMassTranslationalOnly && this->attRefInMsg.isLinked()) {
        bskLogger.bskError(
            "spacecraft: pointMassTranslationalOnly does not support attitude reference input messages.");
    }
}

void Spacecraft::applyPrescribedMotion()
{
    this->validateAttitudeReference();
    if (this->attRefInMsg.isLinked() && this->attRefInMsg.isWritten()) {
        Eigen::Vector3d omega_BN_B;
        AttRefMsgPayload attRefMsgBuffer;
        attRefMsgBuffer = this->attRefInMsg();
        Eigen::MRPd sigma_BN = cArray2EigenMRPd(attRefMsgBuffer.sigma_RN);
        Eigen::Vector3d omega_BN_N = cArray2EigenVector3d(attRefMsgBuffer.omega_RN_N);
        Eigen::Matrix3d dcm_BN = sigma_BN.toRotationMatrix().transpose();
        omega_BN_B = dcm_BN * omega_BN_N;

        this->hubSigma->setState(sigma_BN.coeffs());
        this->hubOmega_BN_B->setState(omega_BN_B);
        *this->cDot_B = *this->cPrime_B + omega_BN_B.cross(Eigen::Vector3d(*this->c_B));
    }

    if (this->transRefInMsg.isLinked() && this->transRefInMsg.isWritten()) {
        Eigen::Vector3d r_RN_N;
        Eigen::Vector3d v_RN_N;
        TransRefMsgPayload transRefMsgBuffer;
        transRefMsgBuffer = this->transRefInMsg();

        r_RN_N = cArray2EigenVector3d(transRefMsgBuffer.r_RN_N);
        v_RN_N = cArray2EigenVector3d(transRefMsgBuffer.v_RN_N);

        this->hubR_N->setState(r_RN_N);
        this->hubV_N->setState(v_RN_N);
    }
}

/*! This method is a part of sysModel and is used to integrate the state and update the state in the messaging system */
void Spacecraft::UpdateState(uint64_t CurrentSimNanos)
{
    if (this->getIntegrationOwner()) {
        this->gravField.writeOutputMessages(CurrentSimNanos);
        // A synchronized secondary can also publish between integration steps.
        if (this->dynManager.inertialFrame.initialMountFlow && this->dynManager.inertialFrame.originReady) {
            this->resolveInitialMountFlow(false);
        }
        this->writeAcceptedStateMessages();
    } else {
        this->integrateState(CurrentSimNanos);
    }
}

void Spacecraft::publishIntegratedState(uint64_t tick)
{
    this->postIntegration(tick);
    this->writeAcceptedStateMessages();
}

void Spacecraft::writeAcceptedStateMessages()
{
    if (!this->dynManager.inertialFrame.acceptedTimeNanos) {
        return; // A failed trial left the state-engine properties at an intermediate stage.
    }
    this->writeOutputStateMessages(this->timeBeforeNanos);
    for (StateEffector* effector : this->states) {
        effector->writeOutputStateMessages(this->timeBeforeNanos);
    }
}

/*! This method allows the spacecraft to have access to the current state of the hub for MRP switching, writing
 messages, and calculating energy and momentum */
void Spacecraft::linkInStates(DynParamManager& statesIn)
{
    // - Get access to all hub states
    this->hubR_N = statesIn.getStateObject(this->hub.nameOfHubPosition);
    this->hubV_N = statesIn.getStateObject(this->hub.nameOfHubVelocity);
    if (this->pointMassTranslationalOnly) {
        if (this->dynEffectors.empty()) {
            this->hubSigma = nullptr;
            this->hubOmega_BN_B = nullptr;
        } else {
            this->hubSigma = statesIn.getStateObject(this->hub.nameOfHubSigma);
            this->hubOmega_BN_B = statesIn.getStateObject(this->hub.nameOfHubOmega);
        }
        this->hubGravVelocity = nullptr;
        this->BcGravVelocity = nullptr;
    } else {
        this->hubSigma = statesIn.getStateObject(this->hub.nameOfHubSigma); /* Need sigmaBN for MRP switching */
        this->hubOmega_BN_B = statesIn.getStateObject(this->hub.nameOfHubOmega);
        this->hubGravVelocity = statesIn.getStateObject(this->hub.nameOfHubGravVelocity);
        this->BcGravVelocity = statesIn.getStateObject(this->hub.nameOfBcGravVelocity);
    }

    // - Get access to the hubs position and velocity in the property manager
    this->inertialPositionProperty = statesIn.getPropertyReference(this->gravField.inertialPositionPropName);
    this->inertialVelocityProperty = statesIn.getPropertyReference(this->gravField.inertialVelocityPropName);
    this->g_N = statesIn.getPropertyReference(this->gravField.vehicleGravityPropName);
}

/*! This method is used to initialize the simulation by registering all of the states, linking the dynamicEffectors,
 stateEffectors, and the hub, initialize gravity, and initialize the sim with the initial conditions specified in python
 for the simulation */
void Spacecraft::registerDynamics()
{
    // The tank can preview the initial nozzle commands before the first force evaluation.
    const ScopedStageTick initial(this->dynManager.inertialFrame, this->timeBeforeNanos);

    // - Spacecraft initiates all of the spaceCraft mass properties
    Eigen::MatrixXd initM_SC(1, 1);
    Eigen::MatrixXd initMDot_SC(1, 1);
    Eigen::MatrixXd initC_B(3, 1);
    Eigen::MatrixXd initISCPntB_B(3, 3);
    Eigen::MatrixXd initCPrime_B(3, 1);
    Eigen::MatrixXd initCDot_B(3, 1);
    Eigen::MatrixXd initISCPntBPrime_B(3, 3);
    Eigen::MatrixXd systemTime(2, 1);
    initM_SC.setZero();
    initMDot_SC.setZero();
    initC_B.setZero();
    initISCPntB_B.setZero();
    initCPrime_B.setZero();
    initCDot_B.setZero();
    initISCPntBPrime_B.setZero();
    systemTime.setZero();
    // - Create the properties
    this->m_SC = this->dynManager.createProperty(this->propName_m_SC, initM_SC);
    this->mDot_SC = this->dynManager.createProperty(this->propName_mDot_SC, initMDot_SC);
    this->c_B = this->dynManager.createProperty(this->propName_centerOfMassSC, initC_B);
    this->ISCPntB_B = this->dynManager.createProperty(this->propName_inertiaSC, initISCPntB_B);
    this->ISCPntBPrime_B = this->dynManager.createProperty(this->propName_inertiaPrimeSC, initISCPntBPrime_B);
    this->cPrime_B = this->dynManager.createProperty(this->propName_centerOfMassPrimeSC, initCPrime_B);
    this->cDot_B = this->dynManager.createProperty(this->propName_centerOfMassDotSC, initCDot_B);
    this->sysTime = this->dynManager.createProperty(this->sysTimePropertyName, systemTime);

    // - Register the gravity properties with the dynManager, 'erbody wants g_N!
    this->gravField.registerProperties(this->dynManager);

    // - Register the hub states
    if (this->pointMassTranslationalOnly) {
        this->hub.registerTranslationalStates(this->dynManager);
        if (!this->dynEffectors.empty()) {
            this->hub.registerAttitudeStates(this->dynManager);
        }
    } else {
        this->hub.registerStates(this->dynManager);
    }

    // - Loop through stateEffectors to register their states
    std::vector<StateEffector*>::iterator stateIt;
    for (stateIt = this->states.begin(); stateIt != this->states.end(); stateIt++) {
        (*stateIt)->registerStates(this->dynManager);
    }

    this->dynManager.finalizeStates();

    // - Link in states for the Spacecraft, gravity and the hub
    this->linkInStates(this->dynManager);
    this->gravField.linkInStates(this->dynManager);
    this->hub.linkInStates(this->dynManager);
    // The center-of-mass offset and its inertial velocity depend on the initial hub attitude and rate.
    this->applyPrescribedMotion();

    // - Update the mass properties of the spacecraft to retrieve c_B and cDot_B to update r_BN_N and v_BN_N
    if (this->pointMassTranslationalOnly) {
        (*this->m_SC)(0, 0) = this->hub.mHub;
        (*this->ISCPntB_B) = this->hub.IHubPntBc_B;
    } else {
        // Use the prescribed pose and rates at reset when converting the initial center-of-mass state to the hub state.
        for (StateEffector* effector : this->states) {
            effector->applyPrescribedCommands(this->timeBeforeNanos);
        }
        this->updateSCMassProps(this->timeBefore);
    }

    // A written translation reference already specifies point B. Otherwise the initial state specifies point C.
    const bool hubTranslationPrescribed = this->transRefInMsg.isLinked() && this->transRefInMsg.isWritten();
    if (!this->pointMassTranslationalOnly && !hubTranslationPrescribed) {
        Eigen::Vector3d rInit_BN_N = this->hubR_N->stateView();
        Eigen::MRPd sigma_BN(this->hubSigma->stateView().data());
        Eigen::Matrix3d dcm_NB = sigma_BN.toRotationMatrix();
        // - Substract off the center mass to leave r_BN_N
        rInit_BN_N -= dcm_NB * (*this->c_B);
        // - Subtract off cDot_B to get v_BN_N
        Eigen::Vector3d vInit_BN_N = this->hubV_N->stateView();
        vInit_BN_N -= dcm_NB * (*this->cDot_B);
        // - Finally set the translational states r_BN_N and v_BN_N with the corrections
        this->hubR_N->setState(rInit_BN_N);
        this->hubV_N->setState(vInit_BN_N);
    }

    // - Loop through the stateEffectros to link in the states needed
    for (stateIt = this->states.begin(); stateIt != this->states.end(); stateIt++) {
        (*stateIt)->linkInStates(this->dynManager);
    }

    // - Loop through the dynamicEffectors to link in the states needed
    std::vector<DynamicEffector*>::iterator dynIt;
    for (dynIt = this->dynEffectors.begin(); dynIt != this->dynEffectors.end(); dynIt++) {
        (*dynIt)->linkInStates(this->dynManager);
    }

    auto& frame = this->dynManager.inertialFrame;
    if (!this->states.empty() && !this->dynManager.externalPoseReaders.empty()) {
        // Sample the same inputs on both sides of the first match. This isolates the new
        // nozzles even when a leak changes at the same tick or flow is shared with slosh.
        auto& initialFlow = frame.initialMountFlow.emplace();
        initialFlow.sampleRate = [this]() -> Eigen::Vector3d {
            this->sumMassProps();
            return *this->cPrime_B;
        };
        initialFlow.applyChange = [this](const Eigen::Vector3d& previousRate_B) {
            this->sumMassProps();
            if (this->transRefInMsg.isLinked() && this->transRefInMsg.isWritten()) {
                return;
            }
            const Eigen::Vector3d rateChange_B = *this->cPrime_B - previousRate_B;
            if (!rateChange_B.isZero(0.0)) {
                // A diagnostic or a synchronized secondary can read this state before preIntegration.
                const Eigen::MRPd sigma_BN(this->hubSigma->stateView().data());
                const Eigen::Vector3d correction_N = sigma_BN.toRotationMatrix() * rateChange_B;
                this->hubV_N->stateView() -= correction_N;
                *this->inertialVelocityProperty -= correction_N;
                this->initialVelocityChanged = true;
            }
        };
    }
    this->updateAcceptedInertialState();
    if (frame.initialMountFlow && frame.originReady) {
        this->resolveInitialMountFlow(true);
    }
    this->refreshInitialDerivatives();
}

void Spacecraft::resolveInitialMountFlow(bool publishPoses)
{
    if (publishPoses) {
        this->writeAcceptedStateMessages();
    }
    // Sample after all platforms have published, independent of their registration order.
    this->dynManager.sampleExternalPoses();
    if (!this->initialVelocityChanged) {
        return;
    }
    // Refresh both ends of the velocity difference used for expelled momentum.
    this->initialVelocityChanged = false;
    this->refreshArticulatedEndpoints(this->timeBefore);
    this->writeAcceptedStateMessages();
    this->dynManager.sampleExternalPoses();
}

void Spacecraft::refreshInitialDerivatives()
{
    this->equationsOfMotion(this->timeBefore, initialDerivativeTimeStep);
}

/*! This method is used to update the mass properties of the entire spacecraft using contributions from stateEffectors
 */
void Spacecraft::updateSCMassProps(double time)
{
    this->hub.updateEffectorMassProps(time);
    for (StateEffector* effector : this->states) {
        effector->effProps.hasMassPropertyRateDynamics = false;
        effector->updateEffectorMassProps(time);
    }
    this->sumMassProps();
}

void Spacecraft::sumMassProps()
{
    // Accumulate in fixed-size locals before writing the shared, dynamically sized properties.
    const auto& hubProps = this->hub.effProps;
    double mass = hubProps.mEff;
    double massRate = 0.0; // [kg/s]
    Eigen::Matrix3d inertia_B = hubProps.IEffPntB_B;
    Eigen::Matrix3d inertiaRate_B = Eigen::Matrix3d::Zero();
    Eigen::Vector3d firstMoment_B = mass * hubProps.rEff_CB_B;
    Eigen::Vector3d firstMomentPrime_B = Eigen::Vector3d::Zero();
    this->mDotDynamics = 0.0; // [kg/s]
    this->cPrimeEffectorDynamics_B.setZero();
    this->ISCPntBPrimeDynamics_B.setZero();

    for (const StateEffector* effector : this->states) {
        const auto& props = effector->effProps;
        mass += props.mEff;
        massRate += props.mEffDot;
        inertia_B += props.IEffPntB_B;
        inertiaRate_B += props.IEffPrimePntB_B;
        firstMoment_B += props.mEff * props.rEff_CB_B;
        firstMomentPrime_B += props.mEff * props.rEffPrime_CB_B + props.mEffDot * props.rEff_CB_B;

        // Dynamics may omit mass-flow terms that still belong in the reported properties.
        const bool useDynamicsRates = props.hasMassPropertyRateDynamics;
        this->mDotDynamics += useDynamicsRates ? props.mEffDotDynamics : props.mEffDot;
        this->cPrimeEffectorDynamics_B +=
            props.mEff * (useDynamicsRates ? props.rEffPrime_CB_BDynamics : props.rEffPrime_CB_B);
        this->ISCPntBPrimeDynamics_B += useDynamicsRates ? props.IEffPrimePntB_BDynamics : props.IEffPrimePntB_B;
    }

    const Eigen::Vector3d center_B = firstMoment_B / mass;
    const Eigen::Vector3d centerPrime_B = firstMomentPrime_B / mass - massRate * center_B / mass;
    const Eigen::Vector3d omega_BN_B = this->hubOmega_BN_B->stateView();
    (*this->m_SC)(0, 0) = mass;
    (*this->mDot_SC)(0, 0) = massRate;
    *this->ISCPntB_B = inertia_B;
    *this->ISCPntBPrime_B = inertiaRate_B;
    *this->c_B = center_B;
    *this->cPrime_B = centerPrime_B;
    *this->cDot_B = centerPrime_B + omega_BN_B.cross(center_B);
    this->cPrimeEffectorDynamics_B /= mass;
}

/*! Return true if the spacecraft can use direct rigid-hub equations instead of
 the full Backsubstitution path. */
bool Spacecraft::useHubOnlyFastPath() const
{
    return this->states.empty() && this->hub.r_BcB_B.isZero();
}

/*! This method is solving Xdot = F(X,t) for the system. The hub needs to calculate its derivatives, along with all of
 the stateEffectors. The hub also has gravity and dynamicEffectors acting on it and these relationships are controlled
 in this method. At the end of this method all of the states will have their corresponding state derivatives set in the
 dynParam Manager thus solving for Xdot*/
void Spacecraft::equationsOfMotion(double integTimeSeconds, double timeStep)
{
    this->stateEffectorDerivativesReady = false;
    const ScopedStageTick stage(this->dynManager.inertialFrame, this->getFixedStageTick());
    this->updateSystemTime(integTimeSeconds);
    // A planet publisher may run after the spacecraft at reset or on the zero-duration initial tick.
    if (!this->gravField.ephemeridesReady()) {
        return;
    }
    this->dynManager.inertialFrame.acceptedTimeNanos.reset();

    const bool hubOnly = this->useHubOnlyFastPath();
    if (!hubOnly || !this->dynEffectors.empty()) {
        this->gravField.updateInertialPosAndVel(this->hubR_N->stateView(), this->hubV_N->stateView());
    }

    if (this->pointMassTranslationalOnly) {
        Eigen::Vector3d rLocal_BN_N = this->hubR_N->stateView();
        Eigen::Vector3d vLocal_BN_N = this->hubV_N->stateView();

        this->gravField.computeGravityField(rLocal_BN_N, vLocal_BN_N);

        this->sumForceExternal_N.setZero();
        this->sumForceExternal_B.setZero();
        std::vector<DynamicEffector*>::iterator dynIt;
        for (dynIt = this->dynEffectors.begin(); dynIt != this->dynEffectors.end(); dynIt++) {
            (*dynIt)->computeForceTorque(integTimeSeconds, timeStep);
            this->sumForceExternal_N += (*dynIt)->forceExternal_N;
            this->sumForceExternal_B += (*dynIt)->forceExternal_B;
        }

        Eigen::MRPd sigmaLocal_BN;
        sigmaLocal_BN = this->hub.sigma_BNInit;
        if (this->hubSigma != nullptr) {
            sigmaLocal_BN = (Eigen::Vector3d)this->hubSigma->stateView();
            this->hubSigma->setDerivative(Eigen::Vector3d::Zero());
        }
        if (this->hubOmega_BN_B != nullptr) {
            this->hubOmega_BN_B->setDerivative(Eigen::Vector3d::Zero());
        }
        Eigen::Matrix3d dcm_NB = sigmaLocal_BN.toRotationMatrix();
        Eigen::Vector3d nonConservativeAccel_N =
            (this->sumForceExternal_N + dcm_NB * this->sumForceExternal_B) / (*this->m_SC)(0, 0);

        this->hubR_N->setDerivative(vLocal_BN_N);
        this->hubV_N->setDerivative(*this->g_N + nonConservativeAccel_N);
        return;
    }

    if (hubOnly) {
        Eigen::Vector3d rLocal_BN_N = this->hubR_N->stateView();
        Eigen::Vector3d vLocal_BN_N = this->hubV_N->stateView();

        this->gravField.computeGravityField(rLocal_BN_N, vLocal_BN_N);

        this->sumForceExternal_B.setZero();
        this->sumForceExternal_N.setZero();
        this->sumTorquePntB_B.setZero();

        std::vector<DynamicEffector*>::iterator dynIt;
        for (dynIt = this->dynEffectors.begin(); dynIt != this->dynEffectors.end(); dynIt++) {
            (*dynIt)->computeForceTorque(integTimeSeconds, timeStep);
            this->sumForceExternal_N += (*dynIt)->forceExternal_N;
            this->sumForceExternal_B += (*dynIt)->forceExternal_B;
            this->sumTorquePntB_B += (*dynIt)->torqueExternalPntB_B;
        }

        this->hub.computeHubOnlyDerivatives(this->sumForceExternal_N, this->sumForceExternal_B, this->sumTorquePntB_B);
        return;
    }

    // - Zero all Matrices and vectors for back-sub and the dynamics
    this->hub.hubBackSubMatrices.matrixA.setZero();
    this->hub.hubBackSubMatrices.matrixB.setZero();
    this->hub.hubBackSubMatrices.matrixC.setZero();
    this->hub.hubBackSubMatrices.matrixD.setZero();
    this->hub.hubBackSubMatrices.vecTrans.setZero();
    this->hub.hubBackSubMatrices.vecRot.setZero();
    this->sumForceExternal_B.setZero();
    this->sumForceExternal_N.setZero();
    this->sumTorquePntB_B.setZero();

    // - Update the mass properties of the spacecraft
    this->updateSCMassProps(integTimeSeconds);

    // Evaluate gravity at the current center of mass.
    Eigen::MRPd sigmaBNLoc(this->hubSigma->stateView().data());
    const Eigen::Matrix3d dcm_NB = sigmaBNLoc.toRotationMatrix();
    Eigen::Vector3d omegaState = this->hubOmega_BN_B->stateView();
    Eigen::Vector3d rLocal_CN_N = this->hubR_N->stateView() + dcm_NB * Eigen::Vector3d(*this->c_B);
    Eigen::Vector3d vLocal_CN_N = this->hubV_N->stateView() + dcm_NB * Eigen::Vector3d(*this->cDot_B);

    this->gravField.computeGravityField(rLocal_CN_N, vLocal_CN_N);

    // - Loop through dynEffectors to compute force and torque on the s/c
    std::vector<DynamicEffector*>::iterator dynIt;
    for (dynIt = this->dynEffectors.begin(); dynIt != this->dynEffectors.end(); dynIt++) {
        // - Compute the force and torque contributions from the dynamicEffectors
        (*dynIt)->computeForceTorque(integTimeSeconds, timeStep);
        this->sumForceExternal_N += (*dynIt)->forceExternal_N;
        this->sumForceExternal_B += (*dynIt)->forceExternal_B;
        this->sumTorquePntB_B += (*dynIt)->torqueExternalPntB_B;
    }

    // - Loop through state effectors to get contributions for Backsubstitution
    std::vector<StateEffector*>::iterator it;
    for (it = this->states.begin(); it != this->states.end(); it++) {
        /* - Set the contribution matrices to zero (just in case a stateEffector += on the matrix or the stateEffector
         doesn't have a contribution for a matrix and doesn't set the matrix to zero */
        this->backSubContributions.matrixA.setZero();
        this->backSubContributions.matrixB.setZero();
        this->backSubContributions.matrixC.setZero();
        this->backSubContributions.matrixD.setZero();
        this->backSubContributions.vecTrans.setZero();
        this->backSubContributions.vecRot.setZero();

        // - Call the update contributions method for the stateEffectors and add in contributions to the hub matrices
        (*it)->updateContributions(integTimeSeconds, this->backSubContributions, sigmaBNLoc, omegaState, *this->g_N);
        this->hub.hubBackSubMatrices.matrixA += this->backSubContributions.matrixA;
        this->hub.hubBackSubMatrices.matrixB += this->backSubContributions.matrixB;
        this->hub.hubBackSubMatrices.matrixC += this->backSubContributions.matrixC;
        this->hub.hubBackSubMatrices.matrixD += this->backSubContributions.matrixD;
        this->hub.hubBackSubMatrices.vecTrans += this->backSubContributions.vecTrans;
        this->hub.hubBackSubMatrices.vecRot += this->backSubContributions.vecRot;
    }

    // - Finish the math that is needed
    Eigen::Vector3d cLocal_B;
    Eigen::Vector3d cPrimeLocal_B;
    cLocal_B = *this->c_B;
    const double mDotLocal = this->mDotDynamics;
    const Eigen::Matrix3d& inertiaRateLocal_B = this->ISCPntBPrimeDynamics_B;
    // source first moments remain omitted from the dynamics rate
    cPrimeLocal_B = this->cPrimeEffectorDynamics_B - mDotLocal * cLocal_B / (*this->m_SC)(0, 0);

    Eigen::Matrix3d intermediateMatrix;
    Eigen::Vector3d intermediateVector;
    Eigen::Vector3d omegaLocalBN_B = omegaState;
    this->hub.hubBackSubMatrices.matrixA += (*this->m_SC)(0, 0) * intermediateMatrix.Identity();
    intermediateMatrix = eigenTilde((*this->c_B)); // make c_B skew symmetric matrix
    this->hub.hubBackSubMatrices.matrixB += -(*this->m_SC)(0, 0) * intermediateMatrix;
    this->hub.hubBackSubMatrices.matrixC += (*this->m_SC)(0, 0) * intermediateMatrix;
    this->hub.hubBackSubMatrices.matrixD += *ISCPntB_B;
    this->hub.hubBackSubMatrices.vecTrans +=
        -2.0 * (*this->m_SC)(0, 0) * omegaLocalBN_B.cross(cPrimeLocal_B) -
        (*this->m_SC)(0, 0) * omegaLocalBN_B.cross(omegaLocalBN_B.cross(cLocal_B)) -
        2.0 * mDotLocal * (cPrimeLocal_B + omegaLocalBN_B.cross(cLocal_B));
    intermediateVector = *ISCPntB_B * omegaLocalBN_B;
    this->hub.hubBackSubMatrices.vecRot +=
        -omegaLocalBN_B.cross(intermediateVector) - inertiaRateLocal_B * omegaLocalBN_B;

    // - Map external force_N to the body frame
    Eigen::Vector3d sumForceExternalMappedToB;
    sumForceExternalMappedToB = dcm_NB.transpose() * this->sumForceExternal_N;

    // - Edit both v_trans and v_rot with gravity and external force and torque
    Eigen::Vector3d gLocal_N = *this->g_N;

    // -  Make additional contributions to the matrices from the hub

    // - Need to find force of gravity on the spacecraft
    Eigen::Vector3d gravityForce_N;
    gravityForce_N = (*this->m_SC)(0, 0) * gLocal_N;

    Eigen::Vector3d gravityForce_B;
    gravityForce_B = dcm_NB.transpose() * gravityForce_N;
    this->hub.hubBackSubMatrices.vecTrans += gravityForce_B + sumForceExternalMappedToB + this->sumForceExternal_B;
    this->hub.hubBackSubMatrices.vecRot += cLocal_B.cross(gravityForce_B) + this->sumTorquePntB_B;

    // - Compute the derivatives of the hub states before looping through stateEffectors
    this->hub.computeDerivatives(
        integTimeSeconds, this->hubV_N->derivativeView(), this->hubOmega_BN_B->derivativeView(), sigmaBNLoc);

    Eigen::Vector3d hubVDeriv = this->hubV_N->derivativeView();
    Eigen::Vector3d hubOmegaDeriv = this->hubOmega_BN_B->derivativeView();

    // - Loop through state effectors for compute derivatives
    for (it = states.begin(); it != states.end(); it++) {
        (*it)->computeDerivatives(integTimeSeconds, hubVDeriv, hubOmegaDeriv, sigmaBNLoc);
    }
    this->stateEffectorDerivativesReady = !this->states.empty();
}

void Spacecraft::equationsOfMotionDiffusion(double integTimeSeconds, double timeStep)
{
    this->equationsOfMotion(integTimeSeconds, timeStep);
}

void Spacecraft::prepareIntegrationInputs(uint64_t integrateToThisTimeNanos)
{
    this->validateAttitudeReference();
    const auto* unwrittenBody = this->gravField.loadEphemerides(false);
    if (!this->gravField.originReady) {
        this->dynManager.inertialFrame.originReady = false;
    }
    if (unwrittenBody && integrateToThisTimeNanos != this->timeBeforeNanos) {
        this->bskLogger.bskError(
            "spacecraft '%s', planet '%s': the linked ephemeris must be written before advancing the dynamics.",
            this->ModelTag.c_str(),
            unwrittenBody->planetName.c_str());
    }
    if (!this->getIntegrationOwner()) {
        // The primary samples first so that secondaries can read its forwarded ephemeris.
        this->gravField.writeOutputMessages(integrateToThisTimeNanos);
    }
}

/*! @brief Prepare the spacecraft state after the group has sampled its inputs.
 * @param integrateToThisTimeNanos [ns] Requested end of the step.
 */
void Spacecraft::preIntegration(uint64_t integrateToThisTimeNanos)
{
    auto& end = this->dynManager.inertialFrame.scheduledEndNanos;
    end.reset();
    this->timeStep = diffNanoToSec(integrateToThisTimeNanos, this->timeBeforeNanos); // - Find the time step in seconds
    // Complete the deferred publication at the accepted start tick. Mounted thrusters
    // need both the hub and the articulated poses before sampling the first interval.
    const bool originAvailable = !this->dynManager.inertialFrame.originReady && this->gravField.originReady;
    if (this->dynManager.inertialFrame.initialMountFlow && this->gravField.originReady) {
        if (originAvailable) {
            this->updateAcceptedInertialState();
        }
        this->resolveInitialMountFlow(originAvailable);
    } else if (originAvailable && integrateToThisTimeNanos != this->timeBeforeNanos) {
        this->updateAcceptedInertialState();
        this->writeAcceptedStateMessages();
    }
    if (integrateToThisTimeNanos > this->timeBeforeNanos) {
        end = integrateToThisTimeNanos;
        // A publisher scheduled after the last spacecraft update may have supplied the start pose.
        this->dynManager.sampleExternalPoses();
    }
    if (!this->pointMassTranslationalOnly && !this->useHubOnlyFastPath()) {
        // Sample current effector motion and mass flow at the start of the delta-v interval.
        for (StateEffector* effector : this->states) {
            effector->applyPrescribedCommands(this->timeBeforeNanos);
        }
        this->updateSCMassProps(this->timeBefore);
    }
    if (integrateToThisTimeNanos == this->timeBeforeNanos) {
        this->applyPrescribedMotion();
        this->updateAcceptedInertialState();
    }
    if (this->pointMassTranslationalOnly) {
        return;
    }

    // - Find v_CN_N before integration for accumulated DV
    Eigen::Vector3d oldV_BN_N = this->hubV_N->stateView(); // - V_BN_N before integration
    Eigen::Vector3d oldV_CN_N;                             // - V_CN_N before integration
    Eigen::MRPd oldSigma_BN;                               // - Sigma_BN before integration
    // - Get the angular rate, oldOmega_BN_B from the dyn manager
    this->oldOmega_BN_B = this->hubOmega_BN_B->stateView();
    // - Get center of mass, v_BN_N and dcm_NB from the dyn manager
    oldSigma_BN = Eigen::MRPd(this->hubSigma->stateView().data());
    // - Finally find v_CN_N
    Eigen::Matrix3d oldDcm_NB = oldSigma_BN.toRotationMatrix(); // - dcm_NB before integration
    oldV_CN_N = oldV_BN_N + oldDcm_NB * (*this->cDot_B);

    // - Integrate the state from the last time (timeBefore) to the integrateToThisTime
    this->hub.matchGravitytoVelocityState(oldV_CN_N); // Set gravity velocity to base velocity for DV estimation
}

/*! Perform post-integration steps
 @param integrateToThisTimeNanos Time to integrate to
 */
void Spacecraft::postIntegration(uint64_t integrateToThisTimeNanos)
{
    this->dynManager.inertialFrame.scheduledEndNanos.reset();
    if (integrateToThisTimeNanos != this->timeBeforeNanos) {
        this->dynManager.inertialFrame.initialMountFlow.reset();
    }
    this->timeBeforeNanos =
        integrateToThisTimeNanos; // - copy the current time into previous time for next integrate state call
    this->timeBefore = epochSeconds(integrateToThisTimeNanos);
    if (this->pointMassTranslationalOnly) {
        this->applyPrescribedMotion();
        this->updateAcceptedInertialState();
        return;
    }

    const double integrateToThisTime = this->timeBefore; // [s]

    // - Call mass properties to get current info on the mass props of the spacecraft
    this->updateSCMassProps(integrateToThisTime);

    // - Find v_CN_N after the integration for accumulated DV
    Eigen::Vector3d newV_BN_N = this->hubV_N->stateView();       // - V_BN_N after integration
    Eigen::Vector3d newV_CN_N;                                   // - V_CN_N after integration
    Eigen::MRPd newSigma_BN(this->hubSigma->stateView().data()); // - Sigma_BN after integration
    // - Get center of mass, v_BN_N and dcm_NB
    Eigen::Matrix3d newDcm_NB = newSigma_BN.toRotationMatrix(); // - dcm_NB after integration
    newV_CN_N = newV_BN_N + newDcm_NB * (*this->cDot_B);

    // - Find accumulated DV of the center of mass in the body frame
    this->dvAccum_CN_B += newDcm_NB.transpose() * (newV_CN_N - this->BcGravVelocity->stateView());

    // - Find the accumulated DV of the body frame in the body frame
    this->dvAccum_BN_B += newDcm_NB.transpose() * (newV_BN_N - this->hubGravVelocity->stateView());

    // - Find the accumulated DV of the center of mass in the inertial frame
    this->dvAccum_CN_N += newV_CN_N - this->BcGravVelocity->stateView();

    // - non-conservative acceleration of the body frame in the body frame
    if (fabs(this->timeStep) > 1e-10) {
        this->nonConservativeAccelpntB_B =
            (newDcm_NB.transpose() * (newV_BN_N - this->hubGravVelocity->stateView())) / this->timeStep;
    } else {
        this->nonConservativeAccelpntB_B = { 0., 0., 0. };
    }

    // - angular acceleration in the body frame
    Eigen::Vector3d newOmega_BN_B;
    newOmega_BN_B = this->hubOmega_BN_B->stateView();
    if (fabs(this->timeStep) > 1e-10) {
        this->omegaDot_BN_B =
            (newOmega_BN_B - this->oldOmega_BN_B) / this->timeStep; // angular acceleration of B wrt N in the Body frame
    } else {
        this->omegaDot_BN_B = { 0., 0., .0 };
    }

    this->hub.modifyStates(integrateToThisTime);
    this->applyPrescribedMotion();
    this->updateAcceptedInertialState();
    // A command stamped at the endpoint sets up the next interval, after the completed step's delta-v.
    for (StateEffector* effector : this->states) {
        effector->applyPrescribedCommands(integrateToThisTimeNanos);
    }

    // - Compute Energy and Momentum
    this->computeAcceptedStateEnergyMomentum();

    // - Loop over stateEffectors to call modifyStates
    std::vector<StateEffector*>::iterator it;
    for (it = this->states.begin(); it != this->states.end(); it++) {
        // - Call energy and momentum calulations for stateEffectors
        (*it)->modifyStates(integrateToThisTime);
    }
    // - Compute force and torque on the body due to stateEffectors
    this->calcForceTorqueFromStateEffectors(integrateToThisTime, this->hubOmega_BN_B->stateView());
}

void Spacecraft::computeEnergyMomentum(double time [[maybe_unused]])
{
    if (this->pointMassTranslationalOnly) {
        this->bskLogger.bskError(
            "spacecraft: computeEnergyMomentum is unavailable in pointMassTranslationalOnly mode.");
    }
    if (this->hubR_N == nullptr || !this->gravField.ephemeridesReady()) {
        this->bskLogger.bskError("spacecraft: orbital energy requires initialized dynamics and a sample from every "
                                 "linked planet ephemeris.");
    }
    if (!this->dynManager.inertialFrame.acceptedTimeNanos) {
        this->bskLogger.bskError("spacecraft: energy and momentum require an accepted spacecraft state.");
    }
    this->computeAcceptedStateEnergyMomentum();
}

void Spacecraft::computeAcceptedStateEnergyMomentum()
{
    this->sumMassProps();

    // - Grab values from state Manager
    Eigen::Vector3d rLocal_BN_N = hubR_N->stateView();
    Eigen::Vector3d rDotLocal_BN_N = hubV_N->stateView();
    Eigen::MRPd sigmaLocal_BN(hubSigma->stateView().data());

    // - Find DCM's
    Eigen::Matrix3d dcmLocal_NB = sigmaLocal_BN.toRotationMatrix();
    Eigen::Matrix3d dcmLocal_BN = dcmLocal_NB.transpose();

    // - Convert from inertial frame to body frame
    Eigen::Vector3d rBNLocal_B;
    Eigen::Vector3d rDotBNLocal_B;
    rBNLocal_B = dcmLocal_BN * rLocal_BN_N;
    rDotBNLocal_B = dcmLocal_BN * rDotLocal_BN_N;

    // - zero necessarry variables
    Eigen::Vector3d totOrbAngMomPntN_B;
    Eigen::Vector3d totRotAngMomPntC_B;
    totOrbAngMomPntN_B.setZero();
    totRotAngMomPntC_B.setZero();
    this->totOrbAngMomPntN_N.setZero();
    this->totRotAngMomPntC_N.setZero();
    this->rotAngMomPntCContr_B.setZero();
    this->totOrbEnergy = 0.0;
    this->totRotEnergy = 0.0;
    this->rotEnergyContr = 0.0;

    // Use the same accepted epoch for the hub, state effectors and gravity.
    this->hub.updateEnergyMomContributions(
        this->timeBefore, this->rotAngMomPntCContr_B, this->rotEnergyContr, this->hubOmega_BN_B->stateView());
    totRotAngMomPntC_B += this->rotAngMomPntCContr_B;
    this->totRotEnergy += this->rotEnergyContr;

    // - Loop over stateEffectors to get their contributions to energy and momentum
    std::vector<StateEffector*>::iterator it;
    for (it = this->states.begin(); it != this->states.end(); it++) {
        // - Set the matrices to zero
        this->rotAngMomPntCContr_B.setZero();
        this->rotEnergyContr = 0.0;

        // - Call energy and momentum calulations for stateEffectors
        (*it)->updateEnergyMomContributions(
            this->timeBefore, this->rotAngMomPntCContr_B, this->rotEnergyContr, this->hubOmega_BN_B->stateView());
        totRotAngMomPntC_B += this->rotAngMomPntCContr_B;
        this->totRotEnergy += this->rotEnergyContr;
    }

    // - Get cDot_B from manager
    Eigen::Vector3d cDotLocal_B = (*this->cDot_B);

    // - Add in orbital kinetic energy into the total orbital energy calculations
    this->totOrbEnergy +=
        1.0 / 2.0 * (*this->m_SC)(0, 0) *
        (rDotBNLocal_B.dot(rDotBNLocal_B) + 2.0 * rDotBNLocal_B.dot(cDotLocal_B) + cDotLocal_B.dot(cDotLocal_B));

    // - Call gravity effector and add in its potential contributions to the total orbital energy calculations
    this->orbPotentialEnergyContr = 0.0;
    Eigen::Vector3d rLocal_CN_N = this->hubR_N->stateView() + dcmLocal_NB * (*this->c_B);
    if (!this->gravField.ephemeridesReady()) {
        // A scheduled update at reset can precede the first ephemeris sample.
        this->orbPotentialEnergyContr = unavailableEnergy;
    } else {
        this->gravField.updateEnergyContributions(rLocal_CN_N, this->orbPotentialEnergyContr, this->timeBeforeNanos);
    }
    this->totOrbEnergy += (*this->m_SC)(0, 0) * this->orbPotentialEnergyContr;

    // - Find total rotational energy
    this->totRotEnergy += -1.0 / 2.0 * (*this->m_SC)(0, 0) * cDotLocal_B.dot(cDotLocal_B);

    // - Find orbital angular momentum for the spacecraft
    Eigen::Vector3d rCN_N;
    Eigen::Vector3d rDotCN_N;
    rCN_N = rLocal_BN_N + dcmLocal_NB * (*this->c_B);
    rDotCN_N = rDotLocal_BN_N + dcmLocal_NB * cDotLocal_B;
    this->totOrbAngMomPntN_N = (*this->m_SC)(0, 0) * (rCN_N.cross(rDotCN_N));

    // - Find rotational angular momentum for the spacecraft
    totRotAngMomPntC_B += -(*this->m_SC)(0, 0) * (Eigen::Vector3d(*this->c_B)).cross(cDotLocal_B);
    this->totRotAngMomPntC_N = dcmLocal_NB * totRotAngMomPntC_B;
}

/*! @brief Update state-effector reaction loads using the last evaluated derivatives.
 * @param time Accepted spacecraft time [s].
 * @param omega_BN_B Hub angular velocity relative to the inertial frame, expressed in body coordinates [rad/s].
 */
void Spacecraft::calcForceTorqueFromStateEffectors(double time, Eigen::Vector3d omega_BN_B)
{
    // Scheduled loads run only after integration succeeds. A direct call can arrive during a trial
    // or after the first ephemeris is sampled but before the hinge derivatives have been evaluated.
    if (!this->dynManager.inertialFrame.acceptedTimeNanos || !this->stateEffectorDerivativesReady ||
        !this->gravField.ephemeridesReady()) {
        return;
    }
    std::vector<StateEffector*>::iterator it;
    for (it = this->states.begin(); it != this->states.end(); it++) {
        (*it)->calcForceTorqueOnBody(time, omega_BN_B);
    }
}
