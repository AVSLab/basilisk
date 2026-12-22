/*
 ISC License

 Copyright (c) 2021, Autonomous Vehicle Systems Lab, University of Colorado Boulder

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

#include "fswAlgorithms/smallBodyNavigation/smallBodyNavEKF/smallBodyNavEKF.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include <cmath>
#include <cstddef>
#include <math.h>

/*! This is the constructor for the module class.  It sets default variable
    values and initializes the various parts of the model */
SmallBodyNavEKF::SmallBodyNavEKF()
{
    this->mu_sun = 1.327124e20;
    this->o_hat_3_tilde.setZero();
    this->o_hat_3_tilde(0, 1) = -1;
    this->o_hat_3_tilde(1, 0) = 1;
    this->o_hat_1 << 1, 0, 0;
    this->I.setIdentity();
    this->I_full.setIdentity();
    this->C_SRP = 1.0;   // [-]
    this->P_0 = 4.56e-6; // [N/m^2] at 1 AU
    this->rho = 0.4;     // [-]
    this->x_hat_dot_k.setZero();
    this->x_hat_k1_.setZero();
    this->x_hat_k1.setZero();
    this->x_hat_k.setZero(stateSize);
    this->P_dot_k.setZero();
    this->P_k1_.setZero();
    this->P_k1.setZero();
    this->A_k.setIdentity();
    this->Phi_dot_k.setZero();
    this->L.setIdentity();
    this->M.setIdentity();
    this->H_k1.setIdentity();
    this->k1.setZero();
    this->k2.setZero();
    this->k3.setZero();
    this->k4.setZero();
    this->k1_phi.setZero();
    this->k2_phi.setZero();
    this->k3_phi.setZero();
    this->k4_phi.setZero();
    return;
}

/*! Module Destructor */
SmallBodyNavEKF::~SmallBodyNavEKF() {}

/*! Initialize C-wrapped output messages */
void SmallBodyNavEKF::SelfInit()
{
    NavTransMsg_C_init(&this->navTransOutMsgC);
    SmallBodyNavMsg_C_init(&this->smallBodyNavOutMsgC);
    EphemerisMsg_C_init(&this->asteroidEphemerisOutMsgC);
}

/*! @brief Validate filter dimensions and required input message connections.
    @param CurrentSimNanos Current simulation time [ns].
*/
void SmallBodyNavEKF::Reset(uint64_t CurrentSimNanos [[maybe_unused]])
{
    this->prevTime.reset();
    this->validateStateDimensions();

    /* check that required input messages are connected */
    if (!this->navTransInMsg.isLinked()) {
        bskLogger.bskError("SmallBodyNavEKF.navTransInMsg was not linked.");
    }
    if (!this->navAttInMsg.isLinked()) {
        bskLogger.bskError("SmallBodyNavEKF.navAttInMsg was not linked.");
    }
    if (!this->asteroidEphemerisInMsg.isLinked()) {
        bskLogger.bskError("SmallBodyNavEKF.asteroidEphemerisInMsg was not linked.");
    }
    if (!this->sunEphemerisInMsg.isLinked()) {
        bskLogger.bskError("SmallBodyNavEKF.sunEphemerisInMsg was not linked.");
    }
}

/*! @brief Reject invalid dimensions before converting Python-facing dynamic arrays to fixed-size Eigen storage. */
void SmallBodyNavEKF::validateStateDimensions()
{
    if (this->x_hat_k.size() != stateSize) {
        bskLogger.bskError("SmallBodyNavEKF.x_hat_k must contain exactly %d states.", stateSize);
    }
    if (this->P_k.rows() != stateSize || this->P_k.cols() != stateSize) {
        bskLogger.bskError("SmallBodyNavEKF.P_k must be a %d-by-%d matrix.", stateSize, stateSize);
    }
    if (this->Q.rows() != stateSize || this->Q.cols() != stateSize) {
        bskLogger.bskError("SmallBodyNavEKF.Q must be a %d-by-%d matrix.", stateSize, stateSize);
    }
    if (this->R.rows() != stateSize || this->R.cols() != stateSize) {
        bskLogger.bskError("SmallBodyNavEKF.R must be a %d-by-%d matrix.", stateSize, stateSize);
    }
}

/*! This method is used to add a thruster to the filter.

*/
void SmallBodyNavEKF::addThrusterToFilter(Message<THROutputMsgPayload>* tmpThrusterMsg)
{
    this->addThrusterToFilter(tmpThrusterMsg->addSubscriber());
}

void SmallBodyNavEKF::addThrusterToFilter(ReadFunctor<THROutputMsgPayload> reader)
{
    this->thrusterInMsgs.push_back(reader);
}

/*! @brief Read available filter inputs and check the three measurement epochs independently.
 *  @param CurrentSimNanos [ns] Current simulation time.
 *  @return True when all required inputs are available for prediction.
 */
bool SmallBodyNavEKF::readMessages(uint64_t CurrentSimNanos)
{
    // A future write can replace the source payload before it is due. Only a completed
    // update since reset guarantees that the retained buffers are usable.
    const auto readAvailable = [this, CurrentSimNanos](auto& input, auto& buffer) {
        if (!input.isLinked() || !input.isWritten()) {
            return false;
        }
        if (input.timeWritten() > CurrentSimNanos) {
            return this->prevTime.has_value();
        }
        buffer = input();
        return true;
    };
    if (!readAvailable(this->navTransInMsg, this->navTransInMsgBuffer) ||
        !readAvailable(this->navAttInMsg, this->navAttInMsgBuffer) ||
        !readAvailable(this->asteroidEphemerisInMsg, this->asteroidEphemerisInMsgBuffer) ||
        !readAvailable(this->sunEphemerisInMsg, this->sunEphemerisInMsgBuffer)) {
        return false;
    }
    this->newMeasurements = isMessageTimeMatched(CurrentSimNanos, this->navTransInMsg.timeWritten()) &&
                            isMessageTimeMatched(CurrentSimNanos, this->navAttInMsg.timeWritten()) &&
                            isMessageTimeMatched(CurrentSimNanos, this->asteroidEphemerisInMsg.timeWritten());
    if (!readAvailable(this->cmdForceBodyInMsg, this->cmdForceBodyInMsgBuffer)) {
        this->cmdForceBodyInMsgBuffer = this->cmdForceBodyInMsg.zeroMsgPayload;
    }

    this->thrusterInMsgBuffer.resize(this->thrusterInMsgs.size());
    if (this->thrusterInMsgs.empty()) {
        bskLogger.bskLog(BSK_WARNING, "Small Body Nav EKF has no thruster messages to read.");
    }
    for (std::size_t i = 0; i < this->thrusterInMsgs.size(); ++i) {
        if (!readAvailable(this->thrusterInMsgs[i], this->thrusterInMsgBuffer[i])) {
            this->thrusterInMsgBuffer[i] = {};
        }
    }
    return true;
}

/*! @brief Predict the state and covariance using the available inputs.
 *  @param timeStep [s] Propagation interval since the last completed update.
 */
void SmallBodyNavEKF::predict(double timeStep)
{
    /* Get the orbital elements of the asteroid, we assume the uncertainty on the pos. and vel. of the body are low
     * enough to consider them known apriori */
    rv2elem(mu_sun, asteroidEphemerisInMsgBuffer.r_BdyZero_N, asteroidEphemerisInMsgBuffer.v_BdyZero_N, &oe_ast);

    /* Compute F_dot and F_ddot */
    F_dot = sqrt(mu_sun / (pow(oe_ast.a * (1 - pow(oe_ast.e, 2)), 3))) * pow(1 + (oe_ast.e) * cos(oe_ast.f), 2);
    F_ddot = -2 * (oe_ast.e) * (sqrt(mu_sun / (pow(oe_ast.a * (1 - pow(oe_ast.e, 2)), 3)))) * sin(oe_ast.f) *
             (1 + oe_ast.e * cos(oe_ast.f)) * (F_dot);

    /* Compute the hill frame DCM of the small body */
    double dcm_ON_array[3][3];
    hillFrame(asteroidEphemerisInMsgBuffer.r_BdyZero_N, asteroidEphemerisInMsgBuffer.v_BdyZero_N, dcm_ON_array);
    dcm_ON = cArray2EigenMatrix3d(*dcm_ON_array);

    /* Compute the direction of the sun from the asteroid in the small body's hill frame, assumes heliocentric frame
     * centered at the origin of the sun, not the solar system's barycenter*/
    Eigen::Vector3d r_ON_N; // inertial to small body pos. vector
    Eigen::Vector3d r_SN_N; // inertial to sun pos. vector
    r_ON_N = cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.r_BdyZero_N);
    r_SN_N = cArray2EigenVector3d(sunEphemerisInMsgBuffer.r_BdyZero_N);
    r_SO_O = dcm_ON * (r_SN_N - r_ON_N); // small body to sun pos vector

    /* Compute the total thrust and torque from the thrusters */
    thrust_B.setZero(); // Set to zero in case no thrusters are used
    for (long unsigned int c = 0; c < thrusterInMsgBuffer.size(); c++) {
        thrust_B += cArray2EigenVector3d(thrusterInMsgBuffer[c].thrustForce_B);
    }

    // The input buffer supplies zero force when no command source is connected.
    cmdForce_B = cArray2EigenVector3d(cmdForceBodyInMsgBuffer.forceRequestBody);

    /* Compute aprior state estimate */
    aprioriState(timeStep);

    /* Compute apriori covariance */
    aprioriCovar();
}

/*! @brief Integrate the state and transition matrix using RK4.
 *  @param timeStep [s] Propagation interval since the last completed update.
 */
void SmallBodyNavEKF::aprioriState(double timeStep)
{
    const StateVector currentState = x_hat_k;
    // P_k already includes earlier propagation. Integrate only this interval's transition.
    Phi_k.setIdentity();

    /* First RK4 step */
    computeEquationsOfMotion(currentState, Phi_k);
    k1 = timeStep * x_hat_dot_k;
    k1_phi = timeStep * Phi_dot_k;

    /* Second RK4 step */
    computeEquationsOfMotion(currentState + k1 / 2, Phi_k + k1_phi / 2);
    k2 = timeStep * x_hat_dot_k;
    k2_phi = timeStep * Phi_dot_k;

    /* Third RK4 step */
    computeEquationsOfMotion(currentState + k2 / 2, Phi_k + k2_phi / 2);
    k3 = timeStep * x_hat_dot_k;
    k3_phi = timeStep * Phi_dot_k;

    /* Fourth RK4 step */
    computeEquationsOfMotion(currentState + k3, Phi_k + k3_phi);
    k4 = timeStep * x_hat_dot_k;
    k4_phi = timeStep * Phi_dot_k;

    /* Perform the RK4 integration on the dynamics and STM */
    x_hat_k1_ = currentState + (k1 + 2 * k2 + 2 * k3 + k4) / 6;
    Phi_k = Phi_k + (k1_phi + 2 * k2_phi + 2 * k3_phi + k4_phi) / 6;
}

/*! @brief Compute the state and state transition matrix derivatives at an RK4 stage.
 *  @param x_hat State estimate at this stage.
 *  @param Phi State transition matrix at this stage.
 */
void SmallBodyNavEKF::computeEquationsOfMotion(const StateVector& x_hat, const StateMatrix& Phi)
{
    /* Create temporary state vectors for readability */
    Eigen::Vector3d x_1;
    Eigen::Vector3d x_2;

    x_1 << x_hat.segment(0, 3);
    x_2 << x_hat.segment(3, 3);

    /* x1_dot */
    x_hat_dot_k.segment(0, 3) = x_2;

    /* x2_dot */
    /* First compute dcm_OB, DCM from sc body-frame to orbit frame*/
    double dcm_BN_meas[3][3];
    MRP2C(this->navAttInMsgBuffer.sigma_BN, dcm_BN_meas);
    Eigen::Matrix3d dcm_OB;
    dcm_OB = dcm_ON * cArray2EigenMatrix3d(*dcm_BN_meas).transpose();
    const double srpDistanceFactor = std::pow(AU2M / r_SO_O.norm(), 2); // [-]
    /* Now compute x2_dot */
    x_hat_dot_k.segment(3, 3) = -F_ddot * o_hat_3_tilde * x_1 - 2 * F_dot * o_hat_3_tilde * x_2 -
                                pow(F_dot, 2) * o_hat_3_tilde * o_hat_3_tilde * x_1 -
                                mu_ast * x_1 / pow(x_1.norm(), 3) +
                                mu_sun * (3 * (r_SO_O / r_SO_O.norm()) * (r_SO_O / r_SO_O.norm()).transpose() - I) *
                                    x_1 / pow(r_SO_O.norm(), 3) +
                                C_SRP * P_0 * (1 + rho) * (A_sc / M_sc) * srpDistanceFactor * o_hat_1 +
                                dcm_OB * thrust_B / M_sc + dcm_OB * cmdForce_B / M_sc;

    /* x3_dot */
    const Eigen::MRPd sigma_AN(x_hat.segment<3>(6));
    const Eigen::Vector3d omega_AN_A = x_hat.segment<3>(9);
    x_hat_dot_k.segment(6, 3) = 0.25 * sigma_AN.Bmat() * omega_AN_A;

    /* x4_dot */
    x_hat_dot_k.segment(9, 3) << 0, 0, 0;

    /* Re-compute the dynamics matrix and compute Phi_dot */
    computeDynamicsMatrix(x_1, sigma_AN, omega_AN_A);
    Phi_dot_k = A_k * Phi;
}

/*! @brief Propagate the covariance with the integrated transition matrix and process noise. */
void SmallBodyNavEKF::aprioriCovar()
{
    const StateMatrix currentCovariance = P_k;
    const StateMatrix processNoise = Q;

    /* Compute the apriori covariance */
    P_k1_ = Phi_k * currentCovariance * Phi_k.transpose() + L * processNoise * L.transpose();
}

/*! This method checks the propagated MRP states to see if they exceed a norm of 1. If they do, the appropriate
    states are transferred to the shadow set and the covariance is updated.

 */
void SmallBodyNavEKF::checkMRPSwitching()
{
    /* Create temporary values for sigma_AN */
    Eigen::Vector3d sigma_AN;
    sigma_AN << x_hat_k1_.segment(6, 3);

    /* Create a shadow covariance matrix */
    StateMatrix P_k1_s = StateMatrix::Zero();

    /* Initialize Lambda, set it to zero, set diagonal 3x3 state blocks to identity */
    StateMatrix Lambda = StateMatrix::Zero();
    Lambda.block(0, 0, 3, 3).setIdentity();
    Lambda.block(3, 3, 3, 3).setIdentity();
    Lambda.block(6, 6, 3, 3).setIdentity();
    Lambda.block(9, 9, 3, 3).setIdentity();

    /* Check the attitude of the small body */
    if (sigma_AN.norm() > 1.0) {
        /* Switch MRPs */
        x_hat_k1_.segment(6, 3) = -sigma_AN / pow(sigma_AN.norm(), 2);
        /* Populate lambda block */
        Lambda.block(6, 6, 3, 3) =
            2 * sigma_AN * sigma_AN.transpose() / pow(sigma_AN.norm(), 4) - I / pow(sigma_AN.norm(), 2);
    }

    /* Compute the new apriori covariance */
    P_k1_s = Lambda * P_k1_ * Lambda.transpose();
    P_k1_ = P_k1_s;
}

/*! This method performs the KF measurement update step

*/
void SmallBodyNavEKF::measurementUpdate()
{
    /* Compute Kalman gain */
    const StateMatrix measurementNoise = R;
    StateMatrix K_k1 =
        P_k1_ * H_k1.transpose() * (H_k1 * P_k1_ * H_k1.transpose() + M * measurementNoise * M.transpose()).inverse();

    /* Grab the measurements from the input messages */
    /* Subtract the asteroid position from the spacecraft position and rotate it into the small body's hill frame*/
    StateVector y_k1 = StateVector::Zero();
    y_k1.segment(0, 3) = dcm_ON * (cArray2EigenVector3d(navTransInMsgBuffer.r_BN_N) -
                                   cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.r_BdyZero_N));

    /* Perform a similar operation for the relative velocity */
    y_k1.segment(3, 3) = dcm_ON * (cArray2EigenVector3d(navTransInMsgBuffer.v_BN_N) -
                                   cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.v_BdyZero_N));

    /* Small body attitude from the ephemeris msg */
    y_k1.segment(6, 3) = cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.sigma_BN);

    /* Check if the shadow set measurement must be considered, i.e. |sigma| > 1/3 */
    if (y_k1.segment(6, 3).norm() > 1.0 / 3.0) {
        /* Create a temporary shadow-set MRP representation */
        Eigen::Vector3d sigma_AN_s = -y_k1.segment(6, 3) / pow(y_k1.segment(6, 3).norm(), 2);
        /* Check to see if the shadow set gives a smaller residual */
        if ((sigma_AN_s - x_hat_k1_.segment(6, 3)).norm() < (y_k1.segment(6, 3) - x_hat_k1_.segment(6, 3)).norm()) {
            y_k1.segment(6, 3) = sigma_AN_s;
        }
    }

    /* Small body attitude rate from the ephemeris msg */
    y_k1.segment(9, 3) = cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.omega_BN_B);

    /* Update the state estimate */
    x_hat_k1 = x_hat_k1_ + K_k1 * (y_k1 - x_hat_k1_);

    /* Update the covariance */
    P_k1 = (I_full - K_k1 * H_k1) * P_k1_ * (I_full - K_k1 * H_k1).transpose() +
           K_k1 * M * measurementNoise * M.transpose() * K_k1.transpose();

    /* Assign the state estimate and covariance to k for the next iteration */
    x_hat_k = x_hat_k1;
    P_k = P_k1;
}

/*! @brief Linearize the state dynamics at the current RK4 stage.
 *  @param x_1 [m] Spacecraft position relative to the small body in the Hill frame.
 *  @param sigma_AN [-] Small body attitude relative to the inertial frame.
 *  @param omega_AN_A [rad/s] Small body angular velocity in the small body's frame.
 */
void SmallBodyNavEKF::computeDynamicsMatrix(const Eigen::Vector3d& x_1,
                                            const Eigen::MRPd& sigma_AN,
                                            const Eigen::Vector3d& omega_AN_A)
{
    /* First set the matrix to zero (many indices are zero) */
    A_k.setZero();

    /* x_1 partial */
    A_k.block(0, 3, 3, 3).setIdentity();

    /* x_2 partial */
    A_k.block(3, 0, 3, 3) =
        -F_ddot * o_hat_3_tilde - pow(F_dot, 2) * o_hat_3_tilde * o_hat_3_tilde - mu_ast / pow(x_1.norm(), 3) * I +
        3 * mu_ast * x_1 * x_1.transpose() / pow(x_1.norm(), 5) +
        mu_sun * (3 * (r_SO_O * r_SO_O.transpose()) / pow(r_SO_O.norm(), 2) - I) / pow(r_SO_O.norm(), 3);

    A_k.block(3, 3, 3, 3) = -2 * F_dot * o_hat_3_tilde;

    /* x_3 partial */
    A_k.block(6, 6, 3, 3) =
        0.5 * (sigma_AN.coeffs() * omega_AN_A.transpose() - omega_AN_A * sigma_AN.coeffs().transpose() -
               eigenTilde(omega_AN_A) + omega_AN_A.dot(sigma_AN.coeffs()) * I);
    A_k.block(6, 9, 3, 3) = 0.25 * sigma_AN.Bmat();
}

/*! This is the main method that gets called every time the module is updated.

*/
void SmallBodyNavEKF::UpdateState(uint64_t CurrentSimNanos)
{
    this->validateStateDimensions();
    if (this->prevTime == CurrentSimNanos) {
        return;
    }
    // The initial state belongs to the first update with all required inputs.
    const double timeStep = diffNanoToSec(CurrentSimNanos, this->prevTime.value_or(CurrentSimNanos)); // [s]
    if (!std::isfinite(timeStep)) {
        this->bskLogger.bskError("SmallBodyNavEKF propagation interval exceeds 2^53 ns. "
                                 "Use shorter intervals or reset with an estimate at the new epoch.");
    }
    if (!this->readMessages(CurrentSimNanos)) {
        return;
    }
    this->predict(timeStep);
    this->checkMRPSwitching();
    if (this->newMeasurements) {
        /* Run the measurement update */
        this->measurementUpdate();
    } else {
        /* Assign the apriori state estimate and covariance to k for the next iteration */
        x_hat_k = x_hat_k1_;
        P_k = P_k1_;
    }
    this->writeMessages(CurrentSimNanos);
    prevTime = CurrentSimNanos;
}

/*! This method writes the output messages

*/
void SmallBodyNavEKF::writeMessages(uint64_t CurrentSimNanos)
{
    /* Create output msg buffers */
    NavTransMsgPayload navTransOutMsgBuffer;
    SmallBodyNavMsgPayload smallBodyNavOutMsgBuffer;
    EphemerisMsgPayload asteroidEphemerisOutMsgBuffer;

    /* Zero the output message buffers before assigning values */
    navTransOutMsgBuffer = this->navTransOutMsg.zeroMsgPayload;
    smallBodyNavOutMsgBuffer = this->smallBodyNavOutMsg.zeroMsgPayload;
    asteroidEphemerisOutMsgBuffer = this->asteroidEphemerisOutMsg.zeroMsgPayload;

    /* Assign values to the nav trans output message */
    navTransOutMsgBuffer.timeTag = navTransInMsgBuffer.timeTag;
    eigenMatrixXd2CArray(cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.r_BdyZero_N) +
                             dcm_ON.transpose() * x_hat_k.segment(0, 3),
                         navTransOutMsgBuffer.r_BN_N);
    eigenMatrixXd2CArray(cArray2EigenVector3d(asteroidEphemerisInMsgBuffer.v_BdyZero_N) +
                             dcm_ON.transpose() * x_hat_k.segment(3, 3),
                         navTransOutMsgBuffer.v_BN_N);
    v3Copy(navTransInMsgBuffer.vehAccumDV, navTransOutMsgBuffer.vehAccumDV);

    /* Assign values to the asteroid ephemeris output message */
    v3Copy(asteroidEphemerisInMsgBuffer.r_BdyZero_N, asteroidEphemerisOutMsgBuffer.r_BdyZero_N);
    v3Copy(asteroidEphemerisInMsgBuffer.v_BdyZero_N, asteroidEphemerisOutMsgBuffer.v_BdyZero_N);
    eigenMatrixXd2CArray(x_hat_k.segment(6, 3), asteroidEphemerisOutMsgBuffer.sigma_BN);
    eigenMatrixXd2CArray(x_hat_k.segment(9, 3), asteroidEphemerisOutMsgBuffer.omega_BN_B);
    asteroidEphemerisOutMsgBuffer.timeTag = asteroidEphemerisInMsgBuffer.timeTag;

    /* Assign values to the small body navigation output message */
    eigenMatrixXd2CArray(x_hat_k, smallBodyNavOutMsgBuffer.state);
    eigenMatrixXd2CArray(P_k, *smallBodyNavOutMsgBuffer.covar);

    /* Write to the C++-wrapped output messages */
    this->navTransOutMsg.write(&navTransOutMsgBuffer, this->moduleID, CurrentSimNanos);
    this->smallBodyNavOutMsg.write(&smallBodyNavOutMsgBuffer, this->moduleID, CurrentSimNanos);
    this->asteroidEphemerisOutMsg.write(&asteroidEphemerisOutMsgBuffer, this->moduleID, CurrentSimNanos);

    /* Write to the C-wrapped output messages */
    NavTransMsg_C_write(&navTransOutMsgBuffer, &this->navTransOutMsgC, this->moduleID, CurrentSimNanos);
    SmallBodyNavMsg_C_write(&smallBodyNavOutMsgBuffer, &this->smallBodyNavOutMsgC, this->moduleID, CurrentSimNanos);
    EphemerisMsg_C_write(
        &asteroidEphemerisOutMsgBuffer, &this->asteroidEphemerisOutMsgC, this->moduleID, CurrentSimNanos);
}
