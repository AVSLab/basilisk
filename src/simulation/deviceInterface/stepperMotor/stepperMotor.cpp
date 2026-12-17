/*
 ISC License

 Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#include "stepperMotor.h"
#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include <algorithm>
#include <cassert>
#include <cmath>

/*! @brief Initialize the motor state and step clock at the reset epoch.
 @param callTime [ns] Time the method is called
*/
void StepperMotor::Reset(uint64_t callTime)
{
    assert(this->motorStepCommandInMsg.isLinked());

    // Reset required module parameters
    this->theta = this->thetaInit;
    this->thetaDot = 0.0;
    this->thetaDDot = 0.0;
    this->stepStartTime = callTime;
    this->stepCount = 0;
    this->hasReadCommand = false;
    this->stepsCommanded = 0; // [steps]
    this->actuationComplete = true;
    this->stepComplete = true;
    this->newMsg = false;
    this->interruptMsg = false;

    // Set motor maximum angular acceleration
    this->thetaDDotMax = this->stepAngle / (0.25 * this->stepTime * this->stepTime); // [rad/s^2]
}

/*! Module update method. This method profiles the stepper motor actuation as a function of time. The motor states
 are then written to the output message.
 @param callTime [ns] Time the method is called
*/
void StepperMotor::UpdateState(uint64_t callTime)
{
    if (this->motorStepCommandInMsg.isWritten()) {
        const uint64_t writtenTime = this->motorStepCommandInMsg.timeWritten(); // [ns]
        if (writtenTime <= callTime && isMessageNew(writtenTime, this->previousWrittenTime, this->hasReadCommand)) {
            this->stepsCommanded = this->motorStepCommandInMsg().stepsCommanded;
            this->hasReadCommand = true;
            this->previousWrittenTime = writtenTime;

            // Update booleans
            this->newMsg = true;
            if (this->actuationComplete) {
                this->interruptMsg = false;
                // An idle motor cannot accrue motion before the new command is due.
                this->stepStartTime = std::max(this->stepStartTime, writtenTime);
            } else {
                this->interruptMsg = true;
            }
            if (this->stepsCommanded == 0) {
                this->actuationComplete = true;
                this->stepCount = 0;
            } else {
                this->actuationComplete = false;
            }
        }
    }

    // Actuate the motor only if a current actuation segment is not complete
    if (!(this->actuationComplete)) {
        // Reset the motor immediately after a new non-interrupting request is received
        if ((this->newMsg && !this->interruptMsg) || (this->interruptMsg && this->stepComplete)) {
            this->resetMotor();
        }
        this->actuateMotor(callTime);
    } else {
        this->stepStartTime = callTime;
        this->thetaDDot = 0.0;
    }

    // Write the output message
    StepperMotorMsgPayload stepperMotorOut{};
    stepperMotorOut.theta = this->theta;
    stepperMotorOut.thetaDot = this->thetaDot;
    stepperMotorOut.thetaDDot = this->thetaDDot;
    stepperMotorOut.stepsCommanded = this->stepsCommanded;
    stepperMotorOut.stepCount = this->stepCount;
    this->stepperMotorOutMsg.write(&stepperMotorOut, moduleID, callTime);
}

/*! @brief Evaluate the two constant-acceleration phases relative to the start of a step.
 @param callTime [ns] Current simulation time.
*/
void StepperMotor::actuateMotor(uint64_t callTime)
{
    if (this->stepComplete) {
        this->updateStepParameters();
    }

    const uint64_t elapsed = callTime >= this->stepStartTime ? callTime - this->stepStartTime : 0; // [ns]
    const double fromEnd = messageAgeMinusLimit(elapsed, this->stepTime);                          // [s]
    const double acceleration = this->intermediateThetaRef > this->intermediateThetaInit
                                    ? this->thetaDDotMax
                                    : -this->thetaDDotMax; // [rad/s^2]
    if (fromEnd >= 0.0) {
        // The deceleration phase includes the final tick. A later sample is at rest.
        this->thetaDDot = fromEnd == 0.0 ? -acceleration : 0.0; // [rad/s^2]
        this->computeStepComplete(callTime);
        return;
    }

    // Integrate forward from rest at the start or backward from rest at the target.
    const bool firstHalf = messageAgeMinusLimit(elapsed, this->stepTime / 2.0) < 0.0;
    const double offset = firstHalf ? static_cast<double>(elapsed) * NANO2SEC : fromEnd;        // [s]
    const double origin = firstHalf ? this->intermediateThetaInit : this->intermediateThetaRef; // [rad]
    this->thetaDDot = firstHalf ? acceleration : -acceleration;
    this->thetaDot = this->thetaDDot * offset;
    this->theta = origin + 0.5 * this->thetaDot * offset;
}

/*! This method resets the motor states when the current request is complete and a new request is received.
 */
void StepperMotor::resetMotor()
{
    this->stepCount = 0;
    this->thetaInit = this->theta;
    this->newMsg = false;
    this->interruptMsg = false;
}

/*! This method updates the step parameters after a step is completed.
 */
void StepperMotor::updateStepParameters()
{
    this->stepComplete = false;
    this->intermediateThetaInit = this->thetaInit + (this->stepCount * this->stepAngle);
    const int direction = this->stepsCommanded > 0 ? 1 : -1;
    this->intermediateThetaRef = this->thetaInit + ((this->stepCount + direction) * this->stepAngle);
}

/*! @brief Finish the current step and set the epoch for the next step.
 @param callTime [ns] Current simulation time.
*/
void StepperMotor::computeStepComplete(uint64_t callTime)
{
    this->stepComplete = true;
    this->thetaDot = 0.0; // [rad/s]
    this->theta = this->intermediateThetaRef;
    this->stepStartTime = callTime;

    // Update the motor step count
    if (this->intermediateThetaRef > this->intermediateThetaInit) {
        this->stepCount++;
    } else {
        this->stepCount--;
    }

    // Update the actuationComplete boolean variable only when motor actuation is complete
    if ((this->stepCount == this->stepsCommanded) && !this->interruptMsg) {
        this->actuationComplete = true;
    }
}

/*! Getter method for the initial motor angle called `thetaInit`.
 @return double
*/
double StepperMotor::getThetaInit() const
{
    return this->thetaInit;
}

/*! Getter method for the motor step angle called `stepAngle`.
 @return double
*/
double StepperMotor::getStepAngle() const
{
    return this->stepAngle;
}

/*! Getter method for the motor step time called `stepTime`.
 @return double
*/
double StepperMotor::getStepTime() const
{
    return this->stepTime;
}

/*! Getter method for the maximum motor angular acceleration called `thetaDDotMax`.
 @return double
*/
double StepperMotor::getThetaDDotMax() const
{
    return this->thetaDDotMax;
}

/*! Setter method for the initial motor angle.
 @param thetaInit [rad] Initial motor angle
*/
void StepperMotor::setThetaInit(const double thetaInit)
{
    this->thetaInit = thetaInit;
}

/*! Setter method for the motor step angle.
 @param stepAngle [rad] Motor step angle
*/
void StepperMotor::setStepAngle(const double stepAngle)
{
    assert(stepAngle > 0.0);
    this->stepAngle = std::abs(stepAngle);
}

/*! Setter method for the motor step time.
 @param stepTime [s] Motor step time
*/
void StepperMotor::setStepTime(const double stepTime)
{
    assert(stepTime > 0.0);
    this->stepTime = std::abs(stepTime);
}
