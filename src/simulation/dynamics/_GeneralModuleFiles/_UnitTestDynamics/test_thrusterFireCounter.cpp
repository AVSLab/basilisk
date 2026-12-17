/*
 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 Distributed under the ISC license. See LICENSE.
 */

#include "simulation/dynamics/Thrusters/thrusterStateEffector/thrusterStateEffector.h"
#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>
#include <memory>

/** @brief Count separated pulses once each, including requests queued within a single spacecraft step. */
TEST(ThrusterFireCounter, CountsRestartsAfterExponentialDecay)
{
    DynParamManager states;
    Message<THRArrayOnTimeCmdMsgPayload> commands;
    auto nozzle = std::make_shared<THRSimConfig>();
    nozzle->thrLoc_B.setZero();
    nozzle->thrDir_B = Eigen::Vector3d::UnitX();
    nozzle->cutoffFrequency = 10.0; // [rad/s]
    ThrusterStateEffector thrusters;
    thrusters.addThruster(nozzle);
    thrusters.cmdsInMsg.subscribeTo(&commands);
    thrusters.Reset(0);
    thrusters.registerStates(states);
    auto& frame = states.inertialFrame;
    frame.acceptedTimeNanos = 0; // [ns]
    thrusters.updateInertialState(0.0, frame, Eigen::MRPd::Identity(), Eigen::Vector3d::Zero());

    constexpr uint64_t period = 10'000'000'000; // [ns]
    THRArrayOnTimeCmdMsgPayload cmd{};
    cmd.OnTimeRequest[0] = 0.1; // [s]
    for (uint64_t i = 0; i < 3; ++i) {
        const uint64_t tick = i * period; // [ns]
        commands.write(&cmd, 0, tick);
        thrusters.UpdateState(tick);
    }
    EXPECT_EQ(nozzle->ThrustOps.fireCounter, 1u);
    StateEffector& effector = thrusters;
    frame.scheduledEndNanos = 3 * period; // [ns]
    effector.applyPrescribedCommands(0);
    EXPECT_EQ(nozzle->ThrustOps.fireCounter, 1u);
    frame.scheduledEndNanos.reset();
    frame.acceptedTimeNanos = 3 * period; // [ns]
    effector.applyPrescribedCommands(*frame.acceptedTimeNanos);
    EXPECT_EQ(nozzle->ThrustOps.fireCounter, 3u);
    // The residual must remain in the physical state even though the counter considers the nozzle idle.
    const double residual = (1.0 - std::exp(-1.0)) * std::exp(-99.0); // [-]
    EXPECT_DOUBLE_EQ(thrusters.kappaState->stateView()(0, 0), residual);
    // A late request that has already expired cannot start another firing.
    commands.write(&cmd, 0, 2 * period + period / 2);
    thrusters.UpdateState(*frame.acceptedTimeNanos);
    EXPECT_EQ(nozzle->ThrustOps.fireCounter, 3u);
    commands.write(&cmd, 0, *frame.acceptedTimeNanos);
    thrusters.UpdateState(*frame.acceptedTimeNanos);
    EXPECT_EQ(nozzle->ThrustOps.fireCounter, 4u);
}

/** @brief Ignore extensions, shutdowns and rejected requests, and count a restart at the idle threshold. */
TEST(ThrusterFireCounter, CountsOnlyStartsFromIdle)
{
    Message<THRArrayOnTimeCmdMsgPayload> commands;
    auto nozzle = std::make_shared<THRSimConfig>();
    nozzle->thrLoc_B.setZero();
    nozzle->thrDir_B = Eigen::Vector3d::UnitX();
    nozzle->MinOnTime = 0.01; // [s]
    ThrusterStateEffector thrusters;
    thrusters.addThruster(nozzle);
    thrusters.cmdsInMsg.subscribeTo(&commands);
    thrusters.Reset(0);
    auto& ops = nozzle->ThrustOps;
    const auto send = [&](uint64_t tick, double duration, double factor) {
        THRArrayOnTimeCmdMsgPayload cmd{};
        cmd.OnTimeRequest[0] = duration;
        commands.write(&cmd, 0, tick);
        ops.ThrustFactor = factor;
        thrusters.UpdateState(tick);
    };
    // Arguments are the command time [ns], duration [s] and current thrust factor [-].
    send(0, 0.1, 0.0);
    send(1, 0.1, 1e-8);
    send(20'000'000, 0.0, 0.2);
    send(30'000'000, 0.1, 0.1);
    send(200'000'000, 0.001, 1e-5);
    EXPECT_EQ(ops.fireCounter, 1u);
    send(300'000'000, 0.1, 1e-5);
    EXPECT_EQ(ops.fireCounter, 2u);
    nozzle->MinOnTime = 0.0; // [s]
    send(500'000'000, 0.4e-9, 0.0);
    EXPECT_EQ(ops.fireCounter, 2u);
    thrusters.Reset(0);
    EXPECT_EQ(ops.fireCounter, 0u);
}
