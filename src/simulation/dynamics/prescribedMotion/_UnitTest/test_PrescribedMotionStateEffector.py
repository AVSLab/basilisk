# ISC License
#
# Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

import inspect
import os
from itertools import permutations

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pytest

from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import fuelTank
from Basilisk.simulation import gravityEffector
from Basilisk.simulation import prescribedLinearTranslation
from Basilisk.simulation import prescribedMotionStateEffector
from Basilisk.simulation import prescribedRotation1DOF
from Basilisk.simulation import spacecraft
from Basilisk.simulation import spinningBodyOneDOFStateEffector
from Basilisk.simulation import spinningBodyTwoDOFStateEffector
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))
splitPath = path.split('simulation')

matplotlib.rc('xtick', labelsize=16)
matplotlib.rc('ytick', labelsize=16)


@pytest.mark.parametrize("command", [None, "translation", "rotation"])
def test_prescribed_motion_starts_at_spacecraft_reset_epoch(command):
    """Motion starts at spacecraft reset and a command only updates its own component."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 100.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    arm = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    arm.setIPntPc_P(np.zeros((3, 3)).tolist())  # massless reference frame
    arm.setR_PM_M([1.0, 0.0, 0.0])  # [m]
    arm.setRPrime_PM_M([0.2, 0.0, 0.0])  # [m/s]
    arm.setRPrimePrime_PM_M([0.001, 0.0, 0.0])  # [m/s^2]
    arm.setOmega_PM_P([0.0, 0.0, 0.3])  # [rad/s]
    arm.setOmegaPrime_PM_P([0.0, 0.0, 0.1])  # [rad/s^2]
    sc.addStateEffector(arm)
    state = arm.prescribedMotionConfigLogOutMsg.addSubscriber()
    epoch = 120_000_000_123_456_789  # [ns]
    sc.Reset(epoch)
    for seconds in (0, 1, 2):
        time = epoch + macros.sec2nano(seconds)  # [ns]
        if seconds:
            sc.UpdateState(time)
        assert state.isWritten() and state.timeWritten() == time
        x = 1 + 0.2 * seconds + 0.0005 * seconds**2  # [m]
        speed = 0.2 + 0.001 * seconds  # [m/s]
        rate = 0.3 + 0.1 * seconds  # [rad/s]
        if seconds == 2 and command == "translation":
            x, speed = 4.5, 0.5  # [m], [m/s]
        if seconds == 2 and command == "rotation":
            rate = 0.75  # [rad/s]
        np.testing.assert_allclose(state().r_BN_N, [x, 0, 0], rtol=0, atol=1e-12)
        np.testing.assert_allclose(state().v_BN_N, [speed, 0, 0], rtol=0, atol=1e-12)
        np.testing.assert_allclose(state().omega_BN_B, [0, 0, rate], rtol=0, atol=1e-12)
        if seconds == 1 and command == "translation":
            translation = messaging.PrescribedTranslationMsgPayload()
            translation.r_PM_M = [4.0, 0.0, 0.0]  # [m]
            translation.rPrime_PM_M = [0.5, 0.0, 0.0]  # [m/s]
            source = messaging.PrescribedTranslationMsg().write(translation, time)
            arm.prescribedTranslationInMsg.subscribeTo(source)
        if seconds == 1 and command == "rotation":
            rotation = messaging.PrescribedRotationMsgPayload()
            rotation.omega_PM_P = [0.0, 0.0, 0.75]  # [rad/s]
            source = messaging.PrescribedRotationMsg().write(rotation, time)
            arm.prescribedRotationInMsg.subscribeTo(source)
        arm.UpdateState(time)
        if seconds == 1 and command == "translation":
            np.testing.assert_allclose(state().r_BN_N, translation.r_PM_M, rtol=0, atol=1e-12)
            np.testing.assert_allclose(state().v_BN_N, translation.rPrime_PM_M, rtol=0, atol=1e-12)


@pytest.mark.parametrize("order", [*permutations(("publisher", "spacecraft", "arm")),
                                   ("publisher", "spacecraft"), ("spacecraft", "publisher")], ids="-".join)
def test_prescribed_commands_at_integration_boundaries(order):
    """Task order may change when telemetry sees a command, but the integrated motion is the same."""
    sim = SimulationBaseClass.SimBaseClass()
    step = macros.sec2nano(1.0)  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
    sc, arm = _spacecraft_with_prescribed_body()
    rotation = messaging.PrescribedRotationMsg()
    translation = messaging.PrescribedTranslationMsg()
    arm.prescribedRotationInMsg.subscribeTo(rotation)
    arm.prescribedTranslationInMsg.subscribeTo(translation)

    class Publisher(sysModel.SysModel):
        def UpdateState(self, tick):
            """Start rotating at zero, then change the attitude, rate, and translation at one second."""
            if tick in (0, step):
                command = messaging.PrescribedRotationMsgPayload()
                angle, rate = (0.0, 0.2) if tick == 0 else (0.45, 0.4)  # [rad], [rad/s]
                command.sigma_PM = [np.tan(angle / 4), 0.0, 0.0]
                command.omega_PM_P = [rate, 0.0, 0.0]
                rotation.write(command, tick)
            if tick == step:
                motion = messaging.PrescribedTranslationMsgPayload()
                motion.rPrimePrime_PM_M = [2.0, 0.0, 0.0]  # [m/s^2]
                translation.write(motion, tick)

    models = {"publisher": Publisher(), "spacecraft": sc, "arm": arm}
    for name in order:
        sim.AddModelToTask("task", models[name])
    relative = arm.prescribedRotationOutMsg.addSubscriber()
    position = arm.prescribedTranslationOutMsg.addSubscriber()
    inertial = arm.prescribedMotionConfigLogOutMsg.addSubscriber()
    sim.InitializeSimulation()
    # When the publisher runs last, same-tick telemetry still contains the propagated attitude.
    first_angle, first_rate = (0.2, 0.2) if order[-1] == "publisher" else (0.45, 0.4)  # [rad], [rad/s]
    for tick, angle, rate, distance in [(step, first_angle, first_rate, 0.0),
                                        (2 * step, 0.85, 0.4, 1.0)]:  # [ns], [rad], [rad/s], [m]
        sim.ConfigureStopTime(tick)
        sim.ExecuteSimulation()
        assert relative.timeWritten() == position.timeWritten() == inertial.timeWritten() == tick
        np.testing.assert_allclose(relative().sigma_PM, [np.tan(angle / 4), 0, 0], rtol=0, atol=1e-6)
        np.testing.assert_allclose(relative().omega_PM_P, [rate, 0, 0], atol=1e-12)
        np.testing.assert_allclose(inertial().sigma_BN, relative().sigma_PM, atol=1e-12)
        # Equal masses: the hub moves half the prescribed displacement in the opposite direction.
        np.testing.assert_allclose(position().r_PM_M, [distance, 0, 0], atol=1e-12)
        hub = sc.scStateOutMsg.read()
        np.testing.assert_allclose(hub.r_BN_N, [-0.5 * distance, 0, 0], atol=1e-12)
        np.testing.assert_allclose(hub.TotalAccumDV_CN_N, np.zeros(3), atol=1e-12)


def test_prescribed_command_between_dynamics_ticks():
    """An early effector call preserves both outputs until dynamics reaches the command."""
    sc, arm = _spacecraft_with_prescribed_body()
    relative = arm.prescribedRotationOutMsg.addSubscriber()
    inertial = arm.prescribedMotionConfigLogOutMsg.addSubscriber()
    step = macros.sec2nano(1.0)  # [ns]
    sc.Reset(0)
    sc.UpdateState(step)
    command = messaging.PrescribedRotationMsgPayload()
    command.sigma_PM = [0.1, 0.0, 0.0]  # [-]
    command.omegaPrime_PM_P = [0.2, 0.0, 0.0]  # [rad/s^2]
    source = messaging.PrescribedRotationMsg().write(command, step + step // 4)
    arm.prescribedRotationInMsg.subscribeTo(source)
    arm.UpdateState(step + step // 2)
    assert relative.timeWritten() == inertial.timeWritten() == step
    np.testing.assert_array_equal(relative().sigma_PM, np.zeros(3))
    np.testing.assert_array_equal(inertial().sigma_BN, np.zeros(3))
    sc.UpdateState(2 * step)
    assert relative.timeWritten() == inertial.timeWritten() == 2 * step
    np.testing.assert_allclose(relative().sigma_PM, command.sigma_PM, atol=1e-14)
    np.testing.assert_allclose(relative().omega_PM_P, [0.15, 0, 0], atol=1e-14)  # [rad/s] after 0.75 s


def _spacecraft_with_prescribed_body():
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 1.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    arm = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    arm.setMass(1.0)  # [kg]
    arm.setIPntPc_P(np.diag([1.0, 2.0, 3.0]).tolist())  # [kg*m^2]
    sc.addStateEffector(arm)
    return sc, arm


@pytest.mark.parametrize("initialization", ["setters", "messages"])
def test_prescribed_initial_state_preserves_spacecraft_center_of_mass(initialization):
    """Setters and commands written before reset give the same hub and center-of-mass motion."""
    sc, arm = _spacecraft_with_prescribed_body()
    sc.hub.r_CN_NInit = [100.0, 0.0, 0.0]  # [m]
    sc.hub.v_CN_NInit = [10.0, 0.0, 0.0]  # [m/s]
    position = [2.0, 0.0, 0.0]  # [m]
    velocity = [4.0, 0.0, 0.0]  # [m/s]
    attitude = [0.1, 0.0, 0.0]  # [-] MRPs
    epoch = macros.sec2nano(5.0)  # [ns]
    if initialization == "setters":
        arm.setR_PM_M(position)
        arm.setRPrime_PM_M(velocity)
        arm.setSigma_PM(attitude)
    else:
        translation = messaging.PrescribedTranslationMsgPayload()
        translation.r_PM_M, translation.rPrime_PM_M = position, velocity
        rotation = messaging.PrescribedRotationMsgPayload()
        rotation.sigma_PM = attitude
        arm.prescribedTranslationInMsg.subscribeTo(messaging.PrescribedTranslationMsg().write(translation, epoch))
        arm.prescribedRotationInMsg.subscribeTo(messaging.PrescribedRotationMsg().write(rotation, epoch))

    rotation_out = arm.prescribedRotationOutMsg.addSubscriber()
    for update, elapsed in ((sc.Reset, 0), (sc.UpdateState, 0), (sc.UpdateState, 1)):  # [s] since reset
        tick = epoch + macros.sec2nano(elapsed)  # [ns]
        update(tick)
        state = sc.scStateOutMsg.read()
        # Equal masses put the center of mass halfway between the hub and the moving arm.
        np.testing.assert_allclose(state.r_BN_N, [99.0 + 8.0 * elapsed, 0, 0], rtol=0, atol=1e-12)  # [m]
        np.testing.assert_allclose(state.v_BN_N, [8.0, 0, 0], rtol=0, atol=1e-12)  # [m/s]
        np.testing.assert_allclose(state.r_CN_N, [100.0 + 10.0 * elapsed, 0, 0], rtol=0, atol=1e-12)  # [m]
        np.testing.assert_allclose(state.v_CN_N, [10.0, 0, 0], rtol=0, atol=1e-12)  # [m/s]
        assert rotation_out.timeWritten() == tick
        np.testing.assert_allclose(rotation_out().sigma_PM, attitude, rtol=0, atol=1e-14)


@pytest.mark.parametrize("translation_reference", ["disconnected", "unwritten", "written"])
def test_offset_arm_reset_with_hub_attitude_reference(translation_reference):
    """A written hub attitude and rate orient the center-of-mass offset at reset."""
    sc, arm = _spacecraft_with_prescribed_body()
    sc.hub.r_CN_NInit = [100.0, 0.0, 0.0]  # [m]
    sc.hub.v_CN_NInit = [10.0, 0.0, 0.0]  # [m/s]
    epoch = macros.sec2nano(5.0)  # [ns]
    motion = messaging.PrescribedTranslationMsgPayload()
    motion.r_PM_M = [2.0, 0.0, 0.0]  # [m]
    arm.prescribedTranslationInMsg.subscribeTo(messaging.PrescribedTranslationMsg().write(motion, epoch))
    attitude = messaging.AttRefMsgPayload()
    attitude.sigma_RN = [0.0, 0.0, np.tan(np.pi / 8)]  # [-] 90 degrees about inertial z
    attitude.omega_RN_N = [0.5, 0.0, 0.0]  # [rad/s]
    sc.attRefInMsg.subscribeTo(messaging.AttRefMsg().write(attitude, epoch))

    # Equal masses put C one meter along inertial y from B. Its velocity relative to B is along z.
    hub_position = [100.0, -1.0, 0.0]  # [m]
    hub_velocity = [10.0, 0.0, -0.5]  # [m/s]
    if translation_reference != "disconnected":
        reference = messaging.TransRefMsg()
        sc.transRefInMsg.subscribeTo(reference)
        if translation_reference == "written":
            hub_position = [20.0, 0.0, 0.0]  # [m]
            hub_velocity = [3.0, 0.0, 0.0]  # [m/s]
            translation = messaging.TransRefMsgPayload()
            translation.r_RN_N, translation.v_RN_N = hub_position, hub_velocity
            reference.write(translation, epoch)

    sc.Reset(epoch)
    state = sc.scStateOutMsg.read()
    np.testing.assert_allclose(state.r_BN_N, hub_position, rtol=0, atol=1e-12)  # [m]
    np.testing.assert_allclose(state.v_BN_N, hub_velocity, rtol=0, atol=1e-12)  # [m/s]
    np.testing.assert_allclose(state.r_CN_N, np.add(hub_position, [0, 1, 0]), rtol=0, atol=1e-12)  # [m]
    np.testing.assert_allclose(state.v_CN_N, np.add(hub_velocity, [0, 0, 0.5]), rtol=0, atol=1e-12)  # [m/s]


def test_prescribed_motion_waits_for_command_epoch():
    """Defer a future command and accept a different, earlier timestamp once it arrives."""
    sc, arm = _spacecraft_with_prescribed_body()
    sample = messaging.PrescribedTranslationMsgPayload()
    sample.r_PM_M = [1.0, 0.0, 0.0]  # [m]
    epoch = 100  # [ns]
    source = messaging.PrescribedTranslationMsg().write(sample, epoch)
    arm.prescribedTranslationInMsg.subscribeTo(source)
    sc.Reset(0)
    for tick, expected in [(epoch - 1, 0.0), (epoch, 1.0), (epoch + 1, 2.0)]:  # [ns, m]
        if tick > epoch:
            sample.r_PM_M = [2.0, 0.0, 0.0]  # [m]
            source.write(sample, 0)
        sc.UpdateState(tick)
        arm.UpdateState(tick)
        assert arm.prescribedTranslationOutMsg.read().r_PM_M[0] == expected


@pytest.mark.parametrize("epoch", [0, 120_000_000_000_000_000])  # [ns]
def test_prescribed_commands_propagate_from_each_write_time(epoch):
    """Late samples use their own write times, and held samples leave the integrated attitude free to advance."""
    sc, arm = _spacecraft_with_prescribed_body()
    step = macros.sec2nano(1.0)  # [ns]
    translation = messaging.PrescribedTranslationMsgPayload()
    translation.r_PM_M = [1.0, 0.0, 0.0]  # [m]
    translation.rPrime_PM_M = [2.0, 0.0, 0.0]  # [m/s]
    translation.rPrimePrime_PM_M = [0.5, 0.0, 0.0]  # [m/s^2]
    position_source = messaging.PrescribedTranslationMsg().write(translation, epoch)
    rotation_source = messaging.PrescribedRotationMsg()
    arm.prescribedTranslationInMsg.subscribeTo(position_source)
    arm.prescribedRotationInMsg.subscribeTo(rotation_source)
    position = arm.prescribedTranslationOutMsg.addSubscriber()
    rotation = arm.prescribedRotationOutMsg.addSubscriber()
    sc.Reset(epoch)

    # Position, speed, angle and angular rate at successive dynamics ticks [m, m/s, rad, rad/s].
    expected = [(1.0, 2.0, 0.0, 0.0), (3.25, 2.5, 0.16, 0.12),
                (8.4375, 0.75, 0.30, 0.16), (8.9375, 0.25, 0.48, 0.20)]
    for index, (x, speed, angle, rate) in enumerate(expected):
        tick = epoch + index * step  # [ns]
        sc.UpdateState(tick)
        if index == 1:
            command = messaging.PrescribedRotationMsgPayload()
            command.sigma_PM = [0.0, 0.0, np.tan(0.16 / 4)]  # 0.16 rad about z
            command.omega_PM_P = [0.0, 0.0, 0.1]  # [rad/s]
            command.omegaPrime_PM_P = [0.0, 0.0, 0.04]  # [rad/s^2]
            rotation_source.write(command, tick - step // 2)
        if index == 2:
            translation.r_PM_M = [8.0, 0.0, 0.0]  # [m]
            translation.rPrime_PM_M = [1.0, 0.0, 0.0]  # [m/s]
            translation.rPrimePrime_PM_M = [-0.5, 0.0, 0.0]  # [m/s^2]
            position_source.write(translation, tick - step // 2)
        arm.UpdateState(tick)
        assert position.timeWritten() == rotation.timeWritten() == tick
        np.testing.assert_allclose(position().r_PM_M, [x, 0, 0])
        np.testing.assert_allclose(position().rPrime_PM_M, [speed, 0, 0])
        np.testing.assert_allclose(rotation().omega_PM_P, [0, 0, rate])
        np.testing.assert_allclose(rotation().sigma_PM, [0, 0, np.tan(angle / 4)], rtol=0, atol=1e-6)


@pytest.mark.parametrize("gravity_query_time", [1.0, 5.0])  # [s]
def test_direct_energy_after_prescribed_motion_command(gravity_query_time):
    """An energy query uses the commanded body inertia and center-of-mass velocity at the accepted tick."""
    sc, arm = _spacecraft_with_prescribed_body()
    sc.Reset(0)
    tick = macros.sec2nano(1.0)  # [ns]
    sc.UpdateState(tick)

    rotation = messaging.PrescribedRotationMsgPayload()
    rotation.sigma_PM = [0.0, 0.0, np.tan(np.pi / 8)]  # +90 deg about z maps body x to inertial y
    rotation.omega_PM_P = [1.0, 0.0, 0.0]  # [rad/s]
    rotation_source = messaging.PrescribedRotationMsg().write(rotation, tick)
    arm.prescribedRotationInMsg.subscribeTo(rotation_source)
    translation = messaging.PrescribedTranslationMsgPayload()
    translation.rPrime_PM_M = [0.0, 0.0, 2.0]  # [m/s]
    translation.rPrimePrime_PM_M = [0.0, 0.0, 1.0]  # [m/s^2]
    translation_source = messaging.PrescribedTranslationMsg().write(translation, tick)
    arm.prescribedTranslationInMsg.subscribeTo(translation_source)
    arm.UpdateState(tick)

    sc.computeEnergyMomentum(gravity_query_time)
    # The two 1 kg bodies have a center-of-mass speed of 1 m/s. Spinning about the arm's x axis adds 0.5 J.
    assert sc.totRotEnergy == pytest.approx(1.5)  # [J]
    assert sc.totOrbEnergy == pytest.approx(1.0)  # [J]
    np.testing.assert_allclose(np.ravel(sc.totRotAngMomPntC_N), [0.0, 1.0, 0.0], atol=1e-14)  # [kg*m^2/s]


@pytest.mark.parametrize("query_energy", [False, True])
@pytest.mark.parametrize("republish_at_command_tick", [False, True])
def test_prescribed_command_telemetry_is_independent_of_energy_query(query_energy, republish_at_command_tick):
    """Publication and the next step use the same commanded center of mass with or without an energy query."""
    sc, arm = _spacecraft_with_prescribed_body()
    state = sc.scStateOutMsg.addSubscriber()
    sc.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    sc.UpdateState(step)

    translation = messaging.PrescribedTranslationMsgPayload()
    translation.r_PM_M = [0.0, 0.0, 2.0]  # [m]
    translation.rPrime_PM_M = [0.0, 0.0, 2.0]  # [m/s]
    source = messaging.PrescribedTranslationMsg().write(translation, step)
    arm.prescribedTranslationInMsg.subscribeTo(source)
    arm.UpdateState(step)
    if query_energy:
        sc.computeEnergyMomentum(1.0)  # [s]
    if republish_at_command_tick:
        sc.writeOutputStateMessages(step)
        assert state.timeWritten() == step
        np.testing.assert_allclose(state().r_CN_N, [0.0, 0.0, 1.0])  # [m]
        np.testing.assert_allclose(state().v_CN_N, [0.0, 0.0, 1.0])  # [m/s]

    sc.UpdateState(2 * step)
    assert state.timeWritten() == 2 * step
    np.testing.assert_allclose(state().v_CN_N, [0.0, 0.0, 1.0])  # [m/s]
    # Constant velocity over the post-command interval contributes zero delta-v in both frames.
    np.testing.assert_allclose(state().TotalAccumDV_CN_N, np.zeros(3), atol=1e-14)  # [m/s]
    np.testing.assert_allclose(state().TotalAccumDVBdy, np.zeros(3), atol=1e-14)  # [m/s]


@pytest.mark.parametrize("query_energy", [False, True])
@pytest.mark.parametrize(
    "arm_connected, arm_speed", [(True, 2.0), (True, 0.0), (False, 0.0)],  # [m/s]
    ids=["moving", "zero-command", "disconnected"],
)
def test_prescribed_command_delta_v_with_fuel_leak(query_energy, arm_connected, arm_speed):
    """The tank and arm set the delta-v baseline for connected and disconnected inputs, with or without a query."""
    sim = SimulationBaseClass.SimBaseClass()
    step = macros.sec2nano(1.0)  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
    sc, arm = _spacecraft_with_prescribed_body()
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = 1.0  # [kg]
    model.radiusTankInit = 0.3  # [m]
    tank.setTankModel(model)
    tank.setR_TB_B([[3.0], [0.0], [0.0]])  # [m]
    sc.addStateEffector(tank)
    for module in (sc, arm, tank):
        sim.AddModelToTask("task", module)

    motion = messaging.PrescribedTranslationMsgPayload()
    source = messaging.PrescribedTranslationMsg().write(motion)
    if arm_connected:
        arm.prescribedTranslationInMsg.subscribeTo(source)
    flow = messaging.MassFlowRateMsgPayload()
    leak = messaging.MassFlowRateMsg().write(flow)
    tank.fuelLeakRateInMsg.subscribeTo(leak)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()

    motion.rPrime_PM_M = [0.0, 0.0, arm_speed]  # [m/s]
    source.write(motion, step)
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()
    if query_energy:
        sc.computeEnergyMomentum(1.0)  # [s]
    flow.massFlowRate = 0.1  # [kg/s]
    leak.write(flow, 2 * step)
    sim.ConfigureStopTime(2 * step)
    sim.ExecuteSimulation()

    # At leak onset the tank is 2 m from the center of mass. Only the 1 kg arm contributes momentum along z.
    initial_mass = 3.0  # [kg]
    final_mass = initial_mass - flow.massFlowRate * (step * macros.NANO2SEC)  # [kg]
    initial_velocity = np.array([-2.0 * flow.massFlowRate, 0.0, arm_speed]) / initial_mass  # [m/s]
    # Both mass and first moment are linear in time, so center-of-mass velocity scales as 1 / mass**2.
    expected_delta_v = initial_velocity * ((initial_mass / final_mass)**2 - 1.0)  # [m/s]
    state = sc.scStateOutMsg.read()
    np.testing.assert_allclose(state.TotalAccumDV_CN_N, expected_delta_v, rtol=0, atol=1e-12)
    np.testing.assert_allclose(state.TotalAccumDVBdy, expected_delta_v, rtol=0, atol=1e-12)


@pytest.mark.parametrize("diagnostic", ["energy", "publication"])
@pytest.mark.parametrize("joint_on_arm", [False, True], ids=["hub-joint", "arm-joint"])
@pytest.mark.parametrize("dof", [1, 2])
def test_diagnostic_preserves_pending_joint_lock(diagnostic, joint_on_arm, dof):
    """At the same task rate, diagnostics preserve the accepted joint rate until the next dynamics step."""
    sim = SimulationBaseClass.SimBaseClass()
    step = macros.sec2nano(1.0)  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
    sc, arm = _spacecraft_with_prescribed_body()
    initial_rate = 1.0  # [rad/s]
    if dof == 1:
        joint = spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector()
        joint.mass = 1.0  # [kg]
        joint.IPntSc_S = np.eye(3).tolist()  # [kg*m^2]
        joint.sHat_S = [[0.0], [0.0], [1.0]]
        joint.thetaDotInit = initial_rate
        rate_name = joint.nameOfThetaDotState
        joint_output = joint.spinningBodyOutMsg.addSubscriber()
        lock_flags = [1]
    else:
        joint = spinningBodyTwoDOFStateEffector.SpinningBodyTwoDOFStateEffector()
        joint.mass1 = joint.mass2 = 0.5  # [kg] each
        joint.IS2PntSc2_S2 = np.eye(3).tolist()  # [kg*m^2]
        joint.s2Hat_S2 = [[0.0], [0.0], [1.0]]
        joint.theta2DotInit = initial_rate
        rate_name = joint.nameOfTheta2DotState
        joint_output = joint.spinningBodyOutMsgs[1].addSubscriber()
        lock_flags = [0, 1]
    parent = arm if joint_on_arm else sc
    parent.addStateEffector(joint)
    for module in (sc, joint, arm):
        sim.AddModelToTask("task", module)
    lock = messaging.ArrayEffectorLockMsgPayload()
    lock_source = messaging.ArrayEffectorLockMsg().write(lock)
    joint.motorLockInMsg.subscribeTo(lock_source)
    motion = messaging.PrescribedTranslationMsgPayload()
    motion_source = messaging.PrescribedTranslationMsg().write(motion)
    arm.prescribedTranslationInMsg.subscribeTo(motion_source)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()

    lock.effectorLockFlag = lock_flags
    lock_source.write(lock, step)
    motion.r_PM_M = [0.0, 0.0, 3.0]  # [m]
    motion_source.write(motion, step)
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()
    rate = sc.dynManager.getStateObject(rate_name)
    assert np.asarray(rate.getState()).item() == pytest.approx(initial_rate)
    if diagnostic == "energy":
        sc.computeEnergyMomentum(1.0)  # [s]
        assert sc.totRotEnergy == pytest.approx(0.5)  # [J]
    else:
        sc.writeOutputStateMessages(step)
        expected_z = 2.0 if joint_on_arm else 1.0  # [m]
        assert sc.scStateOutMsg.read().r_CN_N[2] == pytest.approx(expected_z)
    assert np.asarray(rate.getState()).item() == pytest.approx(initial_rate)
    joint.writeOutputStateMessages(step)
    assert joint_output().thetaDot == pytest.approx(initial_rate)

    sim.ConfigureStopTime(2 * step)
    sim.ExecuteSimulation()
    assert joint_output.timeWritten() == 2 * step
    assert np.asarray(rate.getState()).item() == joint_output().thetaDot == 0.0  # [rad/s]


def test_branch_follows_accepted_attitude_reference():
    """A fixed mount must follow a new hub attitude at the end of a positive step."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    step = macros.sec2nano(1.0)  # [ns]
    process.addTask(sim.CreateNewTask("task", step))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 5.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    platform = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    platform.setR_MB_B([2.0, 0.0, 0.0])  # [m]
    sc.addStateEffector(platform)
    platform_state = platform.prescribedMotionConfigLogOutMsg.addSubscriber()
    ref = messaging.AttRefMsgPayload()
    source = messaging.AttRefMsg().write(ref)
    sc.attRefInMsg.subscribeTo(source)
    sim.AddModelToTask("task", sc, 2)
    sim.AddModelToTask("task", platform, 1)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()
    np.testing.assert_array_equal(platform_state().r_BN_N, [2.0, 0.0, 0.0])  # [m]

    ref.sigma_RN = [0.0, 0.0, np.tan(np.pi / 8)]  # MRP for 90 degrees about +z
    source.write(ref, step)
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()
    assert platform_state.timeWritten() == step
    np.testing.assert_allclose(platform_state().sigma_BN, ref.sigma_RN, atol=1e-14)
    np.testing.assert_allclose(platform_state().r_BN_N, [0.0, 2.0, 0.0], atol=1e-14)  # [m]


@pytest.mark.parametrize("theta_init", [0.0, macros.D2R * 10.0, macros.D2R * -5.0])
@pytest.mark.parametrize("theta_ref", [0.0, macros.D2R * 5.0])
@pytest.mark.parametrize("pos_init", [0.0, 0.1, -0.1])
@pytest.mark.parametrize("pos_ref", [0.0, 0.05])
def test_prescribed_motion_state_effector(show_plots,
                                          theta_init,
                                          theta_ref,
                                          pos_init,
                                          pos_ref):
    r"""
    **Verification Test Description**

    The unit test for this module is an integrated test with two prescribed motion kinematic profiler modules.
    This is required because the prescribed motion module does not define or integrate states for the prescribed body.
    Both the :ref:`prescribedRotation1DOF` and :ref:`prescribedLinearTranslation` modules are configured so that
    the prescribed body simultaneously translates and rotates relative to the spacecraft hub. The initial attitude
    and displacement of the prescribed body are varied relative to the hub.

    The test checks that the conservation quantities of the spacecraft orbital energy, orbital angular momentum,
    and rotational angular momentum remain constant over the duration of the simulation.

    **Test Parameters**

    Args:
        theta_init (float): [rad] Initial PRV angle of the P frame with respect to the M frame
        theta_ref (float): [rad] Reference PRV angle of the P frame with respect to the M frame
        pos_init (float): [m] Initial displacement of the P frame with respect to the M frame
        pos_ref (float): [m] Reference displacement of the P frame with respect to the M frame

    **Description of Variables Being Tested**

    The test checks that the conservation quantities of the spacecraft orbital energy, orbital angular momentum,
    and rotational angular momentum remain constant over the duration of the simulation.
    """

    task_name = "unitTask"
    process_name = "testProcess"
    sim = SimulationBaseClass.SimBaseClass()
    process_rate = macros.sec2nano(0.001)
    process = sim.CreateNewProcess(process_name)
    process.addTask(sim.CreateNewTask(task_name, process_rate))

    # Hub mass properties
    mass_hub = 800  # [kg]
    length_hub = 1.0  # [m]
    width_hub = 1.0  # [m]
    depth_hub = 1.0  # [m]
    I_hub_11 = (1 / 12) * mass_hub * (length_hub * length_hub + depth_hub * depth_hub)  # [kg m^2]
    I_hub_22 = (1 / 12) * mass_hub * (length_hub * length_hub + width_hub * width_hub)  # [kg m^2]
    I_hub_33 = (1 / 12) * mass_hub * (width_hub * width_hub + depth_hub * depth_hub)  # [kg m^2]

    # Create the spacecraft
    sc_object = spacecraft.Spacecraft()
    sc_object.ModelTag = "scObject"
    sc_object.hub.mHub = mass_hub
    sc_object.hub.r_BcB_B = [0.0, 0.0, 0.0]  # [m]
    sc_object.hub.IHubPntBc_B = [[I_hub_11, 0.0, 0.0],
                                 [0.0, I_hub_22, 0.0],
                                 [0.0, 0.0, I_hub_33]]  # [kg m^2]
    sc_object.hub.r_CN_NInit = [[-4020338.690396649], [7490566.741852513], [5248299.211589362]]
    sc_object.hub.v_CN_NInit = [[-5199.77710904224], [-3436.681645356935], [1041.576797498721]]
    sc_object.hub.omega_BN_BInit = [[0.01], [-0.01], [0.01]]
    sc_object.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]
    sim.AddModelToTask(task_name, sc_object)

    # Define the prescribed motion state effector properties
    trans_axis_M = np.array([1.0, 0.0, 0.0])
    rot_axis_M = np.array([1.0, 0.0, 0.0])
    prv_P0M = theta_init * rot_axis_M
    sigma_P0M = rbk.PRV2MRP(prv_P0M)

    mass_prescribed = 100  # [kg]
    length_prescribed = 1.0  # [m]
    width_prescribed = 1.0  # [m]
    depth_prescribed = 1.0  # [m]
    I_prescribed_11 = (1 / 12) * mass_prescribed * (length_prescribed
                                                                      * length_prescribed
                                                                      + depth_prescribed
                                                                      * depth_prescribed)  # [kg m^2]
    I_prescribed_22 = (1 / 12) * mass_prescribed * (length_prescribed
                                                                      * length_prescribed
                                                                      + width_prescribed
                                                                      * width_prescribed)  # [kg m^2]
    I_prescribed_33 = (1 / 12) * mass_prescribed * (width_prescribed
                                                                      * width_prescribed
                                                                      + depth_prescribed
                                                                      * depth_prescribed)  # [kg m^2]
    I_prescribed_Pc_P = [[I_prescribed_11, 0.0, 0.0],
                         [0.0, I_prescribed_22, 0.0],
                         [0.0, 0.0, I_prescribed_33]]  # [kg m^2]

    # Create the prescribed motion state effector
    prescribed_body = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    prescribed_body.ModelTag = "prescribedMotion"
    prescribed_body.setMass(mass_prescribed)
    prescribed_body.setIPntPc_P(I_prescribed_Pc_P)
    prescribed_body.setR_MB_B([0.5, 0.0, 0.0])
    prescribed_body.setR_PcP_P([0.5, 0.0, 0.0])
    prescribed_body.setR_PM_M([0.0, 0.0, 0.0])
    prescribed_body.setRPrime_PM_M(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setRPrimePrime_PM_M(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setOmega_PM_P(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setOmegaPrime_PM_P(np.array([0.0, 0.0, 0.0]))
    prescribed_body.setSigma_PM(sigma_P0M)
    prescribed_body.setSigma_MB([0.0, 0.0, 0.0])
    sc_object.addStateEffector(prescribed_body)

    # Create the prescribed rotational motion profiler
    ang_accel_max = 0.5 * macros.D2R  # [rad/s^2]
    one_dof_rotation_profiler = prescribedRotation1DOF.PrescribedRotation1DOF()
    one_dof_rotation_profiler.ModelTag = "prescribedRotation1DOF"
    one_dof_rotation_profiler.setRotHat_M(rot_axis_M)
    one_dof_rotation_profiler.setThetaDDotMax(ang_accel_max)
    one_dof_rotation_profiler.setThetaInit(theta_init)
    one_dof_rotation_profiler.setCoastOptionBangDuration(1.0)
    one_dof_rotation_profiler.setSmoothingDuration(1.0)
    sim.AddModelToTask(task_name, one_dof_rotation_profiler)

    # Create the prescribed rotational motion reference message
    prescribed_rotation_msg_data = messaging.HingedRigidBodyMsgPayload()
    prescribed_rotation_msg_data.theta = theta_ref
    prescribed_rotation_msg_data.thetaDot = 0.0
    prescribed_rotation_msg = messaging.HingedRigidBodyMsg().write(prescribed_rotation_msg_data)
    one_dof_rotation_profiler.spinningBodyInMsg.subscribeTo(prescribed_rotation_msg)
    prescribed_body.prescribedRotationInMsg.subscribeTo(one_dof_rotation_profiler.prescribedRotationOutMsg)

    # Create the prescribed translational motion profiler
    trans_accel_max = 0.005  # [m/s^2]
    one_dof_translation_profiler = prescribedLinearTranslation.PrescribedLinearTranslation()
    one_dof_translation_profiler.ModelTag = "prescribedLinearTranslation"
    one_dof_translation_profiler.setTransHat_M(trans_axis_M)
    one_dof_translation_profiler.setTransAccelMax(trans_accel_max)
    one_dof_translation_profiler.setTransPosInit(pos_init)
    one_dof_translation_profiler.setCoastOptionBangDuration(1.0)
    one_dof_translation_profiler.setSmoothingDuration(1.0)
    sim.AddModelToTask(task_name, one_dof_translation_profiler)

    # Create the prescribed translational motion reference message
    prescribed_translation_msg_data = messaging.LinearTranslationRigidBodyMsgPayload()
    prescribed_translation_msg_data.rho = pos_ref
    prescribed_translation_msg_data.rhoDot = 0.0
    prescribed_translation_msg = messaging.LinearTranslationRigidBodyMsg().write(prescribed_translation_msg_data)
    one_dof_translation_profiler.linearTranslationRigidBodyInMsg.subscribeTo(prescribed_translation_msg)
    prescribed_body.prescribedTranslationInMsg.subscribeTo(one_dof_translation_profiler.prescribedTranslationOutMsg)
    sim.AddModelToTask(task_name, prescribed_body)

    # Add Earth gravity to the simulation
    earth_gravity = gravityEffector.GravBodyData()
    earth_gravity.planetName = "earth_planet_data"
    earth_gravity.mu = 0.3986004415E+15
    earth_gravity.isCentralBody = True
    sc_object.gravField.gravBodies = spacecraft.GravBodyVector([earth_gravity])

    # Set up data logging
    conservation_data_log = sc_object.logger(["totOrbAngMomPntN_N", "totRotAngMomPntC_N", "totOrbEnergy", "totRotEnergy"])
    prescribed_rotation_data_log = prescribed_body.prescribedRotationOutMsg.recorder()
    prescribed_translation_data_log = prescribed_body.prescribedTranslationOutMsg.recorder()
    one_dof_rotation_profiler_data_log = one_dof_rotation_profiler.spinningBodyOutMsg.recorder()
    sim.AddModelToTask(task_name, conservation_data_log)
    sim.AddModelToTask(task_name, prescribed_rotation_data_log)
    sim.AddModelToTask(task_name, prescribed_translation_data_log)
    sim.AddModelToTask(task_name, one_dof_rotation_profiler_data_log)

    # Run the simulation
    sim.InitializeSimulation()
    sim_time = 30.0  # [s]
    sim.ConfigureStopTime(macros.sec2nano(sim_time))
    sim.ExecuteSimulation()

    # Extract the logged data
    orb_energy = conservation_data_log.totOrbEnergy
    orb_ang_mom_n = conservation_data_log.totOrbAngMomPntN_N
    rot_ang_mom_n = conservation_data_log.totRotAngMomPntC_N
    rot_energy = conservation_data_log.totRotEnergy
    timespan = prescribed_rotation_data_log.times() * macros.NANO2SEC  # [s]
    prescribed_theta = macros.R2D * one_dof_rotation_profiler_data_log.theta  # [deg]
    omega_pm_p = prescribed_rotation_data_log.omega_PM_P * macros.R2D  # [deg/s]
    omega_prime_pm_p = prescribed_rotation_data_log.omegaPrime_PM_P * macros.R2D  # [deg/s^2]
    r_pm_m = prescribed_translation_data_log.r_PM_M  # [m]
    r_prime_pm_m = prescribed_translation_data_log.rPrime_PM_M  # [m/s]
    r_prime_prime_pm_m = prescribed_translation_data_log.rPrimePrime_PM_M  # [m/s^2]

    # Plot prescribed position and angle
    theta_ref_plotting = np.ones(len(timespan)) * theta_ref * macros.R2D  # [deg]
    prescribed_rho_ref_plotting = np.ones(len(timespan)) * pos_ref  # [m]
    prescribed_rho = np.dot(r_pm_m, trans_axis_M)  # [m]
    start_index = 3

    fig1, ax1 = plt.subplots()
    ax1.plot(timespan[start_index:], prescribed_theta[start_index:], label=r"$\theta$", color="teal")
    ax1.plot(timespan[start_index:], theta_ref_plotting[start_index:], "--", label=r"$\theta_{\text{ref}}$", color="teal")
    ax1.tick_params(axis="y", labelcolor="teal")
    ax1.set_xlabel("Time (s)", fontsize=16)
    ax1.set_ylabel("Angle (deg)", color="teal", fontsize=16)
    ax2 = ax1.twinx()
    ax2.plot(timespan[start_index:], 100.0 * prescribed_rho[start_index:], label=r"$\rho$", color="darkviolet")
    ax2.plot(timespan[start_index:], 100.0 * prescribed_rho_ref_plotting[start_index:], "--", label=r"$\rho_{\text{ref}}$", color="darkviolet")
    ax2.set_ylabel("Displacement (cm)", color="darkviolet", fontsize=16)
    ax2.tick_params(axis="y", labelcolor="darkviolet")
    handles_ax1, labels_ax1 = ax1.get_legend_handles_labels()
    handles_ax2, labels_ax2 = ax2.get_legend_handles_labels()
    handles = handles_ax1 + handles_ax2
    labels = labels_ax1 + labels_ax2
    plt.legend(handles=handles, labels=labels, loc="center left", prop={"size": 16})
    plt.grid(True)

    # Plot prescribed velocities
    prescribed_rho_dot = np.dot(r_prime_pm_m, trans_axis_M)  # [m/s]
    prescribed_theta_dot = np.dot(omega_pm_p, rot_axis_M)  # [deg/s]

    fig2, ax1 = plt.subplots()
    ax1.plot(timespan[start_index:], prescribed_theta_dot[start_index:], label=r"$\dot{\theta}$", color="teal")
    ax1.tick_params(axis="y", labelcolor="teal")
    ax1.set_xlabel("Time (s)", fontsize=16)
    ax1.set_ylabel("Angle Rate (deg/s)", color="teal", fontsize=16)
    ax2 = ax1.twinx()
    ax2.plot(timespan[start_index:], 100.0 * prescribed_rho_dot[start_index:], label=r"$\dot{\rho}$", color="darkviolet")
    ax2.set_ylabel("Displacement Rate (cm/s)", color="darkviolet", fontsize=16)
    ax2.tick_params(axis="y", labelcolor="darkviolet")
    handles_ax1, labels_ax1 = ax1.get_legend_handles_labels()
    handles_ax2, labels_ax2 = ax2.get_legend_handles_labels()
    handles = handles_ax1 + handles_ax2
    labels = labels_ax1 + labels_ax2
    plt.legend(handles=handles, labels=labels, loc="center", prop={"size": 16})
    plt.grid(True)

    # Plot prescribed accelerations
    prescribed_rho_ddot = np.dot(r_prime_prime_pm_m, trans_axis_M)
    prescribed_theta_ddot = np.dot(omega_prime_pm_p, rot_axis_M)  # [deg/s^2]

    fig3, ax1 = plt.subplots()
    ax1.plot(timespan[start_index:], prescribed_theta_ddot[start_index:], label=r"$\ddot{\theta}$", color="teal")
    ax1.tick_params(axis="y", labelcolor="teal")
    ax1.set_xlabel("Time (s)", fontsize=16)
    ax1.set_ylabel("Angular Acceleration (deg/$s^2$)", color="teal", fontsize=16)
    ax2 = ax1.twinx()
    ax2.plot(timespan[start_index:], 100.0 * prescribed_rho_ddot[start_index:], label=r"$\ddot{\rho}$", color="darkviolet")
    ax2.set_ylabel("Linear Acceleration (cm/$s^2$)", color="darkviolet", fontsize=16)
    ax2.tick_params(axis="y", labelcolor="darkviolet")
    handles_ax1, labels_ax1 = ax1.get_legend_handles_labels()
    handles_ax2, labels_ax2 = ax2.get_legend_handles_labels()
    handles = handles_ax1 + handles_ax2
    labels = labels_ax1 + labels_ax2
    plt.legend(handles=handles, labels=labels, loc="upper right", prop={"size": 16})
    plt.grid(True)

    # Plot orbital angular momentum relative difference
    plt.figure()
    plt.clf()
    plt.plot(timespan[start_index:], (orb_ang_mom_n[start_index:, 0] - orb_ang_mom_n[start_index, 0]) / orb_ang_mom_n[start_index, 0], color="teal", label=r'$\hat{n}_1$')
    plt.plot(timespan[start_index:], (orb_ang_mom_n[start_index:, 1] - orb_ang_mom_n[start_index, 1]) / orb_ang_mom_n[start_index, 1], color="darkviolet", label=r'$\hat{n}_2$')
    plt.plot(timespan[start_index:], (orb_ang_mom_n[start_index:, 2] - orb_ang_mom_n[start_index, 2]) / orb_ang_mom_n[start_index, 2], color="blue", label=r'$\hat{n}_3$')
    plt.title('Orbital Angular Momentum Relative Difference', fontsize=16)
    plt.ylabel('Relative Difference (Nms)', fontsize=16)
    plt.xlabel('Time (s)', fontsize=16)
    plt.legend(loc='lower right', prop={'size': 16})
    plt.grid(True)

    # Plot orbital energy relative difference
    plt.figure()
    plt.clf()
    plt.plot(timespan[start_index:], (orb_energy[start_index:] - orb_energy[start_index]) / orb_energy[start_index], color="teal")
    plt.title('Orbital Energy Relative Difference', fontsize=16)
    plt.ylabel('Relative Difference (J)', fontsize=16)
    plt.xlabel('Time (s)', fontsize=16)
    plt.grid(True)

    # Plot sc angular momentum relative difference
    plt.figure()
    plt.clf()
    plt.plot(timespan[start_index:], (rot_ang_mom_n[start_index:, 0] - rot_ang_mom_n[start_index, 0]) / rot_ang_mom_n[start_index, 0], color="teal", label=r'$\hat{n}_1$')
    plt.plot(timespan[start_index:], (rot_ang_mom_n[start_index:, 1] - rot_ang_mom_n[start_index, 1]) / rot_ang_mom_n[start_index, 1], color="darkviolet", label=r'$\hat{n}_2$')
    plt.plot(timespan[start_index:], (rot_ang_mom_n[start_index:, 2] - rot_ang_mom_n[start_index, 2]) / rot_ang_mom_n[start_index, 2], color="blue", label=r'$\hat{n}_3$')
    plt.title('Rotational Angular Momentum Relative Difference', fontsize=16)
    plt.ylabel('Relative Difference (Nms)', fontsize=16)
    plt.xlabel('Time (s)', fontsize=16)
    plt.legend(loc='upper right', prop={'size': 16})
    plt.grid(True)

    # Plot sc energy difference
    plt.figure()
    plt.clf()
    plt.plot(timespan[start_index:], (rot_energy[start_index:] - rot_energy[start_index]), color="teal")
    plt.title('Rotational Energy Difference', fontsize=16)
    plt.ylabel('Difference (J)', fontsize=16)
    plt.xlabel('Time (s)', fontsize=16)
    plt.grid(True)

    if show_plots:
        plt.show()
    plt.close("all")

    # Check conservation of orbital angular momentum, energy, and sc rotational angular momentum
    np.testing.assert_allclose(orb_ang_mom_n[start_index], orb_ang_mom_n[-1], rtol=1e-6, verbose=True)
    np.testing.assert_allclose(orb_energy[start_index], orb_energy[-1], rtol=1e-6, verbose=True)
    np.testing.assert_allclose(rot_ang_mom_n[start_index], rot_ang_mom_n[-1], rtol=1e-6, verbose=True)


if __name__ == "__main__":
    test_prescribed_motion_state_effector(
        True,  # show_plots
        0.0 * macros.D2R,  # theta_init [rad]
        10.0 * macros.D2R,  # theta_ref [rad]
        0.0,  # pos_init [m]
        0.1,  # pos_ref [m]
    )
