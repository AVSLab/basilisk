# ISC License
#
# Copyright (c) 2022, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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
import math
import os

import numpy as np
import pytest

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))
splitPath = path.split('simulation')

from Basilisk.utilities import simHelpers
from Basilisk.utilities import SimulationBaseClass, unitTestSupport, macros, RigidBodyKinematics as rbk
from Basilisk.simulation import (fuelTank, gravityEffector, prescribedMotionStateEffector, spacecraft,
                                 spinningBodyTwoDOFStateEffector, svIntegrators, thrusterStateEffector)
from Basilisk.architecture import messaging
from Basilisk.architecture import sysModel
from Basilisk.architecture.bskLogging import BasiliskError
import matplotlib.pyplot as plt


class ResultsStore:
    def __init__(self):
        self.PassFail = []

    def texSnippet(self):
        for i in range(len(self.PassFail)):
            snippetName = 'Result' + str(i)
            if self.PassFail[i] == 'PASSED':
                textColor = 'ForestGreen'
            elif self.PassFail[i] == 'FAILED':
                textColor = 'Red'
            texSnippet = r'\textcolor{' + textColor + '}{' + self.PassFail[i] + '}'
            simHelpers.writeTeXSnippet(snippetName, texSnippet, path)


@pytest.fixture(scope="module")
def testFixture():
    listRes = ResultsStore()
    yield listRes
    listRes.texSnippet()


def thrusterEffectorAllTests(show_plots):
    [testResults, testMessage] = test_unitThrusters(show_plots)

# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail(True)


@pytest.mark.parametrize("thrustNumber, initialConditions, duration, long_angle, lat_angle, location, swirlTorque, rate, attachBody", [
    (1, 0., 2.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 1 thruster, thrust on
    (1, 1., 0.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 1 thruster, thrust off
    (1, 0., 2.0, 60., -15., [[-1.125], [0.5], [-2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 1 thruster, thrust on, different orientation and location
    (1, 1., 0.0, 60., -15., [[-1.125], [0.5], [-2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 1 thruster, thrust off, different orientation and location
    (2, 0., 2.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 2 thrusters, thrust on
    (2, 1., 0.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "OFF"),  # 2 thrusters, thrust off
    (2, 0., 2.0, 30., 15., [[1.125], [0.5], [2.0]], 2.0, macros.sec2nano(0.01), "OFF"),  # 2 thrusters, thrust on, swirl torque
    (2, 0., 2.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "ON")  # 2 thrusters, attached body
])
# provide a unique test method name, starting with test_
def test_unitThrusters(testFixture, show_plots, thrustNumber, initialConditions, duration, long_angle, lat_angle, location, swirlTorque, rate, attachBody):
    r"""
    **Validation Test Description**

    This unit test script tests the stateEffector implementation of thrusters. It sets up the thruster module and runs
    a combination of 6 different scenarios. Each scenario uses either one or two thrusters, while also changing the
    thruster's locations and whether thruster 1 is firing or not.

    For information on how the thruster module works and what the closed-form solution for the ``thrustFactor`` variable
    is, see :ref:`thrusterStateEffector`. Given the ``thrustFactor`` :math:`\kappa`, the thrust is computed as follows:

    .. math::
        \textbf{F} = \kappa \cdot F_{\mathrm{max}} \cdot \hat{n}

    where :math:`\hat{n}` is the thruster's direction vector. The torque is computed by:

    .. math::
        \textbf{T} = \textbf{r}\times\textbf{F} + \kappa \cdot T_{\mathrm{maxSwirl}} \cdot \hat{n}

    where :math:`\textbf{r}` corresponds to the thruster's position relative to the spacecraft's center of mass and the
    second term represents the swirl torque. The mass flow rate is given by:

    .. math::
        \dot{m} = \dfrac{F}{g\cdot I_{sp}}

    where :math:`g` is Earth's gravitational acceleration and :math:`I_{sp}` is the thruster's specific impulse.

    **Test Parameters**

    Args:
        thrustNumber (int): number of thrusters used in the simulation
        initialConditions (float): initial value of the ``thrustFactor`` variable for thruster 1. Thruster always starts
        off.
        duration (float): duration of the thrust in seconds.
        long_angle (float): longitude angle in degrees for thruster 1. Thruster 2 is also impacted by this value.
        lat_angle (float): latitude angle in degrees for thruster 1. Thruster 2 is also impacted by this value.
        location (float): location of thruster 1.
        swirlTorque (float): maximum value of the swirl torque on the thruster.
        rate (int): simulation rate in nanoseconds.
        attachBody (flag): whether the thruster is attached to the hub or to a different body.

    **Description of Variables Being Tested**

    In this file we are checking the values of the variables

    - ``thrForce``
    - ``thrTorque``
    - ``mDot``

    All these variables are compared to the true values from the closed-form expressions given in :ref:`thrusterStateEffector`.
    """
    # each test method requires a single assert method to be called
    [testResults, testMessage] = unitThrusters(testFixture, show_plots, thrustNumber, initialConditions, duration, long_angle,
                                               lat_angle, location, swirlTorque, rate, attachBody)
    assert testResults < 1, testMessage


@pytest.mark.parametrize("mount", ["hub", "hub-message", "external"])
def test_accepted_thrust_after_rkf45_step(mount):
    """Nozzle loads follow the accepted thrust factor and mount pose on successive RKF45 steps."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = (100.0 * np.eye(3)).tolist()  # [kg*m^2]
    sc.hub.v_CN_NInit = [0, 1, 0]  # [m/s]
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = thrusterStateEffector.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.thrLoc_B = [0, 2, 0]  # [m]
    nozzle.MaxThrust = 2.0  # [N]
    nozzle.thrusterMagDisp = 0.25  # [-]
    nozzle.MaxSwirlTorque = 0.3  # [N*m]
    nozzle.cutoffFrequency = 1.0  # [1/s]
    nozzle.steadyIsp = 220.0  # [s]
    force = np.array([2.5, 0, 0])  # [N] at full thrust
    torque = np.array([0.3, 0, -5])  # [N*m] at full thrust
    if mount == "external":
        # Prescribe the hub pose so the expected nozzle loads can be calculated by inspection.
        position = messaging.TransRefMsgPayload()
        position.r_RN_N = [10, 0, 0]  # [m]
        position_msg = messaging.TransRefMsg().write(position)
        sc.transRefInMsg.subscribeTo(position_msg)
        attitude = messaging.AttRefMsgPayload()
        attitude.sigma_RN = [0, 0, math.tan(math.pi / 8)]  # [-] 90 degrees about +Z
        sc.attRefInMsg.subscribeTo(messaging.AttRefMsg().write(attitude))
        pose = messaging.SCStatesMsgPayload()
        pose.r_BN_N = [10, 4, 0]  # [m] mount origin is 4 m along hub +X
        pose.sigma_BN = [0, 0, 1]  # [-] mount +X points along hub +Y
        mount_msg = messaging.SCStatesMsg().write(pose)
        thrusters.addThruster(nozzle, mount_msg)
        force = np.array([0, 2.5, 0])  # [N]
        torque = np.array([0, 0.3, 5])  # [N*m] nozzle at (2, 0, 0) m in the hub frame
    elif mount == "hub-message":
        # A mount coincident with the moving hub must still have zero offset at publication.
        thrusters.addThruster(nozzle, sc.scStateOutMsg)
    else:
        thrusters.addThruster(nozzle)
    thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
    sc.addStateEffector(thrusters)
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    rk = svIntegrators.svIntegratorRKF45(sc)
    rk.relTol = rk.absTol = 1e-12
    sc.setIntegrator(rk)
    thrusters.Reset(0)
    sc.Reset(0)
    state = sc.dynManager.getStateObject(thrusters.nameOfKappaState)
    step = macros.sec2nano(1.0)  # [ns]

    def check(tick):
        assert sc.timeBeforeNanos == output.timeWritten() == tick
        factor = state.getState()[0][0]
        assert factor == pytest.approx(math.exp(-tick * macros.NANO2SEC), abs=1e-9, rel=0)
        msg = output()
        assert msg.thrustFactor == factor
        assert msg.thrustForce == pytest.approx(2.5 * factor)  # [N]
        np.testing.assert_allclose(msg.thrustForce_B, force * factor, atol=1e-14)  # [N]
        np.testing.assert_allclose(msg.thrustTorquePntB_B, torque * factor, atol=1e-14)  # [N*m]

    check(0)  # Spacecraft publication before the first scheduled effector update.
    sc.UpdateState(0)
    thrusters.UpdateState(0)
    check(0)
    if mount == "external":
        # The older mount sample and the new hub position must not be combined into a different moment arm.
        position.r_RN_N = [10, 1, 0]  # [m]
        position_msg.write(position, step)
    sc.UpdateState(step)
    check(step)
    thrusters.UpdateState(step)
    if mount == "external":
        pose.r_BN_N = [10, 1, 3]  # [m] mount origin is 3 m along hub +Z
        pose.sigma_BN = [0, 0, 0]  # [-] mount +X now points along hub -Y
        mount_msg.write(pose, 2 * step)
        force = np.array([0, -2.5, 0])  # [N]
        torque = np.array([7.5, -0.3, -5])  # [N*m] nozzle at (2, 0, 3) m in the hub frame
    sc.UpdateState(2 * step)
    check(2 * step)


def _firing_thruster(method=svIntegrators.svIntegratorRKF45):
    """Keep thrust constant so the hub motion isolates the mount geometry."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = (100.0 * np.eye(3)).tolist()  # [kg*m^2]
    sc.hub.v_CN_NInit = [0, 1, 0]  # [m/s]
    sc.setIntegrator(method(sc))
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = thrusterStateEffector.THRSimConfig()
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.MaxThrust = 2.0  # [N]
    nozzle.steadyIsp = 220.0  # [s]
    nozzle.cutoffFrequency = 1.0  # [1/s]
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [10.0]  # [s]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    return sc, thrusters, nozzle


def _massless_platform(offset):
    """Place the mount at the supplied hub offset without changing the spacecraft inertia."""
    platform = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    platform.setMass(0.0)  # [kg]
    platform.setIPntPc_P(np.zeros((3, 3)).tolist())  # [kg*m^2]
    platform.setR_MB_B(offset)
    return platform


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorRK4, svIntegrators.svIntegratorRKF45])
@pytest.mark.parametrize("case", [
    "offset", "centered", "idle", "prescribed", "platform-last", "delayed-origin", "rotated",
])
def test_initial_velocity_with_mounted_thruster(method, case):
    """Compare a fixed platform with the equivalent hub nozzle at reset, time zero and the first step."""
    step = macros.sec2nano(0.1)  # [ns]
    hub_velocity = [0.0, 3.0, 0.0]  # [m/s] prescribed at B

    def run(on_platform):
        sim = SimulationBaseClass.SimBaseClass()
        sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
        sc, thrusters, nozzle = _firing_thruster(method)
        if case == "delayed-origin":
            ephemeris, planet = _link_central_body(sc)
        if case == "rotated":
            sc.hub.sigma_BNInit = [0, 0, 0.25]  # [-] rotate the tank offset into two inertial axes
            nozzle.updateOnly = False
        if case == "prescribed":
            reference = messaging.TransRefMsgPayload()
            reference.v_RN_N = hub_velocity
            sc.transRefInMsg.subscribeTo(messaging.TransRefMsg().write(reference))

        arm = [0, 2, 0]  # [m]
        if on_platform:
            platform = _massless_platform(arm)
            thrusters.addThruster(nozzle, platform.prescribedMotionConfigLogOutMsg)
            sim.AddModelToTask("task", platform, 2)
            effectors = (thrusters, platform) if case == "platform-last" else (platform, thrusters)
        else:
            nozzle.thrLoc_B = arm
            thrusters.addThruster(nozzle)
            effectors = (thrusters,)
        thrusters.kappaInit = messaging.DoubleVector([0.0 if case == "idle" else 1.0])  # [-]
        for effector in effectors:
            sc.addStateEffector(effector)
        tank = fuelTank.FuelTank()
        model = fuelTank.FuelTankModelConstantVolume()
        model.propMassInit = 20.0  # [kg]
        model.radiusTankInit = 0.5  # [m]
        tank.setTankModel(model)
        if case != "centered":
            tank.setR_TB_B([0, 1.5, 0])  # [m]
        tank.addThrusterSet(thrusters)
        sc.addStateEffector(tank)
        sim.AddModelToTask("task", sc, 3)
        sim.AddModelToTask("task", thrusters, 1)
        sim.AddModelToTask("task", tank)

        output = sc.scStateOutMsg.addSubscriber()

        def sample(tick):
            assert output.isWritten() and output.timeWritten() == tick
            state = output()
            if tick == 0:
                if on_platform:
                    pose = platform.prescribedMotionConfigLogOutMsg.read()
                    np.testing.assert_array_equal(pose.v_BN_N, state.v_BN_N)
                if case == "prescribed":
                    np.testing.assert_array_equal(state.v_BN_N, hub_velocity)
                else:
                    np.testing.assert_allclose(state.v_CN_N, np.ravel(sc.hub.v_CN_NInit), rtol=0, atol=1e-15)
                np.testing.assert_array_equal(state.TotalAccumDV_CN_N, np.zeros(3))
            return [state.v_CN_N, state.v_BN_N, state.r_CN_N, state.TotalAccumDV_CN_N]

        sim.InitializeSimulation()
        states = []
        if case == "delayed-origin":
            assert not output.isWritten()
            ephemeris.write(planet, 0)
        else:
            states.append(sample(0))
        for tick in (0, step):
            sim.TotalSim.SingleStepProcesses()
            states.append(sample(tick))
        assert tank.fuelTankOutMsg.read().fuelMass < model.propMassInit
        return states

    np.testing.assert_allclose(run(True), run(False), rtol=0, atol=1e-14)


@pytest.mark.parametrize("state_name", ["nameOfHubSigma", "nameOfHubOmega"])
def test_missing_thruster_hub_state(state_name):
    """Renaming a hub state after attachment must identify the missing state at reset."""
    sc, thrusters, nozzle = _firing_thruster()
    thrusters.addThruster(nozzle)
    thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
    sc.addStateEffector(thrusters)
    original = getattr(sc.hub, state_name)
    setattr(sc.hub, state_name, original + "Renamed")
    with pytest.raises(BasiliskError, match=f"ThrusterStateEffector: could not link hub state '{original}'"):
        sc.Reset(0)


@pytest.mark.parametrize("mount, torques, rates", [
    # Nozzle torque [N*m] and hub rate [rad/s] at the end of each one-second step.
    ("hub",      [-4, -4, -4], [-0.04, -0.08, -0.12]),
    ("platform", [-4, -4, -4], [-0.04, -0.08, -0.12]),
    ("held",     [-4, -4, -4], [-0.04, -0.08, -0.12]),
    ("moving",   [ 4,  4,  4], [-0.04,  0.00,  0.04]),
    ("late",     [-4,  4,  4], [-0.04,  0.00,  0.04]),
    ("late-translation", [-4, 4, 4], [-0.04, 0.00, 0.04]),
    ("late-rotation",    [-4, 4, 4], [-0.04, 0.00, 0.04]),
])
def test_mount_hub_motion(mount, torques, rates):
    """Use the matching moment arm for the next interval, even if the publisher runs last."""
    step = macros.sec2nano(1.0)  # [ns]
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("dynamics").addTask(sim.CreateNewTask("task", step))
    sc, thrusters, nozzle = _firing_thruster()
    offset = [0, 2, 0]  # [m] +Y from the hub
    if mount == "hub":
        nozzle.thrLoc_B = offset
        thrusters.addThruster(nozzle)
    elif mount in ("platform", "late-translation", "late-rotation"):
        platform = _massless_platform(offset)
        sc.addStateEffector(platform)
        thrusters.addThruster(nozzle, platform.prescribedMotionConfigLogOutMsg)
        if mount == "late-translation":
            translation = messaging.PrescribedTranslationMsg()
            platform.prescribedTranslationInMsg.subscribeTo(translation)
        if mount == "late-rotation":
            # Leave this platform unscheduled so the spacecraft alone reads the command.
            rotation = messaging.PrescribedRotationMsg()
            platform.prescribedRotationInMsg.subscribeTo(rotation)
        else:
            sim.AddModelToTask("task", platform, 3)
    elif mount == "held":
        # A single matching pose fixes the relative transform even as the hub translates and rotates.
        pose = messaging.SCStatesMsgPayload()
        pose.r_BN_N = offset
        thrusters.addThruster(nozzle, messaging.SCStatesMsg().write(pose))
    else:
        platform = attachedBodyModule(np.eye(3), offset)
        platform.scInMsg.subscribeTo(sc.scStateOutMsg)
        thrusters.addThruster(nozzle, platform.bodyOutMsg)
        sim.AddModelToTask("task", platform, 1 if mount == "late" else 3)
    thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
    sc.addStateEffector(thrusters)
    sim.AddModelToTask("task", sc, 4)
    sim.AddModelToTask("task", thrusters, 2)
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    sim.InitializeSimulation()
    sim.TotalSim.SingleStepProcesses()
    if mount in ("moving", "late"):
        platform.r_FB_B = [0, -2, 0]  # [m] reverse the moment arm at t = 1 s
    # A late publisher delays the message change but still supplies the next interval's geometry.
    for i, (torque, rate) in enumerate(zip(torques, rates), start=1):
        sim.TotalSim.SingleStepProcesses()
        assert output.timeWritten() == i * step
        np.testing.assert_allclose(output().thrustTorquePntB_B, [0, 0, torque], atol=1e-12)
        np.testing.assert_allclose(np.ravel(thrusters.torqueOnBodyPntB_B), [0, 0, torque], atol=1e-12)
        np.testing.assert_allclose(sc.scStateOutMsg.read().omega_BN_B, [0, 0, rate], atol=1e-12)
        # Reverse the torque after all models have run. Only the next interval should change.
        if i == 1 and mount == "late-translation":
            command = messaging.PrescribedTranslationMsgPayload()
            command.r_PM_M = [0, -4, 0]  # [m] change the lever arm from +2 m to -2 m
            translation.write(command, step)
        if i == 1 and mount == "late-rotation":
            command = messaging.PrescribedRotationMsgPayload()
            command.sigma_PM = [0, 0, 1]  # [-] half-turn about Z reverses thrust
            rotation.write(command, step)


def _link_central_body(sc):
    """Provide a nonzero inertial origin and let the test choose when to publish it."""
    sc.hub.r_CN_NInit = [7000000, 0, 0]  # [m]
    earth = gravityEffector.GravBodyData()
    earth.planetName = "earth"
    earth.mu = 3.986e14  # [m^3/s^2]
    earth.isCentralBody = True
    planet = messaging.SpicePlanetStateMsgPayload()
    planet.PositionVector = [1.0e6, 0, 0]  # [m] nonzero central-body offset
    ephemeris = messaging.SpicePlanetStateMsg()
    earth.planetBodyInMsg.subscribeTo(ephemeris)
    sc.gravField.addGravBody(earth)
    return ephemeris, planet


@pytest.mark.parametrize("mount", ["hub", "mixed", "hub-message", "platform", "gimbal", "nested-gimbal"])
@pytest.mark.parametrize("delayed", [False, True], ids=["ready", "delayed"])
def test_first_burn_with_gravity(mount, delayed):
    """The first one-second burn must use the same fuel and impulse regardless of gravity startup order."""
    step = macros.sec2nano(1.0)  # [ns]
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
    sc, thrusters, nozzle = _firing_thruster()
    ephemeris, planet = _link_central_body(sc)
    if not delayed:
        ephemeris.write(planet)

    mass = sc.hub.mHub  # [kg]
    inertia = sc.hub.IHubPntBc_B[2][2]  # [kg*m^2]
    if mount == "platform":
        platform = prescribedMotionStateEffector.PrescribedMotionStateEffector()
        platform.setMass(0.0)  # [kg]
        platform.setIPntPc_P(np.zeros((3, 3)).tolist())  # [kg*m^2]
        platform.setR_MB_B([0, 1, 0])  # [m]
        platform.setR_PcP_P([0, 0.5, 0])  # [m]
        nozzle.thrLoc_B = [0, 0.5, 0]  # [m] from Pc, giving the same 2 m arm as the hub nozzle
        sc.addStateEffector(platform)
        thrusters.addThruster(nozzle, platform.prescribedMotionConfigLogOutMsg)
        sim.AddModelToTask("task", platform, 2)
    elif mount in ("gimbal", "nested-gimbal"):
        # As in scenarioSepMomentumManagement, the upper gimbal carries the nozzle.
        platform = spinningBodyTwoDOFStateEffector.SpinningBodyTwoDOFStateEffector()
        platform.mass2 = 10.0  # [kg]
        platform.s2Hat_S2 = [0, 1, 0]  # [-] axes X and Y leave the Z rotation coupled to the hub
        platform.theta2Init = np.pi  # [rad] upper gimbal reverses X relative to the lower gimbal
        nozzle.thrDir_B = [-1, 0, 0]  # [-] thrust along hub +X
        mass += platform.mass2
        inertia += platform.IS1PntSc1_S1[2][2] + platform.IS2PntSc2_S2[2][2]
        if mount == "nested-gimbal":
            arm = prescribedMotionStateEffector.PrescribedMotionStateEffector()
            arm.setMass(0.0)  # [kg]
            arm.setIPntPc_P(np.zeros((3, 3)).tolist())  # [kg*m^2]
            arm.setSigma_PM([1, 0, 0])  # [-] half-turn about X reverses the mount's Y axis
            arm.addStateEffector(platform)
            sc.addStateEffector(arm)
        else:
            sc.addStateEffector(platform)
        nozzle.thrLoc_B = [0, -2 if mount == "nested-gimbal" else 2, 0]  # [m] along hub +Y
        thrusters.addThruster(nozzle, platform.spinningBodyConfigLogOutMsgs[1])
        sim.AddModelToTask("task", platform, 2)
    elif mount == "hub-message":
        nozzle.thrLoc_B = [0, 2, 0]  # [m]
        thrusters.addThruster(nozzle, sc.scStateOutMsg)
    else:
        nozzle.thrLoc_B = [0, 2, 0]  # [m]
        thrusters.addThruster(nozzle)
    if mount == "mixed":
        # An inactive nozzle with a valid external pose must not change the hub nozzle's load.
        idle = thrusterStateEffector.THRSimConfig()
        idle.thrLoc_B = [0, 0, 0]  # [m]
        idle.thrDir_B = [1, 0, 0]  # [-]
        pose = messaging.SCStatesMsgPayload()
        pose.r_BN_N = [8000000, 0, 0]  # [m]
        thrusters.addThruster(idle, messaging.SCStatesMsg().write(pose))
    thrusters.kappaInit = messaging.DoubleVector([1.0, 0.0] if mount == "mixed" else [1.0])  # [-]
    sc.addStateEffector(thrusters)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = 20.0  # [kg]
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    sc.addStateEffector(tank)
    tank.addThrusterSet(thrusters)
    sim.AddModelToTask("task", sc, 3)
    sim.AddModelToTask("task", thrusters, 1)
    sim.AddModelToTask("task", tank)
    fuel = tank.fuelTankOutMsg.addSubscriber()
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    sim.InitializeSimulation()
    sim.TotalSim.SingleStepProcesses()
    if delayed:
        assert output.isWritten() == (mount in ("hub", "mixed"))
        ephemeris.write(planet, 0)
    sim.TotalSim.SingleStepProcesses()

    assert output.timeWritten() == fuel.timeWritten() == step
    np.testing.assert_allclose(output().thrustTorquePntB_B, [0, 0, -4], atol=1e-10)  # [N*m]
    # The thrust direction rotates slightly and the tank inertia decreases during the burn.
    state = sc.scStateOutMsg.read()
    impulse = nozzle.MaxThrust * step * macros.NANO2SEC  # [N*s]
    mass += model.propMassInit
    inertia += 0.4 * model.propMassInit * model.radiusTankInit**2  # [kg*m^2] spherical tank
    assert state.TotalAccumDV_CN_N[0] == pytest.approx(impulse / mass, rel=1e-4)  # [m/s]
    assert state.omega_BN_B[2] == pytest.approx(-4.0 / inertia, rel=2e-6)  # [rad/s]
    standard_gravity = 9.80665  # [m/s^2]
    assert model.propMassInit - fuel().fuelMass == pytest.approx(impulse / (standard_gravity * nozzle.steadyIsp))  # [kg]


@pytest.mark.parametrize("missing", ["mount", "origin"])
def test_external_mount_waits_for_initial_pose(missing):
    """A rotated mount needs both inertial poses before its first force can be reported."""
    sc, thrusters, nozzle = _firing_thruster()
    ephemeris, planet = _link_central_body(sc)
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [8000002, 0, 0]  # [m] 2 m along hub +X
    pose.sigma_BN = [0, 0, math.tan(math.pi / 8)]  # [-] 90 degrees about +Z
    mount = messaging.SCStatesMsg()
    if missing == "mount":
        ephemeris.write(planet)
    else:
        mount.write(pose)
    thrusters.addThruster(nozzle, mount)
    hub_nozzle = thrusterStateEffector.THRSimConfig()
    hub_nozzle.thrLoc_B = [0, 0, 0]  # [m]
    hub_nozzle.thrDir_B = [1, 0, 0]  # [-]
    thrusters.addThruster(hub_nozzle)
    thrusters.kappaInit = messaging.DoubleVector([1.0, 0.0])  # [-]
    sc.addStateEffector(thrusters)
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    hub_output = thrusters.thrusterOutMsgs[1].addSubscriber()
    sc.Reset(0)
    assert not output.isWritten()
    assert hub_output.isWritten()
    sc.UpdateState(0)
    thrusters.UpdateState(0)
    assert not output.isWritten()

    if missing == "mount":
        mount.write(pose)
    else:
        ephemeris.write(planet)
    step = macros.sec2nano(1.0)  # [ns]
    sc.UpdateState(step)
    assert output.timeWritten() == step
    np.testing.assert_allclose(output().thrustForce_B, [0, 2, 0], atol=1e-12)  # [N]
    np.testing.assert_allclose(output().thrustTorquePntB_B, [0, 0, 4], atol=1e-12)  # [N*m]
    np.testing.assert_allclose(sc.scStateOutMsg.read().omega_BN_B, [0, 0, 0.04], atol=1e-12)  # [rad/s]


def test_external_mount_future_pose():
    """A future pose must not cause a burn or consume propellant before its timestamp."""
    sc, thrusters, nozzle = _firing_thruster()
    step = macros.sec2nano(1.0)  # [ns]
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [0, 3, 0]  # [m] 2 m along +Y from the hub at t = 1 s
    thrusters.addThruster(nozzle, messaging.SCStatesMsg().write(pose, step))
    thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
    sc.addStateEffector(thrusters)
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    sc.Reset(0)
    sc.UpdateState(0)
    thrusters.UpdateState(0)
    assert not output.isWritten()
    sc.UpdateState(step)
    np.testing.assert_array_equal(sc.scStateOutMsg.read().v_BN_N, [0, 1, 0])  # [m/s]
    expected_flow = nozzle.MaxThrust / (9.80665 * nozzle.steadyIsp)  # [kg/s], g0 [m/s^2]
    assert thrusters.mDotTotal == pytest.approx(expected_flow)
    assert output.timeWritten() == step
    np.testing.assert_allclose(output().thrustTorquePntB_B, [0, 0, -4], atol=1e-12)  # [N*m]
    sc.UpdateState(2 * step)
    assert thrusters.mDotTotal > 0.0  # [kg/s]
    np.testing.assert_allclose(sc.scStateOutMsg.read().omega_BN_B, [0, 0, -0.04], atol=1e-12)  # [rad/s]


def test_thruster_first_timestamps_at_accepted_tick():
    """A thruster scheduled before its spacecraft publishes the accepted tick on successive RKF45 steps."""
    step = macros.sec2nano(1.0)  # [ns]
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("dynamics").addTask(sim.CreateNewTask("dynamicsTask", step))
    sc = spacecraft.Spacecraft()
    rk = svIntegrators.svIntegratorRKF45(sc)
    rk.relTol = rk.absTol = 1e-12
    sc.setIntegrator(rk)
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = thrusterStateEffector.THRSimConfig()
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.MaxThrust = 1.0  # [N]
    nozzle.steadyIsp = 220.0  # [s]
    nozzle.cutoffFrequency = 1.0  # [1/s]
    thrusters.addThruster(nozzle)
    thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
    sc.addStateEffector(thrusters)
    output = thrusters.thrusterOutMsgs[0].addSubscriber()
    before_spacecraft = thrusters.thrusterOutMsgs[0].recorder()
    sim.AddModelToTask("dynamicsTask", thrusters, 3)
    sim.AddModelToTask("dynamicsTask", before_spacecraft, 2)
    sim.AddModelToTask("dynamicsTask", sc, 1)
    sim.InitializeSimulation()
    sim.TotalSim.SingleStepProcesses()  # Initial tick.
    sim.TotalSim.SingleStepProcesses()  # First positive step.
    assert output.timeWritten() == sc.timeBeforeNanos == step
    accepted_factor = output().thrustFactor
    assert accepted_factor == pytest.approx(math.exp(-1.0))

    sim.TotalSim.SingleStepProcesses()
    # The recorder sees the effector's own write before the spacecraft advances.
    np.testing.assert_array_equal(before_spacecraft.timesWritten(), [0, 0, step])
    assert output.timeWritten() == sc.timeBeforeNanos == 2 * step
    assert output().thrustFactor == pytest.approx(math.exp(-2.0))


# Run the test
def unitThrusters(testFixture, show_plots, thrustNumber, initialConditions, duration, long_angle, lat_angle, location, swirlTorque, rate, attachBody):
    __tracebackhide__ = True

    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty list to store test log messages

    #  Create a simulation and set the rate
    TotalSim = SimulationBaseClass.SimBaseClass()
    testRate = int(rate)  # Parametrized rate of test

    # breakpoint()

    # Create the process and task
    unitTaskName1 = "unitTask1"  # arbitrary name (don't change)
    unitTaskName2 = "unitTask2"  # arbitrary name (don't change)
    unitTaskName3 = "unitTask3"  # arbitrary name (don't change)
    unitProcessName1 = "TestProcess1"  # arbitrary name (don't change)
    unitProcessName2 = "TestProcess2"  # arbitrary name (don't change)
    unitProcessName3 = "TestProcess3"  # arbitrary name (don't change)
    testProc1 = TotalSim.CreateNewProcess(unitProcessName1, 10)
    testProc1.addTask(TotalSim.CreateNewTask(unitTaskName1, testRate))
    testProc2 = TotalSim.CreateNewProcess(unitProcessName2, 0)
    testProc2.addTask(TotalSim.CreateNewTask(unitTaskName2, testRate))
    testProc3 = TotalSim.CreateNewProcess(unitProcessName3, 5)
    testProc3.addTask(TotalSim.CreateNewTask(unitTaskName3, testRate))

    # Create the spacecraft object
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"

    # Define initial conditions of the spacecraft
    scObject.hub.mHub = 750.0
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]
    scObject.hub.IHubPntBc_B = [[900.0, 0.0, 0.0], [0.0, 800.0, 0.0], [0.0, 0.0, 600.0]]
    scObject.hub.r_CN_NInit = [[-4020338.690396649], [7490566.741852513], [5248299.211589362]]
    scObject.hub.v_CN_NInit = [[-5199.77710904224], [-3436.681645356935], [1041.576797498721]]
    scObject.hub.sigma_BNInit = [[0.1], [0.2], [-0.3]]
    scObject.hub.omega_BN_BInit = [[0.001], [-0.01], [0.03]]

    # Constants for thruster creation
    g = 9.80665
    Isp = 226.7

    #  Create the thrusters
    thrusterSet = thrusterStateEffector.ThrusterStateEffector()
    thrusterSet.ModelTag = "ACSThrusterDynamics"

    #  Create thruster characteristic parameters (position, angle thrust, ISP, time of thrust) for thruster 1
    long_angle_deg = long_angle  # Parametrized angle of thrust
    lat_angle_deg = lat_angle
    long_angle_rad = long_angle_deg * math.pi / 180.0
    lat_angle_rad = lat_angle_deg * math.pi / 180.0
    thruster1 = thrusterStateEffector.THRSimConfig()
    thruster1.thrLoc_B = location  # Parametrized location for thruster
    thruster1.thrDir_B = [[math.cos(long_angle_rad) * math.cos(lat_angle_rad)],
                          [math.sin(long_angle_rad) * math.cos(lat_angle_rad)], [math.sin(lat_angle_rad)]]
    thruster1.MaxThrust = 10.0
    thruster1.steadyIsp = 226.7
    thruster1.MinOnTime = 0.006
    thruster1.cutoffFrequency = 5
    thruster1.MaxSwirlTorque = swirlTorque
    thrusterSet.addThruster(thruster1)

    loc1 = np.array([thruster1.thrLoc_B[0][0], thruster1.thrLoc_B[1][0], thruster1.thrLoc_B[2][0]])
    dir1 = np.array([thruster1.thrDir_B[0][0], thruster1.thrDir_B[1][0], thruster1.thrDir_B[2][0]])

    #  Create thruster characteristic parameters for thruster 2
    if thrustNumber == 2:
        thruster2 = thrusterStateEffector.THRSimConfig()
        thruster2.thrLoc_B = np.array([[1.], [0.0], [0.0]]).reshape([3, 1])
        thruster2.thrDir_B = np.array(
            [[math.cos(long_angle_rad + math.pi / 4.) * math.cos(lat_angle_rad - math.pi / 4.)],
             [math.sin(long_angle_rad + math.pi / 4.) * math.cos(lat_angle_rad - math.pi / 4.)],
             [math.sin(lat_angle_rad - math.pi / 4.)]]).reshape([3, 1])
        thruster2.MaxThrust = 20.0
        thruster2.steadyIsp = 226.7
        thruster2.MinOnTime = 0.006
        thruster2.cutoffFrequency = 2

        loc2 = np.array([thruster2.thrLoc_B[0][0], thruster2.thrLoc_B[1][0], thruster2.thrLoc_B[2][0]])
        dir2 = np.array([thruster2.thrDir_B[0][0], thruster2.thrDir_B[1][0], thruster2.thrDir_B[2][0]])

        if attachBody == "ON":
            # Set up the dcm and location
            dcm_BF = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])
            r_FB_B = [0, 0, 1]

            # Create the module
            pyModule = attachedBodyModule(dcm_BF, r_FB_B, True, 100)
            pyModule.ModelTag = "attachedBody"
            TotalSim.AddModelToTask(unitTaskName3, pyModule)

            # Attach messages
            pyModule.scInMsg.subscribeTo(scObject.scStateOutMsg)

            # Update the direction and location of the thruster
            dir2 = dcm_BF.dot(dir2)
            loc2 = dcm_BF.dot(loc2) + r_FB_B

            # Attach thruster
            thrusterSet.addThruster(thruster2, pyModule.bodyOutMsg)
        else:
            thrusterSet.addThruster(thruster2)

    # Set the initial conditions
    thrusterSet.kappaInit = messaging.DoubleVector([initialConditions] + [0.0] * (thrustNumber - 1))  # [-]

    # Attach thrusters and add the effector to the spacecraft
    scObject.addStateEffector(thrusterSet)

    # Save state
    dataRec = thrusterSet.thrusterOutMsgs[0].recorder(testRate)

    # Add both modules and the recorder to tasks
    TotalSim.AddModelToTask(unitTaskName1, scObject)
    TotalSim.AddModelToTask(unitTaskName2, thrusterSet)
    TotalSim.AddModelToTask(unitTaskName2, dataRec)

    #  Define the start of the thrust and its duration
    thrDurationTime = macros.sec2nano(2.0)

    # Log variables of interest
    thrusterSetLog = thrusterSet.logger(["forceOnBody_B", "torqueOnBodyPntB_B", "mDotTotal"])
    TotalSim.AddModelToTask(unitTaskName2, thrusterSetLog)

    #  Configure a single thruster firing, create a message for it
    ThrustMessage = messaging.THRArrayOnTimeCmdMsgPayload()
    if thrustNumber == 1:
        ThrustMessage.OnTimeRequest = [duration]
    if thrustNumber == 2:
        ThrustMessage.OnTimeRequest = [duration, 2.]
    thrCmdMsg = messaging.THRArrayOnTimeCmdMsg().write(ThrustMessage)
    thrusterSet.cmdsInMsg.subscribeTo(thrCmdMsg)

    # Initialize the simulation
    TotalSim.InitializeSimulation()

    # Close all plots
    plt.close("all")

    # Run the simulation
    TotalSim.ConfigureStopTime(TotalSim.TotalSim.CurrentNanos + int(thrDurationTime))
    TotalSim.ExecuteSimulation()

    # Plot the thrust factor if needed
    dataThrustFactor = dataRec.thrustFactor
    plt.figure(1)
    plt.plot(dataRec.times() * macros.NANO2SEC, dataThrustFactor)
    plt.xlabel('Time [s]')
    plt.ylabel('Thrust Factor')
    if show_plots:
        plt.show()

    # Gather the Force, Torque and Mass Rate results
    thrForce = simHelpers.addTimeColumn(thrusterSetLog.times(), thrusterSetLog.forceOnBody_B)
    thrTorque = simHelpers.addTimeColumn(thrusterSetLog.times(), thrusterSetLog.torqueOnBodyPntB_B)
    mDot = simHelpers.addTimeColumn(thrusterSetLog.times(), thrusterSetLog.mDotTotal)

    # Save the time vector
    timeSec = dataRec.times() * macros.NANO2SEC

    # Generate the truth data (force, torque and mass rate)
    expectedThrustData = np.zeros([3, np.shape(thrForce)[0]])
    expectedTorqueData = np.zeros([3, np.shape(thrTorque)[0]])
    expectedMDot = np.zeros([1, np.shape(mDot)[0]])
    for i in range(np.shape(thrForce)[0]):
        if thrustNumber == 1:
            # Compute the thrust force
            if duration == 0.:
                thrustFactor1 = initialConditions * np.exp(- thruster1.cutoffFrequency * timeSec[i])
                force1 = thrustFactor1 * thruster1.MaxThrust * dir1
                expectedThrustData[0:3, i] = force1
            else:
                thrustFactor1 = (1.0 + (initialConditions - 1.0) * np.exp(- thruster1.cutoffFrequency * timeSec[i]))
                force1 = thrustFactor1 * thruster1.MaxThrust * dir1
                expectedThrustData[0:3, i] = force1
            # Compute the torque
            expectedTorqueData[0:3, i] = np.cross(loc1, force1) + thrustFactor1 * swirlTorque * dir1
            # Compute the mass flow rate
            expectedMDot[0, i] = thruster1.MaxThrust * thrustFactor1 / (g * Isp)
        else:
            # Compute the thrust force
            if duration == 0.:
                thrustFactor1 = initialConditions * np.exp(- thruster1.cutoffFrequency * timeSec[i])
                thrustFactor2 = (1.0 - np.exp(- thruster2.cutoffFrequency * timeSec[i]))
                force1 = thrustFactor1 * thruster1.MaxThrust * dir1
                force2 = thrustFactor2 * thruster2.MaxThrust * dir2
                expectedThrustData[0:3, i] = force1 + force2
            else:
                thrustFactor1 = (1.0 + (initialConditions - 1.0) * np.exp(- thruster1.cutoffFrequency * timeSec[i]))
                thrustFactor2 = (1.0 - np.exp(- thruster2.cutoffFrequency * timeSec[i]))
                force1 = thrustFactor1 * thruster1.MaxThrust * dir1
                force2 = thrustFactor2 * thruster2.MaxThrust * dir2
                expectedThrustData[0:3, i] = force1 + force2
            # Compute the torque
            expectedTorqueData[0:3, i] = np.cross(loc1, force1) + thrustFactor1 * swirlTorque * dir1 + np.cross(loc2, force2)
            # Compute the mass flow rate
            expectedMDot[0, i] = (thruster1.MaxThrust * thrustFactor1 + thruster2.MaxThrust * thrustFactor2) / (g * Isp)

    # Modify expected values for comparison and define errorTolerance
    TruthForce = np.transpose(expectedThrustData)
    TruthTorque = np.transpose(expectedTorqueData)
    TruthMDot = np.transpose(expectedMDot)
    ErrTolerance = 1E-3

    # Compare Force values (exclude first element because of python process priority)
    thrForce = np.delete(thrForce, 0, axis=1)  # remove time column
    testFailCount, testMessages = unitTestSupport.compareArray(TruthForce[1:, :], thrForce[1:, :], ErrTolerance, "Force",
                                                               testFailCount, testMessages)

    # Compare Torque values (exclude first element because of python process priority)
    thrTorque = np.delete(thrTorque, 0, axis=1)  # remove time column
    testFailCount, testMessages = unitTestSupport.compareArray(TruthTorque[1:, :], thrTorque[1:, :], ErrTolerance, "Torque",
                                                               testFailCount, testMessages)

    # Compare mass flow rate values
    mDot = np.delete(mDot, 0, axis=1)
    ErrTolerance = 1E-6
    testFailCount, testMessages = unitTestSupport.compareArray(np.transpose(TruthMDot), np.transpose(mDot), ErrTolerance, "MDot",
                                                               testFailCount, testMessages)

    if testFailCount == 0:
        print("PASSED")
        testFixture.PassFail.append("PASSED")
    else:
        testFixture.PassFail.append("FAILED")
        print(testMessages)

    # return fail count and join into a single string all messages in the list
    # testMessage
    return [testFailCount, ''.join(testMessages)]


class attachedBodyModule(sysModel.SysModel):
    def __init__(self, dcm_BF, r_FB_B, modelActive=True, modelPriority=-1):
        super(attachedBodyModule, self).__init__()

        # Input spacecraft state structure message
        self.scInMsg = messaging.SCStatesMsgReader()
        self.scMsgBuffer = None

        # Output body state message
        self.bodyOutMsg = messaging.SCStatesMsg()

        # Save dcm and location
        self.dcm_BF = dcm_BF
        self.r_FB_B = r_FB_B

    def UpdateState(self, CurrentSimNanos):
        # Read input message
        self.scMsgBuffer = self.scInMsg()

        # Write output message
        self.writeOutputMsg(CurrentSimNanos)

    def writeOutputMsg(self, CurrentSimNanos):
        # Create output message buffer
        bodyOutMsgBuffer = messaging.SCStatesMsgPayload()

        # Grab the spacecraft hub states
        sigma_BN = self.scMsgBuffer.sigma_BN
        dcm_BN = rbk.MRP2C(sigma_BN)
        omega_BN_B = self.scMsgBuffer.omega_BN_B
        r_BN_N = self.scMsgBuffer.r_BN_N

        # Compute the attached body states relative to the hub
        dcm_FB = np.transpose(self.dcm_BF)
        sigma_FB = rbk.C2MRP(dcm_FB)
        sigma_FN = rbk.addMRP(np.array(sigma_BN), sigma_FB)
        omega_FB_F = dcm_FB.dot(omega_BN_B)
        r_FN_N = r_BN_N + np.transpose(dcm_BN).dot(np.array(self.r_FB_B))

        # Write the output message information
        bodyOutMsgBuffer.sigma_BN = sigma_FN
        bodyOutMsgBuffer.omega_BN_B = omega_FB_F
        bodyOutMsgBuffer.r_BN_N = r_FN_N
        self.bodyOutMsg.write(bodyOutMsgBuffer, CurrentSimNanos, self.moduleID)


if __name__ == "__main__":
    unitThrusters(ResultsStore(), False, 2, 0., 2.0, 30., 15., [[1.125], [0.5], [2.0]], 0.0, macros.sec2nano(0.01), "ON")
