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
from Basilisk.simulation import spacecraft, spinningBodyOneDOFStateEffector, thrusterDynamicEffector
from Basilisk.architecture import bskLogging, messaging
from Basilisk.architecture import sysModel
import matplotlib.pyplot as plt


def thrusterEffectorAllTests(show_plots):
    [testResults, testMessage] = test_unitThrusters(show_plots)


# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail(True)


@pytest.mark.parametrize("long_angle, lat_angle, location, rate", [
    (30., 15., [[1.125], [0.5], [2.0]], macros.sec2nano(0.01)),  # 1 thruster, thrust on
])
# provide a unique test method name, starting with test_
def test_unitThrusters(show_plots, long_angle, lat_angle, location, rate):
    r"""
    This unit test checks the functionality of attaching a dynamic thruster to a body other than the hub using the
    messaging system. Although the attached body is fixed with respect to the hub, the point where the thruster is
    attached now has an additional offset and a different orientation.

    The unit test sets up the thruster as normal, but then converts the direction and location to take into account the
    attached body for testing purposes. The thruster is set to fire for the first half of the simulation, and then turn
    off.

    As with the other tests, the expected forces and torques are compared with the values from the module to check that
    everything matches accordingly.
    """
    # each test method requires a single assert method to be called
    [testResults, testMessage] = unitThrusters(show_plots, long_angle, lat_angle, location, rate)
    assert testResults < 1, testMessage


# Run the test
def unitThrusters(show_plots, long_angle, lat_angle, location, rate):
    __tracebackhide__ = True

    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty list to store test log messages

    #  Create a simulation and set the rate
    TotalSim = SimulationBaseClass.SimBaseClass()
    testRate = int(rate)  # Parametrized rate of test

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
    thrusterSet = thrusterDynamicEffector.ThrusterDynamicEffector()
    thrusterSet.ModelTag = "ACSThrusterDynamics"

    #  Create thruster characteristic parameters (position, angle thrust, ISP, time of thrust) for thruster 1
    long_angle_deg = long_angle  # Parametrized angle of thrust
    lat_angle_deg = lat_angle
    long_angle_rad = long_angle_deg * math.pi / 180.0
    lat_angle_rad = lat_angle_deg * math.pi / 180.0
    thruster = thrusterDynamicEffector.THRSimConfig()
    thruster.thrLoc_B = location  # Parametrized location for thruster
    thruster.thrDir_B = [[math.cos(long_angle_rad) * math.cos(lat_angle_rad)],
                         [math.sin(long_angle_rad) * math.cos(lat_angle_rad)], [math.sin(lat_angle_rad)]]
    thruster.MaxThrust = 10.0
    thruster.steadyIsp = 226.7
    thruster.MinOnTime = 0.006
    thruster.cutoffFrequency = 5
    thruster.MaxSwirlTorque = 0.0

    # Set up the dcm and location
    dcm_BF = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])
    r_FB_B = [0, 0, 1]

    # Create the module
    pyModule = attachedBodyModule(dcm_BF, r_FB_B, True, 100)
    pyModule.ModelTag = "attachedBody"
    TotalSim.AddModelToTask(unitTaskName3, pyModule)

    # Attach messages
    pyModule.scInMsg.subscribeTo(scObject.scStateOutMsg)
    thrusterSet.addThruster(thruster, pyModule.bodyOutMsg)

    # Define the location and direction with respect to the platform
    loc = np.array([thruster.thrLoc_B[0][0], thruster.thrLoc_B[1][0], thruster.thrLoc_B[2][0]])
    dir = np.array([thruster.thrDir_B[0][0], thruster.thrDir_B[1][0], thruster.thrDir_B[2][0]])

    # Update the direction and location of the thruster to the hub
    dir = dcm_BF.dot(dir)
    loc = dcm_BF.dot(loc) + r_FB_B

    # Add the thrusters to the spacecraft
    scObject.addDynamicEffector(thrusterSet)

    # Save state
    dataRec = thrusterSet.thrusterOutMsgs[0].recorder(testRate)

    # Add both modules and the recorder to tasks
    TotalSim.AddModelToTask(unitTaskName1, scObject)
    TotalSim.AddModelToTask(unitTaskName2, thrusterSet)
    TotalSim.AddModelToTask(unitTaskName2, dataRec)

    #  Define the start of the thrust and its duration
    testDurationTime = 2.0

    # Log variables of interest
    thrusterSetLog = thrusterSet.logger(["forceExternal_B", "torqueExternalPntB_B"])
    TotalSim.AddModelToTask(unitTaskName2, thrusterSetLog)

    # Initialize the simulation
    TotalSim.InitializeSimulation()

    # Close all plots
    plt.close("all")

    #  Configure a single thruster firing, create a message for it
    ThrustMessage = messaging.THRArrayOnTimeCmdMsgPayload()
    thrDuration = testDurationTime / 2
    ThrustMessage.OnTimeRequest = [thrDuration]
    thrCmdMsg = messaging.THRArrayOnTimeCmdMsg().write(ThrustMessage)
    thrusterSet.cmdsInMsg.subscribeTo(thrCmdMsg)

    # Run the simulation
    TotalSim.ConfigureStopTime(macros.sec2nano(testDurationTime))
    TotalSim.ExecuteSimulation()

    # Gather the Force, Torque and Mass Rate results
    thrForce = simHelpers.addTimeColumn(thrusterSetLog.times(), thrusterSetLog.forceExternal_B)
    thrTorque = simHelpers.addTimeColumn(thrusterSetLog.times(), thrusterSetLog.torqueExternalPntB_B)

    # Generate the truth data (force, torque and mass rate)
    expectedThrustData = np.zeros([3, np.shape(thrForce)[0]])
    expectedTorqueData = np.zeros([3, np.shape(thrTorque)[0]])
    for i in range(np.shape(thrForce)[0]):
        # Compute the thrust force (zero at the first time step)
        if i < int(round(macros.sec2nano(thrDuration) / testRate)) + 1 and i != 0:
            thrustFactor = 1
        else:
            thrustFactor = 0
        force = thrustFactor * thruster.MaxThrust * dir
        expectedThrustData[0:3, i] = force
        # Compute the torque
        expectedTorqueData[0:3, i] = np.cross(loc, force)

    # Modify expected values for comparison and define errorTolerance
    TruthForce = np.transpose(expectedThrustData)
    TruthTorque = np.transpose(expectedTorqueData)
    ErrTolerance = 1E-3

    # Compare Force values
    thrForce = np.delete(thrForce, 0, axis=1)  # remove time column
    testFailCount, testMessages = unitTestSupport.compareArray(TruthForce, thrForce, ErrTolerance, "Force",
                                                               testFailCount, testMessages)

    # Compare Torque values
    thrTorque = np.delete(thrTorque, 0, axis=1)  # remove time column
    testFailCount, testMessages = unitTestSupport.compareArray(TruthTorque, thrTorque, ErrTolerance, "Torque",
                                                               testFailCount, testMessages)

    if testFailCount == 0:
        print("PASSED")
    else:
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


class _MovingMount(sysModel.SysModel):
    """Publish an independently known inertial trajectory before or after the spacecraft."""

    def __init__(self):
        super().__init__()
        self.ModelTag = "movingMount"
        self.output = messaging.SCStatesMsg()

    def UpdateState(self, current_time):
        """Translate along the stationary parent's X axis."""
        pose = messaging.SCStatesMsgPayload()
        speed = 10.0  # [m/s]
        pose.r_BN_N = [2.0 + speed * current_time * macros.NANO2SEC, 0, 0]  # [m]
        pose.v_BN_N = [speed, 0, 0]  # [m/s]
        self.output.write(pose, current_time)


def _mounted_thrusters(pose_message, include_hub=False, appendage=None):
    """Fix the hub at the inertial origin so the torque directly measures the sampled arm."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    sc.attRefInMsg.subscribeTo(messaging.AttRefMsg().write(messaging.AttRefMsgPayload()))
    sc.transRefInMsg.subscribeTo(messaging.TransRefMsg().write(messaging.TransRefMsgPayload()))
    thrusters = thrusterDynamicEffector.ThrusterDynamicEffector()
    for index in range(2 if include_hub else 1):
        nozzle = thrusterDynamicEffector.THRSimConfig()
        nozzle.thrLoc_B = [0, 0, 0]  # [m]
        nozzle.thrDir_B = [0, 1, 0] if index == 0 else [1, 0, 0]  # [-]
        nozzle.MaxThrust = 1.0  # [N]
        nozzle.steadyIsp = 220.0  # [s]
        if index == 0:
            thrusters.addThruster(nozzle, pose_message)
        else:
            thrusters.addThruster(nozzle)
    if appendage is None:
        sc.addDynamicEffector(thrusters)
    else:
        appendage.addDynamicEffector(thrusters)
        sc.addStateEffector(appendage)
    thrusters.bskLogger.setLogLevel(bskLogging.WARNING)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0] * (2 if include_hub else 1)  # [s]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    return sc, thrusters


@pytest.mark.parametrize("order", ["SPT", "STP", "PST", "PTS", "TSP", "TPS"])
@pytest.mark.parametrize("on_appendage", [False, True], ids=["hub", "appendage"])
def test_moving_mount_task_order(order, on_appendage, capfd):
    """Use the start pose for each interval for all orders of spacecraft, publisher and thrusters."""
    sim = SimulationBaseClass.SimBaseClass()
    step = macros.sec2nano(0.1)  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("dynamics", step))
    publisher = _MovingMount()
    appendage = None
    offset = 0.5 if on_appendage else 0.0  # [m] parent origin along hub X
    if on_appendage:
        appendage = spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector()
        appendage.mass = 1.0  # [kg]
        appendage.IPntSc_S = np.eye(3)  # [kg*m^2]
        appendage.sHat_S = [1, 0, 0]  # [-] transverse torque leaves the joint at rest
        appendage.dcm_S0B = np.eye(3)
        appendage.r_SB_B = [offset, 0, 0]  # [m]
        appendage.r_ScS_S = [0, 0, 0]  # [m]
    sc, thrusters = _mounted_thrusters(publisher.output, appendage=appendage)
    models = {"S": sc, "P": publisher, "T": thrusters}
    for priority, key in enumerate(reversed(order), start=1):
        sim.AddModelToTask("dynamics", models[key], priority)
    sim.InitializeSimulation()
    sim.TotalSim.SingleStepProcesses()
    for arm in (2, 3, 4, 5, 6):  # [m]
        sim.TotalSim.SingleStepProcesses()
        np.testing.assert_allclose(np.ravel(thrusters.torqueExternalPntB_B), [0, 0, arm - offset], atol=1e-13)  # [N*m]
    assert "no pose matching" not in capfd.readouterr().out


@pytest.mark.parametrize("publish_first", [True, False], ids=["before-spacecraft", "after-spacecraft"])
def test_external_nozzle_telemetry_at_pose_change(publish_first):
    """Report the matched pose immediately while retaining the loads applied during the completed step."""
    step = macros.sec2nano(0.1)  # [ns]
    message = messaging.SCStatesMsg()
    sc, thrusters = _mounted_thrusters(message)
    nozzle = thrusters.thrusterData[0]
    nozzle.MaxSwirlTorque = 0.4  # [N*m]
    nozzle.thrusterMagDisp = 0.25  # [-]
    nozzle.thrBlowDownCoeff.push_back(0.8)  # [N] 0.8 N nominal thrust gives 1 N after dispersion
    thrusters.fuelMass = 2.0  # [kg]
    thrusters.Reset(0)
    sc.Reset(0)
    thrusters.UpdateState(0)
    reader = thrusters.thrusterOutMsgs[0].addSubscriber()
    assert not reader.isWritten()

    previous_torque = np.zeros(3)  # [N*m]
    for i, arm in enumerate((2.0, 4.0, 6.0), start=1):  # [m]
        tick = i * step  # [ns]
        pose = messaging.SCStatesMsgPayload()
        pose.r_BN_N = [arm, 0, 0]  # [m]
        sign = 1.0 if i < 3 else -1.0  # [-] turn the nozzle over on the last step
        if sign < 0:
            pose.sigma_BN = [1, 0, 0]  # [-] half turn about X
        if publish_first:
            message.write(pose, tick)
        sc.UpdateState(tick)
        if not publish_first:
            message.write(pose, tick)
        thrusters.UpdateState(tick)
        assert reader.isWritten() and reader.timeWritten() == tick
        sample = reader()
        assert sample.thrustFactor == pytest.approx(1.0)
        assert sample.thrustForce == pytest.approx(1.0)  # [N]
        np.testing.assert_allclose(sample.thrustForce_B, [0, sign, 0], atol=1e-14)  # [N]
        torque = sign * np.array([0, 0.32, arm])  # [N*m] swirl scales with blowdown alone
        np.testing.assert_allclose(sample.thrustTorquePntB_B, torque, atol=1e-14)  # [N*m]
        np.testing.assert_allclose(np.ravel(thrusters.torqueExternalPntB_B), previous_torque, atol=1e-14)  # [N*m]
        previous_torque = torque


def test_first_external_nozzle_after_linking():
    """A dynamic set linked while empty must still track a subsequently added external nozzle."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    thrusters = thrusterDynamicEffector.ThrusterDynamicEffector()
    sc.addDynamicEffector(thrusters)
    sc.Reset(0)
    thrusters.Reset(0)
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [2, 0, 0]  # [m]
    nozzle = thrusterDynamicEffector.THRSimConfig()
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.thrDir_B = [0, 1, 0]  # [-]
    nozzle.MaxThrust = 1.0  # [N]
    nozzle.steadyIsp = 220.0  # [s]
    thrusters.addThruster(nozzle, messaging.SCStatesMsg().write(pose))
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0]  # [s]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    thrusters.UpdateState(0)
    sc.UpdateState(macros.sec2nano(0.1))  # [s]
    assert sc.scStateOutMsg.read().omega_BN_B[2] == pytest.approx(0.2)  # [rad/s]


def test_reset_invalidates_external_nozzle_output():
    """Keep the subscriber connected while awaiting a matching pose after a new spacecraft reset."""
    step = macros.sec2nano(0.1)  # [ns]
    message = messaging.SCStatesMsg()
    pose = messaging.SCStatesMsgPayload()
    message.write(pose, 0)
    sc, thrusters = _mounted_thrusters(message)
    reader = thrusters.thrusterOutMsgs[0].addSubscriber()
    sc.Reset(0)
    thrusters.UpdateState(0)
    message.write(pose, step)
    sc.UpdateState(step)
    thrusters.UpdateState(step)
    assert reader.isWritten() and reader().thrustForce > 0.0  # [N]

    thrusters.Reset(0)
    sc.Reset(0)
    thrusters.UpdateState(0)
    assert not reader.isWritten()
    assert reader.timeWritten() == 0  # [ns]
    assert reader().thrustForce == 0.0  # [N]
    sc.UpdateState(step)
    thrusters.UpdateState(step)
    assert reader.isWritten() and reader.timeWritten() == step


def test_missing_mount_and_recovery(capfd):
    """Gate the external nozzle alone and retain a matched transform across a missed sample."""
    step = macros.sec2nano(0.1)  # [ns]
    message = messaging.SCStatesMsg()
    sc, thrusters = _mounted_thrusters(message, include_hub=True)
    sc.Reset(0)
    thrusters.UpdateState(0)
    external = thrusters.thrusterOutMsgs[0].addSubscriber()
    assert not external.isWritten()
    flow = 1.0 / (9.80665 * 220.0)  # [kg/s] 1 N, g0 [m/s^2], Isp [s]
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [2, 0, 0]  # [m]
    message.write(pose, 2 * step)
    for tick in (step, 2 * step):
        sc.UpdateState(tick)
        thrusters.computeStateContribution(tick * macros.NANO2SEC)
        np.testing.assert_allclose(np.ravel(thrusters.forceExternal_B), [1, 0, 0], atol=1e-14)  # [N]
        if tick == step:
            assert thrusters.mDotTotal == pytest.approx(flow)
            thrusters.UpdateState(tick)
            assert not external.isWritten()
    assert capfd.readouterr().out.count("Loads and flow are disabled") == 1
    sc.UpdateState(3 * step)
    thrusters.UpdateState(3 * step)
    assert external.isWritten()
    assert external().thrustTorquePntB_B[2] == pytest.approx(2.0)  # [N*m]
    thrusters.computeStateContribution(3 * step * macros.NANO2SEC)
    assert thrusters.mDotTotal == pytest.approx(2 * flow)
    pose.r_BN_N = [8, 0, 0]  # [m]
    message.write(pose, 3 * step + step // 2)  # [ns] no matching parent tick
    sc.UpdateState(4 * step)
    sc.UpdateState(5 * step)
    assert np.ravel(thrusters.torqueExternalPntB_B)[2] == pytest.approx(2.0)  # [N*m]
    assert capfd.readouterr().out.count("Holding the last relative pose") == 1
    message.write(pose, 5 * step)
    sc.UpdateState(6 * step)
    assert np.ravel(thrusters.torqueExternalPntB_B)[2] == pytest.approx(8.0)  # [N*m]


if __name__ == "__main__":
    unitThrusters(False, 30., 15., [[1.125], [0.5], [2.0]], macros.sec2nano(0.01))
