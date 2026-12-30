#
#  ISC License
#
#  Copyright (c) 2021, Autonomous Vehicle Systems Lab, University of Colorado Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#
#

import numpy as np
import pytest
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import forceTorqueThrForceMapping
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import fswSetupThrusters
from Basilisk.utilities import macros
from Basilisk.utilities import unitTestSupport


def test_forceTorqueThrForceMapping1():
    r"""
    **Test Description**

    This pytest ensures that the forceTorqueThrForce module can compute a valid solution for cases where:
    1. There is a direction where no thrusters point - ensures matrix invertibility is handled

    """

    # Test 1 - No thrusters pointing in one direction, CoM offset
    rcsLocationData = [[-0.86360, -0.82550, 1.79070],
                            [-0.82550, -0.86360, 1.79070],
                            [0.82550, 0.86360, 1.79070],
                            [0.86360, 0.82550, 1.79070],
                            [-0.86360, -0.82550, -1.79070],
                            [-0.82550, -0.86360, -1.79070],
                            [0.82550, 0.86360, -1.79070],
                            [0.86360, 0.82550, -1.79070]]

    rcsDirectionData = [[1.0, 0.0, 0.0],
                             [0.0, 1.0, 0.0],
                             [0.0, -1.0, 0.0],
                             [-1.0, 0.0, 0.0],
                             [1.0, 0.0, 0.0],
                             [0.0, 1.0, 0.0],
                             [0.0, -1.0, 0.0],
                             [-1.0, 0.0, 0.0]]

    requested_torque = [0.4, 0.2, 0.4]

    requested_force = [0.9, 1.1, 0.]

    CoM_B = [0.1, 0.1, 0.1]

    [testResults, testMessage] = forceTorqueThrForceMappingTestFunction(rcsLocationData, rcsDirectionData,
                                                                        requested_torque, requested_force, CoM_B,
                                                                        True)

    assert testResults < 1, testMessage

def test_forceTorqueThrForceMapping2():
    r"""
    **Test Description**

    This pytest ensures that the forceTorqueThrForce module can compute a valid solution for the case
    where there is zero requested torque in a connected input message, but a requested non-zero force

    """

    # Test 1 - No thrusters pointing in one direction, CoM offset
    rcsLocationData = [[-0.86360, -0.82550, 1.79070],
                       [-0.82550, -0.86360, 1.79070],
                       [0.82550, 0.86360, 1.79070],
                       [0.86360, 0.82550, 1.79070],
                       [-0.86360, -0.82550, -1.79070],
                       [-0.82550, -0.86360, -1.79070],
                       [0.82550, 0.86360, -1.79070],
                       [0.86360, 0.82550, -1.79070]]

    rcsDirectionData = [[1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0]]

    requested_force = [0.9, 1.1, 0.]

    CoM_B = [0.1, 0.1, 0.1]

    requested_torque = [0.0, 0.0, 0.0]

    [testResults, testMessage] = forceTorqueThrForceMappingTestFunction(rcsLocationData, rcsDirectionData,
                                                                        requested_torque, requested_force, CoM_B,
                                                                        True)

    assert testResults < 1, testMessage

def test_forceTorqueThrForceMapping3():
    r"""
    **Test Description**

    This pytest ensures that the forceTorqueThrForce module can compute a valid solution for the case
    where there is no torque input message, but a requested non-zero force

    """

    # Test 1 - No thrusters pointing in one direction, CoM offset
    rcsLocationData = [[-0.86360, -0.82550, 1.79070],
                       [-0.82550, -0.86360, 1.79070],
                       [0.82550, 0.86360, 1.79070],
                       [0.86360, 0.82550, 1.79070],
                       [-0.86360, -0.82550, -1.79070],
                       [-0.82550, -0.86360, -1.79070],
                       [0.82550, 0.86360, -1.79070],
                       [0.86360, 0.82550, -1.79070]]

    rcsDirectionData = [[1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0]]

    requested_force = [0.9, 1.1, 0.]

    CoM_B = [0.1, 0.1, 0.1]

    requested_torque = [0.0, 0.0, 0.0]

    [testResults, testMessage] = forceTorqueThrForceMappingTestFunction(rcsLocationData, rcsDirectionData,
                                                                        requested_torque, requested_force, CoM_B,
                                                                        False)

    assert testResults < 1, testMessage


def test_forceTorqueThrForceMapping4():
    r"""
    **Test Description**

    This pytest ensures that the forceTorqueThrForce module can compute a valid solution for the case where
    Thrusters point in each direction

    """

    rcsLocationData = [[-1, -1, 1],
                        [-1, -1, 1],
                        [-1, -1, 1],
                        [1, 1, 1],
                        [1, 1, 1],
                        [1, 1, 1],
                        [1, 1, -1],
                        [1, 1, -1],
                        [1, 1, -1],
                        [-1, -1, -1],
                        [-1, -1, -1],
                        [-1, -1, -1]]

    rcsDirectionData = [[1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, 0.0, -1.0],
                        [0.0, 0.0, -1.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [-1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, 0.0, 1.0]]

    CoM_B = [0.1, 0.1, 0.1]
    requested_torque = [0.0, 0.0, 0.0]
    requested_force = [0.9, 1.1, 1.]

    [testResults, testMessage] = forceTorqueThrForceMappingTestFunction(rcsLocationData, rcsDirectionData,
                                                                        requested_torque, requested_force, CoM_B,
                                                                        True)
    assert testResults < 1, testMessage


@pytest.mark.parametrize("missingAxis", [0, 1, 2], ids=["X", "Y", "Z"])
@pytest.mark.parametrize("unavailableForce", [0.0, 1.0], ids=["zero", "nonzero"])  # [N]
def test_forceTorqueThrForceMappingMissingForceAxis(missingAxis, unavailableForce):
    """Ignore the unavailable force component while preserving the other forces and all torques.

    :param missingAxis: Index of the body axis along which no thruster can produce force.
    :param unavailableForce: Force requested along that axis in newtons.
    """
    # Cycle the columns so the original Z axis occupies the requested position.
    axes = np.roll([0, 1, 2], missingAxis-2)
    rcsLocationData = np.array([[-0.86360, -0.82550, 1.79070],
                                [-0.82550, -0.86360, 1.79070],
                                [0.82550, 0.86360, 1.79070],
                                [0.86360, 0.82550, 1.79070],
                                [-0.86360, -0.82550, -1.79070],
                                [-0.82550, -0.86360, -1.79070],
                                [0.82550, 0.86360, -1.79070],
                                [0.86360, 0.82550, -1.79070]])  # [m]
    rcsDirectionData = np.array([[1.0, 0.0, 0.0],
                                 [0.0, 1.0, 0.0],
                                 [0.0, -1.0, 0.0],
                                 [-1.0, 0.0, 0.0],
                                 [1.0, 0.0, 0.0],
                                 [0.0, 1.0, 0.0],
                                 [0.0, -1.0, 0.0],
                                 [-1.0, 0.0, 0.0]])  # [-]
    directions = rcsDirectionData[:, axes]
    np.testing.assert_array_equal(np.flatnonzero(~directions.any(axis=0)), [missingAxis])
    CoM_B = [0.1, 0.1, 0.1]  # [m]
    requestedTorque = [0.4, 0.2, -0.1]  # [N*m]
    expectedForce = np.array([0.3, -0.7, 0.0])[axes]  # [N]
    requestedForce = expectedForce.copy()
    requestedForce[missingAxis] = unavailableForce

    testResults, testMessage = forceTorqueThrForceMappingTestFunction(
        rcsLocationData[:, axes].tolist(), directions.tolist(), requestedTorque,
        requestedForce.tolist(), CoM_B, True, expected_force=expectedForce.tolist()
    )
    assert testResults < 1, testMessage


@pytest.mark.parametrize("requestedTorque", [[0.0, 0.0, 0.0], [0.4, -0.2, 0.1]], ids=["zero", "nonzero"])  # [N*m]
def test_forceTorqueThrForceMappingNoTorque(requestedTorque):
    """Preserve the force request when all thrust axes pass through the center of mass.

    :param requestedTorque: Body torque request in newton meters.
    """
    CoM_B = np.array([0.1, 0.1, 0.1])  # [m]
    distance = 1.0  # [m]
    rcsDirectionData = np.vstack([np.eye(3), -np.eye(3)])
    rcsLocationData = CoM_B - distance*rcsDirectionData
    requestedForce = [0.9, 1.1, 1.0]  # [N]

    testResults, testMessage = forceTorqueThrForceMappingTestFunction(
        rcsLocationData.tolist(), rcsDirectionData.tolist(), requestedTorque,
        requestedForce, CoM_B.tolist(), True, expected_torque=[0.0, 0.0, 0.0]
    )
    assert testResults < 1, testMessage


def test_forceTorqueThrForceMappingPlanar():
    """Keep Y torque and X and Z forces when alternate rows of the mapping matrix vanish."""
    # Opposing X jets above and below the center of mass can also turn the vehicle about Y.
    locations = [[-1, 0, 1], [1, 0, 1], [-1, 0, -1], [1, 0, -1], [0, 0, -1], [0, 0, 1]]  # [m]
    directions = [[1, 0, 0], [-1, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 0, 1], [0, 0, -1]]  # [-]
    requestedTorque = [0.4, -0.2, 0.1]  # [N*m]
    requestedForce = [0.3, 1.0, -0.7]  # [N]
    testResults, testMessage = forceTorqueThrForceMappingTestFunction(
        locations, directions, requestedTorque, requestedForce, [0.0, 0.0, 0.0], True,
        expected_torque=[0.0, -0.2, 0.0],  # [N*m]
        expected_force=[0.3, 0.0, -0.7],  # [N]
    )
    assert testResults < 1, testMessage


@pytest.mark.parametrize("height", [0.0, 1.0], ids=["force", "pureTorque"])  # [m]
def test_unbalanced_thruster_offset(height):
    """Check the full six-axis layouts in issue #1787, including force during a pure torque request."""
    axes = np.vstack((np.eye(3), np.eye(3)))
    arms = np.vstack((np.zeros((3, 3)), -np.eye(3)[[1, 2, 0]]))  # [m]
    locations = np.vstack((arms - axes, arms + axes, [-2.0, -height, 0.0]))  # [m]
    directions = np.vstack((axes, -axes, [1.0, 0.0, 0.0]))
    force = np.zeros(3)
    torque = np.zeros(3)
    if height == 0.0:
        force[0] = 1.0  # [N]
        # The two positive axial jets share the load. Each neutral pair carries the same bias.
        expected = np.full(13, 0.25)  # [N]
        expected[[0, 6, 12]] = [0.5, 0.0, 0.5]  # [N]
    else:
        torque[2] = 1.0  # [N*m]
        # The offset jets supply +1 N and the central jet cancels it with -1 N.
        expected = np.full(13, 0.5)  # [N]
        expected[[0, 6, 3, 9, 12]] = [0.0, 1.0, 2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0]  # [N]
    failures, message = forceTorqueThrForceMappingTestFunction(
        locations, directions, torque.tolist(), force.tolist(), np.zeros(3), True, expected_thrusters=expected)
    assert failures == 0, message


@pytest.mark.parametrize("request_x, expected", [
    (1.0, [0.5, 0.5]),
    (0.0, [0.0, 0.0]),
    (-1.0, [0.0, 0.0]),
])  # [N]
def test_one_way_thrusters(request_x, expected, capfd):
    """Keep positive commands on a one-way axis and report requests that require reverse thrust."""
    locations = np.array([[-1.0, 0.0, 0.0], [-2.0, 0.0, 0.0]])  # [m]
    directions = np.array([[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    failures, message = forceTorqueThrForceMappingTestFunction(
        locations, directions, np.zeros(3), [request_x, 0.0, 0.0], np.zeros(3), True,
        expected_thrusters=expected, expected_force=[sum(expected), 0.0, 0.0])
    assert failures == 0, message
    assert ("Commanding zero thrust" in capfd.readouterr().out) == (request_x < 0.0)


def test_balanced_nearly_parallel_pairs():
    """Retain the requested force when two balanced pairs have nearly parallel lines of action."""
    angles = np.array([np.pi / 6.0, np.pi / 6.0 + 0.0005])  # [rad]
    forward = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(2)))
    directions = np.vstack((forward, -forward))
    locations = -directions  # [m]
    request = forward.mean(axis=0)  # [N]
    expected = [0.5, 0.5, 0.0, 0.0]  # [N]
    failures, message = forceTorqueThrForceMappingTestFunction(
        locations, directions, np.zeros(3), request.tolist(), np.zeros(3), False, expected_thrusters=expected)
    assert failures == 0, message


def test_independent_one_way_axis():
    """A zero null-space component is safe on a jet whose thrust is already positive."""
    directions = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]])
    locations = -directions  # [m]
    request = [1.0, 0.5, 0.0]  # [N]
    expected = [1.0, 0.5, 0.0]  # [N]
    failures, message = forceTorqueThrForceMappingTestFunction(
        locations, directions, np.zeros(3), request, np.zeros(3), True, expected_thrusters=expected)
    assert failures == 0, message


def calculate_force_torque(thruster_forces, locations, directions, CoM_B):
    """Calculate the resulting force and torque from thruster forces"""
    total_force = np.zeros(3)
    total_torque = np.zeros(3)

    for i, force in enumerate(thruster_forces):
        # Force contribution
        force_vector = force * directions[i]
        total_force += force_vector

        # Torque contribution (r x F)
        r_rel_com = locations[i] - CoM_B
        torque_contribution = np.cross(r_rel_com, force_vector)
        total_torque += torque_contribution

    return total_torque, total_force


def forceTorqueThrForceMappingTestFunction(rcsLocation, rcsDirection, requested_torque, requested_force, CoM_B,
                                           torqueInMsgFlag, *, expected_torque=None, expected_force=None,
                                           expected_thrusters=None):
    """Check individual thruster commands, the resulting torque and force, and reset behavior.

    Expected torque and force default to the requests for fully achievable commands.
    """
    if expected_torque is None:
        expected_torque = requested_torque
    if expected_force is None:
        expected_force = requested_force
    testFailCount = 0
    testMessages = []
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProcessRate = macros.sec2nano(0.5)
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # setup module to be tested
    module = forceTorqueThrForceMapping.forceTorqueThrForceMapping()
    module.ModelTag = "forceTorqueThrForceMappingTag"
    unitTestSim.AddModelToTask(unitTaskName, module)

    # Configure blank module input messages
    cmdTorqueInMsgData = messaging.CmdTorqueBodyMsgPayload()
    cmdTorqueInMsgData.torqueRequestBody = requested_torque
    cmdTorqueInMsg = messaging.CmdTorqueBodyMsg().write(cmdTorqueInMsgData)

    cmdForceInMsgData = messaging.CmdForceBodyMsgPayload()
    cmdForceInMsgData.forceRequestBody = requested_force
    cmdForceInMsg = messaging.CmdForceBodyMsg().write(cmdForceInMsgData)

    numThrusters = len(rcsLocation)
    maxThrust = 3.0  # N
    MAX_EFF_CNT = messaging.MAX_EFF_CNT
    rcsLocationData = np.zeros((MAX_EFF_CNT, 3))
    rcsDirectionData = np.zeros((MAX_EFF_CNT, 3))

    rcsLocationData[0:len(rcsLocation)] = rcsLocation

    rcsDirectionData[0:len(rcsLocation)] = rcsDirection

    fswSetupThrusters.clearSetup()
    for i in range(numThrusters):
        fswSetupThrusters.create(rcsLocationData[i], rcsDirectionData[i], maxThrust)
    thrConfigInMsg = fswSetupThrusters.writeConfigMessage()

    vehConfigInMsgData = messaging.VehicleConfigMsgPayload()
    vehConfigInMsgData.CoM_B = CoM_B
    vehConfigInMsg = messaging.VehicleConfigMsg().write(vehConfigInMsgData)

    # subscribe input messages to module
    if torqueInMsgFlag:
        module.cmdTorqueInMsg.subscribeTo(cmdTorqueInMsg)
    module.cmdForceInMsg.subscribeTo(cmdForceInMsg)
    module.thrConfigInMsg.subscribeTo(thrConfigInMsg)
    module.vehConfigInMsg.subscribeTo(vehConfigInMsg)

    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(macros.sec2nano(0.5))
    unitTestSim.ExecuteSimulation()

    # Get actual thruster forces
    actual_thruster_forces = np.array(module.thrForceCmdOutMsg.read().thrForce[0:len(rcsLocation)])

    if expected_thrusters is None:
        # Balanced layouts must retain the original uniform offset, including when rows are missing.
        moment_arms = np.cross(np.asarray(rcsLocation) - CoM_B, rcsDirection)
        mapping = np.column_stack((moment_arms, rcsDirection)).T
        request = np.concatenate((requested_torque if torqueInMsgFlag else np.zeros(3), requested_force))
        reference = np.linalg.lstsq(mapping, request, rcond=None)[0]
        expected_thrusters = reference - reference.min()
    force_tolerance = 1e-10  # [N]
    np.testing.assert_allclose(actual_thruster_forces, expected_thrusters, rtol=0.0, atol=force_tolerance)
    assert np.all(actual_thruster_forces >= 0.0)

    actual_torque, actual_force = calculate_force_torque(
        actual_thruster_forces,
        np.array(rcsLocation),
        np.array(rcsDirection),
        np.array(CoM_B)
    )

    # Print detailed comparison
    print(f"Requested torque: {requested_torque}")
    print(f"Expected torque:  {expected_torque}")
    print(f"Actual torque:    {actual_torque}")
    print(f"Torque error:     {actual_torque - expected_torque}")
    print(f"Requested force:  {requested_force}")
    print(f"Expected force:   {expected_force}")
    print(f"Actual force:     {actual_force}")
    print(f"Force error:      {actual_force - expected_force}")
    print(f"Thruster forces:  {actual_thruster_forces}")

    # Validate thruster force constraints (0 <= force <= maxThrust)
    for i, force in enumerate(actual_thruster_forces):
        if force < -1e-10:
            testFailCount += 1
            testMessages.append(f"FAILED: Thruster {i} has negative force: {force}\n")
        elif force > maxThrust + 1e-10:
            testFailCount += 1
            testMessages.append(f"FAILED: Thruster {i} exceeds max thrust ({maxThrust} N): {force}\n")

    # Test force/torque accuracy using compareVector
    tolerance = 1e-10  # [N*m] torque and [N] force
    expected_torque_force = np.concatenate((expected_torque, expected_force))
    actual_torque_force = np.concatenate((actual_torque, actual_force))

    testFailCount, testMessages = unitTestSupport.compareVector(
        expected_torque_force, actual_torque_force, tolerance,
        "Force/Torque accuracy", testFailCount, testMessages)

    # First set a non-zero force/torque request
    cmdTorqueInMsgData.torqueRequestBody = [1.0, 0.5, 0.7]
    cmdTorqueInMsg = messaging.CmdTorqueBodyMsg().write(cmdTorqueInMsgData)
    module.cmdTorqueInMsg.subscribeTo(cmdTorqueInMsg)

    cmdForceInMsgData.forceRequestBody = [1.0, 0.5, 0.7]
    cmdForceInMsg = messaging.CmdForceBodyMsg().write(cmdForceInMsgData)
    module.cmdForceInMsg.subscribeTo(cmdForceInMsg)

    unitTestSim.InitializeSimulation()
    unitTestSim.ExecuteSimulation()

    # Now call Reset() and verify output is zeroed
    module.Reset(0)  # Pass 0 as currentSimNanos
    expectedForce = [0.] * messaging.MAX_EFF_CNT
    testFailCount, testMessages = unitTestSupport.compareVector(np.array(expectedForce),
                                                                np.array(module.thrForceCmdOutMsg.read().thrForce),
                                                                tolerance,
                                                                "Reset() zeroed thruster force",
                                                                testFailCount, testMessages)

    print(f"Accuracy used: {tolerance}")

    if testFailCount == 0:
        print("PASSED: " + module.ModelTag)
    else:
        print(testMessages)

    return [testFailCount, "".join(testMessages)]


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__]))
