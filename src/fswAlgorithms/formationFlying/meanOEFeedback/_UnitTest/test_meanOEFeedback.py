#
#  ISC License
#
#  Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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
#   Unit Test Script
#   Module Name:        meanOEFeedback
#   Author:             Hirotaka Kondo
#   Creation Date:      March 27, 2020
#

import numpy as np
import pytest
from Basilisk.architecture import bskLogging, messaging
from Basilisk.fswAlgorithms import meanOEFeedback  # import the module that is to be tested
# Import all of the modules that we are going to be called in this simulation
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros
from Basilisk.utilities import orbitalMotion
from Basilisk.utilities import unitTestSupport  # general support file with common unit test functions


# uncomment this line is this test is to be skipped in the global unit test run, adjust message as needed
# @pytest.mark.skipif(conditionstring)
# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail(conditionstring)
# provide a unique test method name, starting with test_

@pytest.mark.parametrize("useClassicElem", [True, False])
@pytest.mark.parametrize("accuracy", [1e-6])

def test_meanOEFeedback(show_plots, useClassicElem, accuracy):
    """Module Unit Test"""
    # each test method requires a single assert method to be called
    [testResults, testMessage] = meanOEFeedbackTestFunction(show_plots, useClassicElem, accuracy)
    assert testResults < 1, testMessage


def meanOEFeedbackTestFunction(show_plots, useClassicElem, accuracy):
    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty array to store test log messages
    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)
    # Create a sim meanOEFeedback as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()
    # Create test thread
    testProcessRate = macros.sec2nano(0.1)  # process rate
    testProc = unitTestSim.CreateNewProcess(unitProcessName)  # create new process
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))  # create new task
    # Construct algorithm and associated C++ container
    module = meanOEFeedback.meanOEFeedback()
    module.ModelTag = "meanOEFeedback"  # update python name of test meanOEFeedback
    module.targetDiffOeMean = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    module.mu = orbitalMotion.MU_EARTH * 1e9  # [m^3/s^2]
    module.req = orbitalMotion.REQ_EARTH * 1e3  # [m]
    module.J2 = orbitalMotion.J2_EARTH      # []
    module.K = [1e7, 0.0, 0.0, 0.0, 0.0, 0.0,
                      0.0, 1e7, 0.0, 0.0, 0.0, 0.0,
                      0.0, 0.0, 1e7, 0.0, 0.0, 0.0,
                      0.0, 0.0, 0.0, 1e7, 0.0, 0.0,
                      0.0, 0.0, 0.0, 0.0, 1e7, 0.0,
                      0.0, 0.0, 0.0, 0.0, 0.0, 1e7]
    if(useClassicElem):
        module.oeType = 0  # 0: classic
    else:
        module.oeType = 1  # 1: equinoctial
    # Add test meanOEFeedback to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, module)
    # Create input message and size it because the regular creator of that message
    # is not part of the test.
    #
    # Chief Navigation Message
    #
    oe = orbitalMotion.ClassicElements()
    oe.a = 20000e3  # [m]
    oe.e = 0.1
    oe.i = 0.2
    oe.Omega = 0.3
    oe.omega = 0.4
    oe.f = 0.5
    (r_BN_N, v_BN_N) = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH*1e9, oe)
    chiefNavStateOutData = messaging.NavTransMsgPayload()  # Create a structure for the input message
    chiefNavStateOutData.timeTag = 0
    chiefNavStateOutData.r_BN_N = r_BN_N
    chiefNavStateOutData.v_BN_N = v_BN_N
    chiefNavStateOutData.vehAccumDV = [0, 0, 0]
    chiefInMsg = messaging.NavTransMsg().write(chiefNavStateOutData)

    #
    # Deputy Navigation Message
    #
    oe2 = orbitalMotion.ClassicElements()
    oe2.a = (1 + 0.0006) * 7000e3  # [m]
    oe2.e = 0.2 + 0.0005
    oe2.i = 0.0 + 0.0004
    oe2.Omega = 0.0 + 0.0003
    oe2.omega = 0.0 + 0.0002
    oe2.f = 0.0001
    (r_BN_N2, v_BN_N2) = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH*1e9, oe2)
    deputyNavStateOutData = messaging.NavTransMsgPayload()  # Create a structure for the input message
    deputyNavStateOutData.timeTag = 0
    deputyNavStateOutData.r_BN_N = r_BN_N2
    deputyNavStateOutData.v_BN_N = v_BN_N2
    deputyNavStateOutData.vehAccumDV = [0, 0, 0]
    deputyInMsg = messaging.NavTransMsg().write(deputyNavStateOutData)

    # Setup logging on the test meanOEFeedback output message so that we get all the writes to it
    dataLog = module.forceOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, dataLog)

    # connect messages
    module.chiefTransInMsg.subscribeTo(chiefInMsg)
    module.deputyTransInMsg.subscribeTo(deputyInMsg)

    # Need to call the self-init and cross-init methods
    unitTestSim.InitializeSimulation()

    # Set the simulation time.
    # NOTE: the total simulation time may be longer than this value. The
    # simulation is stopped at the next logging event on or after the
    # simulation end time.
    unitTestSim.ConfigureStopTime(testProcessRate)  # seconds to stop simulation

    # Begin the simulation time run set above
    unitTestSim.ExecuteSimulation()

    # This pulls the actual data log from the simulation run.
    forceOutput = dataLog.forceRequestInertial

    # Gauss-equation force references include the Eq. (F.11) longitude correction (issue #1728).
    if useClassicElem:
        trueVector = [[-849.5461239045738,
                       1849.7764218655677,
                       136.08637189677057]]  # [N]
    else:
        # The equinoctial reference also includes the radial feedback correction (issue #1772).
        trueVector = [[-2585.4193418475206,
                       1788.0604337562727,
                       52.548030790741294]]  # [N]

    # compare the meanOEFeedback results to the truth values
    for i in range(0, len(trueVector)):
        # check a vector values
        if not unitTestSupport.isArrayEqual(forceOutput[i], trueVector[i], 3, accuracy):
            testFailCount += 1
            testMessages.append("FAILED: " + module.ModelTag + " Module failed "
                                + ".forceRequestInertial" + " unit test at t="
                                + str(dataLog.times()[i]*macros.NANO2SEC) + "sec\n")

    #   print out success message if no error were found
    if testFailCount == 0:
        print("PASSED: " + module.ModelTag)
        print("This test uses an accuracy value of " + str(accuracy))

    # each test method requires a single assert method to be called
    # this check below just makes sure no sub-test failures were found
    return [testFailCount, ''.join(testMessages)]


def _equinoctial_force(eccentricity, inclination, j2, chief_anomaly, deputy_anomaly, deputy_offset=0.0):
    """Run two controller updates from supplied elliptic Cartesian states.

    Anomalies and inclination are in radians; ``deputy_offset`` changes the
    deputy semimajor axis in meters. The output is inertial force in newtons.
    """
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("equatorialProcess")
    step = macros.sec2nano(0.1)  # [ns]
    process.addTask(simulation.CreateNewTask("equatorialTask", step))
    module = meanOEFeedback.meanOEFeedback()
    module.ModelTag = "equatorialFeedback"
    module.oeType = 1
    module.mu = orbitalMotion.MU_EARTH * 1e9  # [m^3/s^2]
    module.req = orbitalMotion.REQ_EARTH * 1e3  # [m]
    module.J2 = j2
    module.K = (1e7 * np.eye(6)).ravel().tolist()  # [N*m/s]; normalized-element gain
    module.targetDiffOeMean = [0.0] * 6
    simulation.AddModelToTask("equatorialTask", module)
    messages = []
    for anomaly, offset in [(chief_anomaly, 0.0), (deputy_anomaly, deputy_offset)]:
        elements = orbitalMotion.ClassicElements()
        elements.a = 8e6 + offset  # [m]
        elements.e = eccentricity
        elements.i = inclination
        elements.Omega = 0.0  # [rad]
        elements.omega = 0.4  # [rad]
        elements.f = anomaly
        payload = messaging.NavTransMsgPayload()
        payload.r_BN_N, payload.v_BN_N = orbitalMotion.elem2rv(module.mu, elements)
        messages.append(messaging.NavTransMsg().write(payload))
    module.chiefTransInMsg.subscribeTo(messages[0])
    module.deputyTransInMsg.subscribeTo(messages[1])
    recorder = module.forceOutMsg.recorder()
    simulation.AddModelToTask("equatorialTask", recorder)
    simulation.InitializeSimulation()
    simulation.ConfigureStopTime(step)
    simulation.ExecuteSimulation()
    return np.asarray(recorder.forceRequestInertial)


@pytest.fixture
def two_body_controller():
    """Connect both inputs to the same elliptic state with the J2 correction disabled."""
    module = meanOEFeedback.meanOEFeedback()
    module.oeType = 1
    module.mu = orbitalMotion.MU_EARTH * 1e9  # [m^3/s^2]
    module.req = orbitalMotion.REQ_EARTH * 1e3  # [m]
    module.J2 = 0.0  # [-]
    module.K = np.eye(6).ravel().tolist()  # [N*m/s]
    module.targetDiffOeMean = [0.0] * 6
    state = messaging.NavTransMsgPayload()
    state.r_BN_N = [7e6, 0.0, 0.0]  # [m]
    state.v_BN_N = [0.0, 7500.0, 1000.0]  # [m/s]
    nav_msg = messaging.NavTransMsg().write(state)
    module.chiefTransInMsg.subscribeTo(nav_msg)
    module.deputyTransInMsg.subscribeTo(nav_msg)
    module.SelfInit()
    return module


@pytest.mark.parametrize("oe_type", [2, 255])
def test_invalid_oe_type_at_reset(two_body_controller, oe_type):
    """Reject unsupported element types during initialization."""
    module = two_body_controller
    module.oeType = oe_type
    with pytest.raises(bskLogging.BasiliskError, match="oeType must be 0 or 1"):
        module.Reset(0)


@pytest.mark.parametrize("oe_type", [2, 255])
def test_invalid_oe_type_at_update(two_body_controller, oe_type):
    """Changing to an unsupported element type must leave the last force message untouched."""
    module = two_body_controller
    module.targetDiffOeMean = [0.0] * 5 + [0.01]  # [rad] Target mean longitude difference
    command = messaging.CmdForceInertialMsgReader()
    command.subscribeTo(module.forceOutMsg)
    module.Reset(0)
    previous_time = macros.sec2nano(0.5)  # [ns]
    module.UpdateState(previous_time)
    assert command.isWritten()
    assert command.timeWritten() == previous_time
    previous_force = np.array(command().forceRequestInertial)
    assert np.all(np.isfinite(previous_force))
    assert np.linalg.norm(previous_force) > 0.0  # [N]

    module.oeType = oe_type
    with pytest.raises(bskLogging.BasiliskError, match="oeType must be 0 or 1"):
        module.UpdateState(macros.sec2nano(1.0))  # [ns]
    assert command.isWritten()
    assert command.timeWritten() == previous_time
    np.testing.assert_array_equal(command().forceRequestInertial, previous_force)


@pytest.mark.parametrize("input_name", ["chiefTransInMsg", "deputyTransInMsg"])
def test_two_body_rejects_hyperbolic_orbit(two_body_controller, input_name):
    """Both orbits must remain elliptic even when the J2 correction is disabled."""
    module = two_body_controller
    state = messaging.NavTransMsgPayload()
    state.r_BN_N = [7e6, 0.0, 0.0]  # [m]
    state.v_BN_N = [0.0, 12000.0, 0.0]  # [m/s] above escape speed
    hyperbolic_msg = messaging.NavTransMsg().write(state)
    getattr(module, input_name).subscribeTo(hyperbolic_msg)
    module.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="invalid mean-element mapping"):
        module.UpdateState(0)


@pytest.mark.parametrize("longitude_error", [0.01, -0.01])  # [rad]
def test_equinoctial_circular_longitude_force(longitude_error):
    """Check the signed radial force for a deputy ahead of or behind the chief on a circular equatorial orbit."""
    radius = 7e6  # [m]
    mu = 3.986004418e14  # [m^3/s^2]
    speed = np.sqrt(mu / radius)
    gain = 1e7  # [N*m/s]

    # Put the chief on the inertial x axis so the negative case crosses the longitude wrap.
    chief = messaging.NavTransMsgPayload()
    chief.r_BN_N = [radius, 0.0, 0.0]  # [m]
    chief.v_BN_N = [0.0, speed, 0.0]  # [m/s]
    radial_N = np.array([np.cos(longitude_error), np.sin(longitude_error), 0.0])
    deputy = messaging.NavTransMsgPayload()
    deputy.r_BN_N = radius * radial_N
    deputy.v_BN_N = speed * np.array([-radial_N[1], radial_N[0], 0.0])
    chief_msg = messaging.NavTransMsg().write(chief)
    deputy_msg = messaging.NavTransMsg().write(deputy)

    module = meanOEFeedback.meanOEFeedback()
    module.oeType = 1
    module.mu = mu
    module.req = orbitalMotion.REQ_EARTH * 1e3  # [m]
    module.J2 = 0.0  # [-]
    module.K = np.diag([0.0] * 5 + [gain]).ravel().tolist()
    module.targetDiffOeMean = [0.0] * 6
    module.chiefTransInMsg.subscribeTo(chief_msg)
    module.deputyTransInMsg.subscribeTo(deputy_msg)
    module.SelfInit()
    module.Reset(0)
    module.UpdateState(0)

    # In the circular limit B[5][0] = -2a/h = -2/speed (issue #1772).
    expected_N = (2.0 * gain * longitude_error / speed) * radial_N
    actual_N = module.forceOutMsg.read().forceRequestInertial
    np.testing.assert_allclose(actual_N, expected_N, rtol=0.0, atol=1e-10)  # [N]


@pytest.mark.parametrize("semi_major_axis, eccentricity, inclination, anomaly", [
    (7e6, 0.0, 0.0, 0.01),
    (7e6, 1e-6, 0.3, 0.7),
    (8e6, 0.15, 0.7, 1.2),
    (12e6, 0.4, 1.8, 2.9),
])  # [m, -, rad, rad]
def test_equinoctial_control_matrix_finite_difference(semi_major_axis, eccentricity, inclination, anomaly):
    """Check the equinoctial control matrix against velocity perturbations at fixed position."""
    module = meanOEFeedback.meanOEFeedback()
    module.oeType = 1
    module.mu = orbitalMotion.MU_EARTH * 1e9  # [m^3/s^2]
    module.req = orbitalMotion.REQ_EARTH * 1e3  # [m]
    module.J2 = 0.0  # [-] Use two-body elements for the velocity derivatives.
    module.K = np.eye(6).ravel().tolist()  # [N*m/s]

    elements = orbitalMotion.ClassicElements()
    elements.a = semi_major_axis
    elements.e = eccentricity
    elements.i = inclination
    elements.Omega = 0.3  # [rad]
    elements.omega = 0.4  # [rad]
    elements.f = anomaly
    r_BN_N, v_BN_N = orbitalMotion.elem2rv(module.mu, elements)
    dcm_HN = orbitalMotion.hillFrameChecked(r_BN_N, v_BN_N)

    payload = messaging.NavTransMsgPayload()
    payload.r_BN_N, payload.v_BN_N = r_BN_N, v_BN_N
    nav_msg = messaging.NavTransMsg().write(payload)
    module.chiefTransInMsg.subscribeTo(nav_msg)
    module.deputyTransInMsg.subscribeTo(nav_msg)
    module.SelfInit()
    module.Reset(0)

    # Identical states give an error of -target. With unit gain, each unit
    # target makes the Hill-frame force equal to one row of the control matrix.
    actual = np.empty((6, 3))
    for row, target in enumerate(np.eye(6)):
        module.targetDiffOeMean = target.tolist()
        module.UpdateState(0)
        actual[row] = dcm_HN @ module.forceOutMsg.read().forceRequestInertial

    def normalized_elements(velocity_N):
        """Return the six elements with semimajor axis normalized by its unperturbed value."""
        classical = orbitalMotion.rv2elem(module.mu, r_BN_N, velocity_N)
        eq = orbitalMotion.EquinoctialElements()
        orbitalMotion.clElem2eqElemChecked(classical, eq)
        return np.array([eq.a / semi_major_axis, eq.P1, eq.P2, eq.Q1, eq.Q2, eq.l])

    # A normal perturbation on a circular orbit induces eccentricity (step / speed)**2.
    # Keep it above the 1e-12 circularity threshold in rv2elem so the periapsis is resolved.
    step = 0.02  # [m/s]
    expected = np.empty_like(actual)
    for column, axis_N in enumerate(dcm_HN):
        delta_v_N = step * axis_N
        difference = normalized_elements(v_BN_N + delta_v_N) - normalized_elements(v_BN_N - delta_v_N)
        difference[5] = np.arctan2(np.sin(difference[5]), np.cos(difference[5]))
        expected[:, column] = difference / (2.0 * step)

    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=2e-12)  # [s/m]


@pytest.mark.parametrize("eccentricity", [0.0, 0.1])
@pytest.mark.parametrize("inclination", [0.0, 1e-8])  # [rad]
@pytest.mark.parametrize("j2", [0.0, orbitalMotion.J2_EARTH])
def test_equinoctial_equatorial_identity(eccentricity, inclination, j2):
    """Identical equatorial states must command finite zero force in equinoctial mode."""
    force = _equinoctial_force(eccentricity, inclination, j2, 0.3, 0.3)
    assert np.all(np.isfinite(force))
    np.testing.assert_array_equal(force, np.zeros_like(force))


@pytest.mark.parametrize("inclination", [0.0, 1e-8, 0.7])  # [rad]
@pytest.mark.parametrize("anomaly", [0.3, -1e-9, np.pi - 1e-9])  # [rad]
def test_equinoctial_anomaly_revolutions(inclination, anomaly):
    """Equivalent chief/deputy states produce the same nonzero controller force."""
    force = _equinoctial_force(0.1, inclination, orbitalMotion.J2_EARTH, anomaly, anomaly + 0.0002, 100.0)
    wrapped = _equinoctial_force(0.1, inclination, orbitalMotion.J2_EARTH,
                                anomaly + 4.0 * np.pi, anomaly + 0.0002 - 6.0 * np.pi, 100.0)
    assert np.all(np.isfinite(force)) and np.all(np.isfinite(wrapped))
    assert np.linalg.norm(force) > 0.0
    np.testing.assert_allclose(wrapped, force, rtol=1e-8, atol=1e-8)  # [N] absolute tolerance


@pytest.mark.parametrize("j2", [-1e-3, np.nan, np.inf])
def test_equinoctial_invalid_j2(j2):
    """Accepting the zero-J2 identity must not admit invalid coefficients."""
    with pytest.raises(bskLogging.BasiliskError, match="J2 must be finite and nonnegative"):
        _equinoctial_force(0.1, 0.0, j2, 0.3, 0.3)


#
# This statement below ensures that the unitTestScript can be run as a
# stand-along python script
#
if __name__ == "__main__":
    test_meanOEFeedback(
        False,  # show_plots
        True,  # useClassicElem
        1e-6    # accuracy
    )


@pytest.mark.parametrize("inclination,message", [
    (np.arccos(1/np.sqrt(5)), "invalid mean-element mapping"),
    (np.pi-np.arccos(1/np.sqrt(5)), "invalid mean-element mapping"),
    (np.pi, "retrograde equator"),
])  # [rad]
def test_equinoctial_rejects_singular_domain(inclination, message):
    """An unsupported conversion must stop the controller instead of producing a NaN force."""
    with pytest.raises(bskLogging.BasiliskError, match=message):
        _equinoctial_force(0.1, inclination, orbitalMotion.J2_EARTH, 0.3, 0.3)
