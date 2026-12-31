
# ISC License
#
# Copyright (c) 2016-2018, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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


import numpy as np
import pytest
from Basilisk.architecture import bskLogging, messaging
from Basilisk.fswAlgorithms import pixelLineBiasUKF  # import the module that is to be tested
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import SimulationBaseClass, macros, orbitalMotion

import pixelLineBias_test_utilities as FilterPlots


def addTimeColumn(time, data):
    return np.transpose(np.vstack([[time], np.transpose(data)]))

def rk4(f, t, x0):
    x = np.zeros([len(t),len(x0)+1])
    h = (t[len(t)-1] - t[0])/len(t)
    x[0,0] = t[0]
    x[0,1:] = x0
    for i in range(len(t)-1):
        h = t[i+1] - t[i]
        x[i,0] = t[i]
        k1 = h * f(t[i], x[i,1:])
        k2 = h * f(t[i] + 0.5 * h, x[i,1:] + 0.5 * k1)
        k3 = h * f(t[i] + 0.5 * h, x[i,1:] + 0.5 * k2)
        k4 = h * f(t[i] + h, x[i,1:] + k3)
        x[i+1,1:] = x[i,1:] + (k1 + 2.*k2 + 2.*k3 + k4) / 6.
        x[i+1,0] = t[i+1]
    return x

def twoBodyGrav(t, x, mu=orbitalMotion.MU_MARS * 1e9):  # [m^3/s^2]
    dxdt = np.zeros(np.shape(x))
    dxdt[0:3] = x[3:6]
    dxdt[3:6] = -mu/np.linalg.norm(x[0:3])**3.*x[0:3]
    return dxdt


def setupFilterData(filterObject):

    filterObject.planetIdInit = 2
    filterObject.alpha = 0.02
    filterObject.beta = 2.0
    filterObject.kappa = 0.0
    filterObject.gamma = 0.9

    mu = orbitalMotion.MU_MARS * 1e9  # [m^3/s^2]
    elementsInit = orbitalMotion.ClassicElements()
    elementsInit.a = 8000*1E3 #m
    elementsInit.e = 0.2
    elementsInit.i = 10.0 * macros.D2R  # [rad]
    elementsInit.Omega = 0.001
    elementsInit.omega = 0.01
    elementsInit.f = 0.1
    r, v = orbitalMotion.elem2rv(mu, elementsInit)
    bias = [1,1,-2]

    filterObject.stateInit = r.tolist() + v.tolist() + bias
    filterObject.covarInit = [1000.*1E6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0, 1000.*1E6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 1000.*1E6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 5*1E6, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 5*1E6, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 5*1E6, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 3.0,]

    qNoiseIn = np.identity(9)
    qNoiseIn[0:3, 0:3] = qNoiseIn[0:3, 0:3]*0.00001*0.00001*1E-6
    qNoiseIn[3:6, 3:6] = qNoiseIn[3:6, 3:6]*0.0001*0.0001*1E-6
    qNoiseIn[6:9, 6:9] = qNoiseIn[3:6, 3:6]*0.0001*0.0001
    filterObject.qNoise = qNoiseIn.reshape(9*9).tolist()

# uncomment this line is this test is to be skipped in the global unit test run, adjust message as needed
# @pytest.mark.skipif(conditionstring)
# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail() # need to update how the RW states are defined
# provide a unique test method name, starting with test_

def test_methods_kf(show_plots):
    """Module Unit Test"""
    [testResults, testMessage] = relOD_method_test(show_plots)
    assert testResults < 1, testMessage
def test_propagation_kf(show_plots):
    """Module Unit Test"""
    [testResults, testMessage] = StatePropRelOD(show_plots, 10.0)
    assert testResults < 1, testMessage


def relOD_method_test(show_plots):
    # The __tracebackhide__ setting influences pytest showing of tracebacks:
    # the mrp_steering_tracking() function will not be shown unless the
    # --fulltrace command line option is specified.
    __tracebackhide__ = True

    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty list to store test log messages

    state = [250, 32000, 1000, 5, 3, 2, 1, 1, 1]
    covar = 10* np.eye(len(state))
    dt = 10
    # Measurement Model Test
    data = pixelLineBiasUKF.PixelLineBiasUKFConfig()
    msg = messaging.OpNavCirclesMsgPayload()
    msg.circlesCenters = [100, 200]
    msg.circlesRadii = [100]
    msg.planetIds = [2]
    data.circlesInBuffer = msg
    data.planetId = 2
    data.countHalfSPs = len(state)
    data.numStates = len(state)

    # Dynamics Model Test
    data.planetId = 2

    stateIn = pixelLineBiasUKF.new_doubleArray(len(state))
    for i in range(len(state)):
        pixelLineBiasUKF.doubleArray_setitem(stateIn, i, state[i])

    pixelLineBiasUKF.relODStateProp(data, stateIn, dt)

    propedState = []
    for i in range(len(state)):
        propedState.append(pixelLineBiasUKF.doubleArray_getitem(stateIn, i))
    expected = rk4(twoBodyGrav, [0, dt], np.array(state)*1E3)
    expected[:,1:]*=1E-3
    if np.linalg.norm((np.array(propedState) - expected[-1,1:])/(expected[-1,1:])) > 1.0E-15:
        testFailCount += 1
        testMessages.append("State Prop Failure")

    # Set up a measurement test
    data = pixelLineBiasUKF.PixelLineBiasUKFConfig()
    # Set up a circle input message
    msg = messaging.OpNavCirclesMsgPayload()
    msg.circlesCenters = [100, 200]
    msg.circlesRadii = [100]
    msg.planetIds = [2]
    data.circlesInBuffer = msg
    data.planetId = 2
    data.countHalfSPs = len(state)
    data.numStates = len(state)

    # Set up attitud message
    att = messaging.NavAttMsgPayload()
    att.sigma_BN = [0, 0.2,-0.1]
    att.omega_BN_B = [0.,0.,0.]
    data.attInfo = att

    # Set up a camera message
    cam = messaging.CameraConfigMsgPayload()
    cam.sigma_CB = [-0.2, 0., 0.3]
    cam.fieldOfView = 2.0 * np.arctan(10*1e-3 / 2.0 / (1.*1e-3) )  # 2*arctan(s/2 / f)
    cam.resolution = [512, 512]
    data.cameraSpecs = cam

    # Populate sigma points
    SP = np.zeros([len(state), 2*len(state) +1])
    for i in range(2*len(state) + 1):
        if i ==0:
            SP[:, i] = np.array(state)
        if i < len(state) + 1 and i>0:
            SP[:,i] = np.array(state) + covar[:,i-1]
        if i > len(state):
            SP[:,i] = np.array(state) - covar[:,i-(len(state)+1)]

    data.SP = np.transpose(SP).flatten().tolist()
    data.state = state
    pixelLineBiasUKF.pixelLineBiasUKFMeasModel(data)

    yMeasOut = data.yMeas
    expectedMeas = np.zeros([6, 2*len(state)+1])

    dcm_CB = rbk.MRP2C(cam.sigma_CB)
    dcm_BN = rbk.MRP2C(att.sigma_BN)
    dcm_CN = np.dot(dcm_CB, dcm_BN)

    pX = 2. * np.tan(cam.fieldOfView * cam.resolution[0] / cam.resolution[1] / 2.0)
    pY = 2. * np.tan(cam.fieldOfView / 2.0)
    X = pX / cam.resolution[0]
    Y = pY / cam.resolution[1]
    planetRad = 3396.19
    obs = np.array([msg.circlesCenters[0], msg.circlesCenters[1], msg.circlesRadii[0], 0, 0, 0])
    for i in range(2*len(state)+1):
        r_C = np.dot(dcm_CN, SP[0:3,i])
        rNorm = np.linalg.norm(SP[0:3,i])
        r_C = -1./r_C[2]*r_C

        centerX = r_C[0] / X
        centerY = r_C[1] / Y
        centerX += cam.resolution[0]/2 - 0.5
        centerY += cam.resolution[1] / 2 - 0.5

        rad = 1.0/X*np.tan(np.arcsin(planetRad/rNorm))

        if i == 0:
            obs[3:5] = np.array(msg.circlesCenters[0:2]) - obs[0:2]
            obs[5] = rad - obs[2]
        for j in range(3):
            obs[3+j] = round(obs[3+j])
        expectedMeas[0,i] = centerX - SP[6, i]
        expectedMeas[1,i] = centerY - SP[7, i]
        expectedMeas[2, i] = rad - SP[8, i]
        expectedMeas[3:, i] = SP[6:, i]

    yMeasTest = np.zeros([6, 2*len(state)+1])
    for i in range(2*len(state)+1):
        yMeasTest[:,i] = yMeasOut[i*6:i*6+6]
    if np.linalg.norm((yMeasTest - expectedMeas))/np.linalg.norm(expectedMeas[:,0]) > 1.0E-15:
        testFailCount += 1
        testMessages.append("State Prop Failure")

    if testFailCount == 0:
        print("PASSED: ")
    else:
        print(testMessages)

    return [testFailCount, ''.join(testMessages)]



def StatePropRelOD(show_plots, dt):
    # The __tracebackhide__ setting influences pytest showing of tracebacks:
    # the mrp_steering_tracking() function will not be shown unless the
    # --fulltrace command line option is specified.
    __tracebackhide__ = True

    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty list to store test log messages

    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)

    #   Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    state = [250, 32000, 1000, 5, 3, 2, 1, 1, 1]
    testProcessRate = macros.sec2nano(dt)  # update process rate update time
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # Construct algorithm and associated C++ container
    module = pixelLineBiasUKF.pixelLineBiasUKF()
    module.ModelTag = "relodSuKF"

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, module)
    setupFilterData(module)

    # Create the input messages.
    inputCamera = messaging.CameraConfigMsgPayload()
    inputAtt = messaging.NavAttMsgPayload()

    # Set camera
    inputCamera.fieldOfView = 2.0 * np.arctan(10*1e-3 / 2.0 / 0.01)  # 2*arctan(s/2 / f)
    inputCamera.resolution = [512, 512]
    inputCamera.sigma_CB = [1., 0.3, 0.1]
    camInMsg = messaging.CameraConfigMsg().write(inputCamera)
    module.cameraConfigInMsg.subscribeTo(camInMsg)

    # Set attitude
    inputAtt.sigma_BN = [0.6, 1., 0.1]
    attInMsg = messaging.NavAttMsg().write(inputAtt)
    module.attInMsg.subscribeTo(attInMsg)

    circlesInMsg = messaging.OpNavCirclesMsg()
    module.circlesInMsg.subscribeTo(circlesInMsg)

    dataLog = module.filtDataOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, dataLog)

    timeSim = 60
    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(macros.min2nano(timeSim))
    unitTestSim.ExecuteSimulation()

    time = np.linspace(0, timeSim*60, (int) (timeSim*60/dt+1))
    dydt = np.zeros(len(module.stateInit))
    energy = np.zeros(len(time))
    expected=np.zeros([len(time), len(module.stateInit)+1])
    expected[0,1:] = module.stateInit
    mu = orbitalMotion.MU_MARS * 1e9  # [m^3/s^2]
    energy[0] = -mu/(2*orbitalMotion.rv2elem(mu, expected[0,1:4], expected[0,4:7]).a)
    expected = rk4(twoBodyGrav, time, module.stateInit)
    for i in range(1, len(time)):
        energy[i] = - mu / (2 * orbitalMotion.rv2elem(mu, expected[i, 1:4], expected[i, 4:7]).a)

    stateLog = addTimeColumn(dataLog.times(), dataLog.state)
    covarLog = addTimeColumn(dataLog.times(), dataLog.covar)

    diff = np.copy(stateLog)
    diff[:,1:]-=expected[:,1:]
    FilterPlots.plot_TwoOrbits(expected[:,0:4], stateLog[:,0:4])
    FilterPlots.EnergyPlot(time, energy, 'Prop', show_plots)
    FilterPlots.StateCovarPlot(stateLog, covarLog, 'Prop', show_plots)
    FilterPlots.StatePlot(diff, 'Prop', show_plots)

    if (np.linalg.norm(diff[-1,1:]/expected[-1,1:]) > 1.0E-10):
        testFailCount += 1
        testMessages.append("State propagation failure")

    if (energy[0] - energy[-1])/energy[0] > 1.0E-10:
        testFailCount += 1
        testMessages.append("State propagation failure")

    # print out success message if no error were found
    if testFailCount == 0:
        print("PASSED: " + module.ModelTag + " state propagation")
    else:
        print(testMessages)

    # return fail count and join into a single string all messages in the list
    # testMessage
    return [testFailCount, ''.join(testMessages)]


if __name__ == "__main__":
    # relOD_method_test(True)
    StatePropRelOD(True, 1.0)


@pytest.mark.parametrize("reset_time", [0.0, 5.0])  # [s]
@pytest.mark.parametrize("measurement_delay", [0.0, 0.5])  # [s]
def test_update_residual_storage_and_time_tags(reset_time, measurement_delay):
    """Preserve adjacent fields and publish all residuals and the propagated state epoch.

    Exercise a valid circle, a subsequent update without a measurement, and a
    repeated reset. Delayed measurements must still produce navigation and
    filter outputs tagged with the final propagation time.
    """
    module = pixelLineBiasUKF.pixelLineBiasUKF()
    setupFilterData(module)
    module.maxTimeJump = 10.0  # [s]

    camera = messaging.CameraConfigMsgPayload()
    camera.fieldOfView = 2.0*np.arctan(0.5)  # [rad]
    camera.resolution = [512, 512]  # [pixel]
    camera.sigma_CB = [1.0, 0.3, 0.1]  # [-]
    attitude = messaging.NavAttMsgPayload()
    attitude.sigma_BN = [0.6, 1.0, 0.1]  # [-]
    circles = messaging.OpNavCirclesMsgPayload()
    circles.planetIds = [2]
    circles.circlesCenters = [256.0, 256.0]  # [pixel]
    circles.circlesRadii = [50.0]  # [pixel]
    circles.uncertainty = np.eye(3).reshape(9).tolist()  # [pixel^2]
    circles.timeTag = macros.sec2nano(123.0)  # [ns] Sentinel following maxTimeJump.

    measurement_time = reset_time + 1.0  # [s]
    update_time = measurement_time + measurement_delay
    camera_msg = messaging.CameraConfigMsg().write(camera)
    attitude_msg = messaging.NavAttMsg().write(attitude, macros.sec2nano(measurement_time))
    circles_msg = messaging.OpNavCirclesMsg()
    module.cameraConfigInMsg.subscribeTo(camera_msg)
    module.attInMsg.subscribeTo(attitude_msg)
    module.circlesInMsg.subscribeTo(circles_msg)
    module.SelfInit()

    for _ in range(2):
        module.Reset(macros.sec2nano(reset_time))
        circles.valid = 1
        circles_msg.write(circles, macros.sec2nano(measurement_time))
        module.UpdateState(macros.sec2nano(update_time))

        residuals = np.asarray(module.filtDataOutMsg.read().postFitRes)
        assert np.all(np.isfinite(residuals))
        assert np.all(np.abs(residuals[3:]) > 1.0)  # [pixel] Exercise all overflow slots.
        assert module.maxTimeJump == 10.0  # [s]
        assert module.circlesInBuffer.timeTag == circles.timeTag
        np.testing.assert_array_equal(module.postFits, residuals)
        assert module.timeTagOut == pytest.approx(update_time)
        assert module.navStateOutMsg.read().timeTag == pytest.approx(update_time)
        assert module.filtDataOutMsg.read().timeTag == pytest.approx(update_time)

        circles.valid = 0
        circles_msg.write(circles)
        next_time = update_time + 1.0  # [s]
        module.UpdateState(macros.sec2nano(next_time))
        np.testing.assert_array_equal(module.postFits, np.zeros(6))
        np.testing.assert_array_equal(module.filtDataOutMsg.read().postFitRes, np.zeros(6))
        assert module.maxTimeJump == 10.0  # [s]
        assert module.timeTagOut == pytest.approx(next_time)
        assert module.navStateOutMsg.read().timeTag == pytest.approx(next_time)
        assert module.filtDataOutMsg.read().timeTag == pytest.approx(next_time)


@pytest.mark.parametrize("planet_id", [0, -1, 4])
def test_state_propagation_rejects_unknown_planet(planet_id):
    """Reject unsupported gravity models before modifying the propagated state."""
    data = pixelLineBiasUKF.PixelLineBiasUKFConfig()
    logger = bskLogging.BSKLogger()
    data.bskLogger = logger
    data.planetId = planet_id
    state = pixelLineBiasUKF.new_doubleArray(9)
    try:
        for index in range(9):
            pixelLineBiasUKF.doubleArray_setitem(state, index, 0.0)
        pixelLineBiasUKF.doubleArray_setitem(state, 0, 7000.0)  # [km]
        with pytest.raises(bskLogging.BasiliskError, match="pixelLineBiasUKF: planetId"):
            pixelLineBiasUKF.relODStateProp(data, state, 1.0)  # [s]
        assert pixelLineBiasUKF.doubleArray_getitem(state, 0) == 7000.0  # [km]
        assert all(pixelLineBiasUKF.doubleArray_getitem(state, index) == 0.0 for index in range(1, 9))
    finally:
        pixelLineBiasUKF.delete_doubleArray(state)


@pytest.mark.parametrize("planet_id", [0, -1, 4, 1.5, float("nan"), float("inf")])
def test_measurement_rejects_unknown_planet(planet_id):
    """Reject invalid circle identifiers before using a planet radius."""
    data = pixelLineBiasUKF.PixelLineBiasUKFConfig()
    logger = bskLogging.BSKLogger()
    data.bskLogger = logger
    camera = messaging.CameraConfigMsgPayload()
    camera.fieldOfView = 0.5  # [rad]
    camera.resolution = [512, 512]  # [pixel]
    data.cameraSpecs = camera
    circles = messaging.OpNavCirclesMsgPayload()
    circles.planetIds = [planet_id]
    data.circlesInBuffer = circles
    with pytest.raises(bskLogging.BasiliskError, match="pixelLineBiasUKF: unsupported circle planet ID"):
        pixelLineBiasUKF.pixelLineBiasUKFMeasModel(data)


@pytest.mark.parametrize("planet_id", [0, -1, 4, 1.5, float("nan"), float("inf"), -float("inf"), 1e30, -1e30])
def test_update_rejects_unknown_planet_before_propagation(planet_id):
    """Reject invalid message IDs before conversion, caching, or filter propagation."""
    module = pixelLineBiasUKF.pixelLineBiasUKF()
    setupFilterData(module)
    update_time = macros.sec2nano(1.0)  # [ns]

    camera = messaging.CameraConfigMsgPayload()
    camera.fieldOfView = 0.5  # [rad]
    camera.resolution = [512, 512]  # [pixel]
    camera_msg = messaging.CameraConfigMsg().write(camera)
    attitude_msg = messaging.NavAttMsg().write(messaging.NavAttMsgPayload(), update_time)
    circles = messaging.OpNavCirclesMsgPayload()
    circles.valid = 1
    circles.planetIds = [planet_id]
    circles_msg = messaging.OpNavCirclesMsg().write(circles, update_time)
    module.cameraConfigInMsg.subscribeTo(camera_msg)
    module.attInMsg.subscribeTo(attitude_msg)
    module.circlesInMsg.subscribeTo(circles_msg)
    module.SelfInit()
    module.Reset(0)  # [ns]

    state_before = list(module.state)
    covar_before = list(module.covar)
    s_bar_before = list(module.sBar)
    planet_before = module.planetId
    cached_planet_before = module.circlesInBuffer.planetIds[0]
    time_before = module.timeTag
    dt_before = module.dt
    with pytest.raises(bskLogging.BasiliskError, match="pixelLineBiasUKF: unsupported circle planet ID"):
        module.UpdateState(update_time)

    np.testing.assert_array_equal(module.state, state_before)
    np.testing.assert_array_equal(module.covar, covar_before)
    np.testing.assert_array_equal(module.sBar, s_bar_before)
    assert module.planetId == planet_before
    assert module.circlesInBuffer.planetIds[0] == cached_planet_before
    assert module.timeTag == time_before
    assert module.dt == dt_before
    assert not messaging.NavTransMsg_C_isWritten(module.navStateOutMsg)
    assert not messaging.PixelLineFilterMsg_C_isWritten(module.filtDataOutMsg)
