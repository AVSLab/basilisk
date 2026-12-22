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
from Basilisk.architecture import astroConstants, bskLogging, messaging
from Basilisk.fswAlgorithms import smallBodyNavEKF
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros, orbitalMotion
from Basilisk.utilities import unitTestSupport
from matplotlib import pyplot as plt


@pytest.mark.parametrize("method", ["Reset", "UpdateState"])
@pytest.mark.parametrize("field, shape", [
    ("x_hat_k", (11,)),
    ("x_hat_k", (18,)),
    ("P_k", (11, 12)),
    ("P_k", (12, 13)),
    ("Q", (11, 12)),
    ("Q", (12, 13)),
    ("R", (11, 12)),
    ("R", (12, 13)),
])
def test_smallBodyNavEKF_rejects_invalid_dimensions(method, field, shape):
    """Reject malformed configuration at reset and after later Python reassignment."""
    module = smallBodyNavEKF.SmallBodyNavEKF()
    module.x_hat_k = np.zeros(12).tolist()
    for matrix in ("P_k", "Q", "R"):
        setattr(module, matrix, np.eye(12).tolist())
    inputs = {
        "navTransInMsg": messaging.NavTransMsg().write(messaging.NavTransMsgPayload()),
        "navAttInMsg": messaging.NavAttMsg().write(messaging.NavAttMsgPayload()),
        "asteroidEphemerisInMsg": messaging.EphemerisMsg().write(messaging.EphemerisMsgPayload()),
        "sunEphemerisInMsg": messaging.EphemerisMsg().write(messaging.EphemerisMsgPayload()),
    }
    for name, message in inputs.items():
        getattr(module, name).subscribeTo(message)
    module.SelfInit()
    module.Reset(0)

    setattr(module, field, np.zeros(shape).tolist())
    with pytest.raises(bskLogging.BasiliskError, match=rf"SmallBodyNavEKF\.{field} must .*12"):
        getattr(module, method)(0)


def make_timed_filter(epoch, radius=2e11):  # [ns, m]
    """Return a reset filter and independent writers with a circular asteroid orbit."""
    module = smallBodyNavEKF.SmallBodyNavEKF()
    module.A_sc = 1.0  # [m^2]
    module.M_sc = 100.0  # [kg]
    module.mu_ast = 5.2  # [m^3/s^2]
    module.x_hat_k = [2010., 1510., 1010., 0., 2., 0., 0.14, 0., 0., 0., 0., 0.]  # [m, m/s, MRP, rad/s]
    for matrix in ("P_k", "Q", "R"):
        setattr(module, matrix, (0.1 * np.eye(12)).tolist())  # squared state units
    speed = np.sqrt(orbitalMotion.MU_SUN * 1e9 / radius)  # [m/s]
    nav = messaging.NavTransMsgPayload()
    nav.r_BN_N = [radius + 1000., 1000., 1000.]  # [m]
    nav.v_BN_N = [0., speed + 1., 0.]  # [m/s]
    asteroid = messaging.EphemerisMsgPayload()
    asteroid.r_BdyZero_N = [radius, 0., 0.]  # [m]
    asteroid.v_BdyZero_N = [0., speed, 0.]  # [m/s]
    inputs = {
        "navTransInMsg": (messaging.NavTransMsg(), nav),
        "navAttInMsg": (messaging.NavAttMsg(), messaging.NavAttMsgPayload()),
        "asteroidEphemerisInMsg": (messaging.EphemerisMsg(), asteroid),
        "sunEphemerisInMsg": (messaging.EphemerisMsg(), messaging.EphemerisMsgPayload()),
    }
    for name, (source, _) in inputs.items():
        getattr(module, name).subscribeTo(source)
    module.addThrusterToFilter(messaging.THROutputMsg().write(messaging.THROutputMsgPayload()))
    module.SelfInit()
    module.Reset(epoch)
    return module, inputs


@pytest.mark.parametrize("missing", ["navTransInMsg", "navAttInMsg", "asteroidEphemerisInMsg", "sunEphemerisInMsg"])
def test_wait_for_initial_filter_inputs(missing):
    """An unwritten input at zero must not corrupt prediction or publish an estimate."""
    module, inputs = make_timed_filter(0)
    output = module.smallBodyNavOutMsg.addSubscriber()
    c_output = messaging.SmallBodyNavMsg_C()
    c_output.subscribeTo(module.smallBodyNavOutMsgC)
    for name, (source, payload) in inputs.items():
        if name != missing:
            source.write(payload, 0)
    initial = np.array(module.x_hat_k)
    module.UpdateState(0)
    assert not output.isWritten()
    assert not messaging.SmallBodyNavMsg_C_isWritten(c_output)
    np.testing.assert_array_equal(module.x_hat_k, initial)

    source, payload = inputs[missing]
    source.write(payload, 0)
    module.UpdateState(0)
    assert output.isWritten()
    assert messaging.SmallBodyNavMsg_C_isWritten(c_output)
    assert np.isfinite(output().state).all()
    assert output().state[0] != initial[0]


@pytest.mark.parametrize("delay", [1_000_000_000, 2**53 + 1])  # [ns]
def test_delayed_filter_start(delay):
    """The initial estimate belongs to the first complete input epoch, even after a long wait."""
    delayed, inputs = make_timed_filter(0)
    reference, reference_inputs = make_timed_filter(delay)
    delayed.UpdateState(0)
    assert not delayed.smallBodyNavOutMsg.addSubscriber().isWritten()

    for module, sources in ((delayed, inputs), (reference, reference_inputs)):
        for source, payload in sources.values():
            source.write(payload, delay)
        module.UpdateState(delay)

    expected = reference.smallBodyNavOutMsg.read()
    for output in (delayed.smallBodyNavOutMsg, delayed.smallBodyNavOutMsgC):
        estimate = output.read()
        assert np.isfinite(estimate.state).all()
        assert np.isfinite(estimate.covar).all()
        np.testing.assert_allclose(estimate.state, expected.state)
        np.testing.assert_allclose(estimate.covar, expected.covar)


@pytest.mark.parametrize("gap", [2**53, 2**53 + 1, 2**63 - 1])  # [ns]
def test_filter_propagation_interval(gap):
    """Reject unrepresentable intervals before changing the estimate, inputs or output epoch."""
    epoch = 2**63  # [ns]
    module, inputs = make_timed_filter(epoch)
    for source, payload in inputs.values():
        source.write(payload, epoch)
    module.UpdateState(epoch)
    state = np.array(module.x_hat_k)
    covariance = np.array(module.P_k)
    output = module.smallBodyNavOutMsg.addSubscriber()
    now = epoch + gap  # [ns]
    if gap > 2**53:  # [ns]
        with pytest.raises(bskLogging.BasiliskError, match="propagation interval"):
            module.UpdateState(now)
        assert output.timeWritten() == epoch
        np.testing.assert_array_equal(module.x_hat_k, state)
        np.testing.assert_array_equal(module.P_k, covariance)
        for message in (module.smallBodyNavOutMsg, module.smallBodyNavOutMsgC):
            np.testing.assert_array_equal(np.ravel(message.read().state), state.ravel())
            np.testing.assert_array_equal(message.read().covar, covariance)
        now = epoch + 1_000_000_000  # [ns] Retry from the last successful update.
    module.UpdateState(now)
    assert output.timeWritten() == now
    assert np.isfinite(output().state).all()
    assert np.isfinite(output().covar).all()


@pytest.mark.parametrize("future", ["navTransInMsg", "navAttInMsg", "asteroidEphemerisInMsg", "sunEphemerisInMsg"])
def test_future_input_at_startup(future):
    """Require a usable first sample on each input and invalidate retained data on reset."""
    epoch = 2**63  # [ns]
    module, inputs = make_timed_filter(epoch)
    output = module.smallBodyNavOutMsg.addSubscriber()
    for name, (source, payload) in inputs.items():
        source.write(payload, epoch + 1 if name == future else epoch)
    module.UpdateState(epoch)
    assert not output.isWritten()
    module.UpdateState(epoch + 1)
    assert output.isWritten()
    assert output.timeWritten() == epoch + 1
    assert np.isfinite(output().state).all()

    module.Reset(epoch + 2)
    source, payload = inputs[future]
    source.write(payload, epoch + 3)
    module.UpdateState(epoch + 2)
    assert output.timeWritten() == epoch + 1


@pytest.mark.parametrize("sigma", [
    [0.0, 0.0, 0.0],
    [0.2, -0.1, 0.2],
    [0.5, 0.4, -0.3],
])
def test_attitude_covariance_matches_state_dynamics(sigma):
    """The predicted attitude covariance must match a linearization of the filter's own state prediction."""
    attitude = np.array(sigma + [0.01, -0.02, 0.015])  # [-, rad/s]
    initial_covariance = np.zeros((12, 12))
    initial_covariance[6:, 6:] = np.diag([1e-4, 2e-4, 3e-4, 1e-6, 2e-6, 3e-6])  # squared state units

    module, inputs = make_timed_filter(0)
    module.Q = np.zeros((12, 12)).tolist()
    for source, payload in inputs.values():
        source.write(payload, 0)
    module.UpdateState(0)
    position_velocity = np.ravel(module.x_hat_k)[:6]
    step = 10_000_000_000  # [ns]
    epoch = 0  # [ns]

    def predict(attitude_state):
        """Run one update without new measurements and return the attitude state and covariance."""
        nonlocal epoch
        module.x_hat_k = np.concatenate((position_velocity, attitude_state)).tolist()
        module.P_k = initial_covariance.tolist()
        epoch += step
        module.UpdateState(epoch)
        return np.ravel(module.x_hat_k)[6:], np.array(module.P_k)[6:, 6:]

    _, covariance = predict(attitude)
    delta = 1e-6  # [-, rad/s]
    transition = np.column_stack([
        (predict(attitude + offset)[0] - predict(attitude - offset)[0]) / (2 * delta)
        for offset in delta * np.eye(6)
    ])
    expected = transition @ initial_covariance[6:, 6:] @ transition.T
    np.testing.assert_allclose(covariance, expected, rtol=1e-6, atol=1e-12)


def test_prediction_uses_last_available_inputs():
    """A future delivery must match a delivery made exactly when the inputs become due."""
    early, early_inputs = make_timed_filter(0)
    on_time, on_time_inputs = make_timed_filter(0)
    step = 1_000_000_000  # [ns]
    due = 2 * step  # [ns]
    for module, inputs in ((early, early_inputs), (on_time, on_time_inputs)):
        inputs["force"] = (messaging.CmdForceBodyMsg(), messaging.CmdForceBodyMsgPayload())
        module.cmdForceBodyInMsg.subscribeTo(inputs["force"][0])
        inputs["thruster"] = (messaging.THROutputMsg(), messaging.THROutputMsgPayload())
        module.addThrusterToFilter(inputs["thruster"][0])
        inputs["force"][1].forceRequestBody = [1.0, 0.0, 0.0]  # [N]
        inputs["thruster"][1].thrustForce_B = [0.0, 1.0, 0.0]  # [N]
        for source, payload in inputs.values():
            source.write(payload, 0)
        module.UpdateState(0)

        inputs["navTransInMsg"][1].timeTag = 2.0  # [s]
        inputs["navTransInMsg"][1].vehAccumDV = [0.1, 0.2, 0.3]  # [m/s]
        inputs["navAttInMsg"][1].sigma_BN = [0.2, 0.0, 0.0]  # [-]
        inputs["asteroidEphemerisInMsg"][1].r_BdyZero_N = [2.01e11, 0.0, 0.0]  # [m]
        inputs["sunEphemerisInMsg"][1].r_BdyZero_N = [1.99e11, 0.0, 0.0]  # [m]
        inputs["force"][1].forceRequestBody = [3.0, 0.0, 0.0]  # [N]
        inputs["thruster"][1].thrustForce_B = [0.0, 4.0, 0.0]  # [N]

    for now, inputs in ((step, early_inputs), (due, on_time_inputs)):
        for source, payload in inputs.values():
            source.write(payload, due)
        early.UpdateState(now)
        on_time.UpdateState(now)
        assert early.smallBodyNavOutMsg.addSubscriber().timeWritten() == now
        expected = on_time.smallBodyNavOutMsg.read()
        for output in (early.smallBodyNavOutMsg, early.smallBodyNavOutMsgC):
            actual = output.read()
            np.testing.assert_allclose(actual.state, expected.state)
            np.testing.assert_allclose(actual.covar, expected.covar)
        nav = early.navTransOutMsg.read()
        assert nav.timeTag == on_time.navTransOutMsg.read().timeTag
        np.testing.assert_allclose(nav.r_BN_N, on_time.navTransOutMsg.read().r_BN_N)
        np.testing.assert_array_equal(nav.vehAccumDV, on_time_inputs["navTransInMsg"][0].read().vehAccumDV)
        asteroid = on_time_inputs["asteroidEphemerisInMsg"][0].read()
        for output in (early.asteroidEphemerisOutMsg, early.asteroidEphemerisOutMsgC):
            np.testing.assert_array_equal(output.read().r_BdyZero_N, asteroid.r_BdyZero_N)
            np.testing.assert_array_equal(output.read().v_BdyZero_N, asteroid.v_BdyZero_N)


@pytest.mark.parametrize("offsets", [(0, 0, 0), (-1, 1, 0), (1, 0, -1), (0, -1, 1), (0, 0, -1)])  # [ns]
def test_measurement_epochs(offsets):
    """Only three individually synchronized measurements may reduce the predicted covariance."""
    epoch = 2**63  # [ns]
    module, inputs = make_timed_filter(epoch - 1)
    for source, payload in inputs.values():
        source.write(payload, epoch - 1)
    module.UpdateState(epoch - 1)
    # Over one nanosecond the change in position variance due to motion is negligible.
    predicted = np.asarray(module.P_k)[0, 0] + np.asarray(module.Q)[0, 0]  # [m^2]
    for name, offset in zip(("navTransInMsg", "navAttInMsg", "asteroidEphemerisInMsg"), offsets):
        source, payload = inputs[name]
        source.write(payload, epoch + offset)
    sun, payload = inputs["sunEphemerisInMsg"]
    sun.write(payload, 0)  # Retained solar ephemeris is valid for prediction.
    module.UpdateState(epoch)
    noise = 0.1  # [m^2]
    expected = predicted if any(offsets) else predicted * noise / (predicted + noise)
    for output in (module.smallBodyNavOutMsg, module.smallBodyNavOutMsgC):
        assert np.asarray(output.read().covar)[0, 0] == pytest.approx(expected)


@pytest.mark.parametrize("epoch", [0, 2**63])  # [ns]
@pytest.mark.parametrize("correction", [False, True])
def test_repeated_filter_update(epoch, correction):
    """A completed epoch may add process noise and apply a correction only once."""
    module, inputs = make_timed_filter(epoch)
    for source, payload in inputs.values():
        source.write(payload, epoch)
    module.UpdateState(epoch)
    if not correction:
        epoch += 1_000_000_000  # [ns] Predict without new measurements.
        module.UpdateState(epoch)

    state = np.array(module.x_hat_k).reshape(-1)
    covariance = np.array(module.P_k)
    module.UpdateState(epoch)
    np.testing.assert_array_equal(np.ravel(module.x_hat_k), state)
    np.testing.assert_array_equal(module.P_k, covariance)
    for output in (module.smallBodyNavOutMsg, module.smallBodyNavOutMsgC):
        np.testing.assert_array_equal(np.ravel(output.read().state), state)
        np.testing.assert_array_equal(output.read().covar, covariance)


def test_prediction_covariance_between_corrections():
    """Propagate uncertainty across two missed corrections and use it at the next measurement."""
    module, inputs = make_timed_filter(0)
    initial = np.array(module.x_hat_k)
    initial[6:9] = 0.0  # Identity attitude
    module.x_hat_k = initial.tolist()
    for source, payload in inputs.values():
        source.write(payload, 0)
    module.UpdateState(0)

    # At zero attitude and angular rate, each MRP component obeys sigma_dot = omega / 4.
    # Its two-state transition is exact and independent of translational dynamics.
    block = np.ix_([6, 9], [6, 9])
    step = 1.0  # [s]
    transition = np.array([[1.0, step / 4], [0.0, 1.0]])
    process = np.asarray(module.Q)[block]
    noise = np.asarray(module.R)[block]
    expected = np.asarray(module.P_k)[block]
    for tick in (1, 2, 3):
        now = macros.sec2nano(tick * step)  # [ns]
        expected = transition @ expected @ transition.T + process
        if tick == 3:
            for source, payload in inputs.values():
                source.write(payload, now)
            # H is the identity, so the correction adds measurement information.
            expected = np.linalg.inv(np.linalg.inv(expected) + np.linalg.inv(noise))
        module.UpdateState(now)
        for output in (module.smallBodyNavOutMsg, module.smallBodyNavOutMsgC):
            published = np.asarray(output.read().covar)
            np.testing.assert_allclose(published[block], expected)
            np.testing.assert_allclose(module.P_k, published)


@pytest.mark.parametrize("distance_au, srp_scale", [
    (1.0, None), (1.355887692, None), (2.0, None), (1.0, 0.5), (1.0, 0.0),  # [AU, -]
])
def test_srp_radial_velocity(distance_au, srp_scale):
    """Check the predicted radial velocity with default, scaled and disabled SRP."""
    epoch = 1  # [ns] Start after the input writes to skip measurement corrections.
    step = 1.0  # [s]
    module, inputs = make_timed_filter(epoch, radius=distance_au * astroConstants.AU2M)
    # Use the documented defaults independently of the filter's runtime values.
    acceleration_at_1_au = 6.384e-8  # [m/s^2] 4.56e-6 N/m^2 * (1 + 0.4) * 1 m^2 / 100 kg
    if srp_scale is not None:
        module.C_SRP = srp_scale
        acceleration_at_1_au *= srp_scale

    # On the Hill z-axis at rest, only SRP produces an initial radial acceleration.
    module.x_hat_k = [0., 0., 1000.] + [0.] * 9  # [m, m/s, MRP, rad/s]
    for source, payload in inputs.values():
        source.write(payload, 0)
    module.UpdateState(epoch)
    module.UpdateState(epoch + macros.sec2nano(step))

    expected_velocity = acceleration_at_1_au * step / distance_au**2  # [m/s]
    # Allow for the small change in radial acceleration as the spacecraft moves.
    np.testing.assert_allclose(module.smallBodyNavOutMsg.read().state[3], expected_velocity, rtol=1e-8, atol=0.)


def test_smallBodyNavEKF(show_plots):
    r"""
    **Validation Test Description**

    This unit test checks that the filter converges to a constant state estimate under the presence of static measurements.
    No thrusters are used, but a message for each is created and connected to avoid warnings.

    **Test Parameters**

    Args:
        :param show_plots: flag if plots should be shown.
    """
    [testResults, testMessage] = smallBodyNavEKFTestFunction(show_plots)
    assert testResults < 1, testMessage


def smallBodyNavEKFTestFunction(show_plots):
    """Test method"""
    testFailCount = 0
    testMessages = []
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProcessRate = macros.sec2nano(0.5)
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # setup module to be tested
    module = smallBodyNavEKF.SmallBodyNavEKF()
    module.ModelTag = "smallBodyNavEKFTag"
    unitTestSim.AddModelToTask(unitTaskName, module)

    # Set the filter parameters (sc area, mass, gravitational constants, etc.)
    module.A_sc = 1.  # Surface area of the spacecraft, m^2
    module.M_sc = 100.  # Mass of the spacecraft, kg
    module.mu_ast = 5.2  # Gravitational constant of the asteroid
    module.Q = (0.1*np.identity(12)).tolist()  # Process Noise
    module.R = (0.1*np.identity(12)).tolist()  # Measurement Noise

    bennu_radius = 1.355887692*orbitalMotion.AU*1000.0  # meters
    bennu_velocity = np.sqrt(orbitalMotion.MU_SUN*(1000.**3)/bennu_radius) # m/s, assumes circular orbit

    x_0 = [2010., 1510., 1010., 0., 2., 0., 0.14, 0., 0., 0., 0., 0.]
    module.x_hat_k = x_0
    module.P_k = (0.1*np.identity(12)).tolist()

    # Configure blank module input messages
    navTransInMsgData = messaging.NavTransMsgPayload()
    navTransInMsgData.r_BN_N = [bennu_radius + 1000., 1000., 1000.]
    navTransInMsgData.v_BN_N = [0., bennu_velocity + 1., 0.]
    navTransInMsg = messaging.NavTransMsg().write(navTransInMsgData)

    navAttInMsgData = messaging.NavAttMsgPayload()
    navAttInMsgData.sigma_BN = [0.1, 0.0, 0.0]
    navAttInMsgData.omega_BN_B = [0.0, 0.0, 0.0]
    navAttInMsg = messaging.NavAttMsg().write(navAttInMsgData)

    asteroidEphemerisInMsgData = messaging.EphemerisMsgPayload()
    asteroidEphemerisInMsgData.r_BdyZero_N = [bennu_radius, 0., 0.]
    asteroidEphemerisInMsgData.v_BdyZero_N = [0., bennu_velocity, 0.]
    asteroidEphemerisInMsgData.sigma_BN = [0.1, 0.0, 0.0]
    asteroidEphemerisInMsgData.omega_BN_B = [0.0, 0.0, 0.0]
    asteroidEphemerisInMsg = messaging.EphemerisMsg().write(asteroidEphemerisInMsgData)

    sunEphemerisInMsgData = messaging.EphemerisMsgPayload()
    sunEphemerisInMsg = messaging.EphemerisMsg().write(sunEphemerisInMsgData)

    THROutputInMsgData = messaging.THROutputMsgPayload()
    THROutputInMsg = messaging.THROutputMsg().write(THROutputInMsgData)

    cmdForceInMsgData = messaging.CmdForceBodyMsgPayload()
    cmdForceInMsg = messaging.CmdForceBodyMsg().write(cmdForceInMsgData)

    # subscribe input messages to module
    module.navTransInMsg.subscribeTo(navTransInMsg)
    module.navAttInMsg.subscribeTo(navAttInMsg)
    module.asteroidEphemerisInMsg.subscribeTo(asteroidEphemerisInMsg)
    module.sunEphemerisInMsg.subscribeTo(sunEphemerisInMsg)
    module.addThrusterToFilter(THROutputInMsg)
    module.cmdForceBodyInMsg.subscribeTo(cmdForceInMsg)

    # setup output message recorder objects
    navTransOutMsgRec = module.navTransOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, navTransOutMsgRec)
    smallBodyNavOutMsgRec = module.smallBodyNavOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, smallBodyNavOutMsgRec)
    smallBodyNavOutMsgRecC = module.smallBodyNavOutMsgC.recorder()
    unitTestSim.AddModelToTask(unitTaskName, smallBodyNavOutMsgRecC)
    asteroidEphemerisOutMsgRec = module.asteroidEphemerisOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, asteroidEphemerisOutMsgRec)

    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(macros.sec2nano(10.))
    unitTestSim.ExecuteSimulation()

    x_hat = smallBodyNavOutMsgRec.state
    x_hat_c_wrapped = smallBodyNavOutMsgRecC.state
    true_x_hat = np.array([[1.33666664e+03,  1.18333330e+03,  1.00333330e+03, -4.77594532e-06,
                            1.33332617,     -6.10976335e-06,  1.13333333e-01,  0.00000000,
                            0.00000000,      0.00000000,      0.00000000,      0.00000000]])

    testFailCount, testMessages = unitTestSupport.compareArray(
        true_x_hat, np.array([x_hat[-1,:]]), 0.1, "x_hat",
        testFailCount, testMessages)

    testFailCount, testMessages = unitTestSupport.compareArray(
        true_x_hat, np.array([x_hat_c_wrapped[-1,:]]), 0.1, "x_hat_c_wrapped",
        testFailCount, testMessages)

    plt.close('all')

    plt.figure(1, figsize=(7, 5), dpi=80, facecolor='w', edgecolor='k')
    plt.ticklabel_format(useOffset=False)
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,0], label='x-pos')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,1], label='y-pos')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,2], label='z-pos')
    plt.legend(loc='upper left')
    plt.xlabel('Time (s)')
    plt.ylabel('r_BO_O (m)')
    plt.title('Estimated Relative Spacecraft Position')

    plt.figure(2, figsize=(7, 5), dpi=80, facecolor='w', edgecolor='k')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,3], label='x-vel')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,4], label='y-vel')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,5], label='z-vel')
    plt.legend(loc='upper left')
    plt.xlabel('Time (s)')
    plt.ylabel('v_BO_O (m/s)')
    plt.title('Estimated Spacecraft Velocity')

    plt.figure(5, figsize=(7, 5), dpi=80, facecolor='w', edgecolor='k')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,6], label='s1')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,7], label='s2')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,8], label='s3')
    plt.legend(loc='upper left')
    plt.xlabel('Time (s)')
    plt.ylabel('sigma_AN (rad)')
    plt.title('Estimated Asteroid Attitude')

    plt.figure(6, figsize=(7, 5), dpi=80, facecolor='w', edgecolor='k')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,9], label='omega1')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,10], label='omega2')
    plt.plot(navTransOutMsgRec.times() * 1.0E-9, x_hat[:,11], label='omega3')
    plt.legend(loc='upper left')
    plt.xlabel('Time (s)')
    plt.ylabel('omega_AN_A (rad/s)')
    plt.title('Estimated Asteroid Rate')

    if show_plots:
        plt.show()

    if testFailCount == 0:
        print("PASSED: " + module.ModelTag)
    else:
        print(testMessages)

    return [testFailCount, "".join(testMessages)]


if __name__ == "__main__":
    test_smallBodyNavEKF(True)
