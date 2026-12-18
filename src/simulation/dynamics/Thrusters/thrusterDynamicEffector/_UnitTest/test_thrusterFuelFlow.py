# ISC License
#
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

"""Check dynamic nozzle flow against stage loads, mount availability and integrated impulse."""

import math

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import (
    fuelTank, gravityEffector, prescribedMotionStateEffector, spacecraft, svIntegrators, thrusterDynamicEffector,
)
from Basilisk.utilities import macros

STEP = 100_000_000  # [ns]
HUB_MASS = 10.0  # [kg]
FUEL_MASS = 20.0  # [kg]
THRUST = 2.0  # [N]
ISP = 220.0  # [s]
GRAVITY = 9.80665  # [m/s^2]
FLOW = THRUST / (ISP * GRAVITY)  # [kg/s]


def _request(seconds):
    """Request a single burn of the given duration."""
    cmd = messaging.THRArrayOnTimeCmdMsgPayload()
    cmd.OnTimeRequest = [seconds]
    return cmd


def _dynamic_tank(mount=None):
    """Attach one centered nozzle and a spherical tank."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    sc.hub.IHubPntBc_B = (np.eye(3) * 100.0).tolist()  # [kg*m^2]
    thrusters = thrusterDynamicEffector.ThrusterDynamicEffector()
    nozzle = thrusterDynamicEffector.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.MaxThrust = THRUST
    nozzle.steadyIsp = ISP
    if mount is None:
        thrusters.addThruster(nozzle)
    else:
        thrusters.addThruster(nozzle, mount)
    sc.addDynamicEffector(thrusters)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = FUEL_MASS
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    tank.addThrusterSet(thrusters)
    sc.addStateEffector(tank)
    return sc, thrusters, tank, nozzle


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorRK4, svIntegrators.svIntegratorRKF45])
@pytest.mark.parametrize("mount", ["prewritten", "platform", "delayed-origin"])
def test_dynamic_command_at_reset(method, mount):
    """Match a hub nozzle when the actuator reads a command before spacecraft reset."""
    def run(location):
        platform = prescribedMotionStateEffector.PrescribedMotionStateEffector()
        platform.setMass(0.0)  # [kg]
        platform.setIPntPc_P(np.zeros((3, 3)).tolist())  # [kg*m^2]
        platform.setR_MB_B([0, 2, 0])  # [m]
        pose = None
        if location in ("platform", "delayed-origin"):
            pose = platform.prescribedMotionConfigLogOutMsg
        elif location == "prewritten":
            state = messaging.SCStatesMsgPayload()
            state.r_BN_N = [0, 1, 0]  # [m] the hub is 1 m below the center of mass
            state.v_BN_N = [0, 1, 0]  # [m/s]
            pose = messaging.SCStatesMsg().write(state, 0)
        sc, thrusters, tank, nozzle = _dynamic_tank(pose)
        sc.setIntegrator(method(sc))
        sc.hub.v_CN_NInit = [0, 1, 0]  # [m/s]
        tank.setR_TB_B([0, 1.5, 0])  # [m]
        if mount == "delayed-origin":
            sc.hub.r_CN_NInit = [7.0e6, 0, 0]  # [m]
            earth = gravityEffector.GravBodyData()
            earth.planetName = "earth"
            earth.mu = 3.986e14  # [m^3/s^2]
            earth.isCentralBody = True
            ephemeris = messaging.SpicePlanetStateMsg()
            earth.planetBodyInMsg.subscribeTo(ephemeris)
            sc.gravField.addGravBody(earth)
        if location == "hub":
            nozzle.thrLoc_B = [0, 2, 0]  # [m]
        elif location in ("platform", "delayed-origin"):
            sc.addStateEffector(platform)
        command = messaging.THRArrayOnTimeCmdMsg().write(_request(10.0), 0)  # [s]
        thrusters.cmdsInMsg.subscribeTo(command)
        thrusters.Reset(0)
        thrusters.UpdateState(0)
        sc.Reset(0)
        velocities = []

        def sample(tick):
            state = sc.scStateOutMsg.read()
            if tick == 0:
                np.testing.assert_allclose(state.v_CN_N, [0, 1, 0], rtol=0, atol=1e-15)  # [m/s]
            velocities.extend([state.v_CN_N, state.v_BN_N, state.TotalAccumDV_CN_N])

        if mount == "delayed-origin":
            assert not sc.scStateOutMsg.addSubscriber().isWritten()
            ephemeris.write(messaging.SpicePlanetStateMsgPayload(), 0)
        else:
            sample(0)
        for tick in (0, STEP):
            sc.UpdateState(tick)
            sample(tick)
        tank.UpdateState(STEP)
        expected_mass = FUEL_MASS - FLOW * STEP * macros.NANO2SEC  # [kg]
        assert tank.fuelTankOutMsg.read().fuelMass == pytest.approx(expected_mass, rel=0, abs=1e-13)
        return velocities

    np.testing.assert_allclose(run(mount), run("hub"), rtol=0, atol=1e-14)


@pytest.mark.parametrize("timing", ["before-reset", "after-reset", "stale"])
def test_dynamic_mount_reset_velocity(timing):
    """Include a pose matched at the reset epoch and discard a previous run's pose."""
    mount = messaging.SCStatesMsg()
    if timing != "after-reset":
        mount.write(messaging.SCStatesMsgPayload(), 0)
    sc, thrusters, tank, nozzle = _dynamic_tank(mount)
    arm = 2.0  # [m]
    velocity = [1.0, 2.0, 3.0]  # [m/s]
    tank.setR_TB_B([arm, 0.0, 0.0])  # [m]
    sc.hub.v_CN_NInit = velocity
    thrusters.Reset(0)
    thrusters.NewThrustCmds = messaging.DoubleVector([1.0])  # [s]
    thrusters.ConfigureThrustRequests(0.0)  # [s]
    thrusters.ComputeThrusterFire(nozzle, 0.0)  # [s] already firing before the tank is sampled
    sc.Reset(0)
    if timing == "stale":
        sc.Reset(STEP // 10)
    elif timing == "after-reset":
        assert thrusters.mDotTotal == 0.0  # [kg/s]
        mount.write(messaging.SCStatesMsgPayload(), 0)
        sc.UpdateState(0)
    flow = 0.0 if timing == "stale" else FLOW  # [kg/s]
    assert thrusters.mDotTotal == pytest.approx(flow)
    state = sc.scStateOutMsg.read()
    np.testing.assert_allclose(state.v_CN_N, velocity, rtol=0, atol=1e-14)  # [m/s]
    # The moving center of mass offsets the hub velocity by -d(m_fuel * arm / m_total)/dt.
    correction = flow * arm * HUB_MASS / (HUB_MASS + FUEL_MASS)**2
    assert state.v_BN_N[0] == pytest.approx(velocity[0] + correction, abs=1e-14)  # [m/s]


def test_unavailable_mount_does_not_correct_leak_velocity():
    """Refreshing an unrelated leak at the reset epoch must leave the hub velocity unchanged."""
    sc, thrusters, tank, _ = _dynamic_tank(messaging.SCStatesMsg())
    tank.setR_TB_B([0, 1.5, 0])  # [m]
    sc.Reset(0)
    tank.setFuelLeakRate(0.1)  # [kg/s]
    sc.updateSCMassProps(0.0)  # [s]
    sc.UpdateState(0)
    assert thrusters.mDotTotal == 0.0  # [kg/s]
    np.testing.assert_array_equal(sc.scStateOutMsg.read().v_BN_N, np.zeros(3))
    assert sc.scStateOutMsg.read().v_CN_N[1] < 0.0  # [m/s]


@pytest.mark.parametrize("publish_first", [False, True])
@pytest.mark.parametrize("command", ["continue", "start", "stop"])
def test_first_dynamic_mount_flow(publish_first, command):
    """The first pose enables instantaneous flow but cannot change the mass used before it arrived."""
    mount = messaging.SCStatesMsg()
    sc, thrusters, tank, _ = _dynamic_tank(mount)
    message = messaging.THRArrayOnTimeCmdMsg()
    if command != "start":
        message.write(_request(1.0), 0)  # [s]
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    thrusters.UpdateState(0)
    if publish_first:
        mount.write(messaging.SCStatesMsgPayload(), STEP)
    sc.UpdateState(STEP)
    if not publish_first:
        mount.write(messaging.SCStatesMsgPayload(), STEP)
    if command != "continue":
        message.write(_request(1.0 if command == "start" else 0.0), STEP)  # [s]
    thrusters.UpdateState(STEP)
    tank.UpdateState(STEP)
    # Telemetry describes the completed ramp before a command at this tick takes effect.
    firing = command != "start"
    assert thrusters.thrusterOutMsgs[0].read().thrustForce == pytest.approx(THRUST * firing)
    assert tank.fuelTankOutMsg.read().fuelMass == FUEL_MASS
    assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-FLOW * firing)
    assert thrusters.mDotTotal == pytest.approx(FLOW * firing)
    sc.UpdateState(2 * STEP)
    tank.UpdateState(2 * STEP)
    expected = FUEL_MASS if command == "stop" else FUEL_MASS - FLOW * STEP * macros.NANO2SEC
    assert tank.fuelTankOutMsg.read().fuelMass == pytest.approx(expected, rel=0, abs=1e-13)  # [kg]


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorEuler, svIntegrators.svIntegratorRK4])
@pytest.mark.parametrize("thrusters_first", [False, True])
@pytest.mark.parametrize("start, stop", [(0, "cutoff"), (1, "cutoff"), (2, "cutoff"), (1, "zero"), (1, "unlink")])
def test_dynamic_pulse_timing(method, thrusters_first, start, stop):
    """Check startup, a step-aligned cutoff and an explicit shutdown in both task orders."""
    sc, thrusters, tank, _ = _dynamic_tank()
    sc.setIntegrator(method(sc))
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    period = STEP * macros.NANO2SEC
    for tick in range(start + 4):
        now = tick * STEP
        if tick == start:
            message.write(_request(period if stop == "cutoff" else 1.0), now)  # [s]
        elif stop == "zero" and tick == start + 1:
            message.write(_request(0.0), now)  # [s]
        elif stop == "unlink" and tick == start + 1:
            thrusters.cmdsInMsg.unsubscribe()
        elif stop == "unlink" and tick == start + 2:
            # Reconnecting to the stale publisher must not replay the canceled burn.
            thrusters.cmdsInMsg.subscribeTo(message)
        if thrusters_first:
            thrusters.UpdateState(now)
        sc.UpdateState(now)
        if not thrusters_first:
            thrusters.UpdateState(now)
        tank.UpdateState(now)
        elapsed = period if tick > start else 0.0  # [s]
        expected_mass = FUEL_MASS - FLOW * elapsed
        assert tank.fuelTankOutMsg.read().fuelMass == pytest.approx(expected_mass, abs=1e-13, rel=0)
        initial_mass = HUB_MASS + FUEL_MASS
        if method is svIntegrators.svIntegratorEuler:
            speed = THRUST * elapsed / initial_mass
        else:
            speed = -GRAVITY * ISP * math.log1p(-FLOW * elapsed / initial_mass)
        assert sc.scStateOutMsg.read().v_CN_N[0] == pytest.approx(speed, abs=1e-14, rel=0)


def test_dynamic_blowdown():
    """For thrust proportional to remaining propellant, RK4 gives a known polynomial in the step size."""
    sc, thrusters, tank, nozzle = _dynamic_tank()
    nozzle.steadyIsp = 0.1  # [s] amplify changes in mass between stages
    slope = THRUST / FUEL_MASS  # [N/kg]
    nozzle.thrBlowDownCoeff.push_back(slope)
    nozzle.thrBlowDownCoeff.push_back(0.0)  # [N]
    message = messaging.THRArrayOnTimeCmdMsg().write(_request(1.0), 0)  # [s]
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    thrusters.UpdateState(0)
    sc.UpdateState(STEP)
    thrusters.UpdateState(STEP)
    tank.UpdateState(STEP)
    z = -slope * STEP * macros.NANO2SEC / (nozzle.steadyIsp * GRAVITY)
    expected = FUEL_MASS * sum(z**k / math.factorial(k) for k in range(5))
    assert tank.fuelTankOutMsg.read().fuelMass == pytest.approx(expected, rel=0, abs=1e-13)
    assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-slope * expected / (nozzle.steadyIsp * GRAVITY))
    force = thrusters.thrusterOutMsgs[0].read().thrustForce
    assert force == pytest.approx(slope * expected, rel=0, abs=1e-13)  # [N]


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorEuler, svIntegrators.svIntegratorRK4])
def test_dynamic_ramp(method):
    """A proportional thrust and specific impulse ramp has constant mass flow after the first stage."""
    sc, thrusters, tank, nozzle = _dynamic_tank()
    sc.setIntegrator(method(sc))
    point = thrusterDynamicEffector.THRTimePair()
    point.TimeDelta = 0.2  # [s]
    point.ThrustFactor = 1.0  # [-]
    point.IspFactor = 1.0  # [-]
    nozzle.ThrusterOnRamp = thrusterDynamicEffector.ThrusterTimeVector([point])
    message = messaging.THRArrayOnTimeCmdMsg().write(_request(1.0), 0)  # [s]
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    thrusters.UpdateState(0)
    sc.UpdateState(STEP)
    thrusters.UpdateState(STEP)
    tank.UpdateState(STEP)
    weight = 0.0 if method is svIntegrators.svIntegratorEuler else 5 / 6  # [-] ignore the stage at zero Isp
    expected = FUEL_MASS - weight * FLOW * STEP * macros.NANO2SEC
    assert tank.fuelTankOutMsg.read().fuelMass == pytest.approx(expected, abs=1e-13, rel=0)
    assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-FLOW)
    assert thrusters.thrusterOutMsgs[0].read().thrustForce == pytest.approx(THRUST / 2)


def _shutdown_point(seconds, thrust_factor, isp_factor):
    """Construct a ramp point with time measured from the start of shutdown."""
    point = thrusterDynamicEffector.THRTimePair()
    point.TimeDelta = seconds
    point.ThrustFactor = thrust_factor
    point.IspFactor = isp_factor
    return point


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorEuler, svIntegrators.svIntegratorRK4])
@pytest.mark.parametrize("start", [0, 1, 3, 5])
@pytest.mark.parametrize("profile", ["proportional", "two-segment", "constant-isp"])
def test_shutdown_boundary(method, start, profile):
    """Moving a step-aligned burn must preserve its fuel use and leave zero flow at shutdown."""
    sc, thrusters, tank, nozzle = _dynamic_tank()
    sc.setIntegrator(method(sc))
    period = STEP * macros.NANO2SEC
    points = []
    if profile == "two-segment":
        points.append(_shutdown_point(period, 0.25, 0.5))  # [s], [-], [-]
    final_isp = 1.0 if profile == "constant-isp" else 0.0  # [-]
    points.append(_shutdown_point(2 * period, 0.0, final_isp))
    nozzle.ThrusterOffRamp = thrusterDynamicEffector.ThrusterTimeVector(points)
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)

    # Flow in units of nominal flow, averaged over the two ramp steps by each integrator.
    if profile == "proportional":
        ramp_weights = (1.0, 1.0)
    elif profile == "constant-isp":
        ramp_weights = (1.0, 0.5) if method is svIntegrators.svIntegratorEuler else (0.75, 0.25)
    else:
        # The first segment's midpoint has thrust factor 5/8 and Isp factor 3/4.
        first = (1 + 4 * (5 / 6) + 0.5) / 6
        ramp_weights = (1.0 if method is svIntegrators.svIntegratorEuler else first, 0.5)
    expected = FUEL_MASS - FLOW * period * (1 + sum(ramp_weights))

    for tick in range(start + 5):
        now = tick * STEP
        if tick == start:
            message.write(_request(period), now)
        sc.UpdateState(now)
        thrusters.UpdateState(now)
        tank.UpdateState(now)
        if tick >= start + 3:
            # Check both the completion tick and the first fully idle step.
            sample = tank.fuelTankOutMsg.read()
            assert sample.fuelMass == pytest.approx(expected, abs=1e-13, rel=0)  # [kg]
            assert sample.fuelMassDot == 0.0  # [kg/s]
            assert thrusters.mDotTotal == 0.0  # [kg/s]
            assert thrusters.thrusterOutMsgs[0].read().thrustFactor == 0.0  # [-]


def test_shutdown_just_before_boundary():
    """A real remaining nanosecond of a proportional ramp still has full mass flow."""
    sc, thrusters, tank, nozzle = _dynamic_tank()
    period = STEP * macros.NANO2SEC
    duration = 2 * period + 1e-9  # [s]
    point = _shutdown_point(duration, 0.0, 0.0)
    nozzle.ThrusterOffRamp = thrusterDynamicEffector.ThrusterTimeVector([point])
    message = messaging.THRArrayOnTimeCmdMsg().write(_request(period), 0)
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    for tick in range(4):
        sc.UpdateState(tick * STEP)
        thrusters.UpdateState(tick * STEP)
    tank.UpdateState(3 * STEP)
    assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-FLOW)
    factor = thrusters.thrusterOutMsgs[0].read().thrustFactor
    assert factor == pytest.approx(1e-9 / duration, rel=1e-6, abs=0.0)  # [-] 1 ns remaining


def test_shutdown_exhaust_reaction():
    """RK4 uses the last segment's flow for exhaust momentum through the final stage only."""
    speed = 2.0  # [m/s] transverse mount velocity
    pose = messaging.SCStatesMsgPayload()
    pose.v_BN_N = [0.0, speed, 0.0]  # [m/s]
    mount = messaging.SCStatesMsg().write(pose, 0)
    sc, thrusters, tank, nozzle = _dynamic_tank(mount)
    sc.setIntegrator(svIntegrators.svIntegratorRK4(sc))
    nozzle.updateOnly = False
    period = STEP * macros.NANO2SEC
    point = _shutdown_point(2 * period, 0.0, 0.0)
    nozzle.ThrusterOffRamp = thrusterDynamicEffector.ThrusterTimeVector([point])
    message = messaging.THRArrayOnTimeCmdMsg().write(_request(period), 0)
    thrusters.cmdsInMsg.subscribeTo(message)
    thrusters.Reset(0)
    sc.Reset(0)
    for tick in range(5):
        sc.UpdateState(tick * STEP)
        thrusters.UpdateState(tick * STEP)
        tank.UpdateState(tick * STEP)
        if tick >= 3:
            reaction = -2 * FLOW * speed if tick == 3 else 0.0  # [N]
            np.testing.assert_allclose(np.ravel(thrusters.forceExternal_B), [0, reaction, 0], atol=1e-14)
            assert tank.fuelTankOutMsg.read().fuelMassDot == 0.0  # [kg/s]
