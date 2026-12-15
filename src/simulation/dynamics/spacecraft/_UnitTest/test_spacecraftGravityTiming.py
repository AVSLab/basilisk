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

"""Check spacecraft integration and publication timing with point-mass gravity."""

from types import SimpleNamespace

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import gravityEffector
from Basilisk.simulation import meanRevertingNoiseStateEffector, spacecraft, svIntegrators
from Basilisk.utilities import RigidBodyKinematics, SimulationBaseClass, macros
from Basilisk.utilities.pythonVariableLogger import PythonVariableLogger


# Five Julian years plus a few nanoseconds that a double absolute epoch cannot retain.
MISSION_EPOCH_NS = 5 * 31_557_600 * 1_000_000_000 + 3  # [ns]


def _make_spacecraft(integrator_name, *, central=False, moving=False, time_step=1.0):  # [s]
    """Set up a spacecraft and a point-mass gravity source, leaving initialization to the test."""
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", macros.sec2nano(time_step)))
    body = gravityEffector.GravBodyData()
    body.planetName = "energy_body"
    body.isCentralBody = central
    body.mu = 4.46e5  # [m^3/s^2]
    payload = messaging.SpicePlanetStateMsgPayload()
    payload.J20002Pfix = RigidBodyKinematics.Mi(0.4, 3).tolist()  # [rad] fixed planet orientation about z
    if moving:
        payload.PositionVector = [8000.0, 1000.0, -500.0]  # [m]
        payload.VelocityVector = [0.1, -0.2, 0.05]  # [m/s]
    message = messaging.SpicePlanetStateMsg().write(payload)
    body.planetBodyInMsg.subscribeTo(message)

    sc = spacecraft.Spacecraft()
    sc.ModelTag = "energy_spacecraft"
    sc.hub.mHub = 75.0  # [kg]
    sc.hub.IHubPntBc_B = np.diag([40.0, 50.0, 60.0]).tolist()  # [kg*m^2]
    position = np.array([6000.0, 3000.0, 1000.0])  # [m] relative to the planet
    velocity = np.array([-2.0, 6.0, 0.4])  # [m/s] relative to the planet
    if not central:
        position += payload.PositionVector
        velocity += payload.VelocityVector
    sc.hub.r_CN_NInit = position.tolist()
    sc.hub.v_CN_NInit = velocity.tolist()
    sc.gravField.addGravBody(body)
    integrator = getattr(svIntegrators, integrator_name)(sc)
    sc.setIntegrator(integrator)
    sim.AddModelToTask("task", sc)
    # Read the integrated states so tests can compare them with the published inertial state.
    log = PythonVariableLogger({
        "position": lambda _: sc.dynManager.getStateObject(sc.hub.nameOfHubPosition).getState(),
        "velocity": lambda _: sc.dynManager.getStateObject(sc.hub.nameOfHubVelocity).getState(),
        "energy": lambda _: sc.totOrbEnergy,
    })
    sim.AddModelToTask("task", log)
    return SimpleNamespace(sim=sim, sc=sc, body=body, message=message, payload=payload, integrator=integrator, log=log)


@pytest.mark.parametrize("epoch_ns", [0, MISSION_EPOCH_NS])
def test_sosri_spacecraft_output_epoch(epoch_ns, capfd):
    """Check the published state at exact clock ticks during a noisy SOSRI step."""
    step_ns = 1_000_000_001  # [ns]
    result = _make_spacecraft("svStochasticIntegratorSOSRI", central=True, moving=True)
    sc = result.sc
    noise = meanRevertingNoiseStateEffector.MeanRevertingNoiseStateEffector()
    noise.setTimeConstant(100.0)  # [s]
    noise.setStationaryStd(1.0)  # [-]
    sc.addStateEffector(noise)
    result.integrator.setRNGSeed(1)

    # The fixed secondary also exercises a five-year offset from its default ephemeris at zero.
    secondary = gravityEffector.GravBodyData()
    secondary.planetName = "secondary"
    secondary.mu = 1.0e6  # [m^3/s^2]
    sc.gravField.addGravBody(secondary)
    result.payload.VelocityVector = [1500.0, -500.0, 200.0]  # [m/s]
    message_ns = epoch_ns + 7  # [ns]
    result.message.write(result.payload, message_ns)
    sc.Reset(epoch_ns)
    velocity = np.array(result.payload.VelocityVector)
    for output_ns in (epoch_ns, epoch_ns + step_ns):
        if output_ns != epoch_ns:
            sc.UpdateState(output_ns)
        dt = (output_ns - message_ns) * macros.NANO2SEC  # [s]
        central = np.array(result.payload.PositionVector) + dt * velocity
        relative = np.ravel(sc.dynManager.getStateObject(sc.hub.nameOfHubPosition).getState())
        relative_velocity = np.ravel(sc.dynManager.getStateObject(sc.hub.nameOfHubVelocity).getState())
        output = sc.scStateOutMsg.read()
        np.testing.assert_allclose(output.r_BN_N, relative + central, rtol=0, atol=1e-10)
        np.testing.assert_allclose(output.v_BN_N, relative_velocity + velocity, rtol=0, atol=1e-12)

    assert "Negative time value" not in capfd.readouterr().err


def test_multi_year_stage_origin():
    """Reset and subsequent Euler steps start at the nearest representable time in seconds."""
    whole = 4 * 31_557_600  # [s] exactly representable four-year epoch
    step_ns = 125_000_000  # [ns]
    epoch_ns = whole * 1_000_000_000  # [ns]
    result = _make_spacecraft("svIntegratorEuler", moving=True, time_step=0.125)
    result.payload.VelocityVector = [30_000.0, 0.0, 0.0]  # [m/s]
    result.message.write(result.payload, epoch_ns)
    result.sc.Reset(epoch_ns)

    def check_stage(offset):
        clock = np.ravel(result.sc.dynManager.getPropertyReference("systemTime"))
        assert clock[1] == whole + offset
        position = np.ravel(result.sc.dynManager.getPropertyReference("energy_body.r_PN_N"))
        expected = result.payload.PositionVector + offset * np.array(result.payload.VelocityVector)
        np.testing.assert_array_equal(position, expected)

    check_stage(0.0)
    result.sc.UpdateState(epoch_ns)
    result.sc.UpdateState(epoch_ns + step_ns)
    result.sc.UpdateState(epoch_ns + 2 * step_ns)
    check_stage(0.125)


@pytest.mark.parametrize("integrator_name", ["svIntegratorRK4", "svIntegratorEuler"])
def test_fixed_stage_system_clock(integrator_name):
    """Use the integer tick at reset and during fixed steps even when conversion through seconds loses 16 ns."""
    tick = 140_000_000_123_456_016  # [ns]
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 1.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    sc.setIntegrator(getattr(svIntegrators, integrator_name)(sc))
    for update in (sc.Reset, sc.UpdateState):
        update(tick)
        nanos, seconds = np.ravel(sc.dynManager.getPropertyReference("systemTime"))
        assert int(nanos) == tick
        assert seconds == tick / 1_000_000_000
    step = 1_000_000_000  # [ns]
    sc.UpdateState(tick + step)
    nanos, seconds = np.ravel(sc.dynManager.getPropertyReference("systemTime"))
    # Euler evaluates at the start, while RK4's last stage is at the end.
    stage_tick = tick if integrator_name == "svIntegratorEuler" else tick + step
    assert int(nanos) == stage_tick
    assert seconds == stage_tick / 1_000_000_000


@pytest.mark.parametrize("fraction, expected_tick", [(0.5, 2), (0.75, 3)])  # [-], [ns]
def test_synchronized_fractional_stage_system_clock(fraction, expected_tick):
    """Both spacecraft report the earlier tick and retain fractional stage seconds for a 5 ns step."""
    primary, secondary = spacecraft.Spacecraft(), spacecraft.Spacecraft()
    # A two-stage method leaves the fractional stage visible after the step.
    primary.setIntegrator(svIntegrators.svIntegratorRungeKutta(
        primary, a_coefficients=[[0, 0], [fraction, 0]], b_coefficients=[0, 1], c_coefficients=[0, fraction]
    ))
    primary.syncDynamicsIntegration(secondary)
    for sc in (primary, secondary):
        sc.hub.mHub = 1.0  # [kg]
        sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
        sc.Reset(0)
    primary.UpdateState(5)  # [ns]
    for sc in (primary, secondary):
        nanos, seconds = np.ravel(sc.dynManager.getPropertyReference("systemTime"))
        assert nanos == expected_tick
        assert seconds == fraction * 5e-9  # [s]
