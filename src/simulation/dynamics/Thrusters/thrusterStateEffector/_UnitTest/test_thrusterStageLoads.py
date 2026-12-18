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

r"""Check the impulse delivered by a first-order thruster during startup and shutdown.

For a scheduled interval with total firing time :math:`T_{\mathrm{on}}`, the impulse is
:math:`J = F_{\max}(T_{\mathrm{on}} - (\kappa_f - \kappa_0)/\omega)`. Compare it
with the spacecraft momentum change and with independent tank depletion.
"""

import math

import numpy as np
import pytest

from Basilisk.architecture import messaging, sysModel
from Basilisk.architecture.bskLogging import BasiliskError
from Basilisk.simulation import (
    fuelTank, linearSpringMassDamper, meanRevertingNoiseStateEffector, spacecraft,
    spinningBodyOneDOFStateEffector, svIntegrators, thrusterStateEffector,
)
from Basilisk.utilities import SimulationBaseClass, macros

STANDARD_GRAVITY = 9.80665  # [m/s^2]
HUB_MASS = 10.0  # [kg]
HUB_INERTIA = 100.0  # [kg*m^2] about each principal axis
ARM = 2.0  # [m] along +Y
DURATION = 1.0  # [s]


def _nozzle():
    """Create a nozzle with a one-second time constant."""
    nozzle = thrusterStateEffector.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.MaxThrust = 2.0  # [N]
    nozzle.cutoffFrequency = 1.0  # [rad/s]
    nozzle.steadyIsp = 220.0  # [s]
    return nozzle


def test_standalone_loads():
    """Outside a scheduled step, direct evaluations use the supplied state and hub rate."""
    sc = spacecraft.Spacecraft()
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.thrLoc_B = [0, ARM, 0]  # [m]
    nozzle.MaxSwirlTorque = 0.3  # [N*m]
    nozzle.thrusterMagDisp = 0.25  # [-]
    nozzle.updateOnly = False
    nozzle.areaNozzle = 0.04  # [m^2]
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    sc.Reset(0)
    state = sc.dynManager.getStateObject(thrusters.nameOfKappaState)
    contributions = thrusterStateEffector.BackSubMatrices()
    time = 0.5  # [s]
    for factor, rate in [(0.5, 0.1), (0.25, -0.2), (0.5, 0.1)]:  # [-], [rad/s]
        state.setState([[factor]])
        thrusters.updateEffectorMassProps(time)
        thrusters.updateContributions(time, contributions, [0, 0, 0], [0, 0, rate], [0, 0, 0])
        flow = factor * nozzle.MaxThrust / (STANDARD_GRAVITY * nozzle.steadyIsp)
        force = factor * nozzle.MaxThrust * (1 + nozzle.thrusterMagDisp)
        assert thrusters.mDotTotal == pytest.approx(flow)
        torque_z = -ARM * force - flow * rate * (ARM**2 + nozzle.areaNozzle / (4 * math.pi))
        np.testing.assert_allclose(
            np.ravel(contributions.vecTrans), [force + 2 * flow * rate * ARM, 0, 0], rtol=1e-12
        )
        np.testing.assert_allclose(
            np.ravel(contributions.vecRot), [factor * nozzle.MaxSwirlTorque, 0, torque_z], rtol=1e-12
        )
        # Trial stages must leave the accepted loads at their initial values.
        np.testing.assert_array_equal(np.ravel(thrusters.forceOnBody_B), np.zeros(3))
        np.testing.assert_array_equal(np.ravel(thrusters.torqueOnBodyPntB_B), np.zeros(3))


def test_trial_factor_does_not_enable_short_firing():
    """A discarded stage must not make an idle nozzle accept a request below its minimum on-time."""
    sc = spacecraft.Spacecraft()
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.MinOnTime = 0.1  # [s]
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    sc.Reset(0)
    state = sc.dynManager.getStateObject(thrusters.nameOfKappaState)
    state.setState([[0.5]])  # [-] trial factor
    thrusters.computeDerivatives(0.5, [0, 0, 0], [0, 0, 0], [0, 0, 0])  # [s]
    state.setState([[0.0]])  # [-] restore the idle state

    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [0.05]  # [s]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    thrusters.UpdateState(0)
    sc.UpdateState(macros.sec2nano(0.025))  # [s] halfway through the rejected request
    assert state.getState()[0][0] == 0.0


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorEuler, svIntegrators.svIntegratorRK4,
                                    svIntegrators.svIntegratorRKF45, svIntegrators.svStochasticIntegratorSOSRI])
@pytest.mark.parametrize("shutdown", [False, True], ids=["startup", "shutdown"])
@pytest.mark.parametrize("case", ["center", "offset", "external", "tank-first", "tank-last"])
@pytest.mark.parametrize("steps", [1, 16])
def test_transient_impulse(method, shutdown, case, steps):
    """Check impulse and endpoint loads independently of step size, mount and tank registration order."""
    sim = SimulationBaseClass.SimBaseClass()
    period = macros.sec2nano(DURATION / steps)  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("dynamics", period))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    sc.hub.IHubPntBc_B = (HUB_INERTIA * np.eye(3)).tolist()
    sc.setIntegrator(method(sc))

    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    if case == "offset":
        nozzle.thrLoc_B = [0, ARM, 0]  # [m]
    if case == "external":
        # Supply the relative geometry only at the initial tick.
        pose = messaging.SCStatesMsgPayload()
        pose.r_BN_N = [0, ARM, 0]  # [m]
        thrusters.addThruster(nozzle, messaging.SCStatesMsg().write(pose))
    else:
        thrusters.addThruster(nozzle)
    initial = 1.0 if shutdown else 0.0  # [-]
    thrusters.kappaInit = messaging.DoubleVector([initial])
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [0.0 if shutdown else 10.0]  # [s] no switching within the interval
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    sim.AddModelToTask("dynamics", sc, 3)
    sim.AddModelToTask("dynamics", thrusters, 2)
    if case in ("tank-first", "tank-last"):
        tank = fuelTank.FuelTank()
        model = fuelTank.FuelTankModelConstantVolume()
        model.propMassInit = 20.0  # [kg]
        model.radiusTankInit = 0.5  # [m]
        tank.setTankModel(model)
        tank.addThrusterSet(thrusters)
        sim.AddModelToTask("dynamics", tank, 1)
        effectors = (tank, thrusters) if case == "tank-first" else (thrusters, tank)
    else:
        effectors = (thrusters,)
    for effector in effectors:
        sc.addStateEffector(effector)

    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(DURATION))
    sim.ExecuteSimulation()
    motion = sc.scStateOutMsg.read()
    if case == "center":
        impulse = HUB_MASS * motion.v_CN_N[0]
    elif case in ("offset", "external"):
        impulse = -HUB_INERTIA * motion.omega_BN_B[2] / ARM
    else:
        consumed = model.propMassInit - tank.fuelTankOutMsg.read().fuelMass
        impulse = consumed * STANDARD_GRAVITY * nozzle.steadyIsp

    decay = math.exp(-nozzle.cutoffFrequency * DURATION)
    expected_factor = decay if shutdown else 1.0 - decay
    tail = (1.0 - decay) / nozzle.cutoffFrequency
    expected_impulse = nozzle.MaxThrust * (tail if shutdown else DURATION - tail)
    tolerance = 1e-10 if case.startswith("tank") else 1e-13  # [N*s]
    assert impulse == pytest.approx(expected_impulse, abs=tolerance, rel=0)
    factor = sc.dynManager.getStateObject(thrusters.nameOfKappaState).getState()[0][0]
    assert factor == pytest.approx(expected_factor, abs=2e-15, rel=0)
    output = thrusters.thrusterOutMsgs[0].read()
    assert output.thrustFactor == factor
    assert output.thrustForce == pytest.approx(nozzle.MaxThrust * factor)  # [N]
    np.testing.assert_allclose(np.ravel(thrusters.forceOnBody_B), output.thrustForce_B)
    np.testing.assert_allclose(np.ravel(thrusters.torqueOnBodyPntB_B), output.thrustTorquePntB_B)


def _pulse_simulation(method, priority, with_tank=False, actuator_period=None):
    """Schedule a centered nozzle and return the live objects for successive ticks."""
    sim = SimulationBaseClass.SimBaseClass()
    period = macros.sec2nano(0.1)  # [ns]
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("dynamics", period))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    sc.hub.IHubPntBc_B = (HUB_INERTIA * np.eye(3)).tolist()
    sc.setIntegrator(method(sc))
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    thrusters.addThruster(_nozzle())
    sc.addStateEffector(thrusters)
    sim.AddModelToTask("dynamics", sc, 3)
    if actuator_period is None:
        sim.AddModelToTask("dynamics", thrusters, priority)
    else:
        process.addTask(sim.CreateNewTask("actuators", actuator_period))
        sim.AddModelToTask("actuators", thrusters, priority)
    tank = None
    if with_tank:
        tank = fuelTank.FuelTank()
        model = fuelTank.FuelTankModelConstantVolume()
        model.propMassInit = 20.0  # [kg]
        model.radiusTankInit = 0.5  # [m]
        tank.setTankModel(model)
        tank.addThrusterSet(thrusters)
        sc.addStateEffector(tank)
        sim.AddModelToTask("dynamics", tank, 1)
    return sim, sc, thrusters, tank


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorRK4, svIntegrators.svIntegratorRKF45,
                                     svIntegrators.svStochasticIntegratorSOSRI])
@pytest.mark.parametrize("duration", [0.015, 0.099, 0.100])  # [s] short pulse, near and at the endpoint
@pytest.mark.parametrize("with_tank", [False, True], ids=["impulse", "fuel"])
def test_pulse_cutoff(method, duration, with_tank):
    """The mean drives the integrated load while accepted force and mass flow use the endpoint."""
    sim, sc, thrusters, tank = _pulse_simulation(method, 2, with_tank)
    nozzle = thrusters.getThrusterAt(0)
    nozzle.cutoffFrequency = 10.0  # [rad/s]
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [duration]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    sim.InitializeSimulation()
    step = 0.1  # [s]
    previous = 0.0  # [N*s]
    for time in (step, 2 * step):
        sim.ConfigureStopTime(macros.sec2nano(time))
        sim.ExecuteSimulation()
        factor = thrusters.thrusterOutMsgs[0].read().thrustFactor
        expected = -math.expm1(-nozzle.cutoffFrequency * duration)
        expected *= math.exp(-nozzle.cutoffFrequency * (time - duration))
        assert factor == pytest.approx(expected, abs=2e-15, rel=0)
        endpoint_force = nozzle.MaxThrust * expected
        endpoint_flow = endpoint_force / (STANDARD_GRAVITY * nozzle.steadyIsp)
        assert thrusters.thrusterOutMsgs[0].read().thrustForce == pytest.approx(endpoint_force, rel=1e-13)
        assert thrusters.mDotTotal == pytest.approx(endpoint_flow, rel=1e-13)
        if with_tank:
            assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-endpoint_flow, rel=1e-13)
            consumed = 20.0 - tank.fuelTankOutMsg.read().fuelMass  # [kg]
            impulse = consumed * STANDARD_GRAVITY * nozzle.steadyIsp
        else:
            impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
        assert impulse > previous
        integrated = duration - expected / nozzle.cutoffFrequency
        assert impulse == pytest.approx(nozzle.MaxThrust * integrated, abs=2e-11, rel=0)  # [N*s]
        previous = impulse


def test_first_command_after_unlinked_update():
    """A synthetic zero request leaves the same tick available for a real command."""
    sim, sc, thrusters, _ = _pulse_simulation(svIntegrators.svIntegratorRK4, 2)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(0.1))  # [ns]
    sim.ExecuteSimulation()
    duration = 0.2  # [s]
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [duration]
    message = messaging.THRArrayOnTimeCmdMsg().write(command, sim.TotalSim.CurrentNanos)
    thrusters.cmdsInMsg.subscribeTo(message)
    sim.ConfigureStopTime(macros.sec2nano(0.4))  # [ns]
    sim.ExecuteSimulation()
    # The actuator runs after the spacecraft. Only 0.1 s remains when it first reads the request.
    remaining = 0.1  # [s]
    nozzle = thrusters.getThrusterAt(0)
    omega = nozzle.cutoffFrequency
    factor = -math.expm1(-omega * remaining) * math.exp(-omega * remaining)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * (remaining - factor / omega), abs=1e-14)


@pytest.mark.parametrize("duration", [0.020, 1.0])  # [s] already expired or still firing at reset
@pytest.mark.parametrize("restart", [False, True])
def test_actuator_reset_during_spacecraft_step(duration, restart):
    """A reset preserves elapsed thrust, cancels the remainder and accepts a new write at the reset tick."""
    period = macros.sec2nano(0.020)  # [ns]
    sim, sc, thrusters, _ = _pulse_simulation(svIntegrators.svIntegratorRK4, 2, actuator_period=period)
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    sim.InitializeSimulation()
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [duration]
    message.write(command, period)
    sim.ConfigureStopTime(3 * period)
    sim.ExecuteSimulation()
    sim.ResetTask("actuators")
    if restart:
        command.OnTimeRequest = [0.020]  # [s]
        message.write(command, sim.TotalSim.CurrentNanos)
    sim.ConfigureStopTime(5 * period)
    sim.ExecuteSimulation()
    nozzle = thrusters.getThrusterAt(0)
    omega = nozzle.cutoffFrequency
    elapsed = min(duration, 0.040)  # [s] firing from 20 ms until cutoff or the 60 ms reset
    factor = -math.expm1(-omega * elapsed) * math.exp(-omega * (0.080 - elapsed))
    if restart:
        factor += -math.expm1(-omega * 0.020) * math.exp(-omega * 0.020)  # [s] 60 to 80 ms
        elapsed += 0.020  # [s]
    assert thrusters.thrusterOutMsgs[0].read().thrustFactor == pytest.approx(factor, abs=1e-14)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * (elapsed - factor / omega), abs=1e-14)


class _PulsePublisher(sysModel.SysModel):
    """Command a long firing at the first positive tick and cancel it at the next tick."""

    def __init__(self):
        super().__init__()
        self.ModelTag = "pulsePublisher"
        self.output = messaging.THRArrayOnTimeCmdMsg()

    def UpdateState(self, current_time):
        """Publish the command with the scheduler's actual write time."""
        command = messaging.THRArrayOnTimeCmdMsgPayload()
        command.OnTimeRequest = [10.0 if current_time == macros.sec2nano(0.1) else 0.0]  # [s]
        self.output.write(command, current_time)


@pytest.mark.parametrize("priority", [2, 4], ids=["spacecraft-first", "thruster-first"])
def test_command_priority(priority):
    """Neither the start nor cancellation of a pulse can change the preceding interval."""
    sim, sc, thrusters, _ = _pulse_simulation(svIntegrators.svIntegratorRK4, priority)
    publisher = _PulsePublisher()
    sim.AddModelToTask("dynamics", publisher, 5)
    thrusters.cmdsInMsg.subscribeTo(publisher.output)
    sim.InitializeSimulation()
    nozzle = thrusters.getThrusterAt(0)
    step = 0.1  # [s]
    rising = -math.expm1(-nozzle.cutoffFrequency * step)
    for tick, expected in enumerate([0.0, rising, rising * (1.0 - rising)], start=1):
        sim.ConfigureStopTime(tick * macros.sec2nano(step))
        sim.ExecuteSimulation()
        factor = thrusters.thrusterOutMsgs[0].read().thrustFactor
        impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
        on_time = 0.0 if tick == 1 else step  # [s]
        assert factor == pytest.approx(expected, abs=2e-15, rel=0)
        assert impulse == pytest.approx(nozzle.MaxThrust * (on_time - factor / nozzle.cutoffFrequency),
                                        abs=1e-14, rel=0)  # [N*s]


@pytest.mark.parametrize("schedule", ["unscheduled", "disabled", "slower"])
def test_command_sampling(schedule):
    """Only the actuator task reads commands. Accepted burns run to their original cutoff while disabled."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    step = macros.sec2nano(0.1)  # [ns]
    process.addTask(sim.CreateNewTask("dynamics", step))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    sim.AddModelToTask("dynamics", sc)
    if schedule != "unscheduled":
        period = 3 * step if schedule == "slower" else step
        process.addTask(sim.CreateNewTask("actuators", period))
        sim.AddModelToTask("actuators", thrusters)
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    duration = 0.15  # [s]
    command.OnTimeRequest = [duration]
    message.write(command, 0)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()
    if schedule == "disabled":
        sim.disableTask("actuators")

    # An unread renewal must neither start an idle nozzle nor extend an accepted burn.
    command.OnTimeRequest = [1.0]  # [s]
    message.write(command, step)
    sim.ConfigureStopTime(2 * step)
    sim.ExecuteSimulation()
    on_time = 0.0 if schedule == "unscheduled" else duration
    elapsed = 2 * step * macros.NANO2SEC
    expected = -math.expm1(-on_time) * math.exp(on_time - elapsed)  # omega = 1 rad/s
    assert thrusters.thrusterOutMsgs[0].read().thrustFactor == pytest.approx(expected, abs=1e-14)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * (on_time - expected), abs=1e-14, rel=0)  # [N*s]
    if schedule == "disabled":
        sim.enableTask("actuators")
    sim.ConfigureStopTime(4 * step)
    sim.ExecuteSimulation()
    if schedule == "unscheduled":
        assert sc.scStateOutMsg.read().v_CN_N[0] == 0.0
    else:
        # At 300 ms the task sees the renewal. It cannot change motion during the preceding 100 ms.
        at_read = expected * math.exp(-step * macros.NANO2SEC)
        final = 1 - (1 - at_read) * math.exp(-step * macros.NANO2SEC)
        assert thrusters.thrusterOutMsgs[0].read().thrustFactor == pytest.approx(final, rel=1e-13)
        # The 1 s renewal expires at 1.1 s even though it was first read at 0.3 s.
        sim.ConfigureStopTime(12 * step)
        sim.ExecuteSimulation()
        at_cutoff = 1 - (1 - at_read) * math.exp(-8 * step * macros.NANO2SEC)
        factor = thrusters.thrusterOutMsgs[0].read().thrustFactor
        assert factor == pytest.approx(at_cutoff * math.exp(-step * macros.NANO2SEC), rel=1e-13)


@pytest.mark.parametrize("start_ms", [0, 20])  # [ms] accepted or queued start
@pytest.mark.parametrize("disconnect", [False, True], ids=["zero", "unlinked"])
def test_midstep_cancellation(start_ms, disconnect):
    """An unlinked input cancels at the actuator tick just like an explicit zero request."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.cutoffFrequency = 10.0  # [rad/s]
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    output = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(output)
    sc.Reset(0)
    start = start_ms * 1e-3  # [s]
    stop = 0.060  # [s]
    end = 0.100  # [s]
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0]  # [s]
    output.write(command, macros.sec2nano(start))
    thrusters.UpdateState(macros.sec2nano(start))
    if disconnect:
        thrusters.cmdsInMsg.unsubscribe()
    else:
        command.OnTimeRequest = [0.0]  # [s]
        output.write(command, macros.sec2nano(stop))
    thrusters.UpdateState(macros.sec2nano(stop))
    sc.UpdateState(macros.sec2nano(end))

    omega = nozzle.cutoffFrequency
    factor = -math.expm1(-omega * (stop - start)) * math.exp(-omega * (end - stop))
    assert thrusters.thrusterOutMsgs[0].read().thrustFactor == pytest.approx(factor, rel=1e-13)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * (stop - start - factor / omega), rel=1e-13)  # [N*s]


def test_unlink_before_future_request():
    """Do not restart the nozzle from a future-dated request after the publisher disconnects."""
    sc = spacecraft.Spacecraft()
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    thrusters.addThruster(_nozzle())
    sc.addStateEffector(thrusters)
    sc.Reset(0)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0]  # [s]
    future = macros.sec2nano(0.08)  # [ns]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command, future))
    thrusters.UpdateState(0)
    thrusters.cmdsInMsg.unsubscribe()
    thrusters.UpdateState(macros.sec2nano(0.06))  # [s]
    sc.UpdateState(macros.sec2nano(0.1))  # [s]
    assert thrusters.thrusterOutMsgs[0].read().thrustFactor == 0.0
    assert sc.scStateOutMsg.read().v_BN_N[0] == 0.0  # [m/s]


def test_reset_discards_external_mount():
    """A previous run's mount must not produce a load or consume fuel during a new run."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    mount = messaging.SCStatesMsg()
    pose = messaging.SCStatesMsgPayload()
    mount.write(pose, 0)
    hub = _nozzle()
    external = _nozzle()
    external.thrDir_B = [0, 1, 0]  # [-]
    hub.cutoffFrequency = external.cutoffFrequency = 0.0  # [rad/s] hold both factors
    thrusters.addThruster(hub)
    thrusters.addThruster(external, mount)
    thrusters.kappaInit = messaging.DoubleVector([1.0, 1.0])  # [-]
    sc.addStateEffector(thrusters)
    step = macros.sec2nano(0.1)  # [ns]
    sc.Reset(0)
    mount.write(pose, 2 * step)
    sc.UpdateState(2 * step)
    np.testing.assert_allclose(np.ravel(thrusters.forceOnBody_B), [hub.MaxThrust, external.MaxThrust, 0])
    reader = thrusters.thrusterOutMsgs[1].addSubscriber()
    assert reader.isWritten() and reader.timeWritten() == 2 * step

    thrusters.Reset(0)
    sc.Reset(0)
    assert not reader.isWritten()
    assert reader.timeWritten() == 0  # [ns]
    assert reader().thrustForce == 0.0  # [N]
    sc.UpdateState(step)
    assert not reader.isWritten()
    np.testing.assert_allclose(np.ravel(thrusters.forceOnBody_B), [hub.MaxThrust, 0, 0])
    assert sc.scStateOutMsg.read().v_BN_N[1] == 0.0  # [m/s]
    assert thrusters.mDotTotal == pytest.approx(hub.MaxThrust / (STANDARD_GRAVITY * hub.steadyIsp))
    sc.UpdateState(2 * step)
    assert sc.scStateOutMsg.read().v_BN_N[1] == 0.0  # [m/s] no retroactive impulse
    assert reader.isWritten() and reader.timeWritten() == 2 * step
    assert reader().thrustForce == pytest.approx(external.MaxThrust)


@pytest.mark.parametrize("tank_first", [False, True])
@pytest.mark.parametrize("epoch", [0, 1_000_000_007])  # [ns]
def test_mounted_initial_mass_flow(tank_first, epoch):
    """Match reset-time poses through the first step and reject a future pose without using fuel."""
    def run(mount_time):
        sc = spacecraft.Spacecraft()
        sc.hub.mHub = HUB_MASS
        sc.hub.IHubPntBc_B = (HUB_INERTIA * np.eye(3)).tolist()
        sc.hub.v_CN_NInit = [1.0, 2.0, 3.0]  # [m/s]
        mount = messaging.SCStatesMsg()
        pose = messaging.SCStatesMsgPayload()
        if mount_time == "before-reset":
            mount.write(pose, epoch)
        elif mount_time == "future":
            mount.write(pose, epoch + 1)  # [ns]
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        nozzle = _nozzle()
        if mount_time != "hub":
            thrusters.addThruster(nozzle, mount)
        else:
            thrusters.addThruster(nozzle)
        thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
        tank = fuelTank.FuelTank()
        model = fuelTank.FuelTankModelConstantVolume()
        model.propMassInit = 20.0  # [kg]
        model.radiusTankInit = 0.5  # [m]
        tank.setTankModel(model)
        tank.setR_TB_B([2.0, 0.0, 0.0])  # [m]
        tank.addThrusterSet(thrusters)
        for effector in ((tank, thrusters) if tank_first else (thrusters, tank)):
            sc.addStateEffector(effector)
        owner = sc
        if mount_time == "secondary":
            owner = spacecraft.Spacecraft()
            owner.syncDynamicsIntegration(sc)
            owner.Reset(epoch)
        thrusters.Reset(epoch)
        sc.Reset(epoch)
        flow = nozzle.MaxThrust / (STANDARD_GRAVITY * nozzle.steadyIsp)  # [kg/s]
        rate = -flow if mount_time in ("hub", "before-reset") else 0.0  # [kg/s]
        for at_reset in (True, False):
            if not at_reset:
                if mount_time == "after-reset":
                    mount.write(pose, epoch)
                    rate = -flow
                owner.UpdateState(epoch)
            np.testing.assert_allclose(sc.dynManager.getPropertyReference("mDot_SC"), rate, rtol=1e-13)
            assert tank.effProps.mEffDot == pytest.approx(rate)
            state = sc.scStateOutMsg.read()
            np.testing.assert_allclose(state.v_CN_N, np.ravel(sc.hub.v_CN_NInit), rtol=0, atol=1e-15)
            np.testing.assert_array_equal(state.TotalAccumDV_CN_N, np.zeros(3))
        if mount_time in ("before-step", "secondary"):
            mount.write(pose, epoch)
            thrusters.UpdateState(epoch)
            if mount_time == "secondary":
                # The secondary can republish before the primary advances either spacecraft.
                sc.UpdateState(epoch)
                state = sc.scStateOutMsg.read()
                np.testing.assert_allclose(state.v_CN_N, np.ravel(sc.hub.v_CN_NInit), rtol=0, atol=1e-15)
                np.testing.assert_array_equal(state.TotalAccumDV_CN_N, np.zeros(3))
            sc.computeEnergyMomentum(epoch * macros.NANO2SEC)
            expected_energy = 0.5 * (HUB_MASS + model.propMassInit) * np.linalg.norm(sc.hub.v_CN_NInit)**2  # [J]
            assert sc.totOrbEnergy == pytest.approx(expected_energy, rel=1e-14)
        end = epoch + macros.sec2nano(0.1)  # [ns]
        owner.UpdateState(end)
        tank.UpdateState(end)
        if mount_time == "future":
            assert tank.fuelTankOutMsg.read().fuelMass == model.propMassInit
            assert thrusters.mDotTotal == 0.0  # [kg/s]
        return sc.scStateOutMsg.read().v_CN_N

    expected = run("hub")
    for timing in ("before-reset", "after-reset", "before-step", "secondary"):
        np.testing.assert_allclose(run(timing), expected, rtol=0, atol=1e-14, err_msg=timing)
    np.testing.assert_allclose(run("future"), [1.0, 2.0, 3.0], rtol=0, atol=1e-14)  # [m/s]


def test_initial_mount_preserves_pending_joint_lock():
    """Matching several nozzles must leave a pending joint lock for the next dynamics step."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    sc.hub.IHubPntBc_B = (HUB_INERTIA * np.eye(3)).tolist()
    sc.hub.v_CN_NInit = [0, 1, 0]  # [m/s]
    joint = spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector()
    joint.mass = 1.0  # [kg]
    joint.IPntSc_S = np.eye(3).tolist()  # [kg*m^2]
    joint.sHat_S = [0, 0, 1]  # [-]
    joint.thetaDotInit = 1.0  # [rad/s]
    lock = messaging.ArrayEffectorLockMsgPayload()
    source = messaging.ArrayEffectorLockMsg().write(lock)
    joint.motorLockInMsg.subscribeTo(source)
    sc.addStateEffector(joint)
    mount = messaging.SCStatesMsg()
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    thrusters.addThruster(_nozzle(), mount)
    thrusters.addThruster(_nozzle(), mount)
    thrusters.kappaInit = messaging.DoubleVector([1.0, 1.0])  # [-]
    sc.addStateEffector(thrusters)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = 20.0  # [kg]
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    tank.setR_TB_B([0, 1.5, 0])  # [m]
    tank.addThrusterSet(thrusters)
    sc.addStateEffector(tank)
    thrusters.Reset(0)
    sc.Reset(0)
    sc.UpdateState(0)
    lock.effectorLockFlag = [1]
    source.write(lock, 0)
    joint.UpdateState(0)
    rate = sc.dynManager.getStateObject(joint.nameOfThetaDotState)
    mount.write(messaging.SCStatesMsgPayload(), 0)
    thrusters.UpdateState(0)
    sc.writeOutputStateMessages(0)
    assert np.asarray(rate.getState()).item() == joint.thetaDotInit
    np.testing.assert_allclose(sc.scStateOutMsg.read().v_CN_N, [0, 1, 0], rtol=0, atol=1e-15)  # [m/s]
    sc.UpdateState(macros.sec2nano(0.1))  # [s]
    assert np.asarray(rate.getState()).item() == 0.0  # [rad/s]


@pytest.mark.parametrize("tank_first", [False, True])
@pytest.mark.parametrize("late", [False, True], ids=["before-spacecraft", "after-spacecraft"])
def test_first_mount_endpoint_flow(tank_first, late):
    """The first matched pose enables instantaneous flow without changing the completed step."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    mount = messaging.SCStatesMsg()
    thrusters.addThruster(nozzle, mount)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = 20.0  # [kg]
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    tank.setR_TB_B([0, 1.5, 0])  # [m]
    tank.addThrusterSet(thrusters)
    for effector in ((tank, thrusters) if tank_first else (thrusters, tank)):
        sc.addStateEffector(effector)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [1.0]  # [s]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    sc.Reset(0)
    thrusters.UpdateState(0)
    duration = 0.1  # [s]
    step = macros.sec2nano(duration)
    pose = messaging.SCStatesMsgPayload()
    if not late:
        mount.write(pose, step)
    sc.UpdateState(step)
    if late:
        assert thrusters.mDotTotal == 0.0  # [kg/s]
        mount.write(pose, step)
        thrusters.UpdateState(step)
    tank.UpdateState(step)
    factor = -math.expm1(-nozzle.cutoffFrequency * duration)
    steady_flow = nozzle.MaxThrust / (STANDARD_GRAVITY * nozzle.steadyIsp)
    assert thrusters.thrusterOutMsgs[0].read().thrustForce == pytest.approx(nozzle.MaxThrust * factor)
    assert thrusters.mDotTotal == pytest.approx(steady_flow * factor)
    assert tank.effProps.mEffDot == pytest.approx(-steady_flow * factor)
    assert tank.fuelTankOutMsg.read().fuelMassDot == pytest.approx(-steady_flow * factor)
    assert tank.fuelTankOutMsg.read().fuelMass == model.propMassInit
    np.testing.assert_array_equal(sc.scStateOutMsg.read().TotalAccumDV_BN_B, np.zeros(3))
    # Once time has advanced, a new mass rate changes the motion of C relative to B only.
    sc.UpdateState(step)
    np.testing.assert_array_equal(sc.scStateOutMsg.read().v_BN_N, np.zeros(3))
    assert sc.scStateOutMsg.read().v_CN_N[1] < 0.0  # [m/s]
    sc.UpdateState(2 * step)
    tank.UpdateState(2 * step)
    final = -math.expm1(-2 * nozzle.cutoffFrequency * duration)
    consumed = steady_flow * (duration - (final - factor) / nozzle.cutoffFrequency)
    assert model.propMassInit - tank.fuelTankOutMsg.read().fuelMass == pytest.approx(consumed, abs=1e-14)


def test_multiple_pending_commands():
    """Preserve two commands read between spacecraft ticks and both nozzles' individual cutoffs."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    thrusters.addThruster(_nozzle())
    thrusters.addThruster(_nozzle())
    sc.addStateEffector(thrusters)
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    epoch = 2**54  # [ns] beyond exact integer conversion to double
    sc.Reset(epoch)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    for offset, durations in [(0.02, [1.0, 0.01]), (0.06, [0.0, 0.02])]:  # [s]
        command.OnTimeRequest = durations
        tick = epoch + macros.sec2nano(offset)
        message.write(command, tick)
        thrusters.UpdateState(tick)

    sc.UpdateState(epoch + macros.sec2nano(0.1))  # [s]
    # The first nozzle fires from 20 to 60 ms. The second fires at 20–30 ms and 60–80 ms.
    factors = [output.read().thrustFactor for output in thrusters.thrusterOutMsgs]
    first = -math.expm1(-0.04) * math.exp(-0.04)
    second = -math.expm1(-0.01) * math.exp(-0.07) - math.expm1(-0.02) * math.exp(-0.02)
    np.testing.assert_allclose(factors, [first, second], atol=2e-15, rtol=0)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    nozzle = thrusters.getThrusterAt(0)
    total_on_time = 0.07  # [s]
    assert impulse == pytest.approx(nozzle.MaxThrust * (total_on_time - sum(factors) / nozzle.cutoffFrequency),
                                    abs=1e-14, rel=0)  # [N*s]


@pytest.mark.parametrize("method", [svIntegrators.svStochasticIntegratorMayurama,
                                    svIntegrators.svStochasticIntegratorSOSRI,
                                    svIntegrators.svStochasticIntegratorDRI1])
@pytest.mark.parametrize("replay", [False, True], ids=["seeded", "prescribed"])
def test_synchronized_noise(method, replay):
    """A pulse on a secondary preserves the primary's noise sequence, including auxiliary increments."""
    def run(request):
        primary = spacecraft.Spacecraft()
        secondary = spacecraft.Spacecraft()
        primary.hub.mHub = secondary.hub.mHub = HUB_MASS
        integrator = method(primary)
        integrator.setRNGSeed(1753)
        if replay:
            generator = svIntegrators.PrescribedGaussianNoiseGenerator()
            generator.pushStep([0.5], [-0.3])  # [sqrt(s)]
            generator.pushStep([-0.1], [0.4])  # [sqrt(s)]
            integrator.setNoiseGenerator(generator)
        primary.setIntegrator(integrator)
        noise = meanRevertingNoiseStateEffector.MeanRevertingNoiseStateEffector()
        noise.setTimeConstant(2.0)  # [s]
        noise.setStationaryStd(1.0)  # [-]
        primary.addStateEffector(noise)
        primary.syncDynamicsIntegration(secondary)
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        nozzle = _nozzle()
        nozzle.MinOnTime = 0.010  # [s]
        thrusters.addThruster(nozzle)
        secondary.addStateEffector(thrusters)
        message = messaging.THRArrayOnTimeCmdMsg()
        thrusters.cmdsInMsg.subscribeTo(message)
        primary.Reset(0)
        secondary.Reset(0)
        primary.UpdateState(0)
        if request is not None:
            command = messaging.THRArrayOnTimeCmdMsgPayload()
            command.OnTimeRequest = [request]
            tick = macros.sec2nano(0.04)  # [ns] between spacecraft updates
            message.write(command, tick)
            thrusters.UpdateState(tick)
        samples = []
        for i in (1, 2):
            time = 0.1 * i  # [s]
            primary.UpdateState(macros.sec2nano(time))
            samples.append(noise.getStateValue())
            if replay:
                assert generator.remaining() == 2 - i
            on_time = request if request and request >= nozzle.MinOnTime else 0.0  # [s]
            factor = -math.expm1(-on_time) * math.exp(-(time - 0.04 - on_time))  # omega = 1 rad/s
            impulse = HUB_MASS * secondary.scStateOutMsg.read().v_CN_N[0]
            assert impulse == pytest.approx(nozzle.MaxThrust * (on_time - factor), abs=1e-14, rel=0)  # [N*s]
        return samples

    reference = run(None)
    if replay:
        # A weak method can map small Gaussian draws to exactly zero. The prescribed first draw is large.
        assert reference[0] != 0.0
    for request in (0.0, 0.005, 0.015):  # [s] idle, below the minimum, then a complete pulse within one step
        assert run(request) == reference


@pytest.mark.parametrize("omega, initial, duration, end_tick", [
    (0.0, 0.25, 0.015, 100_000_000),  # [rad/s], [-], [s], [ns] frozen response
    (1.0, 0.0, 1e-9, 1),              # [rad/s], [-], [s], [ns] very short startup
    (1000.0, 0.0, 0.015, 100_000_000),  # [rad/s], [-], [s], [ns] almost complete shutdown
])
def test_response_limits(omega, initial, duration, end_tick):
    """Resolve very short startups, long decays and the zero-frequency limit."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.cutoffFrequency = omega
    thrusters.addThruster(nozzle)
    thrusters.kappaInit = messaging.DoubleVector([initial])
    sc.addStateEffector(thrusters)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    command.OnTimeRequest = [duration]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    sc.Reset(0)
    thrusters.UpdateState(0)
    sc.UpdateState(end_tick)
    elapsed = end_tick * macros.NANO2SEC
    if omega == 0:
        factor = initial
        integrated = elapsed * initial
    else:
        factor = -math.expm1(-omega * duration) * math.exp(-omega * (elapsed - duration))
        # Independent small-time expansion avoids cancellation in the reference impulse.
        integrated = (omega * elapsed**2 / 2 - omega**2 * elapsed**3 / 6
                      if end_tick == 1 else duration - factor / omega)
    output = thrusters.thrusterOutMsgs[0].read()
    assert output.thrustFactor == pytest.approx(factor, rel=1e-13, abs=0)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * integrated, rel=1e-13, abs=0)  # [N*s]


@pytest.mark.parametrize("omega", [-1.0, math.nan, math.inf])  # [rad/s]
def test_invalid_frequency(omega):
    """A nonphysical rate must be rejected before the first forward step."""
    sim, _, thrusters, _ = _pulse_simulation(svIntegrators.svIntegratorRK4, 2)
    thrusters.getThrusterAt(0).cutoffFrequency = omega
    sim.InitializeSimulation()
    with pytest.raises(BasiliskError, match="cutoffFrequency"):
        sim.ConfigureStopTime(macros.sec2nano(0.1))  # [s]
        sim.ExecuteSimulation()


def test_minimum_request_during_pulse():
    """A subminimum renewal uses the analytical response at the request time."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.MinOnTime = 0.010  # [s]
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    message = messaging.THRArrayOnTimeCmdMsg()
    thrusters.cmdsInMsg.subscribeTo(message)
    sc.Reset(0)
    for time, duration in [(0.02, 0.1), (0.04, 0.005)]:  # [s] write time, requested duration
        command = messaging.THRArrayOnTimeCmdMsgPayload()
        command.OnTimeRequest = [duration]
        message.write(command, macros.sec2nano(time))
        thrusters.UpdateState(macros.sec2nano(time))
    sc.UpdateState(macros.sec2nano(0.1))  # [s]
    # The second command replaces the first cutoff, ending the burn at 45 ms.
    expected = -math.expm1(-0.025) * math.exp(-0.055)
    assert thrusters.thrusterOutMsgs[0].read().thrustFactor == pytest.approx(expected, rel=1e-14)
    impulse = HUB_MASS * sc.scStateOutMsg.read().v_CN_N[0]
    assert impulse == pytest.approx(nozzle.MaxThrust * (0.025 - expected), rel=1e-13)  # [N*s]


def test_pulse_spin_reaction():
    """The circular exit removes angular momentum at the mean flow and instantaneous hub rate."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    inertia = 0.01  # [kg*m^2]
    rate = 0.2  # [rad/s]
    sc.hub.IHubPntBc_B = (inertia * np.eye(3)).tolist()
    sc.hub.omega_BN_BInit = [rate, 0, 0]
    thrusters = thrusterStateEffector.ThrusterStateEffector()
    nozzle = _nozzle()
    nozzle.updateOnly = False
    nozzle.areaNozzle = 0.04  # [m^2]
    nozzle.cutoffFrequency = 10.0  # [rad/s]
    thrusters.addThruster(nozzle)
    sc.addStateEffector(thrusters)
    command = messaging.THRArrayOnTimeCmdMsgPayload()
    duration = 0.015  # [s]
    elapsed = 0.1  # [s]
    command.OnTimeRequest = [duration]
    thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
    sc.Reset(0)
    thrusters.UpdateState(0)
    sc.UpdateState(macros.sec2nano(elapsed))
    factor = -math.expm1(-nozzle.cutoffFrequency * duration) * math.exp(-nozzle.cutoffFrequency * (elapsed - duration))
    impulse = nozzle.MaxThrust * (duration - factor / nozzle.cutoffFrequency)
    mass = impulse / (STANDARD_GRAVITY * nozzle.steadyIsp)
    expected = rate * math.exp(-mass * nozzle.areaNozzle / (2 * math.pi * inertia))
    assert sc.scStateOutMsg.read().omega_BN_B[0] == pytest.approx(expected, abs=1e-14, rel=0)
    np.testing.assert_array_equal(thrusters.thrusterOutMsgs[0].read().thrustTorquePntB_B, np.zeros(3))


@pytest.mark.parametrize("method", [svIntegrators.svIntegratorRK4, svIntegrators.svIntegratorRKF45,
                                    svIntegrators.svStochasticIntegratorSOSRI])
def test_opposing_torque_attitude(method):
    """Recover the finite rotation of two opposing pulses with zero net angular impulse."""
    elapsed = 0.1  # [s]
    omega = 10.0  # [rad/s]
    inertia = 1.0  # [kg*m^2]
    arm = 1.0  # [m]
    thrust = 1.0  # [N]
    # The positive nozzle decays from this factor while the negative nozzle starts up.
    # Their normalized torque is (1 + initial) exp(-omega t) - 1, with zero integral.
    initial = omega * elapsed / -math.expm1(-omega * elapsed) - 1
    # Integrate (elapsed - t) times that torque to obtain the continuous final angle.
    moment = (1 + initial) * (elapsed / omega + math.expm1(-omega * elapsed) / omega**2) - elapsed**2 / 2
    expected_angle = thrust * arm * moment / inertia
    errors = []
    for steps in (1, 4, 8, 16):
        sc = spacecraft.Spacecraft()
        sc.hub.mHub = HUB_MASS
        sc.hub.IHubPntBc_B = (inertia * np.eye(3)).tolist()
        sc.setIntegrator(method(sc))
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        for sign in (1, -1):
            nozzle = _nozzle()
            nozzle.thrLoc_B = [arm, 0, 0]  # [m]
            nozzle.thrDir_B = [0, sign, 0]  # [-]
            nozzle.MaxThrust = thrust
            nozzle.cutoffFrequency = omega
            thrusters.addThruster(nozzle)
        thrusters.kappaInit = messaging.DoubleVector([initial, 0.0])
        sc.addStateEffector(thrusters)
        command = messaging.THRArrayOnTimeCmdMsgPayload()
        command.OnTimeRequest = [0.0, elapsed]  # [s]
        thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
        sc.Reset(0)
        thrusters.UpdateState(0)
        for tick in range(1, steps + 1):
            sc.UpdateState(tick * macros.sec2nano(elapsed) // steps)
        motion = sc.scStateOutMsg.read()
        assert abs(motion.omega_BN_B[2]) < 1e-13  # [rad/s]
        angle = 4 * math.atan(motion.sigma_BN[2])
        errors.append(abs(angle - expected_angle))

    # One mean torque cancels the entire maneuver. Halving a resolved step cuts the error by about four.
    assert errors[0] == pytest.approx(expected_angle, abs=1e-14, rel=0)  # [rad]
    assert errors[2] < 0.27 * errors[1]
    assert errors[3] < 0.27 * errors[2]
    assert errors[3] < 4e-6  # [rad]


def test_flexible_mode_response():
    r"""Compare the spring's displacement and velocity against the continuous forcing integral.

    For a centered axial spring and thrust, the relative displacement obeys
    :math:`\ddot\rho + \nu^2\rho = -F_{\max}\kappa(t)/m_{\rm hub}`.
    The complex response :math:`\dot\rho + i\nu\rho` combines the two states in velocity units.
    """
    elapsed = 0.1  # [s] one natural period
    duration = 0.015  # [s]
    omega = 10.0  # [rad/s] nozzle response rate
    frequency = 2 * math.pi / elapsed  # [rad/s] coupled natural frequency
    particle_mass = 1.0  # [kg]
    thrust = 2.0  # [N]
    pole = 1j * frequency
    # Convolve the continuous startup and decay with exp(i frequency (elapsed - t)).
    tail = -math.expm1(-omega * duration) * math.exp(-omega * (elapsed - duration))
    command_integral = -np.expm1(-pole * duration) / pole
    response = (np.exp(pole * elapsed) * command_integral - tail / omega) / (1 + pole / omega)
    expected = -thrust * response / HUB_MASS
    impulse = thrust * (duration - tail / omega)
    errors = []
    for steps in (1, 8, 16, 32):
        sc = spacecraft.Spacecraft()
        sc.hub.mHub = HUB_MASS
        sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
        integrator = svIntegrators.svIntegratorRKF45(sc)
        integrator.absTol = integrator.relTol = 1e-12
        sc.setIntegrator(integrator)
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        nozzle = _nozzle()
        nozzle.MaxThrust = thrust
        nozzle.cutoffFrequency = omega
        thrusters.addThruster(nozzle)
        sc.addStateEffector(thrusters)
        spring = linearSpringMassDamper.LinearSpringMassDamper()
        spring.massInit = particle_mass
        spring.k = frequency**2 / (1 / HUB_MASS + 1 / particle_mass)  # [N/m]
        spring.c = 0.0  # [N*s/m]
        spring.pHat_B = [1, 0, 0]  # [-]
        spring.rhoInit = 0.0  # [m]
        spring.rhoDotInit = 0.0  # [m/s]
        sc.addStateEffector(spring)
        command = messaging.THRArrayOnTimeCmdMsgPayload()
        command.OnTimeRequest = [duration]
        thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
        sc.Reset(0)
        thrusters.UpdateState(0)
        for tick in range(1, steps + 1):
            sc.UpdateState(tick * macros.sec2nano(elapsed) // steps)
        momentum = (HUB_MASS + particle_mass) * sc.scStateOutMsg.read().v_CN_N[0]
        assert momentum == pytest.approx(impulse, abs=1e-12, rel=0)  # [N*s]
        displacement = sc.dynManager.getStateObject(spring.nameOfRhoState).getState()[0][0]
        velocity = sc.dynManager.getStateObject(spring.nameOfRhoDotState).getState()[0][0]
        errors.append(abs((velocity + pole * displacement) / expected - 1))

    # Constant forcing over one full period leaves the oscillator at rest, even with tight tolerances.
    assert errors[0] == pytest.approx(1.0, abs=1e-5, rel=0)
    assert errors[2] < 0.3 * errors[1]
    assert errors[3] < 0.3 * errors[2]
    assert errors[3] < 0.006  # [-] relative error for this pulse with 32 samples per period


def test_rotating_spacecraft():
    """Reducing the task period resolves the rotation of the nozzle during the pulse."""
    rate = 1.0  # [rad/s] rotation about +Z
    omega = 10.0  # [rad/s] cutoff frequency
    duration = 0.015  # [s]
    # Integrate kappa(t) exp(i rate t) up to DURATION for a rigid body with spherical inertia.
    pole = 1j * rate
    tail = -math.expm1(-omega * duration) * math.exp(-omega * (DURATION - duration))
    integral = (omega * np.expm1(pole * duration) / pole - tail * np.exp(pole * DURATION)) / (omega - pole)
    errors = []
    for steps in (10, 100):
        sc = spacecraft.Spacecraft()
        sc.hub.mHub = HUB_MASS
        sc.hub.IHubPntBc_B = (HUB_INERTIA * np.eye(3)).tolist()
        sc.hub.omega_BN_BInit = [0, 0, rate]
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        nozzle = _nozzle()
        nozzle.cutoffFrequency = omega
        thrusters.addThruster(nozzle)
        sc.addStateEffector(thrusters)
        command = messaging.THRArrayOnTimeCmdMsgPayload()
        command.OnTimeRequest = [duration]
        thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(command))
        sc.Reset(0)
        thrusters.UpdateState(0)
        for i in range(1, steps + 1):
            sc.UpdateState(i * macros.sec2nano(DURATION / steps))
        vx, vy, _ = sc.scStateOutMsg.read().v_CN_N
        impulse = HUB_MASS * complex(vx, vy)
        errors.append(abs(impulse / (nozzle.MaxThrust * integral) - 1))
    assert errors[1] < errors[0]
    assert errors[1] < 1e-5  # [-] relative impulse error at a 10 ms task period


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__]))
