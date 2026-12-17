# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Distributed under the ISC license. See LICENSE.

"""Check command consumption by both spacecraft thruster effectors."""

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import spacecraft, thrusterDynamicEffector, thrusterStateEffector
from Basilisk.utilities import SimulationBaseClass


def run_scheduled_burn(module, write_ticks):
    """Record force and velocity for a mapping of publication ticks to command timestamps in ticks."""
    sim = SimulationBaseClass.SimBaseClass()
    step = 100_000_000  # [ns]
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg m^2]
    nozzle = module.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.MaxThrust = 1.0  # [N]
    nozzle.MinOnTime = 0.001  # [s]
    nozzle.steadyIsp = 220.0  # [s]
    if module is thrusterStateEffector:
        nozzle.cutoffFrequency = 1.0  # [1/s]
        effector = module.ThrusterStateEffector()
        effector.addThruster(nozzle)
        sc.addStateEffector(effector)
    else:
        effector = module.ThrusterDynamicEffector()
        effector.addThruster(nozzle)
        sc.addDynamicEffector(effector)
    command = messaging.THRArrayOnTimeCmdMsg()
    effector.cmdsInMsg.subscribeTo(command)
    sim.AddModelToTask("task", sc)
    sim.AddModelToTask("task", effector)
    sim.InitializeSimulation()
    data = messaging.THRArrayOnTimeCmdMsgPayload()
    data.OnTimeRequest = [0.25]  # [s]
    history = []
    for tick in range(8):
        if tick in write_ticks:
            command.write(data, write_ticks[tick] * step)
        sim.ConfigureStopTime(tick * step)
        sim.ExecuteSimulation()
        history.append([effector.thrusterOutMsgs[0].read().thrustForce,
                        sc.scStateOutMsg.read().v_BN_N[0]])  # [N, m/s]
    return np.array(history)


@pytest.mark.parametrize("module", [thrusterDynamicEffector, thrusterStateEffector])
def test_future_burn(module):
    """Waiting for a scheduled burn must give the same dynamics as an on-time write."""
    expected = run_scheduled_burn(module, {3: 3})
    early = run_scheduled_burn(module, {0: 3})
    np.testing.assert_array_equal(early[:3], 0.0)
    assert early[4, 0] > 0.0  # [N]
    assert early[-1, 1] > 0.0  # [m/s]
    np.testing.assert_array_equal(early, expected)

    # A future write overwritten before it is due must neither block the current burn nor fire later.
    replaced = run_scheduled_burn(module, {0: 6, 3: 3})
    np.testing.assert_array_equal(replaced, expected)


@pytest.mark.parametrize("module", [thrusterDynamicEffector, thrusterStateEffector])
@pytest.mark.parametrize("epoch", [0, 1_000_000_001, 2**53, 2**64 - 1])  # [ns]
def test_thruster_command_timestamps(module, epoch):
    """Accept increasing writes once and start a new history after an observed disconnect."""
    if module is thrusterStateEffector:
        effector = module.ThrusterStateEffector()
    else:
        effector = module.ThrusterDynamicEffector()
    effector.addThruster(module.THRSimConfig())
    command = messaging.THRArrayOnTimeCmdMsg()
    effector.cmdsInMsg.subscribeTo(command)
    effector.Reset(0)
    assert not effector.ReadInputs()

    data = messaging.THRArrayOnTimeCmdMsgPayload()
    data.OnTimeRequest = [0.25]  # [s]
    command.write(data, epoch)
    if epoch:
        assert not effector.ReadInputs(epoch - 1)
    assert effector.ReadInputs(epoch)
    assert effector.NewThrustCmds[0] == 0.25  # [s]
    assert not effector.ReadInputs()

    if epoch < 2**64 - 1:  # [ns]
        data.OnTimeRequest = [0.5]  # [s]
        command.write(data, epoch + 1)
        assert not effector.ReadInputs(epoch)
        assert effector.ReadInputs(epoch + 1)
        assert effector.NewThrustCmds[0] == 0.5  # [s]
        assert not effector.ReadInputs()

    command.write(data, 0)
    assert not effector.ReadInputs()
    effector.cmdsInMsg.unsubscribe()
    assert effector.ReadInputs()
    assert effector.NewThrustCmds[0] == 0.0  # [s]
    replacement = messaging.THRArrayOnTimeCmdMsg().write(data, 0)
    effector.cmdsInMsg.subscribeTo(replacement)
    assert effector.ReadInputs()
    assert not effector.ReadInputs()
