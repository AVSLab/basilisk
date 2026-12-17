# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Distributed under the ISC license. See LICENSE.

"""Check command consumption by both spacecraft thruster effectors."""

import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import thrusterDynamicEffector, thrusterStateEffector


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
    assert effector.ReadInputs()
    assert effector.NewThrustCmds[0] == 0.25  # [s]
    assert not effector.ReadInputs()

    if epoch < 2**64 - 1:  # [ns]
        data.OnTimeRequest = [0.5]  # [s]
        command.write(data, epoch + 1)
        assert effector.ReadInputs()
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
