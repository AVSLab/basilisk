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
# Integrated tests
#
# Purpose:  This script calls a series of opNav related simulation tutorials to ensure
# that they complete properly.
# Author:   Thibaud Teil
# Creation Date:  Feb 7, 2020
#


import ctypes
import importlib
import io
import inspect
import os
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from PIL import Image
from Basilisk import hasBuildFeature
from Basilisk.architecture import bskLogging
from Basilisk.utilities import macros, simHelpers
from Basilisk.utilities.pythonVariableLogger import PythonVariableLogger

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

sys.path.append(path + '/../../examples/OpNavScenarios/scenariosOpNav')
sys.path.append(path + '/../../examples/OpNavScenarios/')

import BSK_OpNav

testScripts = [
      'scenario_faultDetOpNav'
    , 'scenario_OpNavAttOD'
    , 'scenario_OpNavAttODLimb'
    , 'scenario_OpNavHeading'
    , 'scenario_OpNavOD'
    , 'scenario_OpNavODLimb'
    , 'scenario_OpNavPoint'
    , 'scenario_OpNavPointLimb'
    , 'scenario_CNNAttOD'
]


@pytest.mark.parametrize("mode, flags", [("-noDisplay", ["-batchmode"]), ("-directComm", [])])
def test_opnav_vizard_launch_mode(mode, flags):
    """Use Unity batch mode only for OpNav runs without a display."""
    simulation = SimpleNamespace(vizPath="Vizard Test/Vizard")
    scenario = BSK_OpNav.BSKScenario(simulation, showPlots=False)
    with patch.object(subprocess, "Popen") as launch:
        scenario.run_vizard(mode)

    launch.assert_called_once_with(
        [simulation.vizPath, *flags, "--args", mode, "tcp://localhost:5556"], stdout=subprocess.DEVNULL
    )


@pytest.mark.parametrize("failure", ["initialize", "launch", "handshake", "execute", "exit", None])
def test_opnav_vizard_session(failure):
    """Preserve the first failure and reap only the process launched by this session."""
    viz = Mock()
    viz.waitForConnection.return_value = True
    simulation = Mock(vizPath="Vizard Test/Vizard", vizMode="-noDisplay")
    simulation.DynModels.vizInterface = viz
    scenario = BSK_OpNav.BSKScenario(simulation, showPlots=False)
    viewer = Mock(returncode=7 if failure == "exit" else None)
    viewer.poll.return_value = viewer.returncode
    error = RuntimeError("simulation failed")
    if failure == "initialize":
        simulation.InitializeSimulation.side_effect = error
    elif failure == "handshake":
        viz.waitForConnection.side_effect = error
    elif failure == "execute":
        simulation.ExecuteSimulation.side_effect = error
        viewer.wait.side_effect = subprocess.TimeoutExpired("Vizard", 5)  # [s]

    phases = [("pointOpNav", 10)]  # [min]
    with patch.object(subprocess, "Popen", return_value=viewer) as launch:
        if failure == "launch":
            launch.side_effect = FileNotFoundError("missing Vizard")
            with pytest.raises(FileNotFoundError, match="missing Vizard"):
                scenario.run_simulation(phases)
        elif failure == "exit":
            with pytest.raises(RuntimeError, match="exited unexpectedly with status 7"):
                scenario.run_simulation(phases)
        elif failure:
            with pytest.raises(RuntimeError) as caught:
                scenario.run_simulation(phases)
            assert caught.value is error
        else:
            assert scenario.run_simulation(phases) == {}
    viz.closeConnection.assert_called_once_with()
    assert scenario.vizard is None
    assert launch.call_count == (failure != "initialize")
    assert viewer.kill.call_count == (failure not in ("initialize", "launch", "exit"))
    assert viewer.wait.call_count == (failure not in ("initialize", "launch"))
    assert viz.waitForConnection.call_count == (failure not in ("initialize", "launch"))
    assert simulation.ExecuteSimulation.call_count == (failure in ("execute", None))


@pytest.mark.skipif(not hasBuildFeature("vizInterface") or not hasBuildFeature("opNav"),
                    reason="Requires the OpNav scenario modules")
@pytest.mark.parametrize("module, mode", [
    ("CNN_ImageGen.scenario_CNNImages", "-noDisplay"),
    ("OpNavMC.scenario_LimbAttOD", "-directComm"),
    ("OpNavMC.scenario_OpNavAttODMC", "-directComm"),
])
def test_opnav_monte_carlo_session(module, mode, tmp_path):
    """Exercise auxiliary launch modes and failure cleanup without starting Vizard."""
    scene = importlib.import_module(f"scenariosOpNav.{module}")
    sim = Mock(vizPath="Vizard", vizMode="-noDisplay")
    sim.get_DynModel.return_value = sim.DynModels
    viz = sim.DynModels.vizInterface
    viz.waitForConnection.return_value = True
    sim.ExecuteSimulation.side_effect = RuntimeError("simulation interrupted")
    args = [str(tmp_path / "frames")] if mode == "-noDisplay" else []
    with patch.object(subprocess, "Popen") as launch:
        viewer = launch.return_value
        viewer.poll.return_value = None
        with pytest.raises(RuntimeError, match="simulation interrupted"):
            scene.run(sim, *args)
    assert mode in launch.call_args.args[0]
    assert viz.liveStream == (mode == "-directComm")
    assert viz.noDisplay == (mode == "-noDisplay")
    viz.closeConnection.assert_called_once_with()
    viewer.kill.assert_called_once_with()
    viewer.wait.assert_called_once()


def _exposure_time(message, camera_id, now):
    """Decode pixels while the producer still owns this buffer."""
    if now == 0:
        return 0
    image = message.read()
    if (not image.valid or image.cameraID != camera_id or image.timeTag != now
            or image.imageBufferLength <= 0 or not image.imagePointer):
        return -1
    data = ctypes.string_at(int(image.imagePointer), image.imageBufferLength)
    with Image.open(io.BytesIO(data)) as decoded:
        decoded.load()
        if decoded.format != "PNG" or decoded.size != (512, 512):
            return -1
    return image.timeTag


def _run_live_case(name):
    """Check the actual stop time and each camera exposure in one ten-minute run."""
    scene = importlib.import_module(name)
    initialize = BSK_OpNav.BSKSim.InitializeSimulation
    observations = []

    def observe(sim):
        dynamics = sim.DynModels
        viz = dynamics.vizInterface
        assert sum(model is viz for task in sim.TaskList for model in task.TaskModels) == 1
        images = viz.opnavImageOutMsgs
        logger = PythonVariableLogger({
            "camera1": lambda now: _exposure_time(images[0], 1, now),
            "camera3": lambda now: _exposure_time(images[1], 3, now),
        })
        sim.AddModelToTask(dynamics.taskCamera, logger)
        observations.append((sim, logger))
        initialize(sim)

    duration = 10  # [min]
    with patch.object(BSK_OpNav.BSKSim, "InitializeSimulation", observe):
        figures = scene.run(False, duration)
    assert len(observations) == 1, name
    sim, logger = observations[0]
    expected = [macros.min2nano(minute) for minute in range(duration + 1)]  # [ns]
    assert sim.TotalSim.CurrentNanos == expected[-1], name
    assert logger.times().tolist() == expected, name
    for camera in ("camera1", "camera3"):
        assert logger[camera].tolist() == expected, (name, camera)
    for figure_name, figure in (figures or {}).items():
        simHelpers.saveScenarioFigure(figure_name, figure, path)


@pytest.mark.skipif(
    not os.path.exists(BSK_OpNav.appPath),
    reason="Vizard app not found. Set appPath in examples/OpNavScenarios/BSK_OpNav.py.",
)
@pytest.mark.skipif(not hasBuildFeature("vizInterface"), reason="Requires Basilisk built with --vizInterface True")
@pytest.mark.skipif(not hasBuildFeature("opNav"), reason="Requires Basilisk built with --opNav True")
@pytest.mark.slowtest
@pytest.mark.scenarioTest
@pytest.mark.ciSkip
def test_opnavBskScenarios(show_plots):
    """Run the nine live scenarios serially on the shared Vizard port."""
    previous_level = bskLogging.getDefaultLogLevel()
    bskLogging.setDefaultLogLevel(bskLogging.SILENT)
    try:
        for name in testScripts:
            _run_live_case(name)
    finally:
        bskLogging.setDefaultLogLevel(previous_level)


if __name__ == "__main__":
    test_opnavBskScenarios(True)
