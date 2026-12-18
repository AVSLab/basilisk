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


import importlib
import inspect
import os
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from Basilisk import hasBuildFeature
from Basilisk.architecture import bskLogging
from Basilisk.utilities import simHelpers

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
    bskLogging.setDefaultLogLevel(bskLogging.SILENT)

    testFailCount = 0                       # zero unit test result counter
    testMessages = []                       # create empty array to store test log messages
    # import the bskSim script to be tested
    for bskSimCase in testScripts:
        scene_plt = importlib.import_module(bskSimCase)

        try:
            figureList = scene_plt.run(False, 10)

            # save the figures to the RST scenario images folder
            if figureList != {} and figureList is not None:
                for pltName, plt in list(figureList.items()):
                    simHelpers.saveScenarioFigure(pltName, plt, path)

        except OSError as err:
            testFailCount = testFailCount + 1
            testMessages.append("OS error: {0}".format(err))

    # each test method requires a single assert method to be called
    # this check below just makes sure no sub-test failures were found

    assert testFailCount < 1, testMessages

if __name__ == "__main__":
    test_opnavBskScenarios(True)
