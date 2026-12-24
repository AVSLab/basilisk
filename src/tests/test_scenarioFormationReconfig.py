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

import sys
from pathlib import Path

import pytest
from Basilisk.architecture import bskLogging
from Basilisk.utilities import simHelpers

path = Path(__file__).resolve().parent
sys.path.append(str(path.parents[1] / "examples"))
import scenarioFormationReconfig


@pytest.mark.parametrize("useRefAttitude", [True, False])
@pytest.mark.scenarioTest
def test_scenarioFormationReconfig(show_plots, useRefAttitude, capfd):
    """Run the formation example and save its figures for the documentation."""
    # A recorder scheduled before its producer can read an unwritten message at startup.
    previous_log_level = bskLogging.getDefaultLogLevel()
    try:
        bskLogging.setDefaultLogLevel(bskLogging.WARNING)
        figures = scenarioFormationReconfig.run(show_plots, useRefAttitude)
    finally:
        bskLogging.setDefaultLogLevel(previous_log_level)

    captured = capfd.readouterr()
    assert "not properly initialized or written" not in captured.out + captured.err
    assert figures
    for name, figure in figures.items():
        simHelpers.saveScenarioFigure(name, figure, path)
