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

# Author:   Giulio Napolitano
# Creation Date:  Jan. 7, 2017

import sys
from pathlib import Path

import pytest
from Basilisk.utilities import simHelpers

path = Path(__file__).resolve().parent
sys.path.append(str(path.parents[1] / "examples"))
import scenarioAttitudeFeedback2T_TH


@pytest.mark.parametrize("useDVThrusters", [False, True])
@pytest.mark.scenarioTest
def test_bskAttitudeFeedback2T_TH(show_plots, useDVThrusters):
    """Run attitude control with the dynamic thruster effector and save its figures."""
    figures = scenarioAttitudeFeedback2T_TH.run(show_plots, useDVThrusters)
    for name, figure in figures.items():
        simHelpers.saveScenarioFigure(name, figure, path)
