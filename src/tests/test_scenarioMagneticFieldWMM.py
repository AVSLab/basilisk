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
# Basilisk Scenario Script and Integrated Test
#
# Purpose:  Integrated test of the for the magnetic field tutorial script.
# Author:   Hanspeter Schaub
# Creation Date:  March 17, 2019
#

import inspect
import os
import sys
from unittest.mock import patch

import pytest
from Basilisk.utilities import simHelpers

# Get current file path
filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

sys.path.append(path + '/../../examples')
import scenarioMagneticFieldWMM


@pytest.mark.parametrize("orbitCase", ['circular', 'elliptical'])
@pytest.mark.scenarioTest
def test_scenarioMagneticField(show_plots, orbitCase):
    """Verify the WMM model receives the documented UTC epoch for each orbit."""
    model = scenarioMagneticFieldWMM.magneticFieldWMM.MagneticFieldWMM()
    with patch.object(scenarioMagneticFieldWMM.magneticFieldWMM, "MagneticFieldWMM", return_value=model):
        figureList = scenarioMagneticFieldWMM.run(show_plots, orbitCase)

    assert model.epochInMsg.isLinked() and model.epochInMsg.isWritten()
    epoch = model.epochInMsg()
    assert (epoch.year, epoch.month, epoch.day) == (2025, 6, 27)  # [UTC date]
    assert (epoch.hours, epoch.minutes, epoch.seconds) == (10, 23, 0.0)  # [UTC h, min, s]

    for pltName, plt in figureList.items():
        simHelpers.saveScenarioFigure(pltName, plt, path)
