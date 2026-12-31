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
# Basilisk Integrated Test
#
# Purpose:  Integrated test of the MonteCarlo module with Spice usage.
#

import inspect
import os
import platform
import sys

import numpy as np
import pytest

from Basilisk.utilities import planetStates
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile
from Basilisk.utilities.supportDataTools.spiceKernels import DEFAULT_KERNELS

# Get current file path
filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

sys.path.append(path + '/../../examples/')
import scenarioMonteCarloSpice


def test_hubble_heliocentric_state(monkeypatch):
    """Use Hubble's geocentric state and the default Earth ephemeris as an independent reference."""
    epoch = "2012 APR 29 15:18:14.907 (UTC)"
    hubble = planetStates.planetPositionVelocity(
        "HUBBLE SPACE TELESCOPE", epoch, observer="earth",
        spiceKernelFileNames=[DataFile.EphemerisData.naif0012, DataFile.EphemerisData.hst_edited],
    )
    earth = planetStates.planetPositionVelocity("earth", epoch, observer="sun", spiceKernelFileNames=DEFAULT_KERNELS)
    expected = (np.concatenate(hubble) + np.concatenate(earth)) * 1e-3  # [km, km/s]
    printed = []
    monkeypatch.setattr(scenarioMonteCarloSpice, "print", printed.append, raising=False)
    scenarioMonteCarloSpice.MySimulation()
    np.testing.assert_allclose(printed[0], expected, rtol=1e-13)


@pytest.mark.skipif(sys.version_info < (3, 9)  and platform.system() == 'Darwin',
                    reason="Test has issues with Controller class and older python.")
@pytest.mark.scenarioTest
def test_MonteCarloSimulationSpice(show_plots):
    """This function is called by the py.test environment."""

    testFailCount = 0                       # zero unit test result counter
    testMessages = []                       # create empty array to store test log messages

    # each test method requires a single assert method to be called
    try:
        scenarioMonteCarloSpice.run()
    except OSError as err:
        testFailCount += 1
        testMessages.append("MC Spice tutorial failed.")

    assert testFailCount < 1, testMessages

    return
