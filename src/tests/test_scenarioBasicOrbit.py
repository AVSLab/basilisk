
# ISC License
#
# Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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




#
# Basilisk Scenario Script and Integrated Test
#
# Purpose:  Integrated test of the spacecraft() and gravity modules.  Illustrates
#           a 3-DOV spacecraft on a range of orbit types.
# Author:   Hanspeter Schaub
# Creation Date:  Nov. 26, 2016
#

import inspect
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics, simHelpers

# Get current file path
filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

sys.path.append(path + '/../../examples')
import scenarioBasicOrbit


# uncomment this line is this test is to be skipped in the global unit test run, adjust message as needed
# @pytest.mark.skipif(conditionstring)

# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail(True, reason="Previously set sim parameters are not consistent with new formulation\n")


# The following 'parametrize' function decorator provides the parameters and expected results for each
#   of the multiple test runs for this test.
@pytest.mark.parametrize("orbitCase, useSphericalHarmonics, planetCase", [
    ('LEO', False, 'Earth'),
    ('GTO', False, 'Earth'),
    ('GEO', False, 'Earth'),
    ('LEO', True, 'Earth'),
    ('LEO', False, 'Mars'),
    ('LEO', True, 'Mars')
])
@pytest.mark.scenarioTest

def test_scenarioBasicOrbit(show_plots, orbitCase, useSphericalHarmonics, planetCase):
    """This function is called by the py.test environment."""
    # each test method requires a single assert method to be called
    # provide a unique test method name, starting with test_

    testFailCount = 0                       # zero unit test result counter
    testMessages = []                       # create empty array to store test log messages

    try:
        posData, figureList = scenarioBasicOrbit.run(show_plots, orbitCase, useSphericalHarmonics, planetCase)
        # save the figures to the Doxygen scenario images folder
        for pltName, plt in list(figureList.items()):
            simHelpers.saveScenarioFigure(pltName, plt, path)

    except OSError as err:
        testFailCount += 1
        testMessages.append("scenarioBasicOrbit  test are failed.")

    # compare the results to the truth values
    accuracy = 1.0  # meters

    if posData > accuracy:
        testFailCount += 1
        testMessages += "FAILED: scenarioBasicOrbit r_CN_N norm test"

    #   print out success message if no error were found
    if testFailCount == 0:
        print("PASSED ")
    else:
        print(testFailCount)
        print(testMessages)

    # each test method requires a single assert method to be called
    # this check below just makes sure no sub-test failures were found

    assert testFailCount < 1, testMessages


@pytest.mark.scenarioTest
def test_basicOrbitCenterOfMass(monkeypatch):
    """Verify the rotating hub offset and the Keplerian orbit of C.

    :param monkeypatch: Keep the example spacecraft available to inspect its final state.
    """
    vehicle = scenarioBasicOrbit.spacecraft.Spacecraft()
    monkeypatch.setattr(scenarioBasicOrbit, "spacecraft", SimpleNamespace(Spacecraft=lambda: vehicle))
    error, _ = scenarioBasicOrbit.run(False, "LEO", False, "Earth", useCMOffset=True)
    assert error < 0.02  # [m]

    state = vehicle.scStateOutMsg.read()
    displacement = np.subtract(state.r_CN_N, state.r_BN_N)  # [m]
    offset = RigidBodyKinematics.MRP2C(state.sigma_BN) @ displacement  # [m]
    np.testing.assert_allclose(offset, [0.0, 0.0, 1.0], atol=1e-8, rtol=0)  # [m]
    expected_rate = np.deg2rad([0.1, 0.0, 0.0])  # [rad/s]
    np.testing.assert_allclose(state.omega_BN_B, expected_rate, atol=1e-12, rtol=0)  # [rad/s]


if __name__ == "__main__":
    test_scenarioBasicOrbit(
        False,        # show_plots
        'LEO',       # orbit Case (LEO, GTO, GEO)
        False,       # useSphericalHarmonics
        'Mars'      # planetCase (Earth, Mars)
    )
