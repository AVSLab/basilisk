
# ISC License
#
# Copyright (c) 2019, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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
# Purpose:  Integrated test for the TAM sensor on a rigid spacecraft
# Author:   Demet Cilden-Guler
# Creation Date:  September 23, 2019
#

import os
import sys

import numpy as np
import pytest
from Basilisk.utilities import simHelpers

path = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(path, "..", "..", "examples"))
import scenarioTAM


# Noise-free field [nT] at five samples spanning each recorded orbit. Earth
# uses WMM. The Jupiter values were checked against Kepler propagation and
# the degree-one JRM33 field at 120 s (circular) and 370 s (elliptical) intervals.
@pytest.mark.parametrize("orbitCase, planetCase, useBias, useBounds, fieldSamples", [
    ("circular", "Earth", False, False, [
        [-9734.543, -15561.034, -39505.521],
        [17834.369, 13484.145, 14961.614],
        [-365.340, -22255.831, -31687.858],
        [19524.405, 14794.392, 8789.108],
        [-11887.761, -17588.669, -37788.439],
    ]),
    ("elliptical", "Earth", True, False, [
        [-2899.672, -5814.683, -12594.149],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [-1563.700, -3072.241, -1029.584],
        [-2927.551, -5846.887, -12605.337],
    ]),
    ("circular", "Jupiter", False, True, [
        [168678.815, 222427.325, 524945.481],
        [-190647.536, -272787.482, -186090.393],
        [177978.697, 231449.770, 514440.273],
        [-199429.840, -281101.940, -174601.589],
        [187052.797, 240160.512, 503484.207],
    ]),
    ("elliptical", "Jupiter", False, False, [
        [54272.668, 71566.333, 168902.015],
        [-11951.589, -14554.243, 1737.468],
        [-284.678, -2799.559, -10093.313],
        [33170.159, 35142.364, 13425.654],
        [71739.210, 90279.549, 171454.551],
    ]),
])
@pytest.mark.scenarioTest
def test_scenarioTAM(show_plots, orbitCase, planetCase, useBias, useBounds, fieldSamples):
    """Check the ambient field independently of sensor noise, bias and saturation."""
    magData, tamData, figureList, _ = scenarioTAM.run(
        show_plots, orbitCase, planetCase, useBias, useBounds
    )

    indices = np.linspace(0, len(magData) - 1, len(fieldSamples), dtype=int)
    np.testing.assert_allclose(
        magData[indices], np.array(fieldSamples) * 1e-9,  # [T]
        rtol=0.0, atol=1e-11,  # [T]
    )

    # The sensor axes stay aligned with the inertial frame throughout this scenario.
    expected = magData.copy()
    if useBias:
        expected[:, 2] -= 1e-6  # [T]
    if useBounds:
        limit = 3.5e-4  # [T]
        expected = np.clip(expected, -limit, limit)
        assert np.all(np.abs(tamData) <= limit)

    noiseStd = 100e-9  # [T] per axis
    np.testing.assert_allclose(tamData, expected, rtol=0.0, atol=6.0 * noiseStd)

    for pltName, plt in figureList.items():
        simHelpers.saveScenarioFigure(pltName, plt, path)
