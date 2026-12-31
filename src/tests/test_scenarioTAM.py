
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


# Noise-free field [nT] checked against Kepler propagation and the negative
# gradient of the magnetic potential. The circular and elliptical sample
# intervals are 50 s and 170 s for WMM2025 (27 June 2025, 10:23 UTC) and
# 120 s and 370 s for the degree-one JRM33 field.
@pytest.mark.parametrize("orbitCase, planetCase, useBias, useBounds, fieldSamples", [
    ("circular", "Earth", False, False, [
        [-9738.300, -15468.179, -39779.734],
        [17595.941, 13436.268, 14799.865],
        [-380.448, -22138.569, -31263.998],
        [19808.443, 14837.889, 8845.382],
        [-11909.277, -17524.905, -38077.680],
    ]),
    ("elliptical", "Earth", True, False, [
        [-2906.298, -5776.960, -12650.917],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [-1558.155, -3050.607, -1021.159],
        [-2934.289, -5809.280, -12662.431],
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
