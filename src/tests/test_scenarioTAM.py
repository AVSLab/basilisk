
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

import gc
import os
import sys

import numpy as np
import pytest
from Basilisk.utilities import orbitalMotion, simHelpers, vizSupport

path = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(path, "..", "..", "examples"))
import scenarioTAM
import scenarioTAMcomparison


def _check_earth_field_reach(magData):
    """Check both radial cutoffs throughout the elliptical orbit, including periapsis."""
    # Propagate the reference orbit independently of the simulated field and sensor.
    periapsis = 1.1 * orbitalMotion.REQ_EARTH  # [km]
    apoapsis = 3.5 * orbitalMotion.REQ_EARTH  # [km]
    a = (periapsis + apoapsis) / 2.0  # [km]
    e = 1.0 - periapsis / a  # [-]
    f0 = np.deg2rad(85.3)  # [rad]
    mean0 = orbitalMotion.E2M(orbitalMotion.f2E(f0, e), e)
    meanMotion = np.sqrt(orbitalMotion.MU_EARTH / a**3)  # [rad/s]
    sampleTimes = np.arange(0.0, 2.0 * np.pi / meanMotion, 170.0)  # [s]
    eccentricAnomaly = [orbitalMotion.M2E(mean0 + meanMotion * t, e) for t in sampleTimes]
    radius = a * (1.0 - e * np.cos(eccentricAnomaly))  # [km]

    minReach, maxReach = 10000.0, 20000.0  # [km] from Earth's center
    inRange = (radius > minReach) & (radius < maxReach)
    np.testing.assert_array_equal(np.any(magData != 0.0, axis=1), inRange)


# Noise-free field [nT] checked against Kepler propagation and the negative
# gradient of the magnetic potential. The circular and elliptical sample
# intervals are 50 s and 170 s for WMM2025 (27 June 2025, 10:23 UTC) and
# 120 s and 370 s for the degree-one JRM33 field. Each count includes t = 0.
@pytest.mark.parametrize("orbitCase, planetCase, useBias, useBounds, expectedCount, fieldSamples", [
    ("circular", "Earth", False, False, 117, [
        [-9738.300, -15468.179, -39779.734],
        [17595.941, 13436.268, 14799.865],
        [-380.448, -22138.569, -31263.998],
        [19808.443, 14837.889, 8845.382],
        [-11909.277, -17524.905, -38077.680],
    ]),
    ("elliptical", "Earth", True, False, 105, [
        [-2906.298, -5776.960, -12650.917],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [-1558.155, -3050.607, -1021.159],
        [-2934.289, -5809.280, -12662.431],
    ]),
    ("circular", "Jupiter", False, True, 103, [
        [168678.815, 222427.325, 524945.481],
        [-190647.536, -272787.482, -186090.393],
        [177978.697, 231449.770, 514440.273],
        [-199429.840, -281101.940, -174601.589],
        [187052.797, 240160.512, 503484.207],
    ]),
    ("elliptical", "Jupiter", False, False, 101, [
        [54272.668, 71566.333, 168902.015],
        [-11951.589, -14554.243, 1737.468],
        [-284.678, -2799.559, -10093.313],
        [33170.159, 35142.364, 13425.654],
        [71739.210, 90279.549, 171454.551],
    ]),
])
@pytest.mark.scenarioTest
def test_scenarioTAM(show_plots, orbitCase, planetCase, useBias, useBounds, expectedCount, fieldSamples):
    """Check both full recordings, the ambient field, sensor bias, saturation and per-axis noise."""
    magData, tamData, figureList, _ = scenarioTAM.run(
        show_plots, orbitCase, planetCase, useBias, useBounds
    )

    assert magData.shape == (expectedCount, 3), "Incomplete ambient field recording"
    assert tamData.shape == (expectedCount, 3), "Incomplete magnetometer recording"
    assert np.all(np.isfinite(magData)), "Nonfinite ambient magnetic field"
    assert np.all(np.isfinite(tamData)), "Nonfinite magnetometer reading"
    indices = np.linspace(0, expectedCount - 1, len(fieldSamples), dtype=int)
    np.testing.assert_allclose(
        magData[indices], np.array(fieldSamples) * 1e-9,  # [T]
        rtol=0.0, atol=1e-11,  # [T]
    )
    if planetCase == "Earth" and orbitCase == "elliptical":
        _check_earth_field_reach(magData)

    # The sensor axes stay aligned with the inertial frame throughout this scenario.
    expected = magData.copy()
    if useBias:
        expected[:, 2] -= 1e-6  # [T]
    noiseStd = 100e-9  # [T] per axis
    margin = 6.0 * noiseStd  # [T]
    limit = 3.5e-4 if useBounds else np.inf  # [T]
    clipped = np.clip(expected, -limit, limit)
    np.testing.assert_allclose(tamData, clipped, rtol=0.0, atol=margin)
    if useBounds:
        assert np.all(np.abs(tamData) <= limit)
        saturated = np.abs(expected) > limit + margin
        assert np.any(saturated)
        np.testing.assert_array_equal(tamData[saturated], clipped[saturated])

    # Exclude samples close to either limit so clipping cannot bias the noise
    # statistics. Allow five standard errors for each Gaussian estimate.
    for axis in range(3):
        interior = np.abs(expected[:, axis]) < limit - margin
        residual = tamData[interior, axis] - expected[interior, axis]
        count = len(residual)
        # At 51 samples the five-standard-error tolerance for sigma is half its nominal value.
        assert count >= 51, f"Only {count} samples clear of saturation on axis {axis}"
        assert abs(np.mean(residual)) < 5.0 * noiseStd / np.sqrt(count)
        assert abs(np.std(residual, ddof=1) - noiseStd) < 5.0 * noiseStd / np.sqrt(2 * (count - 1))

    for pltName, plt in figureList.items():
        simHelpers.saveScenarioFigure(pltName, plt, path)


@pytest.mark.scenarioTest
@pytest.mark.skipif(not vizSupport.vizFound, reason="Requires vizInterface")
@pytest.mark.parametrize("orbitCase", ["circular", "elliptical"])
@pytest.mark.parametrize("scenario, options", [
    pytest.param(scenarioTAM, ("Earth", False, False), id="TAM"),
    pytest.param(scenarioTAMcomparison, (False, False, False, False), id="TAMcomparison"),
])
def test_tam_vizard_epoch(scenario, options, orbitCase, tmp_path, monkeypatch):
    """Check that both TAM examples record the WMM start time in Vizard's first frame."""
    from google.protobuf import proto
    from Basilisk.utilities.vizProtobuffer import vizMessage_pb2

    output = tmp_path / "tam.bin"
    enable = vizSupport.enableUnityVisualization

    def record(*args, **kwargs):
        """Direct the optional recording to the test directory."""
        kwargs["saveFile"] = str(output)
        return enable(*args, **kwargs)

    monkeypatch.setattr(vizSupport, "enableUnityVisualization", record)
    scenario.run(False, orbitCase, *options)
    gc.collect()  # Release the simulation and close the recording before reading it.
    with output.open("rb") as recording:
        frame = proto.parse_length_prefixed(vizMessage_pb2.VizMessage, recording)
    assert frame is not None and frame.HasField("epoch")
    epoch = frame.epoch
    assert (epoch.year, epoch.month, epoch.day) == (2025, 6, 27)  # [UTC date]
    assert (epoch.hours, epoch.minutes, epoch.seconds) == (10, 23, 0.0)  # [UTC h, min, s]
