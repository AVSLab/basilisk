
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
#   Unit Test Script
#   Module Name:        magneticField - Centered Dipole Model
#   Author:             Hanspeter Schaub
#   Creation Date:      March 10, 2019
#

import os

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import magneticFieldCenteredDipole
from Basilisk.utilities import SimulationBaseClass, macros, orbitalMotion, simHelpers, simSetPlanetEnvironment

path = os.path.dirname(os.path.abspath(__file__))

# Reach is a distance from Earth's center. REQ_EARTH and the altitudes are in km.
_MIN_REACH = (orbitalMotion.REQ_EARTH + 100.0) * 1000.0  # [m]
_MAX_REACH = (orbitalMotion.REQ_EARTH + 300.0) * 1000.0  # [m]
_RELATIVE_TOLERANCE = 1e-5  # [-]
_EARTH_RADIUS = 6371200.0  # [m] magnetic reference radius
_EARTH_COEFFICIENTS = [-29350.0, -1410.3, 4545.5]  # [nT] IGRF-14 (g10, g11, h11), 2025.0


@pytest.mark.parametrize("useDefault", [True, False])
@pytest.mark.parametrize("useMinReach", [True, False])
@pytest.mark.parametrize("useMaxReach", [True, False])
@pytest.mark.parametrize("usePlanetEphemeris", [True, False])
def test_module(show_plots, useDefault, useMinReach, useMaxReach, usePlanetEphemeris):
    """Check both spacecraft at every update with optional reach limits and planet state."""
    failures, message = run(show_plots, useDefault, useMinReach, useMaxReach, usePlanetEphemeris)
    assert failures == 0, message


# SPICE pxform at J2000 from PlanetMag's custom_frames_v01.tf and pck00010.tpc.
# Use independent rotations so the tests need no extra kernels at run time.
_MODEL_TO_IAU = {
    "uranus": [  # ULS -> IAU_URANUS
        [-0.703254503691695, -0.710938185102860, 0.0],
        [-0.710938185102860, 0.703254503691695, 0.0],
        [0.0, 0.0, -1.0],
    ],
    "neptune": [  # NLS -> IAU_NEPTUNE
        [0.978096769124339, -0.208150691155542, 0.0],
        [0.208150691155542, 0.978096769124339, 0.0],
        [0.0, 0.0, 1.0],
    ],
}


@pytest.mark.parametrize("planetPosition", [
    [0.0, 0.0, 0.0],
    [1.2e11, -8.0e10, 3.0e10],  # [m] common translation of planet and spacecraft
], ids=["planet-centered", "translated"])
@pytest.mark.parametrize("planet, radius, coefficients", [
    # Magnetic reference radius [m] and published (g10, g11, h11) [nT].
    ("mercury", 2440000.0, [-190.0, 0.0, 0.0]),              # MESSENGER
    ("earth", _EARTH_RADIUS, _EARTH_COEFFICIENTS),
    ("jupiter", 71492000.0, [410993.4, -71305.9, 20958.4]),  # JRM33
    ("saturn", 60268000.0, [21140.2, 0.0, 0.0]),             # Cassini 11
    ("uranus", 25600000.0, [11893.0, 11579.0, -15684.0]),    # Q3 in ULS
    ("neptune", 24765000.0, [9732.0, 3220.0, -9889.0]),      # O8 in NLS
])
def test_planet_dipole_coefficients(planet, radius, coefficients, planetPosition):
    """Check the IAU coefficients and the same field at twice the radius for both origins."""
    model = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
    simSetPlanetEnvironment.centeredDipoleMagField(model, planet)
    assert model.planetRadius == radius

    # Choose inertial axes coincident with the published model axes at this instant.
    dcm_PN = np.array(_MODEL_TO_IAU.get(planet, np.eye(3)))
    g10, g11, h11 = np.array(coefficients) * 1e-9  # [T]
    tolerance = 1e-15  # [T]
    np.testing.assert_allclose(
        [model.g11, model.h11, model.g10], dcm_PN @ [g11, h11, g10],
        rtol=0.0, atol=tolerance,
    )

    planetState = messaging.SpicePlanetStateMsgPayload()
    planetState.PositionVector = planetPosition
    planetState.J20002Pfix = dcm_PN.tolist()
    planetMsg = messaging.SpicePlanetStateMsg().write(planetState)
    model.planetPosInMsg.subscribeTo(planetMsg)
    scState = messaging.SCStatesMsgPayload()
    scState.r_BN_N = (np.array(planetPosition) + [2.0 * radius, 0.0, 0.0]).tolist()  # [m]
    scMsg = messaging.SCStatesMsg().write(scState)
    model.addSpacecraftToModel(scMsg)
    model.Reset(0)
    model.UpdateState(0)

    # At twice the reference radius the field scales by 1/8. Only X is radial.
    expected_N = np.array([2.0 * g11, -h11, -g10]) / 8.0  # [T]
    np.testing.assert_allclose(
        model.envOutMsgs[0].read().magField_N, expected_N, rtol=0.0, atol=tolerance
    )


@pytest.mark.parametrize("polarity", [1, -1])
def test_signed_dipole_conversion(polarity):
    """Check the signed strength and west longitude convention for custom dipoles."""
    model = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
    strength = polarity * 30e-6  # [T]
    tilt = np.pi / 6.0  # [rad]
    westLongitude = np.pi / 3.0  # [rad]
    simSetPlanetEnvironment.convertToIgrfDipoleCoefficients(strength, tilt, westLongitude, model)
    np.testing.assert_allclose(
        [model.g10, model.g11, model.h11],
        strength * np.array([-np.sqrt(3.0) / 2.0, -0.25, np.sqrt(3.0) / 4.0]),
        rtol=0.0, atol=1e-15,  # [T]
    )


@pytest.mark.parametrize("bothLimits", [False, True], ids=["single", "both"])
@pytest.mark.parametrize("boundary, offset, active", [
    # Offset from the specified boundary [m]. Both endpoints are excluded.
    ("min", -1.0, False),
    ("min",  0.0, False),
    ("min",  1.0, True),
    ("max", -1.0, True),
    ("max",  0.0, False),
    ("max",  1.0, False),
])
def test_reach_boundaries(boundary, offset, active, bothLimits):
    """Check the field at each reach limit and one meter to either side."""
    model = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
    simSetPlanetEnvironment.centeredDipoleMagField(model, "earth")
    if bothLimits or boundary == "min":
        model.envMinReach = _MIN_REACH
    if bothLimits or boundary == "max":
        model.envMaxReach = _MAX_REACH

    # Use the positive X axis so a rotation cannot round a boundary point off the limit.
    radius = (_MIN_REACH if boundary == "min" else _MAX_REACH) + offset  # [m]
    state = messaging.SCStatesMsgPayload()
    state.r_BN_N = [radius, 0.0, 0.0]  # [m]
    stateMsg = messaging.SCStatesMsg().write(state)
    model.addSpacecraftToModel(stateMsg)
    output = model.envOutMsgs[0].addSubscriber()
    model.Reset(0)
    model.UpdateState(0)

    assert output.isWritten()
    field_N = output().magField_N
    if active:
        g10, g11, h11 = np.array(_EARTH_COEFFICIENTS) * 1e-9  # [T]
        expected_N = (_EARTH_RADIUS / radius)**3 * np.array([2.0 * g11, -h11, -g10])  # [T]
        np.testing.assert_allclose(field_N, expected_N, rtol=0.0, atol=1e-15)  # [T]
    else:
        np.testing.assert_array_equal(field_N, np.zeros(3))


def run(show_plots, useDefault, useMinReach, useMaxReach, usePlanetEphemeris):
    """Run the two-spacecraft case and record its result for the technical memorandum."""
    unitTaskName = "unitTask"
    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProc = unitTestSim.CreateNewProcess("TestProcess")
    step = macros.sec2nano(0.5)  # [ns]
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, step))

    testModule = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
    testModule.ModelTag = "CenteredDipole"
    if not useDefault:
        simSetPlanetEnvironment.centeredDipoleMagField(testModule, "earth")
    if useMinReach:
        testModule.envMinReach = _MIN_REACH
    if useMaxReach:
        testModule.envMaxReach = _MAX_REACH

    planetPosition = np.zeros(3)
    dcm_PN = np.eye(3)
    if usePlanetEphemeris:
        planetPosition = np.array([1000.0, 2000.0, -1000.0])  # [m]
        dcm_PN = np.diag([-1.0, -1.0, 1.0])
        planetState = messaging.SpicePlanetStateMsgPayload()
        planetState.PositionVector = planetPosition.tolist()
        planetState.J20002Pfix = dcm_PN.tolist()
        planetMsg = messaging.SpicePlanetStateMsg().write(planetState)
        testModule.planetPosInMsg.subscribeTo(planetMsg)

    # SC0 always stays inside the interval. SC1 tests rejection below or above it.
    altitude1 = 50.0 if useMinReach else 350.0  # [km]
    radii = (orbitalMotion.REQ_EARTH + np.array([200.0, altitude1])) * 1000.0  # [m]
    directions_N = np.array([[2.0, -1.0, 2.0], [1.0, 2.0, -2.0]]) / 3.0  # [-]
    stateMsgs = []
    for radius, direction_N in zip(radii, directions_N):
        state = messaging.SCStatesMsgPayload()
        state.r_BN_N = (planetPosition + radius * direction_N).tolist()
        stateMsgs.append(messaging.SCStatesMsg().write(state))
        testModule.addSpacecraftToModel(stateMsgs[-1])

    unitTestSim.AddModelToTask(unitTaskName, testModule)
    recorders = [output.recorder() for output in testModule.envOutMsgs]
    for recorder in recorders:
        unitTestSim.AddModelToTask(unitTaskName, recorder)
    unitTestSim.InitializeSimulation()

    # An unwritten message has the same timestamp and payload as a zero field at t = 0.
    unitTestSim.ConfigureStopTime(0)  # [ns]
    unitTestSim.ExecuteSimulation()
    initialWrites = [output.addSubscriber().isWritten() for output in testModule.envOutMsgs]
    unitTestSim.ConfigureStopTime(2 * step)  # [ns]
    unitTestSim.ExecuteSimulation()

    # Rotate the dipole into inertial axes before evaluating the reference field.
    g10, g11, h11 = np.array(_EARTH_COEFFICIENTS) * 1e-9  # [T]
    dipole_N = dcm_PN.T @ np.array([g11, h11, g10])
    # Determine the expected coverage from the chosen altitudes, independently
    # of the conversion to meters used to configure the module.
    insideReach = (True, not (useMinReach or useMaxReach))
    expectedTimes = [0, step, 2 * step]  # [ns]
    failures = []
    for index, (radius, direction_N) in enumerate(zip(radii, directions_N)):
        expected_N = np.zeros(3)
        if not useDefault and insideReach[index]:
            expected_N = (_EARTH_RADIUS / radius)**3 * (
                3.0 * direction_N * direction_N.dot(dipole_N) - dipole_N
            )

        recorder = recorders[index]
        data = recorder.magField_N
        try:
            np.testing.assert_equal(initialWrites[index], True, err_msg="Missing field message at t = 0 s")
            np.testing.assert_equal(data.shape, (3, 3))
            np.testing.assert_array_equal(recorder.times(), expectedTimes)
            np.testing.assert_array_equal(recorder.timesWritten(), expectedTimes)
            np.testing.assert_array_equal(np.isfinite(data), True)
            np.testing.assert_allclose(data, np.tile(expected_N, (3, 1)), rtol=_RELATIVE_TOLERANCE, atol=0.0)
        except AssertionError as error:
            failures.append(f"SC{index} magnetic field check failed\n{error}")

    snippetName = f"unitTestPassFail{useDefault}{useMinReach}{useMaxReach}{usePlanetEphemeris}"
    result = r"\textcolor{Red}{FAILED}" if failures else r"\textcolor{ForestGreen}{PASSED}"
    simHelpers.writeTeXSnippet("unitTestToleranceValue", str(_RELATIVE_TOLERANCE), path)
    simHelpers.writeTeXSnippet(snippetName, result, path)
    return [len(failures), "\n".join(failures)]


if __name__ == "__main__":
    test_module(False, False, True, True, True)
