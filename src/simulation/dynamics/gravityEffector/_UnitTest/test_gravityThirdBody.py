# ISC License
#
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

"""Check third-body acceleration on the equator of a body with a nonzero C30 (issue 1755)."""

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import gravityEffector, spacecraft
from Basilisk.simulation.sphericalHarmonicsGravityModel import SphericalHarmonicsGravityModel


MU = 1.0e6  # [m^3/s^2] for each body
RADIUS = 500.0  # [m]
DISTANCE = 1000.0  # [m]
C30 = 0.01  # [-] fully normalized
ATOL = 1.0e-14  # [m/s^2]


def _planet_message(position_x, spin_rate=0.0):
    """Return an initially aligned planet ephemeris at a fixed position.

    :param position_x: Inertial x coordinate in meters.
    :param spin_rate: Angular rate about the inertial x axis in radians per second.
    """
    payload = messaging.SpicePlanetStateMsgPayload()
    payload.PositionVector = [position_x, 0.0, 0.0]  # [m]
    payload.J20002Pfix = np.eye(3).tolist()
    # At initial alignment the inertial-to-body rotation derivative is minus the spin cross-product matrix.
    payload.J20002Pfix_dot = [[0.0, 0.0, 0.0], [0.0, 0.0, spin_rate], [0.0, -spin_rate, 0.0]]  # [1/s]
    return messaging.SpicePlanetStateMsg().write(payload)


def _acceleration(spacecraft_x, perturber_x, c30, *, primary_x=0.0, relative=True, spin_rate=0.0, elapsed=0.0):
    """Evaluate spacecraft gravity for two bodies on the inertial x axis without propagating the orbit.

    :param spacecraft_x: Spacecraft x coordinate relative to the primary in meters.
    :param perturber_x: Perturbing body x coordinate relative to the primary in meters.
    :param c30: Normalized coefficient or ``None`` to use the default point-mass model.
    :param primary_x: Inertial x coordinate of the primary in meters.
    :param relative: Whether to designate the primary as the central body.
    :param spin_rate: Perturber angular rate about the inertial x axis in radians per second.
    :param elapsed: Seconds since the ephemerides were written.
    :return: Acceleration in inertial components in meters per second squared.
    """
    primary = gravityEffector.GravBodyData()
    primary.planetName = "primary"
    primary.mu = MU
    primary.isCentralBody = relative
    primaryMsg = _planet_message(primary_x)
    primary.planetBodyInMsg.subscribeTo(primaryMsg)

    perturber = gravityEffector.GravBodyData()
    perturber.planetName = "perturber"
    perturber.mu = MU
    perturberMsg = _planet_message(primary_x+perturber_x, spin_rate)
    perturber.planetBodyInMsg.subscribeTo(perturberMsg)
    if c30 is not None:
        model = SphericalHarmonicsGravityModel()
        model.radEquator = RADIUS
        model.maxDeg = 3
        model.cBar = [[1.0], [0.0]*2, [0.0]*3, [c30, 0.0, 0.0, 0.0]]  # [-]
        model.sBar = [[0.0]*(degree+1) for degree in range(4)]  # [-]
        perturber.gravityModel = model

    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 1.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg m^2]
    sc.hub.r_CN_NInit = [spacecraft_x if relative else primary_x+spacecraft_x, 0.0, 0.0]  # [m]
    sc.gravField.gravBodies = spacecraft.GravBodyVector([primary, perturber])
    sc.Reset(0)  # [ns]
    # Load both ephemerides and resolve the central body before evaluating gravity.
    sc.gravField.UpdateState(0)  # [ns]
    sc.equationsOfMotion(elapsed, 1.0)  # [s] Set the evaluation time without advancing the state.
    return np.array(sc.dynManager.getPropertyReference("g_N")).reshape(3)


def _equatorial_z(distance, c30):
    """Return the analytical C30 acceleration along the polar axis in meters per second squared."""
    return -1.5*np.sqrt(7.0)*c30*MU*RADIUS**3/distance**5


@pytest.mark.parametrize("c30", [C30, -C30, 0.0, None], ids=["positive", "negative", "zero", "point-mass"])
def test_symmetric_third_body(c30):
    """Equal and opposite displacements give identical C30 accelerations that cancel."""
    actual = _acceleration(2*DISTANCE, DISTANCE, c30)
    expected = [-2.25, 0.0, 0.0]  # [m/s^2] primary plus both point-mass contributions
    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=ATOL)


@pytest.mark.parametrize("primary_x", [0.0, 3250.0])  # [m]
@pytest.mark.parametrize("c30", [C30, -C30], ids=["positive", "negative"])
def test_unequal_distances(primary_x, c30):
    """Check both signs of the field difference before and after translating the system."""
    actual = _acceleration(DISTANCE, 2*DISTANCE, c30, primary_x=primary_x)
    # The two point-mass fields at the spacecraft cancel, leaving the indirect x acceleration.
    expected = [-0.25, 0.0, _equatorial_z(DISTANCE, c30)-_equatorial_z(2*DISTANCE, c30)]  # [m/s^2]
    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=ATOL)


def test_rotating_third_body():
    """Both field evaluations must use the perturber's orientation after a quarter turn about x."""
    elapsed = 10.0  # [s]
    spin_rate = np.pi/(2*elapsed)  # [rad/s]
    actual = _acceleration(DISTANCE, 2*DISTANCE, C30, spin_rate=spin_rate, elapsed=elapsed)
    # The positive body z axis now points along negative inertial y. Both positions remain equatorial.
    polar_acceleration = _equatorial_z(DISTANCE, C30)-_equatorial_z(2*DISTANCE, C30)  # [m/s^2]
    expected = [-0.25, -polar_acceleration, 0.0]  # [m/s^2]
    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=ATOL)


def test_no_central_body():
    """Without a central body, only the fields at the spacecraft contribute."""
    actual = _acceleration(2*DISTANCE, DISTANCE, C30, relative=False)
    expected = [-1.25, 0.0, _equatorial_z(DISTANCE, C30)]  # [m/s^2]
    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=ATOL)


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__]))
