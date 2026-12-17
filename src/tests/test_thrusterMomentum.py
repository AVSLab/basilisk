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

"""Check momentum leaving a circular nozzle in both thruster models."""

import math

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import fuelTank, spacecraft, thrusterDynamicEffector, thrusterStateEffector

pytestmark = pytest.mark.parametrize(
    "module", [thrusterStateEffector, thrusterDynamicEffector], ids=["state", "dynamic"]
)

THRUST = 2.0  # [N]
ISP = 220.0  # [s]
GRAVITY = 9.80665  # [m/s^2]
FLOW = THRUST / (ISP * GRAVITY)  # [kg/s] positive outward
DISPERSION = 0.25  # [-]
TANK_RADIUS = 0.5  # [m]
HUB_VELOCITY = [7.0, -3.0, 2.0]  # [m/s] common inertial translation


def _accelerations(module, location, direction, rate, area, with_tank=False, mount=None):
    """Return initial hub accelerations at full thrust, with an optional external mount."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 1.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    sc.hub.omega_BN_BInit = rate.tolist()  # [rad/s]
    nozzle = module.THRSimConfig()
    nozzle.thrDir_B = direction.tolist()
    nozzle.thrLoc_B = location.tolist()  # [m]
    nozzle.MaxThrust = THRUST
    nozzle.thrusterMagDisp = DISPERSION
    nozzle.steadyIsp = ISP
    nozzle.areaNozzle = area  # [m^2]
    nozzle.updateOnly = False
    is_state = module is thrusterStateEffector
    thrusters = module.ThrusterStateEffector() if is_state else module.ThrusterDynamicEffector()
    if mount is None:
        thrusters.addThruster(nozzle)
    else:
        sc.hub.v_CN_NInit = HUB_VELOCITY
        thrusters.addThruster(nozzle, messaging.SCStatesMsg().write(mount))
    if is_state:
        thrusters.kappaInit = messaging.DoubleVector([1.0])  # [-]
        sc.addStateEffector(thrusters)
    else:
        thrusters.NewThrustCmds = messaging.DoubleVector([1.0])  # [s]
        thrusters.ConfigureThrustRequests(0.0)  # [s]
        # Establish steady flow before the first tank mass evaluation.
        thrusters.ComputeThrusterFire(nozzle, 0.0)  # [s]
        sc.addDynamicEffector(thrusters)
    if with_tank:
        tank = fuelTank.FuelTank()
        model = fuelTank.FuelTankModelConstantVolume()
        model.propMassInit = 20.0  # [kg]
        model.radiusTankInit = TANK_RADIUS
        tank.setTankModel(model)
        tank.setUpdateOnly(False)
        tank.addThrusterSet(thrusters)
        sc.addStateEffector(tank)

    sc.Reset(0)
    if mount is not None:
        thrusters.UpdateThrusterProperties()
        sc.equationsOfMotion(0.0, 0.1)  # [s]
    if with_tank:
        assert tank.effProps.mEffDot == pytest.approx(-FLOW)  # [kg/s]
    velocity = sc.dynManager.getStateObject(sc.hub.nameOfHubVelocity)
    omega = sc.dynManager.getStateObject(sc.hub.nameOfHubOmega)
    return np.ravel(velocity.getStateDeriv()), np.ravel(omega.getStateDeriv())


@pytest.mark.parametrize("arm", [0.0, 1.0, 2.0])  # [m]
def test_point_nozzle(module, arm):
    """Radial thrust gives zero ordinary torque. The flux torque scales with the squared arm."""
    location = np.array([arm, 0, 0])  # [m]
    direction = np.array([1.0, 0, 0])  # [-]
    rate = np.array([0, 0, 1.0])  # [rad/s]
    acceleration, alpha = _accelerations(module, location, direction, rate, 0.0)  # [m^2]
    # The unit hub mass and inertia make the accelerations numerically equal to the loads.
    expected = [THRUST * (1 + DISPERSION), -2 * FLOW * arm * rate[2], 0]  # [N]
    np.testing.assert_allclose(acceleration, expected, atol=1e-14, rtol=0)
    np.testing.assert_allclose(alpha, -FLOW * arm**2 * rate, atol=1e-14, rtol=0)


@pytest.mark.parametrize("axis", np.eye(3), ids=["x", "y", "z"])
def test_matched_axial_inertia(module, axis):
    """Exhaust carrying the same angular momentum per kilogram as the tank preserves the spin."""
    # Match the disk's axial specific inertia to that of the uniform sphere.
    area = 2 * math.pi * (2 / 5) * TANK_RADIUS**2  # [m^2]
    rate = 1.0 * axis  # [rad/s]
    _, alpha = _accelerations(module, np.zeros(3), axis, rate, area, with_tank=True)
    np.testing.assert_allclose(alpha, np.zeros(3), atol=1e-14, rtol=0)  # [rad/s^2]


def test_inclined_nozzle(module):
    """Integrate angular momentum over the disk independently of the effector's tensor formula."""
    direction = np.array([1, 2, 2]) / 3  # [-]
    tangent = np.array([2, 1, -2]) / 3  # [-]
    bitangent = np.cross(direction, tangent)
    location = np.array([0.25, -0.4, 0.7])  # [m]
    rate = np.array([0.3, 0.5, -0.2])  # [rad/s]
    radius = 0.2  # [m]
    area = math.pi * radius**2  # [m^2]
    acceleration, alpha = _accelerations(module, location, direction, rate, area)
    # Four equal weights at the RMS radius integrate all disk moments through degree two exactly.
    points = location + radius / math.sqrt(2) * np.array([tangent, -tangent, bitangent, -bitangent])
    velocities = np.cross(rate, points)
    thrust = THRUST * (1 + DISPERSION) * direction  # [N]
    force = thrust - 2 * FLOW * velocities.mean(axis=0)  # [N]
    torque = np.cross(location, thrust) - FLOW * np.cross(points, velocities).mean(axis=0)  # [N*m]
    np.testing.assert_allclose(acceleration, force, atol=1e-14, rtol=0)
    np.testing.assert_allclose(alpha, torque, atol=1e-14, rtol=0)


@pytest.mark.parametrize("area", [0.0, 0.04])  # [m^2]
def test_spin_about_offset_exit(module, area):
    """Spinning about a stationary exit produces only the disk's intrinsic flux torque."""
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [2.0, 0.0, 0.0]  # [m]
    pose.v_BN_N = HUB_VELOCITY
    pose.omega_BN_B = [0.0, 0.0, 1.0]  # [rad/s]
    direction = np.array([0, 0, 1])
    force, torque = _accelerations(module, np.zeros(3), direction, np.zeros(3), area, mount=pose)
    thrust = THRUST * (1 + DISPERSION) * direction
    disk = FLOW * area / (2 * math.pi) * np.asarray(pose.omega_BN_B)
    np.testing.assert_allclose(force, thrust, atol=1e-14, rtol=0)
    np.testing.assert_allclose(torque, np.cross(pose.r_BN_N, thrust) - disk, atol=1e-14, rtol=0)


def test_translating_rotating_mount(module):
    """Only the local nozzle arm sweeps about the translating pivot on a spinning hub."""
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [2.0, 0.0, 0.0]  # [m]
    pivot_velocity = np.array([0.25, 0.5, 0.0])  # [m/s] relative to point B
    pose.v_BN_N = (HUB_VELOCITY + pivot_velocity).tolist()
    pose.sigma_BN = [0, 0, 1]  # [-] half-turn about Z
    pose.omega_BN_B = [0.0, 0.0, 1.5]  # [rad/s]
    local_arm = np.array([0.0, 0.5, 0.0])  # [m] expressed in the mount frame
    hub_rate = np.array([0.0, 0.0, 0.2])  # [rad/s]
    direction = np.array([0, 0, 1])
    force, torque = _accelerations(module, local_arm, direction, hub_rate, 0.0, mount=pose)  # [m^2]
    location = pose.r_BN_N - local_arm  # [m] the half-turn reverses the arm
    velocity = pivot_velocity + np.cross(pose.omega_BN_B, -local_arm)  # [m/s]
    thrust = THRUST * (1 + DISPERSION) * direction
    np.testing.assert_allclose(force, thrust - 2 * FLOW * velocity, atol=1e-14, rtol=0)
    np.testing.assert_allclose(torque, np.cross(location, thrust - FLOW * velocity), atol=1e-14, rtol=0)
