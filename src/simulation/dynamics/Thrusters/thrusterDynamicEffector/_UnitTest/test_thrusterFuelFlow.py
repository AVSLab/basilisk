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

"""Check dynamic nozzle flow against stage loads, mount availability and integrated impulse."""

import numpy as np
import pytest

from Basilisk.architecture import messaging
from Basilisk.simulation import fuelTank, spacecraft, thrusterDynamicEffector

STEP = 100_000_000  # [ns]
HUB_MASS = 10.0  # [kg]
FUEL_MASS = 20.0  # [kg]
THRUST = 2.0  # [N]
ISP = 220.0  # [s]
GRAVITY = 9.80665  # [m/s^2]
FLOW = THRUST / (ISP * GRAVITY)  # [kg/s]


def _dynamic_tank(mount=None):
    """Attach one centered nozzle and a spherical tank."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = HUB_MASS
    sc.hub.IHubPntBc_B = (np.eye(3) * 100.0).tolist()  # [kg*m^2]
    thrusters = thrusterDynamicEffector.ThrusterDynamicEffector()
    nozzle = thrusterDynamicEffector.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.MaxThrust = THRUST
    nozzle.steadyIsp = ISP
    if mount is None:
        thrusters.addThruster(nozzle)
    else:
        thrusters.addThruster(nozzle, mount)
    sc.addDynamicEffector(thrusters)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = FUEL_MASS
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    tank.addThrusterSet(thrusters)
    sc.addStateEffector(tank)
    return sc, thrusters, tank, nozzle


@pytest.mark.parametrize("repeat", [False, True])
def test_dynamic_mount_reset_velocity(repeat):
    """Initial flow must use the reset epoch even when the previous run had a valid pose."""
    mount = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload(), 0)
    sc, thrusters, tank, nozzle = _dynamic_tank(mount)
    arm = 2.0  # [m]
    velocity = [1.0, 2.0, 3.0]  # [m/s]
    tank.setR_TB_B([arm, 0.0, 0.0])  # [m]
    sc.hub.v_CN_NInit = velocity
    thrusters.Reset(0)
    thrusters.NewThrustCmds = messaging.DoubleVector([1.0])  # [s]
    thrusters.ConfigureThrustRequests(0.0)  # [s]
    thrusters.ComputeThrusterFire(nozzle, 0.0)  # [s] already firing before the tank is sampled
    sc.Reset(0)
    if repeat:
        sc.Reset(STEP // 10)
    flow = 0.0 if repeat else FLOW  # [kg/s] the old mount pose is stale on the second reset
    assert thrusters.mDotTotal == pytest.approx(flow)
    state = sc.scStateOutMsg.read()
    np.testing.assert_allclose(state.v_CN_N, velocity, rtol=0, atol=1e-14)  # [m/s]
    # The moving center of mass offsets the hub velocity by -d(m_fuel * arm / m_total)/dt.
    correction = flow * arm * HUB_MASS / (HUB_MASS + FUEL_MASS)**2
    assert state.v_BN_N[0] == pytest.approx(velocity[0] + correction, abs=1e-14)  # [m/s]
