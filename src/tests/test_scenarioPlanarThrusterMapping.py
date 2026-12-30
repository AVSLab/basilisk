#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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


"""Check the four-jet planar maneuvers and generate the scenario figures."""

import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

from Basilisk.utilities import simHelpers

path = Path(__file__).resolve().parent
sys.path.append(str(path.parents[1] / "examples"))
import scenarioPlanarThrusterMapping as scenario

pytestmark = pytest.mark.scenarioTest


@pytest.mark.parametrize(
    "locations, force_x, torque_z, expected, position",
    [  # nozzle positions [m], X force [N], Z torque [N*m], jet forces [N], final XY [m]
        (scenario.LOCATIONS, 1.0, None, [1.0, 0.0, 0.5, 0.5], [0.90299974, -0.00056532]),
        (scenario.LOCATIONS, None, 0.25, [0.5, 0.5, 0.0, 0.0], [0.0, 0.0]),
        (scenario.LOCATIONS, 1.0, 0.25, [1.0, 0.0, 0.0, 0.0], [0.86597997, 0.16234881]),
        (scenario.SHORT_ARM_LOCATIONS, 1.0, None, [1.0, 0.0, 1.0, 1.0], [0.903, 0.0]),
    ],
    ids=["slide", "turn", "slide-and-turn", "short-arm-slide"],
)
def test_maneuver(locations, force_x, torque_z, expected, position):
    """Check the allocation and the motion produced by rectangular thrust pulses.

    The reference positions come from independent eight-point Gauss-Legendre
    integration of the rotating thrust divided by mass, weighted by the time
    remaining in the burn. Between valve transitions the torque is constant,
    so the yaw angle is a quadratic function of time.

    :param locations: Nozzle positions in the body frame in meters.
    :param force_x: Requested X force in newtons or None for a disconnected input.
    :param torque_z: Requested yaw torque in newton meters or None for a disconnected input.
    :param expected: Hand-calculated average forces in newtons, in jet order.
    :param position: Reference final inertial X and Y coordinates in meters.
    """
    result = scenario.simulate(locations, force_x, torque_z)
    arms = np.cross(locations, scenario.DIRECTIONS)  # [m]
    np.testing.assert_allclose(result.thrust, expected, rtol=0, atol=1e-12)  # [N]
    np.testing.assert_allclose(result.thrust @ scenario.DIRECTIONS, [force_x or 0, 0, 0], atol=1e-12)  # [N]
    np.testing.assert_allclose(result.thrust @ arms, [0, 0, torque_z or 0], atol=1e-12)  # [N*m]

    period = 0.04  # [s]
    duration = 6.0  # [s]
    max_thrust = 2.0  # [N]
    inertia = 4.0  # [kg*m^2]
    pulse = np.array(expected)*period/max_thrust  # [s]
    np.testing.assert_allclose(result.on_time, pulse, rtol=0, atol=1e-12)  # [s]
    assert result.time[-1] == pytest.approx(duration)

    # For the final angle each pulse contributes its angular impulse times
    # the time from its midpoint to the end of the burn, divided by inertia.
    starts = np.arange(0, duration, period)  # [s]
    remaining = duration - (starts[:, None] + pulse/2)  # [s]
    impulse = max_thrust*arms[:, 2]*pulse  # [N*m*s]
    yaw = np.sum(remaining*impulse)/inertia  # [rad]
    assert result.yaw[-1] == pytest.approx(np.degrees(yaw), abs=1e-8)  # [deg]
    np.testing.assert_allclose(result.position[-1], position, rtol=0, atol=1e-7)  # [m]

    # Require actual samples at both pulse cutoffs. Sampling once per period hides the yaw excursion.
    first = result.time <= period
    for instant in (0.0, 0.010, 0.020, period):  # [s]
        assert np.any(np.isclose(result.time[first], instant, rtol=0, atol=1e-12)), f"Missing sample at {instant} s"
    elapsed = np.minimum(result.time[first, None], pulse)  # [s]
    rate = max_thrust*(elapsed @ arms[:, 2])/inertia  # [rad/s]
    np.testing.assert_allclose(result.yaw_rate[first], np.degrees(rate), atol=1e-10)  # [deg/s]


@pytest.mark.parametrize("torque_z", [0.75, -0.75])  # [N*m]
def test_yaw_through_shadow_switch(torque_z):
    """Check accumulated yaw in both directions through an MRP shadow-set switch.

    :param torque_z: Body Z torque in newton meters.
    """
    result = scenario.simulate(scenario.LOCATIONS, torque_z=torque_z)
    # The pulse edges coincide with samples, so integrating the piecewise linear rate is exact.
    mean_rate = (result.yaw_rate[:-1] + result.yaw_rate[1:])/2  # [deg/s]
    yaw = np.cumsum(mean_rate*np.diff(result.time))  # [deg]
    assert np.sign(torque_z)*yaw[-1] > 180.0  # [deg]
    np.testing.assert_allclose(result.yaw[1:], yaw, rtol=0, atol=1e-9)  # [deg]


def test_scenario_planar_thruster_mapping(show_plots):
    """Check the two plotted slide histories and save both documentation figures.

    :param show_plots: Display the scenario figures when requested by pytest.
    """
    # Capture the data used by each schematic while still drawing the actual figures.
    with patch.object(scenario, "plot_platform", wraps=scenario.plot_platform) as draw:
        figures = scenario.run(show_plots)
    platforms = {call.args[1]: call.args[2] for call in draw.call_args_list}
    assert set(figures) == {"scenarioPlanarThrusterMapping1", "scenarioPlanarThrusterMapping2"}

    # Zero yaw rate alone cannot distinguish a correctly balanced pulse from no firing at all.
    comparison = figures["scenarioPlanarThrusterMapping2"]
    curves = {line.get_label(): line for ax in comparison.axes for line in ax.get_lines()}
    times = [0.0, 10.0, 20.0, 40.0]  # [ms]
    # The balanced slide applies -0.5 N*m for 10 ms to a 4 kg*m^2 yaw inertia.
    peak_rate = np.degrees(-0.5*0.010/4.0)  # [deg/s]
    expected = {  # nozzle positions [m], jet forces [N], yaw rates [deg/s]
        "Balanced": (scenario.LOCATIONS, [1., 0., 0.5, 0.5], [0., peak_rate, 0., 0.]),
        "Unbalanced": (scenario.SHORT_ARM_LOCATIONS, [1., 0., 1., 1.], [0., 0., 0., 0.]),
    }
    for label, (locations, thrust, rates) in expected.items():
        np.testing.assert_array_equal(platforms[label].locations, locations)
        np.testing.assert_allclose(platforms[label].thrust, thrust, rtol=0, atol=1e-12)  # [N]
        time, rate = curves[label].get_data()
        for instant, value in zip(times, rates):
            index = np.argmin(np.abs(time-instant))
            assert time[index] == pytest.approx(instant)  # [ms]
            assert rate[index] == pytest.approx(value, abs=1e-10)  # [deg/s]

    for name, figure in figures.items():
        simHelpers.saveScenarioFigure(name, figure, path)
