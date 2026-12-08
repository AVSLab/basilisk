# ISC License
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Permission to use, copy, modify, and/or distribute this software for any purpose
# with or without fee is hereby granted, provided that the above copyright notice
# and this permission notice appear in all copies.
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES WITH
# REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY
# AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT,
# INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM
# LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR
# OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
# PERFORMANCE OF THIS SOFTWARE.

"""Validate the complete access, eclipse, optical visibility, and tracking chain."""

import importlib.util
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pytest


# Resolve rise, penumbra, and setting without repeating the fine-step tracking test.
EVENT_STEP = 0.5  # [s]


def load_scenario():
    """Load the example from the checkout using installed Basilisk modules."""
    path = Path(__file__).resolve().parents[2] / "examples/scenarioGroundTelescope.py"
    spec = importlib.util.spec_from_file_location("scenarioGroundTelescope", path)
    scenario = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(scenario)
    return scenario


def test_scenario_ground_telescope():
    """Use dated SPICE states to track a sunlit target until eclipse closes the gate."""
    scenario = load_scenario()
    model, log, figure = scenario.run(
        show_plots=False, duration=240.0, initial_phase=-0.08, step=EVENT_STEP
    )
    assert model.accessInMsg.isLinked() and model.visibilityInMsg.isLinked()
    assert model.status == "WAITING" and model.reason == "invisible"
    assert log["time"][-1] == 240.0
    assert "SLEWING" in log["status"] and "TRACKING" in log["status"]
    assert all(log["inputs_valid"])
    assert all(log["has_access"])  # Final rejection must be optical, not horizon loss.
    assert all(log["dark_enough"]) and all(log["sun_separated"])
    assert np.degrees(log["sun_elevation"][0]) == pytest.approx(-20.09, abs=0.1)
    assert np.degrees(log["configuration"]["station_latitude"]) == pytest.approx(40.015)
    assert np.degrees(log["configuration"]["station_longitude"]) == pytest.approx(
        -105.2705
    )
    assert log["configuration"]["utc_start"] == "2025 JAN 01 01:35:00.000 (UTC)"
    assert log["configuration"]["origin"] == "earth"
    sun_positions = np.array(log["sun_position"])
    assert np.all(np.linalg.norm(sun_positions, axis=1) > 1.4e11)  # [m]
    assert np.linalg.norm(sun_positions[-1] - sun_positions[0]) > 1e6  # [m] not fixed
    assert (
        np.linalg.norm(np.array(log["earth_dcm"][-1]) - np.array(log["earth_dcm"][0]))
        > 0.01
    )  # [-] Earth rotates
    assert log["illumination_fraction"][0] == pytest.approx(1)
    assert log["illumination_fraction"][-1] == pytest.approx(0)
    fraction = np.array(log["illumination_fraction"])
    assert np.any((fraction > 0) & (fraction < 1))  # Real penumbra samples.
    visible = np.array(log["visible"])
    assert np.array_equal(visible, fraction >= 0.99)
    closed = np.flatnonzero(~visible)
    first_closed = closed[0]
    assert first_closed > 0 and np.all(~visible[first_closed:])
    assert all(state == "WAITING" for state in np.array(log["status"])[closed])
    assert all(reason == "invisible" for reason in np.array(log["reason"])[closed])
    assert all(
        reason == "insufficient_illumination"
        for reason in np.array(log["visibility_reason"])[closed]
    )
    for angle, rate, limit in zip(
        ("azimuth", "elevation"), ("azimuth_rate", "elevation_rate"), model.maxRate
    ):
        assert np.allclose(np.array(log[angle])[closed], log[angle][first_closed])
        assert np.all(np.array(log[rate])[closed] == 0)
        assert np.all(np.abs(log[rate]) <= limit)
    assert not hasattr(model, "command_image") and not hasattr(model, "records")
    plt.close(figure)


def test_scenario_illumination_threshold():
    """Lowering the illumination threshold delays rejection within penumbra."""
    scenario = load_scenario()
    closing_times = []
    for threshold in (0.99, 0.6):  # [-] minimum illumination fraction
        _, log, figure = scenario.run(
            show_plots=False,
            duration=240.0,
            initial_phase=-0.08,
            step=EVENT_STEP,
            min_illumination_fraction=threshold,
        )
        closed = np.flatnonzero(~np.array(log["visible"]))
        closing_times.append(log["time"][closed[0]])
        assert np.array_equal(
            log["visible"], np.array(log["illumination_fraction"]) >= threshold
        )
        plt.close(figure)
    assert closing_times[1] > closing_times[0]


def test_scenario_short_run():
    """Preserve continuous tracking in a short run using the dated geometry."""
    model, log, figure = load_scenario().run(
        show_plots=False, duration=120.0, initial_phase=-0.08
    )
    assert model.status == "TRACKING"
    assert all(log["visible"]) and all(log["has_access"])
    assert all(state == "TRACKING" for state in log["status"][-100:])
    assert abs(log["azimuth"][-1] - log["azimuth"][-101]) > 0.001
    assert model.pointingError <= model.pointingTolerance
    plt.close(figure)


def test_scenario_daylight_epoch():
    """Changing UTC at the same fixed station must produce daylight rejection."""
    model, log, figure = load_scenario().run(
        show_plots=False,
        duration=30.0,
        step=0.1,
        initial_phase=-0.08,
        utc_start="2025 JAN 01 19:00:00.000 (UTC)",
    )
    assert np.all(np.array(log["sun_elevation"]) > 0)
    assert all(log["has_access"]) and all(log["inputs_valid"])
    assert not any(log["dark_enough"]) and not any(log["visible"])
    assert all(state == "WAITING" for state in log["status"])
    assert all("daylight" in reason for reason in log["visibility_reason"])
    assert model.rates == [0, 0]
    assert np.all(np.array(log["azimuth"]) == 0)
    assert np.all(np.array(log["elevation"]) == 0)
    plt.close(figure)


def test_scenario_wait_for_rise():
    """Wait without moving, acquire automatically, then hold through eclipse and setting."""
    model, log, figure = load_scenario().run(show_plots=False, step=EVENT_STEP)
    assert log["time"][-1] == 1200.0
    assert log["configuration"]["initial_phase"] == -0.6
    assert model.accessInMsg.isLinked() and model.visibilityInMsg.isLinked()
    assert log["target_elevation"][0] < 0 and not log["has_access"][0]
    assert log["status"][0] == "WAITING" and log["reason"][0] == "inaccessible"
    available = np.array(log["has_access"]) & np.array(log["visible"])
    active = np.flatnonzero(available)
    assert len(active) > 0
    first, last = active[0], active[-1]
    assert log["time"][first] > 30  # [s] visible initial waiting interval
    assert all(state == "WAITING" for state in log["status"][:first])
    assert log["status"][first] == "SLEWING"
    assert "TRACKING" in log["status"][first : last + 1]
    assert all(log["inputs_valid"])
    assert all(log["dark_enough"])
    assert log["has_access"][last + 1] and not log["visible"][last + 1]
    assert log["reason"][last + 1] == "invisible"
    assert not log["has_access"][-1] and model.reason == "inaccessible"
    assert model.status == "WAITING"
    blocked = ~available
    assert all(state == "WAITING" for state in np.array(log["status"])[blocked])
    for angle, rate, limit in zip(
        ("azimuth", "elevation"), ("azimuth_rate", "elevation_rate"), model.maxRate
    ):
        assert np.all(np.array(log[angle])[: first + 1] == 0)
        assert np.all(np.array(log[rate])[blocked] == 0)
        assert np.allclose(log[angle][last + 1 :], log[angle][last + 1])
        assert np.all(np.abs(log[rate]) <= limit)
    plt.close(figure)


def test_scenario_plot_display(monkeypatch):
    """Request a blocking display when plotting is enabled."""
    calls = []
    monkeypatch.setattr(plt, "show", lambda **kwargs: calls.append(kwargs))
    _, _, figure = load_scenario().run(show_plots=True, duration=1.0, step=0.1)
    assert calls == [{"block": True}]
    plt.close(figure)


def test_scenario_rounded_task_period():
    """Each logged sample corresponds to a fresh task update on the nanosecond clock."""
    _, log, figure = load_scenario().run(show_plots=False, duration=1, step=1 / 6)
    try:
        assert log["time"] == [i * 166_666_667 / 1_000_000_000 for i in range(7)]
        assert np.all(np.diff(log["target_elevation"]) > 0)
        assert log["configuration"]["duration"] == log["time"][-1]
        assert log["configuration"]["step"] == log["time"][1]
    finally:
        plt.close(figure)


def test_scenario_zero_nanosecond_period():
    """Reject a positive task period that rounds to zero nanoseconds."""
    with pytest.raises(ValueError, match="rounds to zero nanoseconds"):
        load_scenario().run(show_plots=False, duration=1e-9, step=1e-10)  # [s]
