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

"""Verify optical geometry, configurable gates, and native message connections."""

import math

import pytest
from Basilisk.architecture import messaging
from Basilisk.simulation import eclipse
from Basilisk.simulation.groundOpticalVisibility import GroundOpticalVisibility
from Basilisk.simulation.groundTelescope import GroundTelescope
from Basilisk.utilities import SimulationBaseClass, macros


def make_model():
    """Create retained native writers and a known right-triangle geometry."""
    model = GroundOpticalVisibility()
    writers, payloads = {}, {}
    for name, kind in (
        ("groundState", "GroundState"),
        ("targetState", "SCStates"),
        ("sun", "SpicePlanetState"),
        ("eclipse", "Eclipse"),
    ):
        writers[name] = getattr(messaging, kind + "Msg")()
        payloads[name] = getattr(messaging, kind + "MsgPayload")()
        getattr(model, name + "InMsg").subscribeTo(writers[name])
    payloads["groundState"].r_LN_N = [0.0, 0.0, 0.0]  # [m]
    payloads["groundState"].rHat_LP_N = [0.0, 0.0, 2.0]  # [-] tests normalization
    payloads["targetState"].r_BN_N = [1000.0, 0.0, 0.0]  # [m]
    payloads["sun"].PositionVector = [1000.0, 1000.0, 0.0]  # [m] synthetic geometry
    set_fraction(payloads["eclipse"], 1.0)
    model.maxSunElevation = 0.0  # [rad] allow Sun exactly at horizon
    model.Reset(0)
    publish(writers, payloads)
    return model, writers, payloads


def set_fraction(payload, value):
    """Set the solar disk fraction using the installed payload spelling."""
    name = (
        "illuminationFactor"
        if hasattr(payload, "illuminationFactor")
        else "shadowFactor"
    )
    setattr(payload, name, value)


def publish(writers, payloads, time=0):
    """Write a complete set of native input messages at time [ns]."""
    for name, writer in writers.items():
        writer.write(payloads[name], time)


def test_geometry_and_defaults():
    """Check analytic angles, default thresholds, and normalized surface normal."""
    defaults = GroundOpticalVisibility()
    assert defaults.maxSunElevation == math.radians(-12)
    assert defaults.minSunSeparation == math.radians(30)
    assert defaults.minIlluminationFraction == 0.99
    assert defaults.maxInputAge == 1.0
    model, writers, payloads = make_model()
    model.UpdateState(0)
    assert model.sunElevation == pytest.approx(0)
    assert model.sunSeparation == pytest.approx(math.pi / 4)
    assert model.phaseAngle == pytest.approx(math.pi / 2)
    assert model.visible and model.inputsValid
    assert model.visibilityOutMsg.read().deviceStatus == 1
    # Geometry is translation invariant when all inputs share an origin.
    for payload, field in (
        (payloads["groundState"], "r_LN_N"),
        (payloads["targetState"], "r_BN_N"),
        (payloads["sun"], "PositionVector"),
    ):
        setattr(payload, field, [x + 5000 for x in getattr(payload, field)])  # [m]
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.phaseAngle == pytest.approx(math.pi / 2)
    assert model.visible


@pytest.mark.parametrize(
    "attribute, diagnostic, delta",
    [
        ("maxSunElevation", "sunElevation", -1e-8),  # [rad]
        ("minSunSeparation", "sunSeparation", 1e-8),  # [rad]
        ("minIlluminationFraction", "illuminationFraction", 1e-8),  # [-]
    ],
)
def test_settable_thresholds(attribute, diagnostic, delta):
    """Accept equality and apply configuration changes on the next update."""
    model, writers, payloads = make_model()
    set_fraction(payloads["eclipse"], 0.995)
    publish(writers, payloads)
    model.UpdateState(0)
    boundary = getattr(model, diagnostic)
    setattr(model, attribute, boundary)
    model.UpdateState(0)
    assert model.visible
    setattr(model, attribute, boundary + delta)
    model.UpdateState(0)
    assert not model.visible and model.inputsValid


@pytest.mark.parametrize("name", ["groundState", "targetState", "sun", "eclipse"])
def test_native_link_lifecycle(name):
    """Close the gate for absent, unwritten, old, or future input and recover."""
    model, writers, payloads = make_model()
    reader = getattr(model, name + "InMsg")
    reader.unsubscribe()
    model.UpdateState(0)
    assert model.reason == "missing_" + name
    assert not model.visible and math.isnan(model.sunElevation)
    replacement = type(writers[name])()
    reader.subscribeTo(replacement)
    model.UpdateState(0)
    assert model.reason == "unwritten_" + name
    replacement.write(payloads[name], 2_000_000_000)  # [ns]
    model.UpdateState(0)
    assert model.reason == "stale_" + name
    reader.subscribeTo(writers[name])
    now = 15_000_000_000  # [ns]
    publish(writers, payloads, now)
    writers[name].write(payloads[name], now - 1_000_000_000)  # [ns]
    model.UpdateState(now)  # Only this reader is exactly at the age limit.
    assert model.visible
    assert model.visibilityOutMsg.read().deviceStatus == 1
    model.UpdateState(now + 1)  # [ns] only this reader is stale
    assert model.reason == "stale_" + name and not model.inputsValid
    assert not model.visible and model.visibilityOutMsg.read().deviceStatus == 0
    writers[name].write(payloads[name], now + 1)
    model.UpdateState(now + 1)
    assert model.visible and model.visibilityOutMsg.read().deviceStatus == 1


@pytest.mark.parametrize(
    "fraction, expected_reason",  # fraction [-]
    [
        (0.0, "insufficient_illumination"),
        (0.5, "insufficient_illumination"),
        (0.989, "insufficient_illumination"),
        (0.99, ""),
        (1.0, ""),
        (-0.1, "invalid_illumination"),
        (1.1, "invalid_illumination"),
        (math.nan, "invalid_illumination"),
    ],
)
def test_illumination(fraction, expected_reason):
    """Check the inclusive 0.99 default threshold and reject invalid fractions."""
    model, writers, payloads = make_model()
    set_fraction(payloads["eclipse"], fraction)
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.reason == expected_reason
    assert model.visible == (expected_reason == "")
    assert model.visibilityOutMsg.read().deviceStatus == int(model.visible)
    if expected_reason == "invalid_illumination":
        assert not model.inputsValid
        assert math.isnan(model.illuminationFraction)
    else:
        assert model.inputsValid
        assert model.illuminationFraction == fraction


def test_zero_illumination_threshold():
    """Allow full shadow when the illumination threshold is disabled."""
    model, writers, payloads = make_model()
    model.minIlluminationFraction = 0.0  # [-]
    set_fraction(payloads["eclipse"], 0.0)
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.inputsValid and model.illuminatedEnough
    assert model.visible and model.reason == ""
    assert model.visibilityOutMsg.read().deviceStatus == 1


@pytest.mark.parametrize(
    "name, field, value",
    [
        ("groundState", "rHat_LP_N", [0, 0, 0]),  # [-]
        ("targetState", "r_BN_N", [0, 0, 0]),  # [m]
        ("sun", "PositionVector", [1000, 0, 0]),  # [m]
        ("sun", "PositionVector", [math.nan, 0, 0]),  # [m]
    ],
)
def test_invalid_geometry(name, field, value):
    """Reject undefined sight lines and nonfinite positions without stale diagnostics."""
    model, writers, payloads = make_model()
    model.UpdateState(0)
    setattr(payloads[name], field, value)
    publish(writers, payloads)
    model.UpdateState(0)
    assert not model.visible and not model.inputsValid
    assert model.reason == "invalid_geometry"
    assert math.isnan(model.phaseAngle)


@pytest.mark.parametrize(
    "name, value",
    [
        ("maxSunElevation", math.pi),  # [rad]
        ("minSunSeparation", -0.1),  # [rad]
        ("minIlluminationFraction", 1.1),  # [-]
        ("maxInputAge", 0),  # [s]
        ("maxInputAge", math.nan),  # [s]
    ],
)
def test_invalid_configuration(name, value):
    """Reject out-of-range settings at initialization and after runtime changes."""
    model = GroundOpticalVisibility()
    setattr(model, name, value)
    with pytest.raises(ValueError):
        model.Reset(0)
    with pytest.raises(ValueError):
        model.UpdateState(0)


def test_native_telescope_connection():
    """Drive a telescope gate through native messages as sunlight changes."""
    model, writers, payloads = make_model()
    telescope = GroundTelescope()
    telescope.trackingGain = [8.0, 8.0]  # [1/s] short native gate test
    telescope.maxInputAge = 2.0  # [s] stationary synthetic messages
    access = messaging.AccessMsg()
    geometry = messaging.AccessMsgPayload()
    geometry.hasAccess = 1
    geometry.elevation = 0.1  # [rad]
    access.write(geometry)
    telescope.accessInMsg.subscribeTo(access)
    telescope.visibilityInMsg.subscribeTo(model.visibilityOutMsg)
    telescope.Reset(0)
    model.UpdateState(0)
    telescope.UpdateState(0)
    assert telescope.status == "SLEWING"
    telescope.UpdateState(2_000_000_000)  # [ns]
    assert telescope.status == "TRACKING"
    set_fraction(payloads["eclipse"], 0)
    publish(writers, payloads, 2_000_000_000)
    model.UpdateState(2_000_000_000)
    telescope.UpdateState(2_000_000_000)
    assert telescope.reason == "invisible"
    assert telescope.rates == [0, 0]
    set_fraction(payloads["eclipse"], 1)
    publish(writers, payloads, 2_000_000_000)
    model.UpdateState(2_000_000_000)
    telescope.UpdateState(2_000_000_000)
    assert telescope.status == "TRACKING"


def test_visibility_does_not_replace_access():
    """A below-horizon target can pass optical tests; access is a separate gate."""
    model, writers, payloads = make_model()
    payloads["targetState"].r_BN_N = [1000.0, 0.0, -1000.0]  # [m]
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.visible


def test_scheduled_native_eclipse():
    """Use real eclipse output in a scheduled simulation through shadow recovery."""
    model, writers, payloads = make_model()
    model.maxSunElevation = math.pi / 2  # [rad] isolate the illumination gate
    model.minSunSeparation = 0.0  # [rad]
    payloads["groundState"].r_LN_N = [0.0, 0.0, 6378e3]  # [m]
    payloads["sun"].PositionVector = [149597870700.0, 0.0, 0.0]  # [m]
    payloads["targetState"].r_BN_N = [-7000e3, 0.0, 0.0]  # [m] behind Earth
    publish(writers, payloads)
    earth_payload = messaging.SpicePlanetStateMsgPayload()
    earth_payload.PlanetName = "earth"
    earth = messaging.SpicePlanetStateMsg().write(earth_payload)
    shadow = eclipse.Eclipse()
    shadow.sunInMsg.subscribeTo(writers["sun"])
    shadow.addPlanetToModel(earth)
    shadow.addSpacecraftToModel(writers["targetState"])
    model.eclipseInMsg.subscribeTo(shadow.eclipseOutMsgs[0])
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("visibilityProcess")
    process.addTask(simulation.CreateNewTask("visibilityTask", macros.sec2nano(0.1)))
    simulation.AddModelToTask("visibilityTask", shadow, 20)
    simulation.AddModelToTask("visibilityTask", model, 10)
    simulation.InitializeSimulation()
    simulation.ConfigureStopTime(0)
    simulation.ExecuteSimulation()
    assert model.illuminationFraction == pytest.approx(0)
    assert not model.visible
    payloads["targetState"].r_BN_N = [7000e3, 0.0, 0.0]  # [m] sunward of Earth
    publish(writers, payloads, macros.sec2nano(0.1))
    simulation.ConfigureStopTime(macros.sec2nano(0.1))
    simulation.ExecuteSimulation()
    assert model.illuminationFraction == pytest.approx(1)
    assert model.visible
