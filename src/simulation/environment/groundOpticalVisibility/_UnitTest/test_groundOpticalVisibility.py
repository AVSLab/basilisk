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

import gc
import math
import weakref

import pytest
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError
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
    model.setMaxSunElevation(0.0)  # [rad] allow Sun exactly at horizon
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


def test_configuration_accessors():
    """Read back the configured optical thresholds and apply them on update."""
    model, _writers, _payloads = make_model()
    model.setMaxSunElevation(-0.1)  # [rad]
    model.setMinSunSeparation(0.2)  # [rad]
    model.setMinIlluminationFraction(0.75)  # [-]
    model.setMaxInputAge(2.0)  # [s]
    assert model.getMaxSunElevation() == -0.1  # [rad]
    assert model.getMinSunSeparation() == 0.2  # [rad]
    assert model.getMinIlluminationFraction() == 0.75  # [-]
    assert model.getMaxInputAge() == 2.0  # [s]
    model.UpdateState(0)
    assert not model.getVisible()
    assert model.getReason() == "daylight"


def test_visibility_diagnostics_are_read_only():
    """Check the individual gate flags and the absence of diagnostic setters."""
    model, _writers, _payloads = make_model()
    model.UpdateState(0)
    assert model.getInputsValid() and model.getVisible()
    assert model.getDarkEnough()
    assert model.getSunSeparated()
    assert model.getIlluminatedEnough()
    assert model.getReason() == ""
    for name in (
        "SunElevation",
        "SunSeparation",
        "PhaseAngle",
        "IlluminationFraction",
        "InputsValid",
        "DarkEnough",
        "SunSeparated",
        "IlluminatedEnough",
        "Visible",
        "Reason",
    ):
        assert not hasattr(model, name[0].lower() + name[1:])
        assert not hasattr(model, "set" + name)


def test_geometry_and_defaults():
    """Check analytic angles, default thresholds, and normalized surface normal."""
    defaults = GroundOpticalVisibility()
    assert defaults.getMaxSunElevation() == math.radians(-12)
    assert defaults.getMinSunSeparation() == math.radians(30)
    assert defaults.getMinIlluminationFraction() == 0.99
    assert defaults.getMaxInputAge() == 1.0
    model, writers, payloads = make_model()
    model.UpdateState(0)
    assert model.getSunElevation() == pytest.approx(0)
    assert model.getSunSeparation() == pytest.approx(math.pi / 4)
    assert model.getPhaseAngle() == pytest.approx(math.pi / 2)
    assert model.getVisible() and model.getInputsValid()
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
    assert model.getPhaseAngle() == pytest.approx(math.pi / 2)
    assert model.getVisible()


def assert_optical_gate(model, separation, phase, visible):
    """Check the angular diagnostics [rad] and the gate sent to the telescope."""
    assert model.getInputsValid()
    assert model.getSunSeparated() == visible
    assert model.getVisible() == visible
    assert model.getReason() == ("" if visible else "sun_separation")
    assert model.visibilityOutMsg.read().deviceStatus == int(visible)
    tolerance = 1e-15  # [rad] Use absolute error at both ends of the interval.
    assert model.getSunSeparation() == pytest.approx(separation, rel=0, abs=tolerance)
    assert model.getPhaseAngle() == pytest.approx(phase, rel=0, abs=tolerance)


@pytest.mark.parametrize(
    "target_scale, minimum, separation, phase, visible",  # [m], [rad], [rad], [rad], [-]
    [
        (1e6, 1e-8, 0.0, math.pi, False),
        (-1e6, math.pi, math.pi, 0.0, True),
    ],
    ids=["aligned", "opposite"],
)
def test_collinear_sight_lines(target_scale, minimum, separation, phase, visible):
    """Reject exact alignment and accept exact opposition at the inclusive pi limit."""
    model, writers, payloads = make_model()
    # A diagonal sight line exposes rounding in the normalized dot product.
    payloads["sun"].PositionVector = [1e11, 1e11, -1e11]  # [m]
    payloads["targetState"].r_BN_N = [target_scale, target_scale, -target_scale]  # [m]
    model.setMinSunSeparation(minimum)
    publish(writers, payloads)
    model.UpdateState(0)

    assert_optical_gate(model, separation, phase, visible)


@pytest.mark.parametrize(
    "target_x", [1e6, -1e6], ids=["near-aligned", "near-opposite"]  # [m]
)
def test_nearly_collinear_sight_lines(target_x):
    """Resolve small offsets from zero and pi at both the station and target."""
    model, writers, payloads = make_model()
    sun_x = 1e11  # [m]
    offset = 0.01  # [m] transverse target offset
    payloads["sun"].PositionVector = [sun_x, 0.0, 0.0]  # [m]
    payloads["targetState"].r_BN_N = [target_x, offset, 0.0]  # [m]
    publish(writers, payloads)

    # The three interior angles of the station-target-Sun triangle sum to pi.
    deviation = math.atan(offset / abs(target_x))  # [rad]
    sun_angle = math.atan(offset / (sun_x - target_x))  # [rad]
    separation = deviation if target_x > 0 else math.pi - deviation  # [rad]
    phase = (math.pi - deviation if target_x > 0 else deviation) - sun_angle  # [rad]
    for delta, visible in [(2e-9, False), (-2e-9, True)]:  # [rad] threshold offset
        model.setMinSunSeparation(separation + delta)
        model.UpdateState(0)
        assert_optical_gate(model, separation, phase, visible)


@pytest.mark.parametrize("side", [-1, 1], ids=["nadir", "zenith"])
def test_vertical_sun_elevation(side):
    """Accept equality at either vertical direction for a diagonal station normal."""
    model, writers, payloads = make_model()
    payloads["groundState"].rHat_LP_N = [1.0, 1.0, 0.0]  # [-]
    payloads["sun"].PositionVector = [side * 1e11, side * 1e11, 0.0]  # [m]
    limit = side * math.pi / 2  # [rad]
    model.setMaxSunElevation(limit)
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.getSunElevation() == pytest.approx(limit, abs=1e-15)  # [rad]
    assert model.getDarkEnough() and model.getVisible()
    assert model.visibilityOutMsg.read().deviceStatus == 1


@pytest.mark.parametrize("side", [-1, 1], ids=["near-nadir", "near-zenith"])
def test_nearly_vertical_sun_elevation(side):
    """Resolve a small horizontal Sun component on both sides of the darkness threshold."""
    model, writers, payloads = make_model()
    horizontal = 500.0  # [m]
    vertical = 1e11  # [m]
    payloads["sun"].PositionVector = [horizontal, 0.0, side * vertical]  # [m]
    publish(writers, payloads)
    elevation = side * (math.pi / 2 - math.atan(horizontal / vertical))  # [rad]
    for delta, visible in [(-3e-9, False), (3e-9, True)]:  # [rad] threshold offset
        model.setMaxSunElevation(elevation + delta)
        model.UpdateState(0)
        assert model.getSunElevation() == pytest.approx(elevation, abs=1e-15)  # [rad]
        assert model.getDarkEnough() == visible
        assert model.getVisible() == visible
        assert model.getReason() == ("" if visible else "daylight")
        assert model.visibilityOutMsg.read().deviceStatus == int(visible)


@pytest.mark.parametrize(
    "setter, getter, delta",
    [
        (
            GroundOpticalVisibility.setMaxSunElevation,
            GroundOpticalVisibility.getSunElevation,
            -1e-8,  # [rad]
        ),
        (
            GroundOpticalVisibility.setMinSunSeparation,
            GroundOpticalVisibility.getSunSeparation,
            1e-8,  # [rad]
        ),
        (
            GroundOpticalVisibility.setMinIlluminationFraction,
            GroundOpticalVisibility.getIlluminationFraction,
            1e-8,  # [-]
        ),
    ],
)
def test_settable_thresholds(setter, getter, delta):
    """Accept equality and apply configuration changes on the next update."""
    model, writers, payloads = make_model()
    set_fraction(payloads["eclipse"], 0.995)
    publish(writers, payloads)
    model.UpdateState(0)
    boundary = getter(model)
    setter(model, boundary)
    model.UpdateState(0)
    assert model.getVisible()
    setter(model, boundary + delta)
    model.UpdateState(0)
    assert not model.getVisible() and model.getInputsValid()


@pytest.mark.parametrize("name", ["groundState", "targetState", "sun", "eclipse"])
def test_native_link_lifecycle(name):
    """Close the gate for absent, unwritten, old, or future input and recover."""
    model, writers, payloads = make_model()
    reader = getattr(model, name + "InMsg")
    reader.unsubscribe()
    model.UpdateState(0)
    assert model.getReason() == "missing_" + name
    assert not model.getVisible() and math.isnan(model.getSunElevation())
    replacement = type(writers[name])()
    reader.subscribeTo(replacement)
    model.UpdateState(0)
    assert model.getReason() == "unwritten_" + name
    replacement.write(payloads[name], 2_000_000_000)  # [ns]
    model.UpdateState(0)
    assert model.getReason() == "stale_" + name
    reader.subscribeTo(writers[name])
    now = 15_000_000_000  # [ns]
    publish(writers, payloads, now)
    writers[name].write(payloads[name], now - 1_000_000_000)  # [ns]
    model.UpdateState(now)  # Only this reader is exactly at the age limit.
    assert model.getVisible()
    assert model.visibilityOutMsg.read().deviceStatus == 1
    model.UpdateState(now + 1)  # [ns] only this reader is stale
    assert model.getReason() == "stale_" + name and not model.getInputsValid()
    assert not model.getVisible() and model.visibilityOutMsg.read().deviceStatus == 0
    writers[name].write(payloads[name], now + 1)
    model.UpdateState(now + 1)
    assert model.getVisible() and model.visibilityOutMsg.read().deviceStatus == 1


@pytest.mark.parametrize("name", ["groundState", "targetState", "sun", "eclipse"])
@pytest.mark.parametrize(
    "max_age_ns",  # [ns]
    [
        1_001_000_000,
        2**23 * 1_000_000_000 + 1,  # [ns] First pair that rounds to the same double in seconds.
        2**53,
        10_000_000_000_000_000,
        2**34 * 1_000_000_000 + 1_953_125,  # [ns] 2**34 s plus 1/512 s
    ],
)
def test_message_age_boundary(name, max_age_ns):
    """Close the gate one nanosecond past the inclusive age limit for each input."""
    model, writers, payloads = make_model()
    model.setMaxInputAge(max_age_ns / 1_000_000_000)  # [s]
    written_ns = 3_100_000_000  # [ns]
    now_ns = written_ns + max_age_ns  # [ns]
    publish(writers, payloads, now_ns)
    writers[name].write(payloads[name], written_ns)
    model.UpdateState(now_ns)
    assert model.getInputsValid() and model.getVisible()
    assert model.visibilityOutMsg.read().deviceStatus == 1

    model.UpdateState(now_ns + 1)  # [ns]
    assert model.getReason() == "stale_" + name
    assert not model.getInputsValid() and not model.getVisible()
    assert model.visibilityOutMsg.read().deviceStatus == 0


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
    assert model.getReason() == expected_reason
    assert model.getVisible() == (expected_reason == "")
    assert model.visibilityOutMsg.read().deviceStatus == int(model.getVisible())
    if expected_reason == "invalid_illumination":
        assert not model.getInputsValid()
        assert math.isnan(model.getIlluminationFraction())
    else:
        assert model.getInputsValid()
        assert model.getIlluminationFraction() == fraction


def test_zero_illumination_threshold():
    """Allow full shadow when the illumination threshold is disabled."""
    model, writers, payloads = make_model()
    model.setMinIlluminationFraction(0.0)  # [-]
    set_fraction(payloads["eclipse"], 0.0)
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.getInputsValid() and model.getIlluminatedEnough()
    assert model.getVisible() and model.getReason() == ""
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
    assert not model.getVisible() and not model.getInputsValid()
    assert model.getReason() == "invalid_geometry"
    assert math.isnan(model.getPhaseAngle())


@pytest.mark.parametrize(
    "setter, value",
    [
        (GroundOpticalVisibility.setMaxSunElevation, math.pi),  # [rad]
        (GroundOpticalVisibility.setMinSunSeparation, -0.1),  # [rad]
        (GroundOpticalVisibility.setMinIlluminationFraction, 1.1),  # [-]
        (GroundOpticalVisibility.setMaxInputAge, 0),  # [s]
        (GroundOpticalVisibility.setMaxInputAge, math.nan),  # [s]
    ],
)
def test_invalid_configuration(setter, value):
    """Reject out-of-range settings at initialization and after runtime changes."""
    model = GroundOpticalVisibility()
    setter(model, value)
    with pytest.raises(BasiliskError):
        model.Reset(0)
    with pytest.raises(BasiliskError):
        model.UpdateState(0)


def test_native_telescope_connection():
    """Drive a telescope gate through native messages as sunlight changes."""
    model, writers, payloads = make_model()
    telescope = GroundTelescope()
    telescope.setTrackingGain([8.0, 8.0])  # [1/s] short native gate test
    telescope.setMaxInputAge(2.0)  # [s] stationary synthetic messages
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
    assert telescope.getStatus() == "SLEWING"
    telescope.UpdateState(2_000_000_000)  # [ns]
    assert telescope.getStatus() == "TRACKING"
    set_fraction(payloads["eclipse"], 0)
    publish(writers, payloads, 2_000_000_000)
    model.UpdateState(2_000_000_000)
    telescope.UpdateState(2_000_000_000)
    assert telescope.getReason() == "invisible"
    assert telescope.getRates() == (0, 0)
    set_fraction(payloads["eclipse"], 1)
    publish(writers, payloads, 2_000_000_000)
    model.UpdateState(2_000_000_000)
    telescope.UpdateState(2_000_000_000)
    assert telescope.getStatus() == "TRACKING"


def test_native_visibility_output_lifetime():
    """Keep the gate's embedded output alive until the mount observes disconnection."""
    gate = GroundOpticalVisibility()
    gate.Reset(0)
    telescope = GroundTelescope()
    telescope.visibilityInMsg.subscribeTo(gate.visibilityOutMsg)
    telescope.Reset(0)
    producer = weakref.ref(gate)
    del gate
    gc.collect()
    assert producer() is not None
    assert telescope.visibilityInMsg().deviceStatus == 0

    telescope.visibilityInMsg.unsubscribe()
    gc.collect()
    assert producer() is not None
    telescope.UpdateState(0)
    gc.collect()
    assert producer() is None


def test_visibility_does_not_replace_access():
    """A below-horizon target can pass optical tests; access is a separate gate."""
    model, writers, payloads = make_model()
    payloads["targetState"].r_BN_N = [1000.0, 0.0, -1000.0]  # [m]
    publish(writers, payloads)
    model.UpdateState(0)
    assert model.getVisible()


def test_scheduled_native_eclipse():
    """Use real eclipse output in a scheduled simulation through shadow recovery."""
    model, writers, payloads = make_model()
    model.setMaxSunElevation(math.pi / 2)  # [rad] isolate the illumination gate
    model.setMinSunSeparation(0.0)  # [rad]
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
    assert model.getIlluminationFraction() == pytest.approx(0)
    assert not model.getVisible()
    payloads["targetState"].r_BN_N = [7000e3, 0.0, 0.0]  # [m] sunward of Earth
    publish(writers, payloads, macros.sec2nano(0.1))
    simulation.ConfigureStopTime(macros.sec2nano(0.1))
    simulation.ExecuteSimulation()
    assert model.getIlluminationFraction() == pytest.approx(1)
    assert model.getVisible()
