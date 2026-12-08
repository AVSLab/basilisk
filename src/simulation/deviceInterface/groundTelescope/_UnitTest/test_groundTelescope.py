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

"""Validate continuous tracking, explicit connections, and availability gating."""

import gc
import math
import weakref

import pytest
from Basilisk.architecture import messaging
from Basilisk.simulation import groundLocation
from Basilisk.simulation.groundTelescope import GroundTelescope
from Basilisk.utilities import SimulationBaseClass, macros


def write_inputs(
    access,
    visibility,
    now,
    azimuth=0.0,  # [rad]
    elevation=0.4,  # [rad]
    visible=True,
    has_access=True,
    az_rate=0.0,  # [rad/s]
    el_rate=0.0,  # [rad/s]
):
    """Publish geometry [rad, rad/s] and an optical gate at simulation time [s]."""
    payload = messaging.AccessMsgPayload()
    payload.azimuth, payload.elevation = azimuth, elevation
    payload.az_dot, payload.hasAccess = az_rate, int(has_access)
    payload.el_dot = el_rate
    access.write(payload, macros.sec2nano(now))
    gate = messaging.DeviceStatusMsgPayload()
    gate.deviceStatus = int(visible)
    visibility.write(gate, macros.sec2nano(now))


def make_model():
    """Return a connected, reset mount and retained input writers."""
    model = GroundTelescope()
    model.trackingGain = [
        8.0,
        8.0,
    ]  # [1/s] short connection tests; nominal gain tested below
    model.initialAngles = [0.0, 0.4]  # [rad]
    access, visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    model.accessInMsg.subscribeTo(access)
    model.visibilityInMsg.subscribeTo(visibility)
    model.Reset(0)
    write_inputs(access, visibility, 0.0)
    return model, access, visibility


def advance(model, access, visibility, start, stop, **kwargs):
    """Advance through fresh samples spaced by 50 ms."""
    step = 0.05  # [s]
    for index in range(round(start / step), round(stop / step) + 1):
        now = index * step  # [s]
        write_inputs(access, visibility, now, **kwargs)
        model.UpdateState(macros.sec2nano(now))


@pytest.mark.parametrize(
    "distance, expected",  # distance [rad], expected duration [s]
    [(0.0, 0.0), (0.1, 0.5), (0.8, 4.0), (-0.8, 4.0)],
)
def test_analytic_slew(distance, expected):
    """Check the kinematic slew-time lower bound against displacement divided by rate."""
    max_rate = 0.2  # [rad/s]
    assert GroundTelescope.slew_duration(distance, max_rate) == pytest.approx(expected)


def test_disconnected_mount():
    """Without a target, hold position for arbitrarily long simulation times."""
    model = GroundTelescope()
    model.initialAngles = [0.2, 0.5]  # [rad]
    model.Reset(0)
    model.UpdateState(macros.sec2nano(1000.0))
    assert model.angles == [0.2, 0.5] and model.rates == [0.0, 0.0]
    assert model.status == "IDLE"
    assert not model.accessInMsg.isLinked() and not model.visibilityInMsg.isLinked()
    assert math.isnan(model.pointingError)


def test_continuous_tracking():
    """Follow one moving target for 120 s while respecting axis speed limits."""
    model, access, visibility = make_model()
    previous = list(model.angles)
    for index in range(2401):
        now = index * 0.05  # [s]
        angle = 0.1 + 0.005 * now  # [rad]
        write_inputs(access, visibility, now, azimuth=angle, az_rate=0.005)
        model.UpdateState(macros.sec2nano(now))
        for axis in range(2):
            assert abs(model.rates[axis]) <= model.maxRate[axis]
            assert (
                abs(model.angles[axis] - previous[axis])
                <= 0.05 * model.maxRate[axis] + 1e-12
            )
        previous = list(model.angles)
    assert model.accessInMsg.isSubscribedTo(access) and model.status == "TRACKING"
    assert model.angles == pytest.approx([0.7, 0.4])
    assert model.rates == pytest.approx([0.005, 0.0])
    assert model.azimuthOutMsg.read().theta == pytest.approx(0.7)


@pytest.mark.parametrize(
    "gate, reason", [("visible", "invisible"), ("has_access", "inaccessible")]
)
def test_wait_and_resume(gate, reason):
    """Hold while blocked, resume automatically, and repeat after tracking loss."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 2.0, azimuth=0.5, **{gate: False})
    assert model.status == "WAITING" and model.reason == reason
    assert model.angles == [0.0, 0.4] and model.rates == [0.0, 0.0]
    advance(model, access, visibility, 2.05, 8.0, azimuth=0.5)
    assert model.status == "TRACKING"
    before = list(model.angles)
    advance(model, access, visibility, 8.05, 9.0, azimuth=-0.5, **{gate: False})
    assert model.angles == before and model.rates == [0.0, 0.0]
    assert model.accessInMsg.isSubscribedTo(access) and model.reason == reason
    advance(model, access, visibility, 9.05, 20.0, azimuth=-0.5)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(
        -0.5, abs=model.pointingTolerance
    )


def test_disconnect_reconnect_reset():
    """Detach old inputs, connect another target, and preserve that wiring on reset."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    model.accessInMsg.unsubscribe()
    model.visibilityInMsg.unsubscribe()
    before = list(model.angles)
    advance(model, access, visibility, 1.05, 2.0, azimuth=-0.5)
    assert model.angles == before and model.status == "IDLE"
    assert not model.accessInMsg.isLinked() and not model.visibilityInMsg.isLinked()
    other_access, other_visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    model.accessInMsg.subscribeTo(other_access)
    model.visibilityInMsg.subscribeTo(other_visibility)
    advance(model, other_access, other_visibility, 2.05, 10.0, azimuth=-0.3)
    assert model.status == "TRACKING" and model.accessInMsg.isSubscribedTo(other_access)
    assert model.angles[0] == pytest.approx(-0.3)
    model.Reset(0)
    assert (
        model.accessInMsg.isSubscribedTo(other_access)
        and model.angles == model.initialAngles
    )
    advance(model, other_access, other_visibility, 0.0, 4.0, azimuth=0.2)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(0.2)
    model.accessInMsg.unsubscribe()
    model.visibilityInMsg.unsubscribe()
    model.accessInMsg.unsubscribe()
    model.visibilityInMsg.unsubscribe()


@pytest.mark.parametrize(
    "port, reason",
    [("accessInMsg", "missing_access"), ("visibilityInMsg", "missing_visibility")],
)
def test_partial_connection(port, reason):
    """Unlinking either input holds position without reading the missing reader."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    before = list(model.angles)
    getattr(model, port).unsubscribe()
    advance(model, access, visibility, 1.05, 2.0, azimuth=-0.5)
    assert model.status == "WAITING" and model.reason == reason
    assert model.angles == before and model.rates == [0.0, 0.0]
    getattr(model, port).subscribeTo(access if port == "accessInMsg" else visibility)
    advance(model, access, visibility, 2.05, 10.0, azimuth=-0.5)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(-0.5)


@pytest.mark.parametrize("unavailable", ["unwritten", "stale", "future"])
def test_input_recovery(unavailable):
    """Bad timestamps or unwritten messages cause waiting without losing the target."""
    model, access, visibility = make_model()
    if unavailable == "unwritten":
        access, visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
        model.accessInMsg.subscribeTo(access)
        model.visibilityInMsg.subscribeTo(visibility)
    elif unavailable == "future":
        write_inputs(access, visibility, 5.0)
    model.UpdateState(macros.sec2nano(2.0))
    assert model.reason == "stale_input" and model.status == "WAITING"
    assert model.angles == [0.0, 0.4]
    advance(model, access, visibility, 2.05, 4.0, azimuth=0.1)
    assert model.status == "TRACKING" and model.accessInMsg.isSubscribedTo(access)


@pytest.mark.parametrize(
    "azimuth, elevation, rate, reason",  # azimuth/elevation [rad], rate [rad/s]
    [
        (0.0, -0.1, 0.0, "travel_limit"),
        (0.0, 0.4, 0.2, "tracking_rate_limit"),
        (math.nan, 0.4, 0.0, "invalid_geometry"),
    ],
)
def test_untrackable_geometry(azimuth, elevation, rate, reason):
    """Recover from mount constraints once valid geometry becomes available."""
    model, access, visibility = make_model()
    write_inputs(access, visibility, 0.0, azimuth, elevation, az_rate=rate)
    model.UpdateState(0)
    assert model.status == "WAITING" and model.reason == reason
    advance(model, access, visibility, 0.05, 1.0)
    assert model.status == "TRACKING"


def test_wrap():
    """Follow a moving target across the azimuth seam on a permitted branch."""
    model, access, visibility = make_model()
    model.azimuthLimits = [-2 * math.pi, 2 * math.pi]  # [rad]
    model.initialAngles = [3.1, 0.4]  # [rad]
    model.Reset(0)
    for index in range(301):
        now = index * 0.05  # [s]
        angle = 3.1 + 0.01 * now  # [rad]
        write_inputs(
            access,
            visibility,
            now,
            (angle + math.pi) % (2 * math.pi) - math.pi,
            az_rate=0.01,
        )
        model.UpdateState(macros.sec2nano(now))
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(3.25)
    assert model.rates[0] == pytest.approx(0.01)


def test_scheduler():
    """Run a preconnected mount and native output recorder in a Basilisk task."""
    model, _access, _visibility = make_model()
    model.maxInputAge = 10.0  # [s] static synthetic inputs
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(0.05)))
    sim.AddModelToTask("task", model)
    recorder = model.azimuthOutMsg.recorder()
    sim.AddModelToTask("task", recorder)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(2.0))
    sim.ExecuteSimulation()
    assert model.status == "TRACKING" and model.accessInMsg.isLinked()
    assert len(recorder.times()) > 1


@pytest.mark.parametrize(
    "attribute, value",
    [
        ("maxRate", [0.0, 0.1]),  # [rad/s]
        ("trackingGain", [0.0, 0.5]),  # [1/s]
        ("trackingGain", [math.nan, 0.5]),  # [1/s]
        ("trackingGain", [0.5]),  # [1/s]
        ("rateTolerance", 0.0),  # [rad/s]
        ("maxInputAge", 0.0),  # [s]
        ("azimuthLimits", [1.0, -1.0]),  # [rad]
        ("pointingTolerance", 0.0),  # [rad]
        ("pointingTolerance", math.nan),  # [rad]
        ("elevationLimits", [0.5, 0.1]),  # [rad]
        ("initialAngles", [0.0, -0.1]),  # [rad]
        ("maxRate", [math.inf, 0.1]),  # [rad/s]
    ],
)
def test_configuration(attribute, value):
    """Reject invalid configuration at reset."""
    model = GroundTelescope()
    setattr(model, attribute, value)
    with pytest.raises(ValueError):
        model.Reset(0)


def test_rate_only_motion():
    """Reverse rates immediately and reach a stationary target without overshoot."""
    model, access, visibility = make_model()
    model.maxRate = [0.1, 0.2]  # [rad/s]
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5, elevation=0.0)
    assert model.angles == pytest.approx([0.1, 0.2])
    assert model.rates == pytest.approx([0.1, -0.2])
    write_inputs(access, visibility, 1.05, azimuth=-0.5, elevation=0.8)
    model.UpdateState(macros.sec2nano(1.05))
    assert model.angles == pytest.approx([0.095, 0.21])
    assert model.rates == pytest.approx([-0.1, 0.2])
    advance(model, access, visibility, 1.1, 8.0, azimuth=-0.103)
    assert model.angles == pytest.approx([-0.103, 0.4], abs=model.pointingTolerance)
    assert all(abs(rate) <= model.rateTolerance for rate in model.rates)


def test_no_retroactive_motion():
    """Never apply new target motion over preceding disconnected or blocked time."""
    model, access, visibility = make_model()
    model.accessInMsg.unsubscribe()
    model.visibilityInMsg.unsubscribe()
    model.UpdateState(macros.sec2nano(5.0))
    model.accessInMsg.subscribeTo(access)
    model.visibilityInMsg.subscribeTo(visibility)
    write_inputs(access, visibility, 10.0, azimuth=0.5)
    model.UpdateState(macros.sec2nano(10.0))
    assert model.angles == [0.0, 0.4]
    write_inputs(access, visibility, 11.0, visible=False)
    model.UpdateState(macros.sec2nano(11.0))
    write_inputs(access, visibility, 20.0, azimuth=0.5)
    model.UpdateState(macros.sec2nano(20.0))
    assert model.angles == [0.0, 0.4]


@pytest.mark.parametrize("port", ["accessInMsg", "visibilityInMsg"])
def test_resubscribe_without_unlink(port):
    """Detect a new writer on the same reader even with identical writer IDs/times."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    before = list(model.angles)
    new_access, new_visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access, visibility, 1.05, azimuth=0.5)
    write_inputs(new_access, new_visibility, 1.05, azimuth=-0.5)
    getattr(model, port).subscribeTo(
        new_access if port == "accessInMsg" else new_visibility
    )
    model.UpdateState(macros.sec2nano(1.05))
    assert (
        model.angles == before
    )  # Do not apply new source over the preceding interval.
    writer_access = new_access if port == "accessInMsg" else access
    writer_visibility = new_visibility if port == "visibilityInMsg" else visibility
    angle = -0.5 if port == "accessInMsg" else 0.5  # [rad]
    advance(model, writer_access, writer_visibility, 1.1, 1.1, azimuth=angle)
    expected = before[0] + (-0.005 if port == "accessInMsg" else 0.005)  # [rad]
    assert model.angles[0] == pytest.approx(expected)
    # Ordinary updates from the same writer do not keep resetting motion.
    advance(model, writer_access, writer_visibility, 1.15, 10.0, azimuth=angle)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(angle)


@pytest.mark.parametrize("port", ["accessInMsg", "visibilityInMsg"])
def test_source_address_reuse_is_prevented(port):
    """Retain the previous writer until a switch is observed, preventing address reuse.

    Release all caller references after unlinking. A live writer cannot have its
    storage reused by the replacement, so this check is independent of allocator
    behavior. The old writer must be released after the next update.
    """
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)  # [s], [rad]
    previous_angles = list(model.angles)
    reader = getattr(model, port)
    previous_address = int(reader.GetPointers().payload)
    previous_writer = weakref.ref(access if port == "accessInMsg" else visibility)
    reader.unsubscribe()
    if port == "accessInMsg":
        del access
    else:
        del visibility
    gc.collect()
    assert previous_writer() is not None

    if port == "accessInMsg":
        access = messaging.AccessMsg()
        reader.subscribeTo(access)
        target_azimuth = -0.5  # [rad]
    else:
        visibility = messaging.DeviceStatusMsg()
        reader.subscribeTo(visibility)
        target_azimuth = 0.5  # [rad]
    assert int(reader.GetPointers().payload) != previous_address
    write_inputs(access, visibility, 10.0, azimuth=target_azimuth)  # [s], [rad]
    model.UpdateState(macros.sec2nano(10.0))  # [s]
    assert model.angles == previous_angles
    gc.collect()
    assert previous_writer() is None

    advance(model, access, visibility, 10.05, 10.05, azimuth=target_azimuth)  # [s], [rad]
    expected_delta = -0.005 if port == "accessInMsg" else 0.005  # [rad]
    assert model.angles[0] == pytest.approx(previous_angles[0] + expected_delta)

    replacement_writer = weakref.ref(access if port == "accessInMsg" else visibility)
    reader.unsubscribe()
    if port == "accessInMsg":
        del access
    else:
        del visibility
    model.UpdateState(macros.sec2nano(10.1))  # [s]
    gc.collect()
    assert replacement_writer() is None


@pytest.mark.parametrize("release_method", ["UpdateState", "Reset"])
def test_native_source_address_reuse_is_prevented(release_method):
    """Keep a borrowed output's native producer alive until its replacement is sampled.

    A ``GroundLocation`` owns its access messages; retaining only a borrowed
    message proxy cannot prevent the producer's storage from being reused.
    Verify retention without depending on the allocator to reuse an address,
    then check that switching producers does not apply elapsed time to the
    replacement target. Both updates and resets must release unlinked producers.
    """
    model, access, visibility = make_model()
    spacecraft = messaging.SCStatesMsg()
    station = groundLocation.GroundLocation()
    station.addSpacecraftToModel(spacecraft)
    access = station.accessOutMsgs[0]
    model.accessInMsg.subscribeTo(access)
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)  # [s], [rad]

    # A fresh proxy for the same native message must not interrupt motion.
    model.accessInMsg.subscribeTo(station.accessOutMsgs[0])
    advance(model, access, visibility, 1.05, 1.05, azimuth=0.5)  # [s], [rad]
    assert model.angles[0] == pytest.approx(0.105)  # [rad]
    previous_angles = list(model.angles)
    previous_address = int(model.accessInMsg.GetPointers().payload)
    previous_station = weakref.ref(station)
    model.accessInMsg.unsubscribe()
    del access, station
    gc.collect()
    assert previous_station() is not None

    station = groundLocation.GroundLocation()
    station.addSpacecraftToModel(spacecraft)
    access = station.accessOutMsgs[0]
    model.accessInMsg.subscribeTo(access)
    assert int(model.accessInMsg.GetPointers().payload) != previous_address
    write_inputs(access, visibility, 10.0, azimuth=-0.5)  # [s], [rad]
    model.UpdateState(macros.sec2nano(10.0))  # [s]
    assert model.angles == previous_angles
    gc.collect()
    assert previous_station() is None

    advance(model, access, visibility, 10.05, 10.05, azimuth=-0.5)  # [s], [rad]
    assert model.angles[0] == pytest.approx(previous_angles[0] - 0.005)  # [rad]

    replacement_station = weakref.ref(station)
    model.accessInMsg.unsubscribe()
    del access, station
    gc.collect()
    assert replacement_station() is not None
    getattr(model, release_method)(macros.sec2nano(10.1))  # [s]
    gc.collect()
    assert replacement_station() is None


def test_same_source_subscription_does_not_interrupt():
    """Re-subscribing to the same writer is not treated as a target change."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    model.accessInMsg.subscribeTo(access)
    model.visibilityInMsg.subscribeTo(visibility)
    advance(model, access, visibility, 1.05, 1.05, azimuth=0.5)
    assert model.angles[0] == pytest.approx(0.105)


def test_live_links_in_scheduler():
    """Exercise no inputs, linking, switching, partial unlinking, and relinking in a task."""
    model = GroundTelescope()
    model.trackingGain = [8.0, 8.0]  # [1/s] keep scheduler link-change intervals short
    model.initialAngles = [0.0, 0.4]  # [rad]
    model.maxInputAge = 20.0  # [s] stationary synthetic writers
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("linkProcess")
    process.addTask(sim.CreateNewTask("linkTask", macros.sec2nano(0.05)))
    sim.AddModelToTask("linkTask", model)
    recorder = model.azimuthOutMsg.recorder()
    sim.AddModelToTask("linkTask", recorder)
    sim.InitializeSimulation()

    def execute_until(time):
        """Continue the same initialized simulation to an absolute stop time [s]."""
        sim.ConfigureStopTime(macros.sec2nano(time))
        sim.ExecuteSimulation()

    execute_until(0.5)
    assert model.status == "IDLE" and model.angles == [0.0, 0.4]
    access_a, visibility_a = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access_a, visibility_a, 0.5, azimuth=0.1)
    model.accessInMsg.subscribeTo(access_a)
    model.visibilityInMsg.subscribeTo(visibility_a)
    execute_until(2.0)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(
        0.1, abs=model.pointingTolerance
    )
    access_b, visibility_b = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access_b, visibility_b, 2.0, azimuth=-0.1)
    model.accessInMsg.subscribeTo(access_b)
    model.visibilityInMsg.subscribeTo(visibility_b)
    execute_until(4.5)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(
        -0.1, abs=model.pointingTolerance
    )
    model.visibilityInMsg.unsubscribe()
    execute_until(5.0)
    assert model.status == "WAITING" and model.reason == "missing_visibility"
    assert model.rates == [0.0, 0.0]
    model.accessInMsg.unsubscribe()
    execute_until(5.5)
    assert model.status == "IDLE" and model.angles[0] == pytest.approx(
        -0.1, abs=model.pointingTolerance
    )
    write_inputs(access_a, visibility_a, 5.5, azimuth=0.1)
    model.accessInMsg.subscribeTo(access_a)
    model.visibilityInMsg.subscribeTo(visibility_a)
    execute_until(8.0)
    assert model.status == "TRACKING" and model.angles[0] == pytest.approx(
        0.1, abs=model.pointingTolerance
    )
    assert recorder.theta[-1] == pytest.approx(model.angles[0])


@pytest.mark.parametrize("angle", [0.5, -0.5, 0.05, -0.05])  # [rad]
def test_proportional_approach(angle):
    """Match the stationary analytic solution and approach without overshooting."""
    model, access, visibility = make_model()
    model.trackingGain = [0.5, 0.5]  # [1/s] nominal gains
    previous_error = abs(angle)  # [rad]
    for index in range(361):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=angle)
        model.UpdateState(macros.sec2nano(now))
        error = abs(angle - model.angles[0])  # [rad]
        boundary = model.maxRate[0] / model.trackingGain[0]  # [rad]
        saturated_time = max(0.0, (abs(angle) - boundary) / model.maxRate[0])  # [s]
        expected = (
            abs(angle) - model.maxRate[0] * now
            if now <= saturated_time
            else min(abs(angle), boundary)
            * math.exp(-model.trackingGain[0] * (now - saturated_time))
        )  # [rad]
        assert error == pytest.approx(expected, abs=1e-12)
        assert error <= previous_error + 1e-12
        assert min(0, angle) <= model.angles[0] <= max(0, angle)
        assert abs(model.rates[0]) <= model.maxRate[0]
        previous_error = error
    assert model.status == "TRACKING"
    assert 0 < abs(model.rates[0]) < model.rateTolerance  # No snapping to the endpoint.


@pytest.mark.parametrize("rate", [-0.03, 0.03])  # [rad/s]
def test_target_rate_feedforward(rate):
    """An aligned moving target needs no persistent proportional pointing lag."""
    model, access, visibility = make_model()
    model.trackingGain = [0.5, 0.5]  # [1/s]
    for index in range(101):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=rate * now, az_rate=rate)
        model.UpdateState(macros.sec2nano(now))
        assert model.angles[0] == pytest.approx(rate * now, abs=1e-12)
        assert model.rates[0] == pytest.approx(rate)
    assert model.status == "TRACKING"


def test_rate_limit_leaves_no_catchup_margin():
    """A target already moving at the axis limit cannot be caught from behind."""
    model, access, visibility = make_model()
    model.trackingGain = [0.5, 0.5]  # [1/s]
    for index in range(101):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=0.5 + 0.1 * now, az_rate=0.1)
        model.UpdateState(macros.sec2nano(now))
        assert model.angles[0] == pytest.approx(0.1 * now)
        assert model.rates[0] == pytest.approx(0.1)
    assert model.status == "SLEWING"


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("side", [-1, 1])
def test_mount_travel_bounds_and_recovery(axis, side):
    """Enforce both hard stops through native messages and allow inward recovery."""
    model = GroundTelescope()
    limits = (model.azimuthLimits, model.elevationLimits)[axis]
    boundary = limits[0 if side < 0 else 1]  # [rad]
    model.initialAngles[axis] = boundary
    access, visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    model.accessInMsg.subscribeTo(access)
    model.visibilityInMsg.subscribeTo(visibility)
    model.Reset(0)

    def update(now, target_angle, target_rate):
        """Publish an accessible target at simulation time [s]."""
        payload = messaging.AccessMsgPayload()
        payload.hasAccess = 1
        payload.azimuth, payload.elevation = model.initialAngles
        if axis == 0:
            payload.azimuth, payload.az_dot = target_angle, target_rate
        else:
            payload.elevation, payload.el_dot = target_angle, target_rate
        gate = messaging.DeviceStatusMsgPayload()
        gate.deviceStatus = 1
        time = macros.sec2nano(now)  # [ns]
        access.write(payload, time)
        visibility.write(gate, time)
        model.UpdateState(time)

    outward_rate = side * model.maxRate[axis]  # [rad/s]
    update(0.0, boundary, outward_rate)
    assert model.angles[axis] == boundary
    assert model.rates[axis] == 0.0
    update(1.0, boundary, outward_rate)
    assert model.angles[axis] == boundary
    assert model.rates[axis] == 0.0
    output = (model.azimuthOutMsg, model.elevationOutMsg)[axis].read()
    assert output.theta == boundary and output.thetaDot == 0.0
    assert model.status == "SLEWING"

    update(2.0, boundary - side * 0.1, 0.0)
    assert limits[0] <= model.angles[axis] <= limits[1]
    assert side * (model.angles[axis] - boundary) < 0
    assert side * model.rates[axis] < 0
    assert abs(model.angles[axis] - boundary) <= model.maxRate[axis]


def test_large_step_crosses_proportional_boundary():
    """A coarse update agrees with fine updates across the saturation boundary."""
    results = []
    for step in (0.05, 7.0):  # [s]
        model, access, visibility = make_model()
        model.trackingGain = [0.5, 0.5]  # [1/s]
        for index in range(round(7.0 / step) + 1):
            now = index * step  # [s]
            write_inputs(access, visibility, now, azimuth=0.5)
            model.UpdateState(macros.sec2nano(now))
        results.append((model.angles[0], model.rates[0]))
    assert results[0] == pytest.approx(results[1], abs=1e-12)


@pytest.mark.parametrize("threshold", ["pointingTolerance", "rateTolerance"])
@pytest.mark.parametrize(
    "offset", [-1e-8, 0.0, 1e-8]  # [rad] for pointing, [rad/s] for rate
)
def test_tracking_thresholds(threshold, offset):
    """Each tolerance independently accepts equality and rejects excess error."""
    model, access, visibility = make_model()
    model.initialAngles = [0.0, 0.0]  # [rad]
    model.pointingTolerance = math.pi  # [rad]
    model.rateTolerance = 1.0  # [rad/s]
    # A quarter turn on the horizon gives exactly pi/2 sky error and a saturated rate.
    boundary = math.pi / 2 if threshold == "pointingTolerance" else model.maxRate[0]
    setattr(model, threshold, boundary + offset)
    model.Reset(0)
    write_inputs(access, visibility, 0.0, azimuth=math.pi / 2, elevation=0.0)
    model.UpdateState(0)
    assert model.status == ("SLEWING" if offset < 0 else "TRACKING")


@pytest.mark.parametrize(
    "initial_angles, target_angles, expected_error, expected_status",  # angles/errors [rad]
    [
        ([0.0, 0.009], [0.0, 0.009], 0.0, "TRACKING"),
        ([0.0, 0.0], [1e-8, 0.0], 1e-8, "SLEWING"),
        ([0.0, 0.0], [0.0, 1e-8], 1e-8, "SLEWING"),
        ([0.0, 0.0], [5e-10, 0.0], 5e-10, "TRACKING"),
        ([0.0, 0.0], [math.pi, 0.0], math.pi, "SLEWING"),
        ([0.0, math.pi / 2], [math.pi, math.pi / 2], 0.0, "TRACKING"),
        (
            [0.0, math.pi / 2 - 1e-8],
            [math.pi, math.pi / 2 - 1e-8],
            2e-8,
            "SLEWING",
        ),
    ],
)
def test_small_angle_pointing_accuracy(
    initial_angles, target_angles, expected_error, expected_status
):
    """Resolve small sky errors and exact alignment without losing wide-angle accuracy.

    Horizon cases isolate each axis. Zenith cases check that large azimuth
    differences represent small sky separations, while antipodal directions
    retain a half-turn separation.
    """
    model, access, visibility = make_model()
    model.initialAngles = initial_angles
    model.pointingTolerance = 1e-9  # [rad]
    model.rateTolerance = 1.0  # [rad/s] isolate sky pointing while azimuth slews near zenith
    model.Reset(0)
    write_inputs(access, visibility, 0.0, *target_angles)  # [s], [rad]
    model.UpdateState(0)
    assert model.pointingError == pytest.approx(expected_error, rel=1e-7, abs=1e-15)  # [rad]
    assert model.status == expected_status


@pytest.mark.parametrize("older", ["access", "visibility"])
def test_independent_message_age(older):
    """Accept the exact age limit and hold one nanosecond beyond it."""
    model, access, visibility = make_model()
    model.maxInputAge = 0.5  # [s]
    fresh = visibility if older == "access" else access
    fresh.write(fresh.read(), 500_000_000)
    model.UpdateState(500_000_000)
    assert model.status == "TRACKING"
    model.UpdateState(500_000_001)
    assert (model.status, model.reason) == ("WAITING", "stale_input")


@pytest.mark.parametrize("older", ["access", "visibility"])
@pytest.mark.parametrize(
    "max_age_ns, written_ns",  # [ns] input age limit and initial message timestamp
    [(1_000_000_000, 3_100_000_000), (100_000_000, 200_000_000)],
)
def test_message_age_boundary_preserves_motion(older, max_age_ns, written_ns):
    """Keep slewing with exact-age inputs at nonzero epochs; reject one ns beyond.

    Exercise each input independently with one-second and tenth-second age limits.
    Integer timestamps ensure the boundary is exact throughout consecutive updates.
    """
    model, access, visibility = make_model()
    model.maxInputAge = max_age_ns / 1_000_000_000  # [s]
    geometry = access.read()
    geometry.azimuth = 0.5  # [rad] remain in the saturated slew for all samples
    gate = visibility.read()
    step_ns = 100_000_000  # [ns]
    for index in range(10):
        now_ns = written_ns + max_age_ns + index * step_ns  # [ns]
        access.write(geometry, now_ns - max_age_ns if older == "access" else now_ns)
        visibility.write(gate, now_ns - max_age_ns if older == "visibility" else now_ns)
        model.UpdateState(now_ns)
        assert (model.status, model.reason) == ("SLEWING", "")
        expected_angle = index * step_ns / 1_000_000_000 * model.maxRate[0]  # [rad]
        assert model.angles[0] == pytest.approx(expected_angle, abs=1e-12)  # [rad]
        assert model.rates == pytest.approx([model.maxRate[0], 0.0])  # [rad/s]

    previous_angles = list(model.angles)
    model.UpdateState(now_ns + 1)  # [ns] only the older input is now stale
    assert (model.status, model.reason) == ("WAITING", "stale_input")
    assert model.angles == previous_angles and model.rates == [0.0, 0.0]


def test_delayed_two_axis_target():
    """Follow both moving axes using a still-valid sample from half a second ago."""
    model, access, visibility = make_model()
    write_inputs(access, visibility, 0.0, az_rate=0.04, el_rate=-0.02)
    model.UpdateState(0)
    model.UpdateState(500_000_000)
    assert model.angles == pytest.approx([0.02, 0.39])
    assert model.rates == pytest.approx([0.04, -0.02])
    assert model.status == "TRACKING"


def test_independent_axis_settings():
    """Follow a moving target with saturated azimuth and proportional elevation."""
    model, access, visibility = make_model()
    model.maxRate = [0.06, 0.08]  # [rad/s]
    model.trackingGain = [2.0, 0.5]  # [1/s]
    model.Reset(0)
    for time in (0.0, 1.0):  # [s]
        write_inputs(
            access,
            visibility,
            time,
            azimuth=0.4 + 0.02 * time,
            elevation=0.45 - 0.01 * time,
            az_rate=0.02,
            el_rate=-0.01,
        )
        model.UpdateState(macros.sec2nano(time))
    elevation_error = 0.05 * math.exp(-0.5)  # [rad]
    assert model.angles == pytest.approx([0.06, 0.44 - elevation_error])
    assert model.rates == pytest.approx([0.06, -0.01 + 0.5 * elevation_error])


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__]))
