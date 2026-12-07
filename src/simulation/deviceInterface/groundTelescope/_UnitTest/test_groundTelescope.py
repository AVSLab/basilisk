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
from Basilisk.architecture.bskLogging import BasiliskError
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
    model.setTrackingGain([8.0, 8.0])  # [1/s] Shorten the connection tests.
    model.setInitialAngles([0.0, 0.4])  # [rad]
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
    assert GroundTelescope.slewDuration(distance, max_rate) == pytest.approx(expected)


def test_helper_keywords():
    """Use the native helper names and keyword arguments from Python."""
    start = [0.0, 0.0]  # [rad]
    end = [0.5, 0.0]  # [rad]
    distance = GroundTelescope.angularSeparation(firstAngles=start, secondAngles=end)
    max_rate = 0.25  # [rad/s]
    duration = GroundTelescope.slewDuration(distance=distance, maxRate=max_rate)
    assert duration == pytest.approx(2.0)  # [s]


@pytest.mark.parametrize(
    "distance, max_rate",  # [rad], [rad/s]
    [(math.nan, 0.1), (1.0, 0.0), (1.0, -0.1), (1.0, math.inf)],
)
def test_invalid_slew_duration(distance, max_rate):
    """Report invalid slew arguments through the standard Basilisk exception."""
    with pytest.raises(BasiliskError, match="slewDuration"):
        GroundTelescope.slewDuration(distance, max_rate)


def test_configuration_accessors():
    """Set the mount configuration and verify that axis getters return snapshots."""
    model = GroundTelescope()
    initial = [0.1, 0.2]  # [rad]
    model.setInitialAngles(initial)
    snapshot = model.getInitialAngles()
    model.setInitialAngles([0.1, 0.3])  # [rad]
    assert snapshot == pytest.approx(initial)
    assert model.getInitialAngles() == pytest.approx([0.1, 0.3])  # [rad]

    model.setMaxRate([0.2, 0.3])  # [rad/s]
    model.setTrackingGain([1.0, 2.0])  # [1/s]
    model.setAzimuthLimits([-1.0, 1.0])  # [rad]
    model.setElevationLimits([0.0, 1.0])  # [rad]
    model.setPointingTolerance(0.01)  # [rad]
    model.setRateTolerance(0.02)  # [rad/s]
    model.setMaxInputAge(3.0)  # [s]
    model.Reset(0)
    assert model.getAngles() == pytest.approx(model.getInitialAngles())
    assert model.getMaxRate() == pytest.approx([0.2, 0.3])  # [rad/s]
    assert model.getTrackingGain() == pytest.approx([1.0, 2.0])  # [1/s]
    assert model.getAzimuthLimits() == pytest.approx([-1.0, 1.0])  # [rad]
    assert model.getElevationLimits() == pytest.approx([0.0, 1.0])  # [rad]
    assert model.getPointingTolerance() == 0.01  # [rad]
    assert model.getRateTolerance() == 0.02  # [rad/s]
    assert model.getMaxInputAge() == 3.0  # [s]


def test_mount_diagnostics_are_read_only():
    """Only the native mount may update its state and tracking diagnostics."""
    model, _access, _visibility = make_model()
    model.UpdateState(0)
    assert model.getStatus() == "TRACKING"
    assert model.getReason() == ""
    assert model.getPointingError() == pytest.approx(0.0)  # [rad]
    assert model.getRates() == pytest.approx([0.0, 0.0])  # [rad/s]
    for name in ("Angles", "Rates", "Status", "Reason", "PointingError"):
        assert not hasattr(model, name[0].lower() + name[1:])
        assert not hasattr(model, "set" + name)


def test_disconnected_mount():
    """Without a target, hold position for arbitrarily long simulation times."""
    model = GroundTelescope()
    model.setInitialAngles([0.2, 0.5])  # [rad]
    model.Reset(0)
    model.UpdateState(macros.sec2nano(1000.0))
    assert model.getAngles() == (0.2, 0.5) and model.getRates() == (0.0, 0.0)
    assert model.getStatus() == "IDLE"
    assert not model.accessInMsg.isLinked() and not model.visibilityInMsg.isLinked()
    assert math.isnan(model.getPointingError())


def test_continuous_tracking():
    """Follow one moving target for 120 s while respecting axis speed limits."""
    model, access, visibility = make_model()
    previous = model.getAngles()
    for index in range(2401):
        now = index * 0.05  # [s]
        angle = 0.1 + 0.005 * now  # [rad]
        write_inputs(access, visibility, now, azimuth=angle, az_rate=0.005)
        model.UpdateState(macros.sec2nano(now))
        for axis in range(2):
            assert abs(model.getRates()[axis]) <= model.getMaxRate()[axis]
            assert (
                abs(model.getAngles()[axis] - previous[axis])
                <= 0.05 * model.getMaxRate()[axis] + 1e-12
            )
        previous = model.getAngles()
    assert model.accessInMsg.isSubscribedTo(access) and model.getStatus() == "TRACKING"
    assert model.getAngles() == pytest.approx([0.7, 0.4])
    assert model.getRates() == pytest.approx([0.005, 0.0])
    assert model.azimuthOutMsg.read().theta == pytest.approx(0.7)


@pytest.mark.parametrize(
    "gate, reason", [("visible", "invisible"), ("has_access", "inaccessible")]
)
def test_wait_and_resume(gate, reason):
    """Hold while blocked, resume automatically, and repeat after tracking loss."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 2.0, azimuth=0.5, **{gate: False})
    assert model.getStatus() == "WAITING" and model.getReason() == reason
    assert model.getAngles() == (0.0, 0.4) and model.getRates() == (0.0, 0.0)
    advance(model, access, visibility, 2.05, 8.0, azimuth=0.5)
    assert model.getStatus() == "TRACKING"
    before = model.getAngles()
    advance(model, access, visibility, 8.05, 9.0, azimuth=-0.5, **{gate: False})
    assert model.getAngles() == before and model.getRates() == (0.0, 0.0)
    assert model.accessInMsg.isSubscribedTo(access) and model.getReason() == reason
    advance(model, access, visibility, 9.05, 20.0, azimuth=-0.5)
    assert model.getStatus() == "TRACKING" and model.getAngles()[0] == pytest.approx(
        -0.5, abs=model.getPointingTolerance()
    )


def test_disconnect_reconnect_reset():
    """Detach old inputs, connect another target, and preserve that wiring on reset."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    model.accessInMsg.unsubscribe()
    model.visibilityInMsg.unsubscribe()
    before = model.getAngles()
    advance(model, access, visibility, 1.05, 2.0, azimuth=-0.5)
    assert model.getAngles() == before and model.getStatus() == "IDLE"
    assert not model.accessInMsg.isLinked() and not model.visibilityInMsg.isLinked()
    other_access, other_visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    model.accessInMsg.subscribeTo(other_access)
    model.visibilityInMsg.subscribeTo(other_visibility)
    advance(model, other_access, other_visibility, 2.05, 10.0, azimuth=-0.3)
    assert model.getStatus() == "TRACKING"
    assert model.accessInMsg.isSubscribedTo(other_access)
    assert model.getAngles()[0] == pytest.approx(-0.3)
    model.Reset(0)
    assert (
        model.accessInMsg.isSubscribedTo(other_access)
        and model.getAngles() == model.getInitialAngles()
    )
    advance(model, other_access, other_visibility, 0.0, 4.0, azimuth=0.2)
    assert model.getStatus() == "TRACKING"
    assert model.getAngles()[0] == pytest.approx(0.2)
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
    before = model.getAngles()
    getattr(model, port).unsubscribe()
    advance(model, access, visibility, 1.05, 2.0, azimuth=-0.5)
    assert model.getStatus() == "WAITING" and model.getReason() == reason
    assert model.getAngles() == before and model.getRates() == (0.0, 0.0)
    getattr(model, port).subscribeTo(access if port == "accessInMsg" else visibility)
    advance(model, access, visibility, 2.05, 10.0, azimuth=-0.5)
    assert model.getStatus() == "TRACKING"
    assert model.getAngles()[0] == pytest.approx(-0.5)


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
    assert model.getReason() == "stale_input" and model.getStatus() == "WAITING"
    assert model.getAngles() == (0.0, 0.4)
    advance(model, access, visibility, 2.05, 4.0, azimuth=0.1)
    assert model.getStatus() == "TRACKING" and model.accessInMsg.isSubscribedTo(access)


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
    assert model.getStatus() == "WAITING" and model.getReason() == reason
    advance(model, access, visibility, 0.05, 1.0)
    assert model.getStatus() == "TRACKING"


def test_wrap():
    """Follow a moving target across the azimuth seam on a permitted branch."""
    model, access, visibility = make_model()
    model.setAzimuthLimits([-2 * math.pi, 2 * math.pi])  # [rad]
    model.setInitialAngles([3.1, 0.4])  # [rad]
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
    assert model.getStatus() == "TRACKING"
    assert model.getAngles()[0] == pytest.approx(3.25)
    assert model.getRates()[0] == pytest.approx(0.01)


def test_scheduler():
    """Run a preconnected mount and native output recorder in a Basilisk task."""
    model, _access, _visibility = make_model()
    model.setMaxInputAge(10.0)  # [s] static synthetic inputs
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(0.05)))
    sim.AddModelToTask("task", model)
    recorder = model.azimuthOutMsg.recorder()
    sim.AddModelToTask("task", recorder)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(2.0))
    sim.ExecuteSimulation()
    assert model.getStatus() == "TRACKING" and model.accessInMsg.isLinked()
    assert len(recorder.times()) > 1


@pytest.mark.parametrize(
    "setter, value",
    [
        (GroundTelescope.setMaxRate, [0.0, 0.1]),  # [rad/s]
        (GroundTelescope.setTrackingGain, [0.0, 0.5]),  # [1/s]
        (GroundTelescope.setTrackingGain, [math.nan, 0.5]),  # [1/s]
        (GroundTelescope.setRateTolerance, 0.0),  # [rad/s]
        (GroundTelescope.setMaxInputAge, 0.0),  # [s]
        (GroundTelescope.setAzimuthLimits, [1.0, -1.0]),  # [rad]
        (GroundTelescope.setPointingTolerance, 0.0),  # [rad]
        (GroundTelescope.setPointingTolerance, math.nan),  # [rad]
        (GroundTelescope.setElevationLimits, [0.5, 0.1]),  # [rad]
        (GroundTelescope.setInitialAngles, [0.0, -0.1]),  # [rad]
        (GroundTelescope.setMaxRate, [math.inf, 0.1]),  # [rad/s]
    ],
)
def test_configuration(setter, value):
    """Reject invalid configuration at reset and on a subsequent update."""
    model = GroundTelescope()
    setter(model, value)
    with pytest.raises(BasiliskError):
        model.Reset(0)
    with pytest.raises(BasiliskError):
        model.UpdateState(0)


@pytest.mark.parametrize(
    "setter",
    [
        GroundTelescope.setMaxRate,
        GroundTelescope.setTrackingGain,
        GroundTelescope.setAzimuthLimits,
        GroundTelescope.setElevationLimits,
        GroundTelescope.setInitialAngles,
    ],
)
@pytest.mark.parametrize("values", [(0.5,), (0.1, 0.2, 0.3)])  # [rad], [rad/s] or [1/s]
def test_axis_pair_length(setter, values):
    """Reject wrong-length sequences at the Python boundary before reset."""
    with pytest.raises(TypeError):
        setter(GroundTelescope(), values)


def test_rate_only_motion():
    """Reverse rates immediately and reach a stationary target without overshoot."""
    model, access, visibility = make_model()
    model.setMaxRate([0.1, 0.2])  # [rad/s]
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5, elevation=0.0)
    assert model.getAngles() == pytest.approx([0.1, 0.2])
    assert model.getRates() == pytest.approx([0.1, -0.2])
    write_inputs(access, visibility, 1.05, azimuth=-0.5, elevation=0.8)
    model.UpdateState(macros.sec2nano(1.05))
    assert model.getAngles() == pytest.approx([0.095, 0.21])
    assert model.getRates() == pytest.approx([-0.1, 0.2])
    advance(model, access, visibility, 1.1, 8.0, azimuth=-0.103)
    assert model.getAngles() == pytest.approx(
        [-0.103, 0.4], abs=model.getPointingTolerance()
    )
    assert all(abs(rate) <= model.getRateTolerance() for rate in model.getRates())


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
    assert model.getAngles() == (0.0, 0.4)
    write_inputs(access, visibility, 11.0, visible=False)
    model.UpdateState(macros.sec2nano(11.0))
    write_inputs(access, visibility, 20.0, azimuth=0.5)
    model.UpdateState(macros.sec2nano(20.0))
    assert model.getAngles() == (0.0, 0.4)


@pytest.mark.parametrize("port", ["accessInMsg", "visibilityInMsg"])
def test_resubscribe_without_unlink(port):
    """Detect a new writer on the same reader even with identical writer IDs/times."""
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)
    before = model.getAngles()
    new_access, new_visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access, visibility, 1.05, azimuth=0.5)
    write_inputs(new_access, new_visibility, 1.05, azimuth=-0.5)
    getattr(model, port).subscribeTo(
        new_access if port == "accessInMsg" else new_visibility
    )
    model.UpdateState(macros.sec2nano(1.05))
    assert (
        model.getAngles() == before
    )  # Do not apply new source over the preceding interval.
    writer_access = new_access if port == "accessInMsg" else access
    writer_visibility = new_visibility if port == "visibilityInMsg" else visibility
    angle = -0.5 if port == "accessInMsg" else 0.5  # [rad]
    advance(model, writer_access, writer_visibility, 1.1, 1.1, azimuth=angle)
    expected = before[0] + (-0.005 if port == "accessInMsg" else 0.005)  # [rad]
    assert model.getAngles()[0] == pytest.approx(expected)
    # Ordinary updates from the same writer do not keep resetting motion.
    advance(model, writer_access, writer_visibility, 1.15, 10.0, azimuth=angle)
    assert model.getStatus() == "TRACKING"
    assert model.getAngles()[0] == pytest.approx(angle)


@pytest.mark.parametrize("port", ["accessInMsg", "visibilityInMsg"])
def test_source_address_reuse_is_prevented(port):
    """Retain the previous writer until a switch is observed, preventing address reuse.

    Release all caller references after unlinking. A live writer cannot have its
    storage reused by the replacement, so this check is independent of allocator
    behavior. The old writer must be released after the next update.
    """
    model, access, visibility = make_model()
    advance(model, access, visibility, 0.0, 1.0, azimuth=0.5)  # [s], [rad]
    previous_angles = model.getAngles()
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
    assert model.getAngles() == previous_angles
    gc.collect()
    assert previous_writer() is None

    advance(model, access, visibility, 10.05, 10.05, azimuth=target_azimuth)  # [s], [rad]
    expected_delta = -0.005 if port == "accessInMsg" else 0.005  # [rad]
    assert model.getAngles()[0] == pytest.approx(previous_angles[0] + expected_delta)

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
    assert model.getAngles()[0] == pytest.approx(0.105)  # [rad]
    previous_angles = model.getAngles()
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
    assert model.getAngles() == previous_angles
    gc.collect()
    assert previous_station() is None

    advance(model, access, visibility, 10.05, 10.05, azimuth=-0.5)  # [s], [rad]
    assert model.getAngles()[0] == pytest.approx(previous_angles[0] - 0.005)  # [rad]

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
    assert model.getAngles()[0] == pytest.approx(0.105)


def test_live_links_in_scheduler():
    """Exercise no inputs, linking, switching, partial unlinking, and relinking in a task."""
    model = GroundTelescope()
    model.setTrackingGain([8.0, 8.0])  # [1/s] Shorten the link-change intervals.
    model.setInitialAngles([0.0, 0.4])  # [rad]
    model.setMaxInputAge(20.0)  # [s] stationary synthetic writers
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
    assert model.getStatus() == "IDLE" and model.getAngles() == (0.0, 0.4)
    access_a, visibility_a = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access_a, visibility_a, 0.5, azimuth=0.1)
    model.accessInMsg.subscribeTo(access_a)
    model.visibilityInMsg.subscribeTo(visibility_a)
    execute_until(2.0)
    assert model.getStatus() == "TRACKING" and model.getAngles()[0] == pytest.approx(
        0.1, abs=model.getPointingTolerance()
    )
    access_b, visibility_b = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    write_inputs(access_b, visibility_b, 2.0, azimuth=-0.1)
    model.accessInMsg.subscribeTo(access_b)
    model.visibilityInMsg.subscribeTo(visibility_b)
    execute_until(4.5)
    assert model.getStatus() == "TRACKING" and model.getAngles()[0] == pytest.approx(
        -0.1, abs=model.getPointingTolerance()
    )
    model.visibilityInMsg.unsubscribe()
    execute_until(5.0)
    assert model.getStatus() == "WAITING" and model.getReason() == "missing_visibility"
    assert model.getRates() == (0.0, 0.0)
    model.accessInMsg.unsubscribe()
    execute_until(5.5)
    assert model.getStatus() == "IDLE" and model.getAngles()[0] == pytest.approx(
        -0.1, abs=model.getPointingTolerance()
    )
    write_inputs(access_a, visibility_a, 5.5, azimuth=0.1)
    model.accessInMsg.subscribeTo(access_a)
    model.visibilityInMsg.subscribeTo(visibility_a)
    execute_until(8.0)
    assert model.getStatus() == "TRACKING" and model.getAngles()[0] == pytest.approx(
        0.1, abs=model.getPointingTolerance()
    )
    assert recorder.theta[-1] == pytest.approx(model.getAngles()[0])


@pytest.mark.parametrize("angle", [0.5, -0.5, 0.05, -0.05])  # [rad]
def test_proportional_approach(angle):
    """Match the stationary analytic solution and approach without overshooting."""
    model, access, visibility = make_model()
    model.setTrackingGain([0.5, 0.5])  # [1/s] nominal gains
    max_rate = model.getMaxRate()[0]  # [rad/s]
    gain = model.getTrackingGain()[0]  # [1/s]
    boundary = max_rate / gain  # [rad]
    saturated_time = max(0.0, (abs(angle) - boundary) / max_rate)  # [s]
    previous_error = abs(angle)  # [rad]
    for index in range(361):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=angle)
        model.UpdateState(macros.sec2nano(now))
        error = abs(angle - model.getAngles()[0])  # [rad]
        expected = (
            abs(angle) - max_rate * now
            if now <= saturated_time
            else min(abs(angle), boundary) * math.exp(-gain * (now - saturated_time))
        )  # [rad]
        assert error == pytest.approx(expected, abs=1e-12)
        assert error <= previous_error + 1e-12
        assert min(0, angle) <= model.getAngles()[0] <= max(0, angle)
        assert abs(model.getRates()[0]) <= max_rate
        previous_error = error
    assert model.getStatus() == "TRACKING"
    assert 0 < abs(model.getRates()[0]) < model.getRateTolerance()


@pytest.mark.parametrize("rate", [-0.03, 0.03])  # [rad/s]
def test_target_rate_feedforward(rate):
    """An aligned moving target needs no persistent proportional pointing lag."""
    model, access, visibility = make_model()
    model.setTrackingGain([0.5, 0.5])  # [1/s]
    for index in range(101):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=rate * now, az_rate=rate)
        model.UpdateState(macros.sec2nano(now))
        assert model.getAngles()[0] == pytest.approx(rate * now, abs=1e-12)
        assert model.getRates()[0] == pytest.approx(rate)
    assert model.getStatus() == "TRACKING"


def test_rate_limit_leaves_no_catchup_margin():
    """A target already moving at the axis limit cannot be caught from behind."""
    model, access, visibility = make_model()
    model.setTrackingGain([0.5, 0.5])  # [1/s]
    for index in range(101):
        now = index * 0.05  # [s]
        write_inputs(access, visibility, now, azimuth=0.5 + 0.1 * now, az_rate=0.1)
        model.UpdateState(macros.sec2nano(now))
        assert model.getAngles()[0] == pytest.approx(0.1 * now)
        assert model.getRates()[0] == pytest.approx(0.1)
    assert model.getStatus() == "SLEWING"


@pytest.mark.parametrize("side", [-1, 1], ids=["lower", "upper"])
@pytest.mark.parametrize(
    "stop_deg, target_deg",  # [deg] same pointing direction one revolution apart
    [(462.0, 102.0), (257.4, -102.6), (210.0, -150.0), (503.0, 143.0), (459.0, 99.0)],
)
def test_wrapped_azimuth_at_stop(side, stop_deg, target_deg):
    """Keep an aligned mount at its stop even when a second azimuth is reachable."""
    model, access, visibility = make_model()
    stop = math.radians(side * stop_deg)  # [rad]
    target = math.radians(side * target_deg)  # [rad]
    model.setAzimuthLimits(sorted([-side * math.pi, stop]))  # [rad]
    model.setInitialAngles([stop, 0.4])  # [rad]
    model.Reset(0)

    for now in (0.0, 1.0):  # [s]
        write_inputs(access, visibility, now, azimuth=target)
        model.UpdateState(macros.sec2nano(now))
        assert model.getStatus() == "TRACKING"
        assert model.azimuthOutMsg.read().theta == stop
        assert model.azimuthOutMsg.read().thetaDot == 0.0


@pytest.mark.parametrize("side", [-1, 1], ids=["lower", "upper"])
def test_wrapped_azimuth_beyond_stop(side):
    """Reject a real overrun unless the next equivalent angle is reachable."""
    model, access, visibility = make_model()
    stop = side * math.radians(257.4)  # [rad]
    target = side * (math.radians(-102.6) + 1e-10)  # [rad] just past the stop after wrapping
    model.setAzimuthLimits(sorted([0.0, stop]))  # [rad]
    model.setInitialAngles([stop, 0.4])  # [rad]
    model.Reset(0)
    write_inputs(access, visibility, 0.0, azimuth=target)
    model.UpdateState(0)
    assert (model.getStatus(), model.getReason()) == ("WAITING", "travel_limit")
    assert model.getAngles()[0] == stop

    model.setAzimuthLimits(sorted([-side * math.pi, stop]))  # [rad]
    model.UpdateState(0)
    assert model.getStatus() == "SLEWING"
    assert model.getRates()[0] == -side * model.getMaxRate()[0]


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("side", [-1, 1])
def test_mount_travel_bounds_and_recovery(axis, side):
    """Enforce both hard stops through native messages and allow inward recovery."""
    model = GroundTelescope()
    limits = (model.getAzimuthLimits(), model.getElevationLimits())[axis]
    boundary = limits[0 if side < 0 else 1]  # [rad]
    initial_angles = list(model.getInitialAngles())
    initial_angles[axis] = boundary
    model.setInitialAngles(initial_angles)
    access, visibility = messaging.AccessMsg(), messaging.DeviceStatusMsg()
    model.accessInMsg.subscribeTo(access)
    model.visibilityInMsg.subscribeTo(visibility)
    model.Reset(0)

    def update(now, target_angle, target_rate):
        """Publish an accessible target at simulation time [s]."""
        payload = messaging.AccessMsgPayload()
        payload.hasAccess = 1
        payload.azimuth, payload.elevation = model.getInitialAngles()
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

    outward_rate = side * model.getMaxRate()[axis]  # [rad/s]
    update(0.0, boundary, outward_rate)
    assert model.getAngles()[axis] == boundary
    assert model.getRates()[axis] == 0.0
    update(1.0, boundary, outward_rate)
    assert model.getAngles()[axis] == boundary
    assert model.getRates()[axis] == 0.0
    output = (model.azimuthOutMsg, model.elevationOutMsg)[axis].read()
    assert output.theta == boundary and output.thetaDot == 0.0
    assert model.getStatus() == "SLEWING"

    update(2.0, boundary - side * 0.1, 0.0)
    assert limits[0] <= model.getAngles()[axis] <= limits[1]
    assert side * (model.getAngles()[axis] - boundary) < 0
    assert side * model.getRates()[axis] < 0
    assert abs(model.getAngles()[axis] - boundary) <= model.getMaxRate()[axis]


@pytest.mark.parametrize("axis", [0, 1], ids=["azimuth", "elevation"])
@pytest.mark.parametrize("side", [-1, 1], ids=["lower", "upper"])
@pytest.mark.parametrize("visible", [True, False], ids=["slew", "hold"])
def test_runtime_travel_limits(axis, side, visible):
    """Reject limits that exclude the current position and allow a retry at the same time."""
    model, access, visibility = make_model()
    set_limits = (model.setAzimuthLimits, model.setElevationLimits)[axis]
    output = (model.azimuthOutMsg, model.elevationOutMsg)[axis].addSubscriber()
    initial = model.getInitialAngles()
    target = list(initial)
    target[axis] += side * 0.3  # [rad]
    slew_time = 2.0  # [s]
    for now in (0.0, slew_time):  # [s]
        write_inputs(access, visibility, now, *target)
        model.UpdateState(macros.sec2nano(now))

    angles, rates = model.getAngles(), model.getRates()
    written = output.timeWritten()  # [ns]
    # The new range contains the reset position and the next target, but excludes the mount.
    narrow = [initial[axis] - 0.1, initial[axis] + 0.1]  # [rad]
    set_limits(narrow)
    step = 0.01  # [s]
    update_time = macros.sec2nano(slew_time + step)  # [ns]
    write_inputs(access, visibility, slew_time + step, *initial, visible=visible)
    with pytest.raises(BasiliskError, match="current azimuth" if axis == 0 else "current elevation"):
        model.UpdateState(update_time)
    assert model.getAngles() == angles
    assert model.getRates() == rates
    assert output.timeWritten() == written

    # A stop exactly at the current angle permits a rate-limited return or a hold.
    set_limits(sorted([initial[axis], angles[axis]]))
    model.UpdateState(update_time)
    travel = model.getMaxRate()[axis] * step if visible else 0.0  # [rad]
    assert model.getAngles()[axis] == pytest.approx(angles[axis] - side * travel)
    assert output.timeWritten() == update_time

    set_limits(narrow)
    model.Reset(update_time)
    assert model.getAngles() == initial
    assert model.getRates() == (0.0, 0.0)


def test_large_step_crosses_proportional_boundary():
    """A coarse update agrees with fine updates across the saturation boundary."""
    results = []
    for step in (0.05, 7.0):  # [s]
        model, access, visibility = make_model()
        model.setTrackingGain([0.5, 0.5])  # [1/s]
        for index in range(round(7.0 / step) + 1):
            now = index * step  # [s]
            write_inputs(access, visibility, now, azimuth=0.5)
            model.UpdateState(macros.sec2nano(now))
        results.append((model.getAngles()[0], model.getRates()[0]))
    assert results[0] == pytest.approx(results[1], abs=1e-12)


@pytest.mark.parametrize("threshold", ["pointingTolerance", "rateTolerance"])
@pytest.mark.parametrize(
    "offset", [-1e-8, 0.0, 1e-8]  # [rad] for pointing, [rad/s] for rate
)
def test_tracking_thresholds(threshold, offset):
    """Each tolerance independently accepts equality and rejects excess error."""
    model, access, visibility = make_model()
    model.setInitialAngles([0.0, 0.0])  # [rad]
    model.setPointingTolerance(math.pi)  # [rad]
    model.setRateTolerance(1.0)  # [rad/s]
    # A quarter turn on the horizon gives exactly pi/2 sky error and a saturated rate.
    if threshold == "pointingTolerance":
        model.setPointingTolerance(math.pi / 2 + offset)  # [rad]
    else:
        model.setRateTolerance(model.getMaxRate()[0] + offset)  # [rad/s]
    model.Reset(0)
    write_inputs(access, visibility, 0.0, azimuth=math.pi / 2, elevation=0.0)
    model.UpdateState(0)
    assert model.getStatus() == ("SLEWING" if offset < 0 else "TRACKING")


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
    model.setInitialAngles(initial_angles)
    model.setPointingTolerance(1e-9)  # [rad]
    model.setRateTolerance(1.0)  # [rad/s] Isolate sky pointing near zenith.
    model.Reset(0)
    write_inputs(access, visibility, 0.0, *target_angles)  # [s], [rad]
    model.UpdateState(0)
    assert model.getPointingError() == pytest.approx(
        expected_error, rel=1e-7, abs=1e-15  # [rad]
    )
    assert model.getStatus() == expected_status


@pytest.mark.parametrize("older", ["access", "visibility"])
def test_independent_message_age(older):
    """Accept the exact age limit and hold one nanosecond beyond it."""
    model, access, visibility = make_model()
    model.setMaxInputAge(0.5)  # [s]
    fresh = visibility if older == "access" else access
    fresh.write(fresh.read(), 500_000_000)
    model.UpdateState(500_000_000)
    assert model.getStatus() == "TRACKING"
    model.UpdateState(500_000_001)
    assert (model.getStatus(), model.getReason()) == ("WAITING", "stale_input")


@pytest.mark.parametrize("older", ["access", "visibility"])
@pytest.mark.parametrize(
    "max_age_ns, written_ns",  # [ns] input age limit and initial message timestamp
    [
        (1_000_000_000, 3_100_000_000),
        (100_000_000, 200_000_000),
        (1_001_000_000, 200_000_000),
        (2**23 * 1_000_000_000 + 1, 3_100_000_000),  # [ns] First pair that rounds to the same double in seconds.
        (2**53, 3_100_000_000),
        (10_000_000_000_000_000, 3_100_000_000),
        (2**34 * 1_000_000_000 + 1_953_125, 3_100_000_000),  # [ns] 2**34 s plus 1/512 s
    ],
)
def test_message_age_boundary_preserves_motion(older, max_age_ns, written_ns):
    """Keep slewing at the inclusive input age limit and hold one nanosecond later.

    Exercise each reader independently, including ages for which consecutive
    nanosecond counts round to the same floating-point value.
    """
    model, access, visibility = make_model()
    model.setMaxInputAge(max_age_ns / 1_000_000_000)  # [s]
    geometry = access.read()
    geometry.azimuth = 0.5  # [rad] remain in the saturated slew for all samples
    gate = visibility.read()
    step_ns = 100_000_000  # [ns]
    max_rate = model.getMaxRate()[0]  # [rad/s]
    for index in range(10):
        now_ns = written_ns + max_age_ns + index * step_ns  # [ns]
        access.write(geometry, now_ns - max_age_ns if older == "access" else now_ns)
        visibility.write(gate, now_ns - max_age_ns if older == "visibility" else now_ns)
        model.UpdateState(now_ns)
        assert (model.getStatus(), model.getReason()) == ("SLEWING", "")
        expected_angle = index * step_ns / 1_000_000_000 * max_rate  # [rad]
        assert model.getAngles()[0] == pytest.approx(expected_angle, abs=1e-12)  # [rad]
        assert model.getRates() == pytest.approx([max_rate, 0.0])  # [rad/s]

    previous_angles = model.getAngles()
    model.UpdateState(now_ns + 1)  # [ns] only the older input is now stale
    assert (model.getStatus(), model.getReason()) == ("WAITING", "stale_input")
    assert model.getAngles() == previous_angles and model.getRates() == (0.0, 0.0)


def test_nanosecond_step_at_large_epoch():
    """Preserve a one-nanosecond interval even when absolute seconds round together."""
    model, access, visibility = make_model()
    start_ns = 1_700_000_000_000_000_000  # [ns]
    step_ns = 1  # [ns]
    geometry = access.read()
    geometry.azimuth = 0.5  # [rad] saturated slew
    access.write(geometry, start_ns)
    visibility.write(visibility.read(), start_ns)
    model.Reset(start_ns)
    model.UpdateState(start_ns)
    model.UpdateState(start_ns + step_ns)
    expected_angle = model.getMaxRate()[0] * step_ns / 1_000_000_000  # [rad]
    assert model.getAngles()[0] == pytest.approx(expected_angle, abs=1e-16)  # [rad]
    with pytest.raises(BasiliskError, match="monotonic"):
        model.UpdateState(start_ns)


def test_delayed_two_axis_target():
    """Follow both moving axes using a still-valid sample from half a second ago."""
    model, access, visibility = make_model()
    write_inputs(access, visibility, 0.0, az_rate=0.04, el_rate=-0.02)
    model.UpdateState(0)
    model.UpdateState(500_000_000)
    assert model.getAngles() == pytest.approx([0.02, 0.39])
    assert model.getRates() == pytest.approx([0.04, -0.02])
    assert model.getStatus() == "TRACKING"


def test_independent_axis_settings():
    """Follow a moving target with saturated azimuth and proportional elevation."""
    model, access, visibility = make_model()
    model.setMaxRate([0.06, 0.08])  # [rad/s]
    model.setTrackingGain([2.0, 0.5])  # [1/s]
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
    assert model.getAngles() == pytest.approx([0.06, 0.44 - elevation_error])
    assert model.getRates() == pytest.approx([0.06, -0.01 + 0.5 * elevation_error])


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__]))
