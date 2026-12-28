#
#  ISC License
#
#  Copyright (c) 2024, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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


#
#   Unit Test Script
#   Module Name:        vizInterface
#   Author:             Jack Fox
#   Creation Date:      November 4, 2024
#

import gc
import inspect
import os
import tempfile

import numpy as np
import psutil
import pytest

# Protobuffer-specific modules are generated with vizInterface.
from Basilisk import hasBuildFeature

vizInterfaceEnabled = hasBuildFeature("vizInterface")
pytestmark = pytest.mark.skipif(
    not vizInterfaceEnabled,
    reason="Requires Basilisk built with --vizInterface True",
)
if vizInterfaceEnabled:
    from Basilisk.utilities.vizProtobuffer import vizMessage_pb2
    from google.protobuf import descriptor_pb2
    import google.protobuf.internal.decoder as decoder

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))
bskName = 'Basilisk'
splitPath = path.split(bskName)


# Import all modules that are going to be called in this simulation
from Basilisk.utilities import (
    SimulationBaseClass,
    macros,
    orbitalMotion,
    simIncludeGravBody,
    vizSupport,
    simIncludeThruster,
)
from Basilisk.utilities import simHelpers
from Basilisk.simulation import spacecraft
from Basilisk.architecture import messaging, bskLogging
from Basilisk.simulation import thrusterDynamicEffector
import time
if vizInterfaceEnabled:
    from Basilisk.simulation import vizInterface


# Uncomment this line if this test is to be skipped in the global unit test run, adjust message as needed.
# @pytest.mark.skipif(conditionstring)
# Uncomment this line if this test has an expected failure, adjust message as needed.
# @pytest.mark.xfail(conditionstring)
# Provide a unique test method name, starting with 'test_'.
# The following 'parametrize' function decorator provides the parameters and expected results for each
# of the multiple test runs for this test.  Note that the order in that you add the parametrize method
# matters for the documentation in that it impacts the order in which the test arguments are shown.
# The first parametrize arguments are shown last in the pytest argument list
@pytest.mark.parametrize("accuracy", [1e-8])
def test_vizInterface(show_plots, accuracy, tmp_path):
    r"""
    **Validation Test Description**

    This unit test script tests the ``vizInterface`` module. Though this module is largely hand-tested due to its
    interactive nature, this script tests the packed protocol buffers in the saved binary file to ensure all elements
    are captured as expected.

    :param show_plots: Flag controlling whether validation plots are displayed.
    :param accuracy: Absolute accuracy used in the validation checks.
    :param tmp_path: Temporary directory for the generated protobuf file.
    """
    output_file = tmp_path / "testVizInterface_UnityViz.bin"
    [testResults, testMessage] = vizInterfaceTest(show_plots, accuracy, output_file)
    assert testResults < 1, testMessage


def test_vizInterface_long_gravity_body_name_reset():
    r"""
    **Validation Test Description**

    This test verifies that ``vizInterface`` can reset with a celestial body name longer than the fixed
    ``SpicePlanetStateMsgPayload.PlanetName`` storage.  The full body name remains available to the Vizard
    protocol buffer path, while the default SPICE payload name must be copied without overflowing its backing array.
    """
    reset_time = 0  # [ns]
    long_body_name = "body_" + "x" * 128

    grav_body = vizInterface.GravBodyInfo()
    grav_body.bodyName = long_body_name

    viz = vizInterface.VizInterface()
    viz.gravBodyInformation = vizInterface.GravBodyInfoVector([grav_body])

    with pytest.raises(bskLogging.BasiliskError, match="celestial body name is 133 characters"):
        viz.Reset(reset_time)


# Payloads encoded with the last Basilisk schema before each field was retired.
@pytest.mark.parametrize("message, number, name, payload", [
    ("VizMessage", 6, "imageRequests", "32 02 08 01"),
    ("CameraConfig", 6, "sensorSize", "32 10 0000000000001040 0000000000001840"),
    ("GenericStorage", 8, None, "42 02 14 50"),
    ("StandardCameraSettings", 2, "viewPanel", "10 01"),
    ("Thruster", 7, "thrusterGroupID", "38 02"),
    ("Transceiver", 7, "size", "39 000000000000f83f"),
])
def test_retired_vizard_fields(message, number, name, payload):
    """Check that retired fields stay reserved and survive a binary round trip.

    :param message: Message that previously defined the field.
    :param number: Retired field number.
    :param name: Retired name, or ``None`` if still in use.
    :param payload: Hexadecimal bytes of the historical field.
    """
    root = vizMessage_pb2.VizMessage
    message_type = root if message == "VizMessage" else getattr(root, message)
    schema = descriptor_pb2.DescriptorProto()
    message_type.DESCRIPTOR.CopyToProto(schema)
    assert any(interval.start <= number < interval.end for interval in schema.reserved_range)
    if name is not None:
        assert name in schema.reserved_name
    else:
        assert message_type.DESCRIPTOR.fields_by_name["thresholds"].number == 7

    data = bytes.fromhex(payload)
    decoded = message_type.FromString(data)
    assert not decoded.ListFields()
    assert decoded.SerializeToString() == data


def test_legacy_multishape_radius():
    """Verify that the deprecated radius remains readable at its original number."""
    shape_type = vizMessage_pb2.VizMessage.MultiShape
    radius = shape_type.DESCRIPTOR.fields_by_name["radius"]
    assert radius.number == 3
    assert radius.GetOptions().deprecated
    assert shape_type.DESCRIPTOR.fields_by_name["dimensions"].number == 10
    legacy = bytes.fromhex("19 00 00 00 00 00 00 f8 3f")  # Field 3, radius 1.5 m
    shape = shape_type.FromString(legacy)
    assert shape.radius == 1.5  # [m]
    assert shape.SerializeToString() == legacy


@pytest.mark.parametrize("options", [
    {"width": -1.0}, {"width": 8.1}, {"width": float("nan")},  # [px]
    {"blinkHz": -1.0}, {"blinkHz": float("inf")},  # [Hz]
    {"color": [255, 40, 3]}, {"color": [255, 256, 0, 255]},
    {"useSpriteEdge": True, "color": "red"}, {"useSpriteEdge": 2},
])
def test_invalid_model_outline(options):
    """Reject malformed widths, blink rates, colors and ambiguous inherited styles.

    :param options: Invalid outline arguments.
    """
    with pytest.raises(ValueError):
        vizSupport.modelOutline(**options)


def test_ellipsoid_lighting(tmp_path):
    """Verify independent lighting flags, omission of false and switching back to lit.

    :param tmp_path: Private directory for the Vizard recording.
    """
    output = tmp_path / "ellipsoids.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "Test"
    craft.scStateInMsg.subscribeTo(state)
    plain, grid = vizInterface.Ellipsoid(), vizInterface.Ellipsoid()
    for shape in (plain, grid):
        assert shape.unlit is False
        shape.isOn = 1
        shape.semiMajorAxes = [2.0, 3.0, 4.0]  # [m]
        shape.color = vizInterface.IntVector([213, 0, 50, 89])
    grid.showGridLines = 1
    craft.ellipsoidList = vizInterface.EllipsoidVector([plain, grid])
    viz.scData.push_back(craft)
    viz.Reset(0)
    modes = [(False, False), (True, False), (False, True), (True, True), (False, False)]
    step = macros.sec2nano(1.0)  # [ns]
    for index, mode in enumerate(modes, start=1):
        plain.unlit, grid.unlit = mode
        viz.UpdateState(index * step)
    del viz

    frames = read_protobuf_messages(output)
    assert len(frames) == len(modes)
    for frame, mode in zip(frames, modes):
        shapes = frame.spacecraft[0].ellipsoids
        assert tuple(s.unlit for s in shapes) == mode
        assert [s.showGridLines for s in shapes] == [0, 1]
        for shape in shapes:
            fields = {field.name for field, _ in shape.ListFields()}
            assert ("unlit" in fields) == shape.unlit
            assert list(shape.color) == [213, 0, 50, 89]
    assert frames[0].spacecraft[0] == frames[-1].spacecraft[0]


LINE_FIELDS = (
    "showOsculatingOrbitLine", "showTrueTrajectoryLine",
    "showOsculatingGroundTrack", "showTrueTrajectoryGroundTrack",
)


def test_spacecraft_line_visibility(tmp_path):
    """Check independent frame values and the zero-cost default on a second spacecraft.

    :param tmp_path: Directory for the recording.
    """
    output = tmp_path / "lines.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    for name in ("Imager", "Target"):
        craft = vizInterface.VizSpacecraftData()
        craft.spacecraftName = name
        craft.scStateInMsg.subscribeTo(state)
        viz.scData.push_back(craft)
    viz.settings.orbitLinesOn = 2
    viz.settings.trueTrajectoryLinesOn = 3
    viz.Reset(0)
    modes = [(0, 0, 0, 0), (1, -1, 0, 1), (-1, 1, 1, -1), (0, 0, -1, 0), (0, 0, 0, 0)]
    for index, values in enumerate(modes, start=1):
        for field, value in zip(LINE_FIELDS, values):
            setattr(viz.scData[0], field, value)
        viz.UpdateState(macros.sec2nano(index))  # [ns]
    del viz

    frames = read_protobuf_messages(output)
    assert len(frames) == len(modes)
    assert frames[0].settings.orbitLinesOn == 2
    assert frames[0].settings.trueTrajectoryLinesOn == 3
    for frame, expected in zip(frames, modes):
        imager, target = frame.spacecraft
        assert tuple(getattr(imager, field) for field in LINE_FIELDS) == expected
        assert not set(LINE_FIELDS).intersection(field.name for field, _ in target.ListFields())
        # Each nonzero sint32 uses a two-byte tag and one byte for either sign.
        assert imager.ByteSize() - target.ByteSize() == 3 * sum(value != 0 for value in expected)


@pytest.mark.parametrize("field", LINE_FIELDS)
@pytest.mark.parametrize("value", [-2, 2])
def test_invalid_spacecraft_line_visibility(tmp_path, field, value):
    """Reject invalid settings even after a valid first frame.

    :param tmp_path: Directory for the recording.
    :param field: Spacecraft line property under test.
    :param value: Invalid visibility code.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "invalid.bin")
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    viz.scData.push_back(craft)
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    setattr(viz.scData[0], field, value)
    with pytest.raises(bskLogging.BasiliskError, match=field):
        viz.UpdateState(2 * step)


@pytest.mark.parametrize("broadcast", [False, True])
@pytest.mark.parametrize("device", ["reaction wheel", "thruster", "coarse sun sensor", "state"])
def test_missing_scene_input(tmp_path, device, broadcast):
    """Reject an incomplete layout before publishing any part of the first frame.

    :param tmp_path: Directory for the test recording.
    :param device: Input that has not published a sample yet.
    :param broadcast: Also publish the recorded scene over a local socket.
    """
    state = messaging.SCStatesMsg()
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "bus"
    craft.scStateInMsg.subscribeTo(state)
    if device != "state":
        state.write(messaging.SCStatesMsgPayload())
    if device == "reaction wheel":
        # Skipping the first mount would assign wheel 1 to slot 0.
        missing = messaging.RWConfigLogMsg()
        ready = messaging.RWConfigLogMsg().write(messaging.RWConfigLogMsgPayload())
        craft.rwInMsgs = messaging.RWConfigLogMsgInMsgsVector([missing.addSubscriber(), ready.addSubscriber()])
    elif device == "thruster":
        missing = messaging.THROutputMsg()
        craft.thrInMsgs = messaging.THROutputMsgInMsgsVector([missing.addSubscriber()])
        craft.thrInfo = vizInterface.ThrClusterVector([vizInterface.ThrClusterMap()])
    elif device == "coarse sun sensor":
        missing = messaging.CSSConfigLogMsg()
        craft.cssInMsgs = messaging.CSSConfigLogMsgInMsgsVector([missing.addSubscriber()])

    output = tmp_path / "incomplete.bin"
    previous = b"previous recording"
    output.write_bytes(previous)
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.broadcastStream = broadcast
    viz.pubComAddress = "127.0.0.1"
    viz.pubPortNumber = "*"
    viz.protoFilename = str(output)
    viz.scData.push_back(craft)
    viz.Reset(0)
    viz.UpdateState(0)  # [ns] No scene is due at initialization.
    if device == "reaction wheel":
        viz.settings.dataFresh = False  # Clearing a settings update cannot suppress the initial setup.
    reason = "bus has no state" if device == "state" else f"{device} 0 on spacecraft bus"
    with pytest.raises(bskLogging.BasiliskError, match=reason):
        viz.UpdateState(macros.sec2nano(1.0))  # [ns]
    assert output.read_bytes() == previous


def test_wheel_ready_at_first_frame(tmp_path):
    """Allow publication after initialization and retain device order until reset.

    :param tmp_path: Directory for the test recording.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    wheels = [messaging.RWConfigLogMsg() for _ in range(2)]
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.rwInMsgs = messaging.RWConfigLogMsgInMsgsVector([wheel.addSubscriber() for wheel in wheels])
    output = tmp_path / "wheels.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.scData.push_back(craft)
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    payload = messaging.RWConfigLogMsgPayload()
    payload.gsHat_B = [1, 0, 0]  # [-]
    payload.Omega = 2.0  # [rad/s]
    wheels[1].write(payload)
    viz.UpdateState(0)  # [ns]
    payload.gsHat_B = [0, 1, 0]  # [-]
    payload.Omega = 9.0  # [rad/s]
    wheels[0].write(payload, step)
    viz.UpdateState(step)
    viz.UpdateState(2 * step)
    del viz
    setup, sample = read_protobuf_messages(output)
    assert [list(w.spinAxisVector) for w in setup.spacecraft[0].reactionWheels] == [[0, 1, 0], [1, 0, 0]]
    assert not sample.HasField("settings")
    assert [w.wheelSpeed for w in sample.spacecraft[0].reactionWheels] == [9.0, 2.0]
    assert all(not w.spinAxisVector for w in sample.spacecraft[0].reactionWheels)


def test_device_setup_and_readings(tmp_path):
    """Keep every device slot and its current reading between complete setup frames.

    :param tmp_path: Directory for the test recording.
    """
    output = tmp_path / "devices.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.modelDictionaryKey = "3USat"
    craft.logoTexture = "mission"
    wheel = messaging.RWConfigLogMsgPayload()
    wheel.gsHat_B = [0, 1, 0]  # [-]
    wheel.Omega_max = 100.0  # [rad/s]
    wheels = [messaging.RWConfigLogMsg().write(wheel) for _ in range(2)]
    craft.rwInMsgs = messaging.RWConfigLogMsgInMsgsVector([msg.addSubscriber() for msg in wheels])
    thruster = messaging.THROutputMsgPayload()
    thruster.thrusterLocation = [2, 0, 0]  # [m]
    thruster.thrusterDirection = [1, 0, 0]  # [-]
    thruster.maxThrust = 5.0  # [N]
    thruster_msg = messaging.THROutputMsg().write(thruster)
    craft.thrInMsgs = messaging.THROutputMsgInMsgsVector([thruster_msg.addSubscriber()])
    group = vizInterface.ThrClusterMap()
    group.thrTag = "main"
    group.color = [255, 0, 0, 255]
    craft.thrInfo = vizInterface.ThrClusterVector([group])
    css = messaging.CSSConfigLogMsgPayload()
    css.nHat_B = [0, 0, 1]  # [-]
    css.maxSignal = 1.0  # [-]
    css_msg = messaging.CSSConfigLogMsg().write(css)
    craft.cssInMsgs = messaging.CSSConfigLogMsgInMsgsVector([css_msg.addSubscriber()])
    light = vizInterface.Light()
    light.label = "lamp"
    light.normalVector = [1, 0, 0]  # [-]
    craft.lightList = vizInterface.LightVector([light])
    radio = vizInterface.Transceiver()
    radio.label = "antenna"
    radio.normalVector = [0, 0, 1]  # [-]
    craft.transceiverList = vizInterface.TransceiverVector([radio])
    shape = vizInterface.MultiShape()
    shape.dimensions = [1, 2, 3]  # [m]
    craft.msmInfo.msmList = vizInterface.MultiShapeVector([shape])
    storage = vizInterface.GenericStorage()
    storage.units = "J"
    craft.genericStorageList = vizInterface.GenericStorageVector([storage])

    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.scData.push_back(craft)
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    wheel.Omega = 9.0  # [rad/s]
    wheel.u_current = 0.25  # [N*m]
    wheels[1].write(wheel, 2 * step)
    thruster.thrustForce = 2.0  # [N]
    thruster_msg.write(thruster, 2 * step)
    css.signal = 0.25  # [-]
    css_msg.write(css, 2 * step)
    light.lightOn = 1
    radio.transceiverState = 2
    radio.animationSpeed = 4
    shape.isOn = 1
    shape.currentValue = 0.5  # [C]
    storage.currentValue = 42.0  # [J]
    storage.maxValue = 100.0  # [J]
    viz.UpdateState(2 * step)
    viz.settings.dataFresh = True
    viz.UpdateState(3 * step)
    del viz

    first, sample, refreshed = read_protobuf_messages(output)
    assert first.HasField("settings") and refreshed.HasField("settings")
    assert not sample.HasField("settings") and not sample.HasField("epoch")
    assert sample.ByteSize() < refreshed.ByteSize()
    for setup in (first.spacecraft[0], refreshed.spacecraft[0]):
        assert setup.modelDictionaryKey == "3USat" and setup.logoTexture == "mission"
        assert setup.reactionWheels[1].maxSpeed == 100.0
        assert list(setup.reactionWheels[0].spinAxisVector) == [0, 1, 0]
        assert setup.thrusters[0].thrusterTag == "main" and setup.thrusters[0].maxThrust == 5.0
        assert list(setup.CSS[0].normalVector) == [0, 0, 1]
        assert setup.lights[0].label == "lamp" and setup.transceivers[0].label == "antenna"
        assert list(setup.multiShapes[0].dimensions) == [1, 2, 3]
        assert setup.storageDevices[0].units == "J"

    types = vizMessage_pb2.VizMessage
    sc = sample.spacecraft[0]
    assert not sc.modelDictionaryKey and not sc.logoTexture
    assert list(sc.reactionWheels) == [types.ReactionWheel(), types.ReactionWheel(wheelSpeed=9, wheelTorque=0.25)]
    assert list(sc.thrusters) == [types.Thruster(currentThrust=2, color=[255, 0, 0, 255])]
    assert list(sc.CSS) == [types.CoarseSunSensor(currentMsmt=0.25)]
    assert list(sc.lights) == [types.Light(lightOn=1)]
    assert list(sc.transceivers) == [types.Transceiver(transmitStatus=2, animationSpeed=4)]
    assert list(sc.multiShapes) == [types.MultiShape(isOn=1, currentValue=0.5)]
    assert list(sc.storageDevices) == [types.GenericStorage(currentValue=42, maxValue=100)]


def test_dynamic_labels(tmp_path):
    """Record overrides, labels and explicit clearing without changing object identities.

    :param tmp_path: Directory for the test recording.
    """
    output = tmp_path / "labels.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "SDA_4"
    craft.scStateInMsg.subscribeTo(state)
    sensor = vizInterface.GenericSensor()
    sensor.r_SB_B = [0.0, 0.0, 0.0]  # [m]
    sensor.normalVector = [1.0, 0.0, 0.0]  # [-]
    sensor.fieldOfView.push_back(0.1)  # [rad]
    craft.genericSensorList = vizInterface.GenericSensorVector([sensor])
    viz.scData.push_back(craft)
    vizSupport.addLocation(viz, "A", "earth", r_GP_P=[1.0, 0, 0], label="Ready", showLabel=1)  # [m]
    other = vizInterface.VizInterface()
    vizSupport.addLocation(other, "A", "mars", r_GP_P=[0, 1.0, 0], showLabel=-1)  # [m]
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    sc = viz.scData[0]
    sc.displayLabel = "Observer"
    sc.statusText = "RW friction"
    sc.statusColor = vizSupport.toRGBA255("orange")
    sc.showLabel = 1
    sensor.label = "Monitoring"
    sensor.showLabel = -1
    vizSupport.changeLocation(viz, "A", label="Tracking")
    viz.UpdateState(2 * step)
    sc.statusText = sc.displayLabel = sensor.label = ""
    sc.showLabel = sensor.showLabel = 0
    vizSupport.changeLocation(viz, "A", label="", showLabel=0)
    viz.UpdateState(3 * step)
    del sc, viz
    first, active, cleared = read_protobuf_messages(output)
    initial = first.spacecraft[0]
    assert list(initial.genericSensors[0].normalVector) == [1.0, 0.0, 0.0]
    for field in ("position", "normalVector", "fieldOfView"):
        initial.genericSensors[0].ClearField(field)
    assert initial == cleared.spacecraft[0]
    sample = active.spacecraft[0]
    assert sample.spacecraftName == "SDA_4" and sample.displayLabel == "Observer"
    assert sample.statusText == "RW friction" and sample.showLabel == 1
    assert sample.statusColor == bytes([255, 165, 0, 255])
    assert sample.genericSensors[0].label == "Monitoring" and sample.genericSensors[0].showLabel == -1
    assert cleared.spacecraft[0].genericSensors[0].HasField("label")
    for frame, label, flag in [(first, "Ready", 1), (active, "Tracking", 1), (cleared, "", 0)]:
        station = frame.locations[0]
        assert station.stationName == "A" and station.parentBodyName == "earth"
        assert station.HasField("label") and station.label == label
        assert station.HasField("showLabel") and station.showLabel == flag


def test_location_label_visibility_overrides():
    """Reject invalid flags and preserve the previous label when only visibility changes."""
    viz = vizInterface.VizInterface()
    with pytest.raises(ValueError, match="must be -1, 0, or 1"):
        vizSupport.addLocation(viz, "Station", "earth", r_GP_P=[1, 0, 0], showLabel=2)  # [m]
    assert not viz.locations
    vizSupport.addLocation(viz, "Station", "earth", r_GP_P=[1, 0, 0], label="Ready", showLabel=-1)  # [m]
    with pytest.raises(ValueError, match="must be -1, 0, or 1"):
        vizSupport.changeLocation(viz, "Station", label="Rejected", showLabel=-2)
    vizSupport.changeLocation(viz, "Station", showLabel=1)
    assert len(viz.locations) == 2
    assert viz.locations[0].showLabel == -1 and viz.locations[1].showLabel == 1
    assert viz.locations[1].label == "Ready"


@pytest.mark.parametrize("field", ["spacecraft", "location", "sensor", "color"])
def test_invalid_dynamic_labels(tmp_path, field):
    """Stop on invalid native visibility flags and color channels.

    :param tmp_path: Directory for the test recording.
    :param field: Label setting to invalidate.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "invalid.bin")
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    if field == "color":
        craft.statusText = "Fault"
        craft.statusColor = [255, -1, 0, 255]
    elif field == "location":
        vizSupport.addLocation(viz, "A", "earth", r_GP_P=[1, 0, 0])  # [m]
        viz.locations[0].showLabel = 2
    elif field == "sensor":
        sensor = vizInterface.GenericSensor()
        sensor.r_SB_B = [0, 0, 0]  # [m]
        sensor.normalVector = [1, 0, 0]  # [-]
        sensor.showLabel = -2
        craft.genericSensorList = vizInterface.GenericSensorVector([sensor])
    else:
        craft.showLabel = 2
    viz.scData.push_back(craft)
    viz.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="showLabel|RGBA channel"):
        viz.UpdateState(macros.sec2nano(1.0))  # [ns]


def test_location_link_activity(tmp_path):
    """Check direction, overlap, message ownership and the transition back to idle.

    :param tmp_path: Directory for the test recording.
    """
    output = tmp_path / "links.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.settings.showLocationCommLines = -1
    for name, mode in (("Relay", 1), ("Legacy", 0), ("Silent", -1)):
        craft = vizInterface.VizSpacecraftData()
        craft.spacecraftName = name
        craft.showLocationCommLines = mode
        craft.scStateInMsg.subscribeTo(state)
        viz.scData.push_back(craft)
    for name in ("North", "South"):
        vizSupport.addLocation(viz, name, "earth", r_GP_P=[1.0, 0, 0])  # [m]
    tx = messaging.DataNodeUsageMsg()
    rx = messaging.DataNodeUsageMsg()
    vizSupport.addLocationLink(viz, 0, "North", [tx, rx], downlinkColor="lime",
                               uplinkColor="cyan", duplexColor=[1, 2, 3, 255])
    manual = vizSupport.addLocationLink(viz, 0, "South")
    vizSupport.addLocationLink(viz, 2, "South", state=1)
    gc.collect()
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    for i, (send, receive) in enumerate([(-10, 0), (-10, 10), (0, 10), (0, 0)], start=2):  # [bit/s]
        tx.write(messaging.DataNodeUsageMsgPayload(baudRate=send), i * step)
        rx.write(messaging.DataNodeUsageMsgPayload(baudRate=receive), i * step)
        manual.state = 2 if i == 3 else 0
        viz.UpdateState(i * step)
    del viz

    frames = read_protobuf_messages(output)
    assert frames[0].settings.showLocationCommLines == -1
    assert [[(link.stationName, link.state, list(link.color)) for link in frame.spacecraft[0].locationLinks]
            for frame in frames] == [
        [], [("North", 1, [0, 255, 0, 255])],
        [("North", 3, [1, 2, 3, 255]), ("South", 2, [])],
        [("North", 2, [0, 255, 255, 255])], [],
    ]
    for frame in frames:
        assert [sc.showLocationCommLines for sc in frame.spacecraft] == [1, 0, -1]
        assert not any(sc.locationLinks for sc in frame.spacecraft[1:])
        legacy = frame.spacecraft[1]
        assert "showLocationCommLines" not in [field.name for field, _ in legacy.ListFields()]


def test_location_link_after_station_updates(tmp_path):
    """Resolve station identity independently of pending updates and other simulations.

    :param tmp_path: Directory for the test recording.
    """
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    output = tmp_path / "late-link.bin"
    viz.protoFilename = str(output)
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    viz.scData.push_back(craft)
    vizSupport.addLocation(viz, "North", "earth", r_GP_P=[1.0, 0, 0])  # [m]
    vizSupport.addLocation(viz, "South", "earth", r_GP_P=[0, 1.0, 0])  # [m]
    vizSupport.changeLocation(viz, "North", color="red")
    source = messaging.DataNodeUsageMsg_C()
    source.write(messaging.DataNodeUsageMsgPayload(baudRate=10.0))  # [bit/s]
    vizSupport.addLocationLink(viz, 0, "North", source)
    del source
    gc.collect()
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    assert len(viz.locations) == 0

    other = vizInterface.VizInterface()
    vizSupport.addLocation(other, "Other", "earth", r_GP_P=[0, 0, 1.0])  # [m]
    with pytest.raises(ValueError, match="stationName"):
        vizSupport.addLocationLink(viz, 0, "Other")
    viz.scData[0].showLocationCommLines = 2
    vizSupport.addLocationLink(viz, 0, "South", state=1)
    gc.collect()
    viz.UpdateState(2 * step)
    del viz
    first, second = read_protobuf_messages(output)
    assert [(link.stationName, link.state) for link in first.spacecraft[0].locationLinks] == [("North", 2)]
    assert second.spacecraft[0].showLocationCommLines == 2
    assert [(link.stationName, link.state) for link in second.spacecraft[0].locationLinks] == [
        ("North", 2), ("South", 1)
    ]


def test_location_link_validation():
    """Reject ambiguous links, invalid indices, colors and states."""
    viz = vizInterface.VizInterface()
    viz.scData.push_back(vizInterface.VizSpacecraftData())
    vizSupport.addLocation(viz, "North", "earth", r_GP_P=[1.0, 0, 0])  # [m]
    for _ in range(2):
        vizSupport.addLocation(viz, "Duplicate", "earth", r_GP_P=[1.0, 0, 0])  # [m]
    for index, name, options in [
        (-1, "North", {}), (1, "North", {}), (0, "Missing", {}),
        (0, "Duplicate", {}),
        (0, "North", {"state": 4}), (0, "North", {"uplinkColor": [1, 2, 3]}),
        (0, "North", {"dataNodeInMsg": []}), (0, "North", {"dataNodeInMsg": [None]}),
        (0, "North", {"dataNodeInMsg": messaging.DataNodeUsageMsg(), "state": 1}),
    ]:
        with pytest.raises(ValueError):
            vizSupport.addLocationLink(viz, index, name, **options)
    vizSupport.addLocationLink(viz, 0, "North")
    with pytest.raises(ValueError, match="already exists"):
        vizSupport.addLocationLink(viz, 0, "North")


@pytest.mark.parametrize("mode, activity", [(-2, 0), (3, 0), (1, -1), (2, 4)])
def test_invalid_native_location_link(tmp_path, mode, activity):
    """Reject out-of-range values changed after link registration.

    :param tmp_path: Private output directory.
    :param mode: Per-spacecraft visibility choice.
    :param activity: Manual activity value.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "invalid.bin")
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.showLocationCommLines = mode
    viz.scData.push_back(craft)
    vizSupport.addLocation(viz, "North", "earth", r_GP_P=[1.0, 0, 0])  # [m]
    link = vizSupport.addLocationLink(viz, 0, "North")
    link.state = activity
    viz.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="showLocationCommLines|location link state"):
        viz.UpdateState(macros.sec2nano(1.0))  # [ns]


def test_model_outline_updates(tmp_path, monkeypatch):
    """Check legacy omission, sparse updates, full setup snapshots and explicit clear.

    :param tmp_path: Private recording directory.
    :param monkeypatch: Isolate the custom model list from other scenarios.
    """
    monkeypatch.setattr(vizSupport, "customModelList", [])
    output = tmp_path / "model-outline.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    updates = messaging.VizModelOutlineMsg()
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    for name in ("Target", "Other"):
        craft = vizInterface.VizSpacecraftData()
        craft.spacecraftName = name
        craft.scStateInMsg.subscribeTo(state)
        if name == "Target":
            craft.modelOutlineInMsg = updates.addSubscriber()
        viz.scData.push_back(craft)
    vizSupport.createCustomModel(
        viz, "CUBE", simBodiesToModify=["Target"], outlineColor="red",
        outlineWidth=4,  # [px]
        outlineBlinkHz=1.5,  # [Hz]
    )
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    updates.write(vizSupport.modelOutline("orange", width=1), 2 * step)
    viz.UpdateState(2 * step)
    viz.UpdateState(3 * step)
    viz.settings.dataFresh = True
    viz.UpdateState(4 * step)
    updates.write(vizSupport.modelOutline(), 5 * step)
    viz.UpdateState(5 * step)
    updates.write(vizSupport.modelOutline(useSpriteEdge=True), 6 * step)
    viz.UpdateState(6 * step)
    del viz

    frames = read_protobuf_messages(output)
    assert not frames[0].settings.customModels[-1].color
    assert all(not frame.spacecraft[1].HasField("modelOutline") for frame in frames)
    samples = [frame.spacecraft[0] for frame in frames]
    assert [sc.modelOutline.width if sc.HasField("modelOutline") else None for sc in samples] == [4, 1, None, 1, 0, 0]
    assert samples[0].modelOutline.color == bytes([255, 0, 0, 255])
    assert samples[0].modelOutline.blinkHz == 1.5  # [Hz]
    assert samples[1].modelOutline == samples[3].modelOutline
    assert samples[4].modelOutline.color == bytes(4)
    assert samples[5].modelOutline.useSpriteEdge


def test_fleet_model_outline(monkeypatch):
    """Keep base colors and per-spacecraft outlines independent when sharing models.

    :param monkeypatch: Isolate the custom model list from other scenarios.
    """
    monkeypatch.setattr(vizSupport, "customModelList", [])
    viz = vizInterface.VizInterface()
    for name, parent in (("A", ""), ("Panel", "A"), ("B", "")):
        craft = vizInterface.VizSpacecraftData()
        craft.spacecraftName = name
        craft.parentSpacecraftName = parent
        viz.scData.push_back(craft)
    vizSupport.createCustomModel(viz, "CUBE", simBodiesToModify=["ALL_SPACECRAFT"],
                                 color="blue", outlineColor="red")
    assert list(viz.settings.customModelList[0].color) == [0, 0, 255, 255]
    assert list(viz.scData[0].modelOutline.color) == [255, 0, 0, 255]
    assert viz.scData[1].modelOutline.width == 0  # [px] Attached parts follow their parent.
    vizSupport.createCustomModel(viz, "CUBE", simBodiesToModify=["B"], outlineColor="orange", outlineWidth=0)
    assert viz.scData[0].modelOutline.width == 2  # [px]
    assert viz.scData[2].modelOutline.width == 0  # [px]


@pytest.mark.parametrize("field, value", [
    ("width", 9.0), ("width", float("inf")),  # [px]
    ("blinkHz", -0.1), ("blinkHz", float("nan")),  # [Hz]
    ("useSpriteEdge", 2), ("color", [-1, 0, 0, 0]),
])
def test_invalid_native_model_outline(field, value, tmp_path):
    """Reject invalid outline payloads written directly from a source module.

    :param field: Payload field to exercise.
    :param value: Invalid field value.
    :param tmp_path: Private recording directory.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "bad-outline.bin")
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.modelOutline = vizSupport.modelOutline("blue")
    setattr(craft.modelOutline, field, value)
    viz.scData.push_back(craft)
    viz.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="outline|RGBA"):
        viz.UpdateState(macros.sec2nano(1.0))


@pytest.mark.parametrize("shape", ["CIRCLE", "SQUARE", "STAR", "TRIANGLE"])
def test_sprite_settings(shape, tmp_path):
    """Check legacy compatibility, explicit zero alpha and style presence.

    :param shape: Geometric sprite primitive.
    :param tmp_path: Private recording directory.
    """
    output = tmp_path / "default-style.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    legacy = vizSupport.setSprite(shape, color="blue")
    assert type(legacy) is str and legacy == shape + " 0 0 255 255"
    assert vizSupport.setSprite(shape, [0, 0, 255]) == shape + " 0 0 255"
    styled = vizSupport.setSprite(
        shape, [1, 2, 3, 0], edgeColor="orange",
        edgeWidth=2.5,  # [px]
        fillBlinkHz=0.75,  # [Hz]
        edgeBlinkHz=1.5,  # [Hz]
    )
    viz.settings.defaultSpacecraftSprite = styled
    assert viz.settings.hasSpriteStyle
    viz.settings.defaultSpacecraftSprite = legacy
    assert not viz.settings.hasSpriteStyle
    viz.settings.defaultSpacecraftSprite = styled
    viz.Reset(0)
    viz.UpdateState(0)
    viz.UpdateState(macros.sec2nano(1.0))
    del viz
    settings = read_protobuf_messages(output)[0].settings
    assert settings.defaultSpacecraftSprite == shape + " 1 2 3 0"
    style = settings.defaultSpriteStyle
    assert style.fillColor == bytes([1, 2, 3, 0])
    assert style.edgeColor == bytes([255, 165, 0, 255])
    assert style.edgeWidth == 2.5  # [px]
    assert style.fillBlinkHz == 0.75  # [Hz]
    assert style.edgeBlinkHz == 1.5  # [Hz]


@pytest.mark.parametrize("options", [
    {"size": 0}, {"size": 21}, {"size": -1}, {"size": 2.5}, {"size": True},  # [-]
    {"edgeWidth": -1},  # [px]
    {"color": [False, 0, 255, 255]},
    {"color": [False, 0, 255, 255], "size": 10},
    {"edgeColor": [0, 0, 255, True]},
    {"edgeColor": [0, 0, 255]},
    {"edgeColor": [1, 2, 3, 257]},
    {"fillBlinkHz": float("nan")},  # [Hz]
    {"edgeBlinkHz": float("inf")},  # [Hz]
])
def test_invalid_sprite_settings(options):
    """Reject invalid sizes, colors, widths and frequencies.

    :param options: Keyword arguments with one invalid value.
    """
    with pytest.raises(ValueError):
        vizSupport.setSprite("STAR", **options)


def test_sprite_icon_rejects_styling():
    """Keep the bskSat artwork independent of the geometric sprite colors."""
    with pytest.raises(ValueError):
        vizSupport.setSprite("bskSat", edgeColor="orange")


@pytest.mark.parametrize(
    "factor, absolute, factory",
    [
        ("spacecraftPlanetViewSizeFactor", "spacecraftSizeMultiplier", 5.0),
        ("spacecraftHelioViewSizeFactor", "spacecraftHelioViewSizeMultiplier", 5.0),
        ("celestialBodyHelioViewSizeFactor", "celestialBodyHelioViewSizeMultiplier", 10.0),
    ],
)
def test_model_size_factor(factor, absolute, factory):
    """Check both names share one scale and invalid input leaves it unchanged.

    :param factor: Python property for the relative size.
    :param absolute: Corresponding legacy scale field.
    :param factory: Absolute scale at factory size [-].
    """
    settings = vizInterface.VizSettings()
    assert getattr(settings, factor) is None
    for value in (0.5, 1, 2, np.float64(0.3)):
        setattr(settings, factor, value)
        assert getattr(settings, absolute) == value * factory
        assert getattr(settings, factor) == pytest.approx(value)
    setattr(settings, absolute, 2.0)
    assert getattr(settings, factor) == 2.0 / factory
    for invalid in (0, -1, True, "2", np.nan, np.inf, -np.inf, 1e38, 1e-50, 10**400):
        with pytest.raises(ValueError):
            setattr(settings, factor, invalid)
        assert getattr(settings, absolute) == 2.0
    setattr(settings, factor, None)
    assert getattr(settings, absolute) == -1
    assert getattr(settings, factor) is None
    for unusable in (0, -1, np.nan, np.inf, -np.inf, 1e39, 1e-50):
        setattr(settings, absolute, unusable)
        assert getattr(settings, factor) is None


def test_model_size_recording(tmp_path):
    """Repeat setup snapshots and compare legacy scales with equivalent factors.

    :param tmp_path: Private recording directory.
    """
    output = tmp_path / "model-size.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.settings.spacecraftSizeMultiplier = 2.0  # [-] Legacy absolute scale
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)
    viz.settings.spacecraftPlanetViewSizeFactor = 2.0  # [-]
    viz.settings.spacecraftHelioViewSizeFactor = 0.5  # [-]
    viz.settings.celestialBodyHelioViewSizeFactor = 1.0  # [-]
    for index in (2, 3):
        viz.settings.dataFresh = True
        viz.UpdateState(index * step)
    viz.settings.spacecraftPlanetViewSizeFactor = None
    viz.settings.dataFresh = True
    viz.UpdateState(4 * step)
    del viz

    scales = [
        (
            frame.settings.spacecraftSizeMultiplier,
            frame.settings.spacecraftHelioViewSizeMultiplier,
            frame.settings.celestialBodyHelioViewSizeMultiplier,
        )
        for frame in read_protobuf_messages(output)
    ]
    assert scales == [(2, -1, -1), (10, 2.5, 10), (10, 2.5, 10), (-1, 2.5, 10)]


def test_always_show_as_sprite(tmp_path):
    """Check per-sample sprite selection without losing the spacecraft state.

    :param tmp_path: Directory for the test recording.
    """
    output = tmp_path / "forced-sprite.bin"
    payload = messaging.SCStatesMsgPayload()
    payload.v_BN_N = [0.0, 7500.0, 0.0]  # [m/s]
    payload.sigma_BN = [0.1, 0.2, 0.3]  # [-]
    state = messaging.SCStatesMsg().write(payload)
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "RSO"
    craft.scStateInMsg.subscribeTo(state)
    assert not craft.alwaysShowAsSprite
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.settings.showSpacecraftAsSprites = -1
    viz.scData.push_back(craft)
    viz.Reset(0)
    choices = [False, True, True, False]
    for index, forced in enumerate(choices, start=1):
        viz.scData[0].alwaysShowAsSprite = forced
        viz.UpdateState(macros.sec2nano(index))  # [ns]
    del viz

    samples = [frame.spacecraft[0] for frame in read_protobuf_messages(output)]
    assert [sc.alwaysShowAsSprite for sc in samples] == choices
    for sc in samples:
        assert list(sc.velocity) == list(payload.v_BN_N)
        assert list(sc.rotation) == list(payload.sigma_BN)
        assert ("alwaysShowAsSprite" in {field.name for field, _ in sc.ListFields()}) == sc.alwaysShowAsSprite


@pytest.mark.parametrize("plain, fill", [
    (vizSupport.setSprite("CIRCLE", "blue"), [0, 0, 255, 255]),
    (vizSupport.setSprite("CIRCLE", "yellow"), [255, 255, 0, 255]),
    ("CIRCLE", [255, 255, 255, 255]),
    ("CIRCLE 10 20 30", [10, 20, 30, 255]),
    ("CIRCLE 10 20 30 0", [10, 20, 30, 255]),
    ("CIRCLE 10 20 30 40", [10, 20, 30, 40]),
])
def test_plain_sprite_replaces_style(tmp_path, plain, fill):
    """Replace a style once, repeat the replacement on setup and clear it on reset.

    :param tmp_path: Private recording directory.
    :param plain: Legacy sprite string assigned after the first sample.
    :param fill: Expected RGBA channels using Vizard's legacy alpha convention.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    styled = vizSupport.setSprite(
        "CIRCLE", "blue", size=10, edgeColor="red",
        fillBlinkHz=0.75,  # [Hz]
        edgeBlinkHz=1.5,  # [Hz]
    )
    craft.spacecraftSprite = styled
    viz = vizInterface.VizInterface()
    viz.scData.push_back(craft)
    other = vizInterface.VizSpacecraftData()
    other.spacecraftName = "Other"
    other.scStateInMsg.subscribeTo(state)
    other.spacecraftSprite = "STAR"
    viz.scData.push_back(other)
    viz.saveFile = True
    output = tmp_path / "transition.bin"
    viz.protoFilename = str(output)
    step = macros.sec2nano(1.0)  # [ns]
    viz.Reset(0)
    viz.UpdateState(step)
    viz.scData[0].spacecraftSprite = plain
    assert not viz.scData[0].hasSpriteStyle
    viz.settings.dataFresh = True
    viz.UpdateState(2 * step)
    viz.UpdateState(3 * step)
    viz.settings.dataFresh = True
    viz.UpdateState(4 * step)
    viz.scData[0].spacecraftSprite = styled
    viz.UpdateState(5 * step)
    viz.scData[0].spacecraftSprite = plain
    viz.UpdateState(6 * step)
    restarted = tmp_path / "restarted.bin"
    viz.protoFilename = str(restarted)
    viz.Reset(0)
    viz.UpdateState(step)
    del viz

    frames = read_protobuf_messages(output)
    assert all(not frame.spacecraft[1].HasField("spriteStyle") for frame in frames)
    assert frames[3].spacecraft[1].spacecraftSprite == "STAR"
    samples = [frame.spacecraft[0] for frame in frames]
    # Vizard b8 compares the entire initial sprite string on subsequent live setups.
    assert [s.spacecraftSprite for s in samples] == [styled, styled, "", styled, "", ""]
    expected = vizMessage_pb2.VizMessage.SpriteStyle(fillColor=bytes(fill), edgeColor=bytes(4))
    assert samples[1].spriteStyle == samples[3].spriteStyle == samples[5].spriteStyle == expected
    assert not samples[2].HasField("spriteStyle")
    assert samples[4].spriteStyle == samples[0].spriteStyle
    assert samples[4].spriteStyle.size == 10
    first = read_protobuf_messages(restarted)[0].spacecraft[0]
    assert first.spacecraftSprite == plain
    assert not first.HasField("spriteStyle")


@pytest.mark.parametrize("channels", ["12 34", "red", "0 1 2 3 4", "256 0 0"])
def test_invalid_plain_sprite_color(tmp_path, channels):
    """Reject malformed color channels when replacing a style from a raw string.

    :param tmp_path: Private recording directory.
    :param channels: Invalid RGB or RGBA values following the sprite shape.
    """
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.spacecraftSprite = vizSupport.setSprite("STAR", size=10)
    viz = vizInterface.VizInterface()
    viz.scData.push_back(craft)
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "bad-color.bin")
    step = macros.sec2nano(1.0)  # [ns]
    viz.Reset(0)
    viz.UpdateState(step)
    viz.scData[0].spacecraftSprite = "STAR " + channels
    with pytest.raises(bskLogging.BasiliskError, match="RGBA"):
        viz.UpdateState(2 * step)


def test_sprite_style_updates_and_setup(tmp_path):
    """Send a complete snapshot at setup and only changed styles between setups.

    :param tmp_path: Private recording directory.
    """
    output = tmp_path / "updates.bin"
    state = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())
    updates = messaging.VizSpriteStyleMsg()
    craft = vizInterface.VizSpacecraftData()
    craft.scStateInMsg.subscribeTo(state)
    craft.spacecraftSprite = vizSupport.setSprite("CIRCLE", "blue", size=10)
    craft.spriteStyleInMsg = updates.addSubscriber()
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    viz.scData.push_back(craft)
    viz.Reset(0)
    step = macros.sec2nano(1.0)  # [ns]
    viz.UpdateState(step)  # The subscriber has not been written yet.
    for index in (2, 3):
        updates.write(vizSupport.spriteStyle("red", size=20), index * step)
        viz.UpdateState(index * step)
    # A written style message takes precedence over a new plain configuration.
    viz.scData[0].spacecraftSprite = vizSupport.setSprite("CIRCLE", "yellow")
    viz.settings.dataFresh = True  # The next setup must work for a late subscriber.
    viz.UpdateState(4 * step)
    updates.write(vizSupport.spriteStyle("red"), 5 * step)
    viz.UpdateState(5 * step)
    del viz

    frames = read_protobuf_messages(output)
    assert frames[3].HasField("settings")
    samples = [frame.spacecraft[0] for frame in frames]
    assert [sc.spriteStyle.size if sc.HasField("spriteStyle") else None for sc in samples] == [10, 20, None, 20, 0]
    assert samples[0].spriteStyle.fillColor == bytes([0, 0, 255, 255])
    assert samples[1].spriteStyle.fillColor == bytes([255, 0, 0, 255])
    assert samples[3].spriteStyle == samples[1].spriteStyle
    sprite = "CIRCLE 0 0 255 255"
    assert [sc.spacecraftSprite for sc in samples] == [sprite, "", "", sprite, ""]


@pytest.mark.parametrize("size", [None, 1, 20])
def test_sprite_size(size, tmp_path):
    """Check global and individual sprite sizes independently of the legacy string.

    :param size: Requested size or ``None`` for the player preference.
    :param tmp_path: Private recording directory.
    """
    output = tmp_path / "sprite-size.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    assert viz.settings.spacecraftSpriteSize == -1
    if size is not None:
        viz.settings.spacecraftSpriteSize = size
    viz.settings.defaultSpacecraftSprite = vizSupport.setSprite("STAR", color="blue", size=size)
    viz.Reset(0)
    viz.UpdateState(0)
    viz.UpdateState(macros.sec2nano(1.0))
    del viz
    settings = read_protobuf_messages(output)[0].settings
    assert settings.defaultSpacecraftSprite == "STAR 0 0 255 255"
    assert settings.HasField("spacecraftSpriteSize") == (size is not None)
    assert settings.HasField("defaultSpriteStyle") == (size is not None)
    if size is not None:
        assert settings.spacecraftSpriteSize == settings.defaultSpriteStyle.size == size
        assert vizSupport.setSprite("bskSat", size=size).spriteStyle.size == size
    assert vizSupport.spriteStyle("green").size == 0


@pytest.mark.parametrize("field, value, error", [
    ("fillColor", [0, 256, 1, 0], "RGBA channel"),
    ("size", 21, "spacecraftSpriteSize"),  # [-]
    ("size", -1, "spacecraftSpriteSize"),  # [-]
])
def test_invalid_native_sprite_style(field, value, error, tmp_path):
    """Catch out-of-range values supplied directly through the native payload.

    :param field: Payload field to exercise.
    :param value: Invalid value supplied by the publisher.
    :param error: Expected error text.
    :param tmp_path: Private recording directory.
    """
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "bad-style.bin")
    viz.settings.defaultSpacecraftSprite = vizSupport.setSprite("SQUARE", edgeColor="red")
    setattr(viz.settings.spriteStyle, field, value)
    viz.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match=error):
        viz.UpdateState(0)
        viz.UpdateState(macros.sec2nano(1.0))


@pytest.mark.parametrize("limit, quality, glow", [
    (None, None, None), (-1, -1, -1.0),
    (0, None, None), (1, None, None), (4, None, None), (10, None, None), (16, None, None), (32, None, None),
    (None, 0, None), (None, 1, None), (None, 2, None), (None, 3, None),
    (None, None, 0.0), (None, None, 0.5), (None, None, 1.0), (None, None, 1.5), (None, None, 2.0),
    (0, 3, None), (None, 0, 1.5), (4, None, 0.0),
    (0, 0, 0.0), (4, 3, 1.25),
])
def test_camera_settings(limit, quality, glow, tmp_path):
    """Check independent launch overrides in a binary recording, including explicit zeros.

    :param limit: Shadow limit to request, or ``None`` to use the Basilisk default.
    :param quality: Reflection quality to request, or ``None`` to use the Basilisk default.
    :param glow: Dimensionless planetshine multiplier, or ``None`` to use the Basilisk default.
    :param tmp_path: Temporary directory for the recording.
    """
    output_file = tmp_path / "camera-settings.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output_file)
    options = {
        "heliocentricShadowLimit": limit,
        "spacecraftReflectionQuality": quality,
        "planetshineMultiplier": glow,
    }
    for name, value in options.items():
        assert getattr(viz.settings, name) == -1
        if value is not None:
            setattr(viz.settings, name, value)

    start_time = 0  # [ns]
    step = macros.sec2nano(1.0)  # [ns]
    viz.Reset(start_time)
    viz.UpdateState(start_time)
    viz.UpdateState(start_time + step)
    viz.UpdateState(start_time + 2 * step)
    del viz  # Close the output stream before reading it.

    first, second = read_protobuf_messages(output_file)
    assert first.HasField("settings")
    for name, value in options.items():
        expected = value not in (None, -1)
        assert first.settings.HasField(name) == expected
        if expected:
            assert getattr(first.settings, name) == value
    assert not second.HasField("settings")


@pytest.mark.parametrize("point, visible", [("", 0), ("B", -1), ("C", 1)])
def test_center_of_mass_tracking(point, visible, tmp_path):
    """Record synchronized offsets, including a true zero and a missing sample.

    :param point: Initial tracking point.
    :param visible: Initial center of mass marker setting.
    :param tmp_path: Temporary recording directory.
    """
    output = tmp_path / "tracking.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output)
    assert viz.settings.mainCameraTrackingPoint == ""
    assert viz.settings.showCenterOfMass == 0
    viz.settings.mainCameraTrackingPoint = point
    viz.settings.showCenterOfMass = visible
    state = messaging.SCStatesMsg()
    mass = messaging.SCMassPropsMsg()
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "Hub"
    craft.scStateInMsg.subscribeTo(state)
    craft.scMassInMsg.subscribeTo(mass)
    viz.scData.push_back(craft)
    child = vizInterface.VizSpacecraftData()
    child.spacecraftName = "Link"
    child.parentSpacecraftName = "Hub"
    child.scStateInMsg.subscribeTo(state)
    viz.scData.push_back(child)
    viz.Reset(0)
    pose = messaging.SCStatesMsgPayload()
    pose.r_BN_N = [1.5e11, 2.0, 3.0]  # [m]
    pose.v_BN_N = [1.0, -5.0, 8.0]  # [m/s]
    props = messaging.SCMassPropsMsgPayload()
    for index in range(1, 6):
        now = macros.sec2nano(index)  # [ns]
        pose.v_CN_N = pose.v_BN_N if index == 3 else [3.0, -4.0, 5.0]  # [m/s]
        state.write(pose, now)
        if index in (2, 3, 5):
            props.c_B = [0.0, 0.0, 0.0] if index == 2 else [0.125, -0.25, 1.0]  # [m]
            mass.write(props, now)
        viz.UpdateState(now)
    del viz

    frames = read_protobuf_messages(output)
    assert len(frames) == 5
    assert frames[0].settings.mainCameraTrackingPoint == point
    assert frames[0].settings.showCenterOfMass == visible
    assert not frames[1].HasField("settings")
    assert [msg.spacecraft[0].HasField("centerOfMass_B") for msg in frames] == [False, True, True, False, True]
    assert not any(msg.spacecraft[1].HasField("centerOfMass_B") for msg in frames)
    assert not any(msg.spacecraft[1].centerOfMassVelocity for msg in frames)
    # At index 1 the centers coincide, but their velocities differ.
    assert [list(msg.spacecraft[0].centerOfMassVelocity) for msg in frames] == [
        [], list(pose.v_CN_N), [], [], list(pose.v_CN_N)
    ]
    for index in (1, 2, 4):
        sample = frames[index].spacecraft[0]
        assert list(sample.position) == list(pose.r_BN_N)
        assert list(sample.velocity) == list(pose.v_BN_N)
        c = sample.centerOfMass_B
        assert [c.x, c.y, c.z] == ([0.0] * 3 if index == 1 else list(props.c_B))


@pytest.mark.parametrize("invalid_velocity", [False, True])
def test_invalid_center_of_mass(tmp_path, invalid_velocity):
    """Stop before a nonfinite mass offset can reach the camera.

    :param tmp_path: Temporary recording directory.
    :param invalid_velocity: Test the velocity instead of the offset.
    """
    pose = messaging.SCStatesMsgPayload()
    payload = messaging.SCMassPropsMsgPayload()
    if invalid_velocity:
        pose.v_CN_N = [0.0, 0.0, float("inf")]  # [m/s]
    else:
        payload.c_B = [0.0, float("nan"), 0.0]  # [m]
    state = messaging.SCStatesMsg().write(pose)
    mass = messaging.SCMassPropsMsg().write(payload)
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(tmp_path / "invalid-offset.bin")
    craft = vizInterface.VizSpacecraftData()
    craft.spacecraftName = "Hub"
    craft.scStateInMsg.subscribeTo(state)
    craft.scMassInMsg.subscribeTo(mass)
    viz.scData.push_back(craft)
    viz.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="Nonfinite center of mass.*for Hub"):
        viz.UpdateState(macros.sec2nano(1.0))  # [ns]


@pytest.mark.parametrize("name, value", [("mainCameraTrackingPoint", "Earth"), ("showCenterOfMass", 2)])
def test_invalid_tracking_setting(name, value):
    """Reject unsupported tracking points and invalid visibility flags.

    :param name: Setting to check.
    :param value: Invalid setting value.
    """
    viz = vizInterface.VizInterface()
    setattr(viz.settings, name, value)
    with pytest.raises(bskLogging.BasiliskError, match=name):
        viz.Reset(0)


@pytest.mark.parametrize("name, value", [
    ("spacecraftSpriteSize", 0), ("spacecraftSpriteSize", 21), ("spacecraftSpriteSize", -2),
    ("heliocentricShadowLimit", -2), ("heliocentricShadowLimit", 3), ("heliocentricShadowLimit", 33),
    ("spacecraftReflectionQuality", -2), ("spacecraftReflectionQuality", 4),
    ("planetshineMultiplier", -2), ("planetshineMultiplier", -0.5), ("planetshineMultiplier", 2.5),
    ("planetshineMultiplier", float("nan")), ("planetshineMultiplier", float("inf")),
    ("planetshineMultiplier", float("-inf")),
])
def test_invalid_camera_setting(name, value, tmp_path):
    """Reject invalid camera options both at reset and when writing updated settings.

    :param name: Camera setting to validate.
    :param value: Unsupported value.
    :param tmp_path: Temporary directory for the recording.
    """
    output_file = tmp_path / "invalid-setting.bin"
    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(output_file)
    start_time = 0  # [ns]
    setattr(viz.settings, name, value)
    with pytest.raises(bskLogging.BasiliskError, match=f"Invalid {name} "):
        viz.Reset(start_time)
    assert not output_file.exists()

    setattr(viz.settings, name, -1)
    viz.Reset(start_time)
    viz.UpdateState(start_time)
    setattr(viz.settings, name, value)
    first_write = macros.sec2nano(1.0)  # [ns]
    with pytest.raises(bskLogging.BasiliskError, match=f"Invalid {name} "):
        viz.UpdateState(first_write)
    del viz
    assert not output_file.exists()


def test_vizInterface_closes_output_files(tmp_path):
    """Verify that output files are released on reset and module destruction.

    Windows does not permit removing a file while the writing process still
    holds it open, so these removals also exercise the stream lifetime.

    :param tmp_path: Temporary directory for the generated protobuf files.
    """
    first_output = tmp_path / "first.bin"
    second_output = tmp_path / "second.bin"
    reset_time = 0  # [ns]
    first_frame = macros.sec2nano(1.0)  # [ns]
    previous = b"previous recording"
    first_output.write_bytes(previous)

    viz = vizInterface.VizInterface()
    viz.saveFile = True
    viz.protoFilename = str(first_output)
    viz.Reset(reset_time)
    assert first_output.read_bytes() == previous
    viz.UpdateState(first_frame)
    assert read_protobuf_messages(first_output)[0].HasField("settings")

    viz.protoFilename = str(second_output)
    viz.Reset(reset_time)
    first_output.unlink()
    assert not second_output.exists()
    viz.UpdateState(first_frame)

    del viz
    second_output.unlink()


@pytest.mark.flaky(reruns=3, reruns_delay=0)
def test_vizInterface_broadcast_without_subscriber():
    r"""Verify that broadcast-only execution remains memory-bounded without a Vizard subscriber.

    This exercises the publisher serialization path and the no-save-file return
    path over multiple frames. RSS is sampled after an initial warm-up so one-time
    Python, protobuf, and ZeroMQ allocations are excluded from the measured growth.
    A subscriber is intentionally absent because a ZeroMQ publisher must be able
    to operate without one.
    """
    taskRate = macros.sec2nano(0.01)  # [ns]
    warmupFrames = 200
    measuredFrames = 2000
    totalFrames = warmupFrames + measuredFrames
    warmupTime = warmupFrames * taskRate  # [ns]
    simulationTime = totalFrames * taskRate  # [ns]
    # Comparable macOS soak runs grew about 0.5 MiB with the fix and more than
    # 4.5 MiB with the original leak; this limit allows for allocator noise.
    maxAllowedGrowth = 3.0  # [MiB]

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProcess = unitTestSim.CreateNewProcess("broadcastProcess")
    testProcess.addTask(unitTestSim.CreateNewTask("broadcastTask", taskRate))

    spacecraftModel = spacecraft.Spacecraft()
    spacecraftModel.ModelTag = "broadcastSat"
    unitTestSim.AddModelToTask("broadcastTask", spacecraftModel)

    viz = vizSupport.enableUnityVisualization(
        unitTestSim,
        "broadcastTask",
        spacecraftModel,
        saveFile=None,
        liveStream=False,
        broadcastStream=True,
    )

    viz.pubComAddress = "127.0.0.1"
    viz.pubPortNumber = "*"

    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(warmupTime)
    unitTestSim.ExecuteSimulation()

    process = psutil.Process(os.getpid())
    gc.collect()
    initialMemory = process.memory_info().rss / 1024**2  # [MiB]

    unitTestSim.ConfigureStopTime(simulationTime)
    unitTestSim.ExecuteSimulation()

    gc.collect()
    finalMemory = process.memory_info().rss / 1024**2  # [MiB]
    memoryGrowth = finalMemory - initialMemory  # [MiB]

    assert viz.FrameNumber == totalFrames
    assert memoryGrowth < maxAllowedGrowth, (
        f"Broadcast-only RSS grew by {memoryGrowth:.2f} MiB over {measuredFrames} frames; "
        f"expected less than {maxAllowedGrowth:.2f} MiB."
    )


def vizInterfaceTest(show_plots, accuracy, output_file):
    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty list to store test log messages

    # Create simulation variable names
    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)

    # Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    #
    # Create the simulation process
    #
    testProcessRate = macros.sec2nano(1)
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    frames = 10
    simulationTime = macros.sec2nano(frames)

    #
    # Set up the simulation tasks/objects
    #

    # Create the spacecraft object
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "testSat"
    # Add spacecraft object to the simulation process
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    # Setup Gravity Body
    gravFactory = simIncludeGravBody.gravBodyFactory()
    planet = gravFactory.createEarth()
    planet.isCentralBody = True
    mu = planet.mu
    # Attach gravity model to spacecraft
    gravFactory.addBodiesTo(scObject)

    #
    # Set up orbit
    #
    oe = orbitalMotion.ClassicElements()
    rGEO = 42000. * 1000  # meters
    oe.a = rGEO
    oe.e = 0.00001
    oe.i = 0.0 * macros.D2R
    oe.Omega = 0 * macros.D2R
    oe.omega = 0 * macros.D2R
    oe.f = 0 * macros.D2R
    rN, vN = orbitalMotion.elem2rv(mu, oe)
    oe = orbitalMotion.rv2elem(mu, rN, vN)

    #
    # Initialize Spacecraft States with the initialization variables
    #
    scObject.hub.r_CN_NInit = rN                   # m   - r_BN_N
    scObject.hub.v_CN_NInit = vN                   # m/s - v_BN_N
    scObject.hub.omega_BN_BInit = (0.1, 0.2, 0.3)  # rad/s - sigma_BN

    # Create spacecraft data container
    scData = vizInterface.VizSpacecraftData()
    scData.spacecraftName = scObject.ModelTag
    scData.scStateInMsg.subscribeTo(scObject.scStateOutMsg)

    samplingTime = simHelpers.samplingTime(simulationTime, testProcessRate, 100)

    # Create data recorders
    scState_dataRec = scObject.scStateOutMsg.recorder(samplingTime)
    unitTestSim.AddModelToTask(unitTaskName, scState_dataRec)

    viz = vizSupport.enableUnityVisualization(unitTestSim, unitTaskName, scObject
                                              , saveFile=str(output_file))

    viz.settings.orbitLinesOn = 1
    viz.settings.spacecraftCSon = 1
    viz.settings.keyboardLiveInput = "abcd"

    #
    #   Initialize/execute simulation
    #
    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(simulationTime)
    unitTestSim.ExecuteSimulation()

    # Read in binary save file, parse message list
    msgList = read_protobuf_messages(output_file)

    # Assert file size
    assert len(msgList) == frames, "File is missing messages"

    # Check spacecraft states (pos, vel, rot)
    checkSpacecraftStates(msgList, scState_dataRec, accuracy)

    # Check celestial bodies
    checkCelestialBodies(msgList)

    # Check settings
    checkSettings(msgList, testProcessRate)

    # Each test method requires a single assert method to be called
    # This check below just makes sure no subtest failures were found
    return [testFailCount, ''.join(testMessages)]


# Parses varint from file
def read_varint(file):
    """Reads a varint from the file."""
    varint_buffer = []
    while True:
        byte = file.read(1)
        if not byte:
            raise EOFError("Unexpected end of file while reading varint.")
        varint_buffer.append(byte)
        # If the highest bit is 0, this is the last byte of the varint.
        if ord(byte) < 0x80:
            break
    # Convert the list of bytes into a bytes object.
    varint_bytes = b"".join(varint_buffer)
    # Decode the varint from the bytes object.
    message_size, _ = decoder._DecodeVarint32(varint_bytes, 0)
    return message_size


# Parses protobuffer messages from binary file
def read_protobuf_messages(fname):
    messages = []
    with open(fname, 'rb') as f:
        while True:
            try:
                # Read the varint that indicates the message size.
                message_size = read_varint(f)

                # Now read the serialized message based on the decoded size.
                serialized_message = f.read(message_size)
                if len(serialized_message) != message_size:
                    raise EOFError("File ended unexpectedly while reading a message.")

                # Parse the message into a Protobuf object.
                message = vizMessage_pb2.VizMessage()
                message.ParseFromString(serialized_message)

                # Append the parsed message to the list.
                messages.append(message)

            except EOFError:
                # Break the loop if we reach the end of the file.
                break

    return messages


# Checks spacecraft states between data recorder and saved binary
def checkSpacecraftStates(msgList, scState_dataRec, accuracy):

    r_BN_N = scState_dataRec.r_BN_N
    v_BN_N = scState_dataRec.v_BN_N
    sigma_BN = scState_dataRec.sigma_BN

    n = len(msgList)

    for i in range(n):
        msg_i = msgList[i]
        # Num spacecraft check
        assert len(msg_i.spacecraft) == 1, "Number of spacecraft mismatch"
        # The standard spacecraft publishes a valid zero offset through vizSupport.
        assert msg_i.spacecraft[0].HasField("centerOfMass_B")
        assert not msg_i.spacecraft[0].centerOfMassVelocity
        offset = msg_i.spacecraft[0].centerOfMass_B
        assert (offset.x, offset.y, offset.z) == (0.0, 0.0, 0.0)
        # Position check
        protoPos = msg_i.spacecraft[0].position
        recPos = r_BN_N[i+1][0:3]
        assert np.isclose(protoPos, recPos, 0, accuracy).all(), "Position mismatch"
        # Velocity check
        protoVel = msg_i.spacecraft[0].velocity
        recVel = v_BN_N[i+1][0:3]
        assert np.isclose(protoVel, recVel, 0, accuracy).all(), "Velocity mismatch"
        # Rotation check
        protoRot = msg_i.spacecraft[0].rotation
        recRot = sigma_BN[i+1][0:3]
        assert np.isclose(protoRot, recRot, 0, accuracy).all(), "Rotation mismatch"


# Checks number of celestial bodies and central body pos/vel
def checkCelestialBodies(msgList):
    n = len(msgList)
    for i in range(n):
        msg_i = msgList[i]
        # Number of celestial bodies check
        assert len(msg_i.celestialBodies) == 1, "Celestial bodies mismatch"
        assert (msg_i.celestialBodies[0].mu > 0) == (i == 0)
        assert (msg_i.celestialBodies[0].radiusEq > 0) == (i == 0)
        # Central body checks
        assert msg_i.celestialBodies[0].position == [0.0, 0.0, 0.0], "Celestial body position mismatch"
        assert msg_i.celestialBodies[0].velocity == [0.0, 0.0, 0.0], "Celestial body velocity mismatch"


# Checks for settings message at first timestep, validates contents
def checkSettings(msgList, testProcessRate):
    n = len(msgList)
    for i in range(n):
        msg_i = msgList[i]

        assert msg_i.currentTime.frameNumber == i+1, "Frame number is incorrect"
        assert msg_i.currentTime.simTimeElapsed == testProcessRate*(i+1), "Sim time elapsed is incorrect"

        if i == 0:
            # Check for settings
            assert msg_i.HasField("settings"), "Should have settings message at first timestep"
            assert msg_i.HasField("epoch"), "Should have epoch message at first timestep"
            # Validate specific settings
            assert msg_i.settings.orbitLinesOn == 1, "Orbit lines not on"
            assert msg_i.settings.spacecraftCSon == 1, "Spacecraft CS not on"
            assert msg_i.settings.keyboardLiveInput == "abcd", "Incorrect key listeners"
        else:
            # Check for absence of settings
            assert not msg_i.HasField("settings"), "Should only have settings message at first timestep"


#
# Run this unit test as a stand-alone Python script
#
if __name__ == "__main__":
    if not vizInterfaceEnabled:
        raise RuntimeError("Requires Basilisk built with --vizInterface True")
    with tempfile.TemporaryDirectory() as temporary_directory:
        output_file = os.path.join(temporary_directory, "testVizInterface_UnityViz.bin")
        [testResults, testMessage] = vizInterfaceTest(
            False,  # show_plots
            1e-8,   # [-] accuracy
            output_file,
        )
        assert testResults < 1, testMessage
