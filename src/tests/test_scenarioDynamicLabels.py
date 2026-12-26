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

"""Exercise the dynamic label example."""

import gc
import sys
from pathlib import Path

import pytest

from Basilisk import hasBuildFeature

sys.path.append(str(Path(__file__).resolve().parents[2] / "examples"))
import scenarioDynamicLabels as demo


@pytest.mark.scenarioTest
def test_scenarioDynamicLabels(tmp_path, monkeypatch):
    """Check the example labels before, during and after the warning.

    :param tmp_path: Private destination for the recorded simulation.
    :param monkeypatch: Enable recording without changing the example's default.
    """
    output = tmp_path / "labels.bin"
    if hasBuildFeature("vizInterface"):
        enable = demo.vizSupport.enableUnityVisualization

        def record(*args, **kwargs):
            """Direct the recording to the test directory."""
            kwargs["saveFile"] = str(output)
            return enable(*args, **kwargs)

        monkeypatch.setattr(demo.vizSupport, "enableUnityVisualization", record)

    demo.run()
    if not hasBuildFeature("vizInterface"):
        return

    from Basilisk.utilities.vizProtobuffer import vizMessage_pb2
    from google.protobuf.internal.decoder import _DecodeVarint

    gc.collect()
    data = output.read_bytes()
    pos = 0
    samples = set()
    while pos < len(data):
        size, pos = _DecodeVarint(data, pos)
        frame = vizMessage_pb2.VizMessage.FromString(data[pos:pos + size])
        pos += size
        now = int(frame.currentTime.simTimeElapsed // 1e9)  # [s]
        samples.add(now)
        battery, wheel = frame.spacecraft[1], frame.spacecraft[3]
        assert battery.statusText == f"Battery {77 - now // 9}%" and battery.showLabel == 1
        fault = 30 <= now < 60  # [s]
        assert wheel.spacecraftName == "SDA_4" and wheel.showLabel == int(fault)
        assert wheel.statusText == ("RW friction" if fault else "")
        assert wheel.genericSensors[0].label == ("Camera suspended" if fault else "Camera ready")
        if len(samples) == 1:
            assert len(frame.locations) == 6000
            assert [site.stationName for site in frame.locations if site.showLabel] == ["Site 17"]
        elif now in (30, 60):  # [s]
            assert len(frame.locations) == 1
            site = frame.locations[0]
            assert site.HasField("label") and site.label == ("Site 17 · Tracking" if fault else "")
            assert site.showLabel == 1
        else:
            assert not frame.locations
    assert {1, 29, 30, 59, 60, 90} <= samples
