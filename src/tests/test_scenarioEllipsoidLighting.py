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

"""Exercise the ellipsoid lighting example."""

import gc
import sys
from pathlib import Path

import pytest

from Basilisk import hasBuildFeature

sys.path.append(str(Path(__file__).resolve().parents[2] / "examples"))
import scenarioEllipsoidLighting as demo


@pytest.mark.scenarioTest
def test_scenarioEllipsoidLighting(tmp_path, monkeypatch):
    """Check the four lighting and grid combinations over the complete color cycle.

    :param tmp_path: Private destination for the recorded simulation.
    :param monkeypatch: Enable recording without changing the example's default.
    """
    output = tmp_path / "ellipsoids.bin"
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
    colors = ([20, 200, 120, 89], [255, 174, 25, 89], [213, 0, 50, 89])
    slots = set()
    while pos < len(data):
        size, pos = _DecodeVarint(data, pos)
        frame = vizMessage_pb2.VizMessage.FromString(data[pos:pos + size])
        pos += size
        slot = int(frame.currentTime.simTimeElapsed // 1e12)  # 1000 s in ns
        slots.add(slot)
        assert frame.liveSettings.playbackInRealTime == 0 and frame.liveSettings.playbackMultiplier == 0
        assert len(frame.spacecraft) == 4
        for i, vehicle in enumerate(frame.spacecraft):
            assert len(vehicle.ellipsoids) == 1
            shape = vehicle.ellipsoids[0]
            assert shape.isOn == 1
            assert shape.unlit == (i in (1, 3))
            assert shape.showGridLines == (1 if i >= 2 else -1)
            assert list(shape.color) == colors[slot % 3]
    assert slots == set(range(6))
