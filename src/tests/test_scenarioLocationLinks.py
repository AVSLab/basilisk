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

"""Exercise the station link example."""

import gc
import sys
from pathlib import Path

import pytest

from Basilisk import hasBuildFeature

sys.path.append(str(Path(__file__).resolve().parents[2] / "examples"))
import scenarioLocationLinks as demo


@pytest.mark.scenarioTest
def test_scenarioLocationLinks(tmp_path, monkeypatch):
    """Check the example schedule, including both idle transitions.

    :param tmp_path: Private destination for the recorded simulation.
    :param monkeypatch: Enable recording without changing the example's default.
    """
    output = tmp_path / "links.bin"
    if hasBuildFeature("vizInterface"):
        monkeypatch.setattr(demo.vizSupport, "locationDict", {})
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
    slots = set()
    while pos < len(data):
        size, pos = _DecodeVarint(data, pos)
        frame = vizMessage_pb2.VizMessage.FromString(data[pos:pos + size])
        pos += size
        slot = int(frame.currentTime.simTimeElapsed // 20e9)  # 20 s in ns
        slots.add(slot)
        assert [sc.showLocationCommLines for sc in frame.spacecraft] == [1, 2, -1, 0]
        assert frame.liveSettings.playbackInRealTime == 0 and frame.liveSettings.playbackMultiplier == 0
        expected = []
        if slot % 5 in (1, 2):
            expected.append(("Relay", "North", 1))
        if slot % 5 in (2, 3):
            expected.append(("Survey", "South", slot % 5))
        assert [(sc.spacecraftName, link.stationName, link.state)
                for sc in frame.spacecraft for link in sc.locationLinks] == expected
    assert slots == set(range(10))
