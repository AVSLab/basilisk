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

"""Exercise the spacecraft sprite observation example."""

import gc
import sys
from pathlib import Path

import pytest

from Basilisk import hasBuildFeature

sys.path.append(str(Path(__file__).resolve().parents[2] / "examples"))
import scenarioSpriteObservation as demo


@pytest.mark.scenarioTest
def test_scenarioSpriteObservation(tmp_path, monkeypatch):
    """Verify scheduled observations and the resulting sparse Vizard stream.

    :param tmp_path: Private destination for the test recording.
    :param monkeypatch: Enable recording without changing the example's default.
    """
    output = tmp_path / "observation.bin"
    if hasBuildFeature("vizInterface"):
        enable = demo.vizSupport.enableUnityVisualization

        def record(*args, **kwargs):
            """Always direct the example recording to the test directory."""
            kwargs["saveFile"] = str(output)
            return enable(*args, **kwargs)

        monkeypatch.setattr(demo.vizSupport, "enableUnityVisualization", record)

    assert demo.run() == [75, 0, 15, 30, 45, 60]  # [s]
    if not hasBuildFeature("vizInterface"):
        return

    from Basilisk.utilities.vizProtobuffer import vizMessage_pb2
    from google.protobuf.internal.decoder import _DecodeVarint

    gc.collect()
    data = output.read_bytes()
    frames = []
    pos = 0
    while pos < len(data):
        size, pos = _DecodeVarint(data, pos)
        frames.append(vizMessage_pb2.VizMessage.FromString(data[pos:pos + size]))
        pos += size

    assert frames[0].settings.spacecraftSpriteSize == 6  # [-]
    # The demo must leave playback mode and speed under the user's control.
    assert all(frame.liveSettings.playbackInRealTime == 0 and frame.liveSettings.playbackMultiplier == 0
               for frame in frames)
    first = frames[0].spacecraft
    assert len(first) == 7
    assert first[0].spacecraftSprite == "SQUARE 255 255 255 255"
    assert first[0].spriteStyle.edgeWidth == 2.0  # [px]
    assert all(sc.spriteStyle.size == 0 for sc in first[1:])
    changes = [(frame.currentTime.simTimeElapsed, frame.spacecraft[0].spriteStyle)
               for frame in frames if frame.spacecraft[0].HasField("spriteStyle")]
    assert [style.size for _, style in changes] == [10, 20] * 6  # [-]
    interval = 15_000_000_000  # [ns]
    for slot, (time, style) in enumerate(changes):
        if slot:
            assert time == slot * interval
        assert style.fillColor == first[0].spriteStyle.fillColor
        assert style.edgeColor == first[0].spriteStyle.edgeColor
    assert first[6].spriteStyle.edgeBlinkHz == 1.75  # [Hz]
    assert all(not sc.HasField("spriteStyle") for sc in frames[1].spacecraft)
    updates = {frame.currentTime.simTimeElapsed: frame.spacecraft for frame in frames}
    observed = updates[15_000_000_000][6].spriteStyle  # [ns]
    assert observed.edgeBlinkHz == 0.0  # [Hz]
    assert observed.edgeColor == bytes([0, 255, 127, 255])
    promoted = updates[90_000_000_000][2].spriteStyle  # [ns]
    assert promoted.fillColor == first[1].spriteStyle.fillColor
    assert promoted.fillColor != first[2].spriteStyle.fillColor
