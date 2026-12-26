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

"""Check the mixed-fleet orbit and ground-track recording."""

import gc
import sys
from pathlib import Path

import pytest

from Basilisk import hasBuildFeature

sys.path.append(str(Path(__file__).resolve().parents[2] / "examples"))
import scenarioOrbitLineVisibility as demo


@pytest.mark.scenarioTest
def test_scenarioOrbitLineVisibility(tmp_path, monkeypatch):
    """Verify the doubled imager size, line handoff and 100 persistent RSO sprites.

    :param tmp_path: Temporary recording directory.
    :param monkeypatch: Enable recording without modifying the example.
    """
    output = tmp_path / "lines.bin"
    if hasBuildFeature("vizInterface"):
        enable = demo.vizSupport.enableUnityVisualization

        def record(*args, **kwargs):
            """Write the recording to the test directory."""
            return enable(*args, saveFile=str(output), **kwargs)

        monkeypatch.setattr(demo.vizSupport, "enableUnityVisualization", record)

    demo.run()
    if not hasBuildFeature("vizInterface"):
        return

    from Basilisk.utilities.vizProtobuffer import vizMessage_pb2
    from google.protobuf.internal.decoder import _DecodeVarint

    gc.collect()
    data = output.read_bytes()
    offset = 0
    times = set()
    # Vizard's default Earth camera direction expressed in the simulation's inertial axes.
    earth_to_camera = (-350, 350, -5)  # [-] Unnormalized direction
    while offset < len(data):
        size, offset = _DecodeVarint(data, offset)
        frame = vizMessage_pb2.VizMessage.FromString(data[offset:offset + size])
        offset += size
        if not times:
            settings = frame.settings
            assert settings.showSpacecraftAsSprites == -1
            assert settings.spacecraftSizeMultiplier == 10.0  # [-] Twice the factory scale
            assert settings.defaultSpacecraftSprite.startswith("CIRCLE ")
            assert settings.defaultSpriteStyle.size == 1
            assert settings.orbitLinesOn == settings.trueTrajectoryLinesOn == -1
            assert settings.showOsculatingGroundTrackLines == settings.showTruePathGroundTrackLines == -1
        now = frame.currentTime.simTimeElapsed / 1e9  # [s]
        times.add(now)
        orbit_index = 0 if now <= 900 else 1  # [s] Switch after the first interval.
        assert len(frame.spacecraft) == 102
        for index, craft in enumerate(frame.spacecraft):
            assert craft.alwaysShowAsSprite == (index >= 2)
            if index < 2:
                expected = 1 if index == orbit_index else -1
                assert craft.spacecraftName == f"Imager {index + 1}"
                # Both imagers should stay on the camera-facing side through the handoff.
                assert sum(r * d for r, d in zip(craft.position, earth_to_camera)) > 0
            else:
                expected = 0
            assert craft.showOsculatingOrbitLine == craft.showOsculatingGroundTrack == expected
            assert craft.showTrueTrajectoryLine == craft.showTrueTrajectoryGroundTrack == -expected
    assert {900, 910, 1800} <= times  # [s]
