# ISC License
#
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

"""Validate nearby-satellite imaging, with an optional short Vizard render test."""

import csv
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import psutil
import pytest
from PIL import Image

from Basilisk import hasBuildFeature
from Basilisk.architecture import messaging
from Basilisk.utilities import macros, simHelpers

camera_enabled = hasBuildFeature("vizInterface") and hasBuildFeature("opNav")
pytestmark = pytest.mark.skipif(not camera_enabled, reason="Requires vizInterface and opNav")
if camera_enabled:
    from Basilisk.simulation import camera

    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "examples"))
    import scenarioCameraDemo as demo


@pytest.fixture
def vizard_executable():
    """Locate Vizard using an override or the existing OpNav scenario configuration."""
    from OpNavScenarios import BSK_OpNav

    executable = Path(os.environ.get("VIZARD_PATH", BSK_OpNav.appPath)).expanduser().resolve()
    if executable.suffix.lower() == ".app":
        executable = executable / "Contents" / "MacOS" / "Vizard"
    if not executable.is_file() or not os.access(executable, os.X_OK):
        pytest.skip(f"Vizard executable not available: {executable}. Set VIZARD_PATH to select an installation.")
    return executable


@pytest.fixture
def port():
    """Select a local TCP port for this test's DirectComm connection."""
    with socket.socket() as available_port:
        available_port.bind(("127.0.0.1", 0))
        return available_port.getsockname()[1]


def _kill_descendants(pid):
    """Stop renderer descendants of a demo that exceeded its test deadline."""
    for child in psutil.Process(pid).children(recursive=True):
        try:
            child.kill()
        except psutil.NoSuchProcess:
            pass


@pytest.mark.scenarioTest
@pytest.mark.ciSkip
def test_scenarioCameraDemo(tmp_path, vizard_executable, port):
    """Render a short satellite image stream through the complete camera demo.

    Validation Test Description
    ---------------------------
    Use the public launcher to capture four 64 x 64 frames at 4.1 s intervals. Check synchronized
    clean, degraded, and single-channel monochrome PNGs, capture intervals,
    visible scene content, and a measurable sensor-processing effect.

    Test Parameter Discussion
    -------------------------
    The Vizard fixture skips unavailable installations. ``ciSkip`` excludes
    this two-way renderer interaction from normal CI. Native modules must be
    enabled in the Basilisk build. A separate wall-clock deadline bounds the entire capture.
    """
    output_dir = tmp_path / "frames"
    demo_log = tmp_path / "demo.log"
    duration_s = 16.4  # [s]
    interval_s = 4.1  # [s] Truncating to integer nanoseconds would miss the camera ticks.
    timeout_s = 45.0  # [s]
    resolution = 64
    environment = os.environ.copy()
    environment["MPLBACKEND"] = "Agg"
    command = [sys.executable, "-u", str(Path(demo.__file__).resolve()), "--mode", "headless", "--no-show",
               "--port", str(port), "--duration", str(duration_s), "--frame-interval", str(interval_s),
               "--resolution", str(resolution), "--output-dir", str(output_dir), "--vizard", str(vizard_executable)]
    with demo_log.open("wb") as log, subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                                      env=environment) as bsk:
        try:
            assert bsk.wait(timeout=timeout_s) == 0, demo_log.read_text(errors="replace")
        finally:
            if bsk.poll() is None:
                _kill_descendants(bsk.pid)
                bsk.kill()

    with (output_dir / "frames.csv").open(newline="", encoding="utf-8") as metadata:
        frames = list(csv.DictReader(metadata))
    expected_count = round(duration_s/interval_s)
    assert len(frames) == expected_count
    np.testing.assert_allclose([float(frame["time_s"]) for frame in frames],
                               np.arange(1, expected_count + 1)*interval_s)
    assert all(int(frame["camera_id"]) == 1 for frame in frames)
    names = [f"frame_{index:06d}.png" for index in range(1, expected_count + 1)]
    images = {}
    for stream in ("clean", "degraded", "monochrome"):
        files = sorted((output_dir / stream).glob("*.png"))
        assert [path.name for path in files] == names
        images[stream] = []
        for path in files:
            with Image.open(path) as image:
                assert image.size == (resolution, resolution)
                assert image.mode == ("L" if stream == "monochrome" else "RGB")
                images[stream].append(np.array(image))

    # Ignore black startup frames when checking for a changing visible scene.
    visible = [i for i, clean in enumerate(images["clean"]) if np.count_nonzero(clean.max(axis=2) > 25) > 10]
    assert len({images["clean"][i].tobytes() for i in visible}) >= 2, "Expected two distinct visible Vizard frames"
    last = visible[-1]
    assert not np.array_equal(images["clean"][last], images["degraded"][last])
    assert np.ptp(images["monochrome"][last]) > 25
    assert (output_dir / "comparison.png").is_file()


@pytest.fixture
def fixed_scene(tmp_path, monkeypatch):
    """Schedule a native camera image source in place of the external renderer."""
    pixels = np.full((64, 64, 3), 128, dtype=np.uint8)
    pixels[24:40, 24:40] = 255
    source_path = tmp_path / "scene.png"
    Image.fromarray(pixels).save(source_path)
    source = camera.Camera()
    source.filename = str(source_path)
    camera_messages = []

    def configure_source(msg):
        source.cameraID = msg.read().cameraID
        camera_messages.append(msg)

    viz = SimpleNamespace(settings=SimpleNamespace(), opnavImageOutMsgs=[source.imageOutMsg],
                          addCamMsgToModule=configure_source, closeConnection=lambda: None,
                          setCommunicationDeadline=Mock(), waitForConnection=lambda ms: time.sleep(ms / 1000))

    def use_fixed_scene(sim, task_name, *_args, **_kwargs):
        """Replace the external renderer with a scheduled BSK image source."""
        sim.AddModelToTask(task_name, source)
        return viz

    monkeypatch.setattr(demo.vizSupport, "enableUnityVisualization", use_fixed_scene)
    return SimpleNamespace(pixels=pixels, source=source, camera_messages=camera_messages, viz=viz)


def test_failed_launch_can_retry(tmp_path, monkeypatch, fixed_scene):
    """Reap failed renderers and reuse the same output path for a successful capture."""
    output = tmp_path / "capture"
    options = dict(mode="headless", duration=0.4, resolution=64, output_dir=output,  # duration [s]
                   flowchart=output / "flow.dot", vizard_path=sys.executable)
    failures = [
        ("raise SystemExit(17)", 5.0, RuntimeError, "exited with status 17"),  # timeout [s]
        ("import time; time.sleep(60)", 0.05, TimeoutError, "did not complete the handshake"),  # timeout [s]
    ]
    for code, timeout, error, message in failures:
        with subprocess.Popen([sys.executable, "-c", code]) as child:
            monkeypatch.setattr(demo, "_launch_vizard", lambda *_args: child)
            try:
                with pytest.raises(error, match=message):
                    demo.run(False, startup_timeout=timeout, **options)
                assert child.poll() is not None
            finally:
                if child.poll() is None:
                    child.kill()
        assert not output.exists()

    deadline = fixed_scene.viz.setCommunicationDeadline
    deadline.reset_mock()
    timeout_ms = 1000  # [ms]
    renderer = Mock()
    renderer.poll.return_value = None

    def launch(*_args):
        deadline.assert_called_once_with(timeout_ms)
        return renderer

    fixed_scene.viz.waitForConnection = lambda _ms: True
    monkeypatch.setattr(demo, "_launch_vizard", launch)
    execute = demo.SimulationBaseClass.SimBaseClass.ExecuteSimulation
    deadlines_at_capture = []

    def capture(sim):
        deadlines_at_capture.append(deadline.call_count)
        deadline.assert_called_with(timeout_ms)
        return execute(sim)

    monkeypatch.setattr(demo.SimulationBaseClass.SimBaseClass, "ExecuteSimulation", capture)
    result = demo.run(False, startup_timeout=timeout_ms / 1000, **options)
    assert deadlines_at_capture == [1, 2]
    assert result["frame_times_s"] == pytest.approx([0.2, 0.4])  # [s]
    assert (output / "clean" / "frame_000001.png").is_file()
    assert (output / "flow.dot").is_file()


def test_flowchart_capture_paths(tmp_path):
    """Reject collisions before starting the renderer or creating capture files."""
    output = tmp_path / "capture.dot"
    for chart in (output / "comparison.png", output / "frames.csv",
                  output / "clean" / "frame_000001.png", output.with_suffix(".svg")):
        with pytest.raises(ValueError, match="Flowchart conflicts"):
            demo.run(False, mode="headless", output_dir=output, flowchart=chart,
                     vizard_path=tmp_path / "missing-vizard")
    assert not output.exists()


def test_missing_headless_frame(tmp_path, monkeypatch, fixed_scene):
    """Preserve surrounding frames and report the missing capture at its scheduled time."""
    source = fixed_scene.source
    filename = source.filename
    execute = demo.SimulationBaseClass.SimBaseClass.ExecuteSimulation
    missing_ns = macros.sec2nano(0.4)  # [ns]

    def execute_with_gap(sim):
        source.filename = "" if sim.StopTime == missing_ns else filename
        return execute(sim)

    monkeypatch.setattr(demo.SimulationBaseClass.SimBaseClass, "ExecuteSimulation", execute_with_gap)
    output = tmp_path / "capture"
    with pytest.raises(RuntimeError, match=r"Incomplete headless capture\. Missing camera frames at 0\.4 s\.$"):
        demo.run(False, mode="headless", duration=0.6, resolution=64, output_dir=output)  # [s]
    with (output / "frames.csv").open(newline="", encoding="utf-8") as metadata:
        rows = list(csv.DictReader(metadata))
    assert [int(row["frame"]) for row in rows] == [1, 3]
    assert [float(row["time_s"]) for row in rows] == pytest.approx([0.2, 0.6])  # [s]
    for stream in ("clean", "degraded", "monochrome"):
        assert sorted(p.name for p in (output / stream).glob("*.png")) == ["frame_000001.png", "frame_000003.png"]


@pytest.mark.scenarioTest
def test_inspection_geometry():
    """Run the demo dynamics and keep a nearby satellite in the camera field of view.

    Validation Test Description
    ---------------------------
    Run two seconds without a renderer. Check the 40 m along-track formation
    relative to the camera's 2 m mounting offset while the servicer maintains
    camera pointing.

    Description of Variables Being Tested
    -------------------------------------
    Camera-to-target range remains within 1 mm of 38 m. The target center stays
    inside the camera field of view with a one-degree pointing-error bound.
    Native image processing is exercised separately using a known RGB image.
    """
    duration_s = 2.0  # [s]
    # The docs build runs this test with Graphviz installed and without Vizard.
    chart = (simHelpers.getScenarioFigureFileName("scenarioCameraDemoMessageConnectionsGraphviz", __file__)
             if shutil.which("dot") else None)
    result = demo.run(False, mode="offline", duration=duration_s, flowchart=chart)
    assert result["time_s"][-1] == pytest.approx(duration_s)
    expected_range_m = 38.0  # [m]
    range_tolerance_m = 1e-3  # [m]
    np.testing.assert_allclose(result["range_m"], expected_range_m, rtol=0, atol=range_tolerance_m)
    error_bound_deg = 1.0  # [deg]
    assert np.max(result["boresight_error_deg"]) < error_bound_deg
    assert np.max(result["boresight_error_deg"]) < np.rad2deg(result["field_of_view_rad"])/2
    assert result["frame_times_s"].size == 0
    assert result["clean"] is None and result["degraded"] is None and result["monochrome"] is None


def test_camera_image_pair(tmp_path):
    """Preserve RGB channels, timestamps, and owned pixels through native messages.

    Validation Test Description
    ---------------------------
    A native Camera reads a generated color image and publishes an encoded
    CameraImageMsg. A second native Camera consumes that message, matching the
    demo's filter path. Disabled filters must preserve every pixel and the frame identity.
    Advancing the producers must not invalidate already-decoded Python arrays.
    """
    pixels = np.zeros((64, 64, 3), dtype=np.uint8)
    pixels[:32, :32] = [220, 30, 10]
    pixels[:32, 32:] = [20, 210, 30]
    pixels[32:, :32] = [10, 40, 230]
    pixels[32:, 32:] = [180, 160, 140]
    source_path = tmp_path / "color_source.png"
    Image.fromarray(pixels).save(source_path)
    source = camera.Camera()
    source.filename = str(source_path)
    source.cameraID = 7
    filtered = camera.Camera()
    filtered.imageInMsg.subscribeTo(source.imageOutMsg)
    time_ns = macros.sec2nano(0.2)  # [ns]
    source.UpdateState(time_ns)
    filtered.UpdateState(time_ns)
    clean_payload = source.imageOutMsg.read()
    degraded_payload = filtered.imageOutMsg.read()
    pair = demo.image_pair(clean_payload, degraded_payload, -1)
    np.testing.assert_array_equal(pair[0], pixels)
    assert pair[1].shape == pixels.shape
    assert pair[0].dtype == pair[1].dtype == np.uint8
    assert clean_payload.timeTag == degraded_payload.timeTag == time_ns
    assert clean_payload.cameraID == degraded_payload.cameraID == 7
    np.testing.assert_array_equal(pair[1], pixels)
    assert demo.image_pair(clean_payload, degraded_payload, time_ns) is None

    # Overwrite the native producers' buffers with different pixels.
    Image.fromarray(255 - pixels).save(source_path)
    source.UpdateState(2*time_ns)
    filtered.UpdateState(2*time_ns)
    for image in pair:
        np.testing.assert_array_equal(image, pixels)


def test_missing_and_mismatched_frames():
    """Ignore missing frames and reject mixed camera IDs or timestamps before decoding."""
    clean = messaging.CameraImageMsgPayload()
    degraded = messaging.CameraImageMsgPayload()
    assert demo.decode_image(clean) is None
    assert demo.image_pair(clean, degraded, -1) is None
    clean.valid = degraded.valid = 1
    clean.timeTag = macros.sec2nano(0.2)  # [ns]
    degraded.timeTag = macros.sec2nano(0.4)  # [ns]
    with pytest.raises(RuntimeError, match="same frame"):
        demo.image_pair(clean, degraded, -1)
    degraded.timeTag = clean.timeTag
    degraded.cameraID = 2
    with pytest.raises(RuntimeError, match="same frame"):
        demo.image_pair(clean, degraded, -1)


def test_monochrome_luminance():
    """Check linear-light luminance at known primaries and neutral levels."""
    colors = np.array([[[0, 0, 0], [255, 255, 255], [255, 0, 0],
                        [0, 255, 0], [0, 0, 255], [128, 128, 128]]], dtype=np.uint8)
    clean, color, monochrome = demo.camera_views(colors, colors, soft_blur=0, bloom_strength=0)
    # Known Rec. 709 primary luminances encoded with the sRGB transfer function.
    np.testing.assert_array_equal(monochrome, [[0, 255, 127, 220, 76, 128]])
    np.testing.assert_array_equal(clean, colors)
    np.testing.assert_array_equal(color, colors)


def test_scene_highlight_bloom():
    """Spread a bright scene feature into its neighbors without blooming detector defects."""
    scene = np.zeros((65, 65, 3), dtype=np.uint8)
    scene[29:36, 29:36] = 255
    saved_scene = scene.copy()
    _, bloomed, monochrome = demo.camera_views(
        scene, scene, soft_blur=0, bloom_strength=2.0, bloom_radius=4.0, bloom_threshold=0.5,
    )
    assert bloomed[32, 39, 0] > 0  # A halo outside the bright feature
    assert bloomed[32, 39, 0] > bloomed[32, 45, 0]
    assert bloomed[0, 0, 0] == monochrome[0, 0] == 0
    assert bloomed[32, 32, 0] == 255  # Saturation must not wrap
    np.testing.assert_array_equal(scene, saved_scene)
    _, thresholded, _ = demo.camera_views(scene, scene, soft_blur=0, bloom_threshold=1.0)
    np.testing.assert_array_equal(thresholded, scene)

    dark_scene = np.zeros_like(scene)
    detector_frame = dark_scene.copy()
    detector_frame[32, 32] = 255
    _, detector_output, _ = demo.camera_views(dark_scene, detector_frame, soft_blur=0)
    np.testing.assert_array_equal(detector_output, detector_frame)


def test_soft_blur_preserves_channels():
    """Soften an edge without introducing other colors or a background-wide offset."""
    scene = np.zeros((65, 65, 3), dtype=np.uint8)
    scene[32, 32, 0] = 255
    _, softened, _ = demo.camera_views(scene, scene, soft_blur=2.0, bloom_strength=0)
    assert 0 < softened[32, 32, 0] < 255
    assert softened[32, 33, 0] > 0
    assert softened[32, 31, 0] == softened[32, 33, 0]
    assert np.count_nonzero(softened[:, :, 1:]) == 0
    assert softened[0, 0, 0] == 0


def test_live_effect_sliders(tmp_path, monkeypatch, fixed_scene):
    """Check displayed pixels and exported settings across slider changes and reset."""
    from matplotlib.backend_bases import MouseEvent

    pixels, camera_messages = fixed_scene.pixels, fixed_scene.camera_messages
    make_controls = demo._add_effect_sliders
    displayed = []
    noise = 10.0  # [-]
    optical_settings = {"soft_blur": 3.0, "bloom_strength": 1.5,
                        "bloom_radius": 8.0, "bloom_threshold": 0.4}  # Widths [pixel], gain and threshold [-]

    def add_controls(figure, settings):
        sliders, reset = make_controls(figure, settings)

        def between_frames(_interval):
            # The demo services GUI events here after updating the comparison panel.
            displayed.append(np.array(figure.axes[1].images[0].get_array()))
            if len(displayed) == 1:
                sliders["gaussian"].set_val(noise)
            elif len(displayed) == 2:
                sliders["gaussian"].set_val(0)
                for name, value in optical_settings.items():
                    sliders[name].set_val(value)
            elif len(displayed) == 3:
                x, y = reset.ax.transAxes.transform((0.5, 0.5))
                for name in ("button_press_event", "button_release_event"):
                    event = MouseEvent(name, figure.canvas, x, y, button=1)
                    figure.canvas.callbacks.process(name, event)

        monkeypatch.setattr(demo.plt, "pause", between_frames)
        return sliders, reset

    monkeypatch.setattr(demo, "_add_effect_sliders", add_controls)
    monkeypatch.setattr(demo.plt, "show", lambda **kwargs: None)
    interval_s = 4.1  # [s]
    output_dir = tmp_path / "frames"
    demo.run(True, duration=4*interval_s, frame_interval=interval_s, resolution=64, gaussian=0, blur=0,
             salt_pepper=0, soft_blur=0, bloom_strength=0, output_dir=output_dir)
    assert camera_messages[0].read().renderRate == 4_100_000_000  # [ns]

    initial, noisy, optical, restored = displayed
    np.testing.assert_array_equal(initial, pixels)
    assert np.mean(np.abs(noisy.astype(float) - pixels)) > 1.0
    np.testing.assert_array_equal(optical, demo.camera_views(pixels, pixels, **optical_settings)[1])
    np.testing.assert_array_equal(restored, pixels)

    with (output_dir / "frames.csv").open(newline="", encoding="utf-8") as metadata:
        rows = list(csv.DictReader(metadata))
    columns = ["gaussian", "soft_blur_px", "bloom_strength", "bloom_radius_px", "bloom_threshold"]
    initial_settings = [0, 0, 0, 5.0, 0.65]  # Noise/gain/threshold [-], blur/radius [pixel]
    np.testing.assert_allclose([float(row["time_s"]) for row in rows], np.arange(1, 5)*interval_s)
    np.testing.assert_allclose([[float(row[name]) for name in columns] for row in rows],
                               [initial_settings, [noise, *initial_settings[1:]],
                                [0, 3.0, 1.5, 8.0, 0.4], initial_settings])


@pytest.mark.parametrize("arguments", [
    {"frame_interval": 0.15},  # [s] Misses dynamics task ticks
    {"blur": 2},  # [pixel] Even filter width
])
def test_invalid_settings(arguments):
    """Reject unsupported capture timing and filter inputs before opening a socket."""
    with pytest.raises(ValueError):
        demo.run(False, mode="offline", **arguments)
