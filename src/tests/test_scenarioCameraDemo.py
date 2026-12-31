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
    pytest.importorskip("scipy", reason="The camera demo requires the optional examples dependencies")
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
    Use the public launcher at its default cadence to capture four 64 x 64 frames. Check synchronized
    color, monochrome, and packed depth PNGs at the BSK request times. Check
    the depth against the inspection geometry and compare the moving target's
    silhouette across the color and depth views.

    Test Parameter Discussion
    -------------------------
    The Vizard fixture skips unavailable installations. ``ciSkip`` excludes
    this two-way renderer interaction from normal CI. Native modules must be
    enabled in the Basilisk build. A separate wall-clock deadline bounds the entire capture.
    """
    output_dir = tmp_path / "frames"
    demo_log = tmp_path / "demo.log"
    duration_s = 0.8  # [s]
    interval_s = 0.2  # [s] Expected default camera interval.
    timeout_s = 45.0  # [s]
    resolution = 64
    environment = os.environ.copy()
    environment["MPLBACKEND"] = "Agg"
    command = [sys.executable, "-u", str(Path(demo.__file__).resolve()), "--mode", "headless", "--no-show",
               "--port", str(port), "--duration", str(duration_s),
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
    np.testing.assert_allclose([float(frame["bsk_request_time_s"]) for frame in frames],
                               np.arange(1, expected_count + 1)*interval_s)
    assert all(int(frame["camera_id"]) == 1 for frame in frames)
    assert all(int(frame["depth_camera_id"]) == 2 for frame in frames)
    names = [f"frame_{index:06d}.png" for index in range(1, expected_count + 1)]
    images = {}
    for stream in ("clean", "degraded", "monochrome", "depth"):
        files = sorted((output_dir / stream).glob("*.png"))
        assert [path.name for path in files] == names
        images[stream] = []
        for path in files:
            with Image.open(path) as image:
                assert image.size == (resolution, resolution)
                assert image.mode == ("L" if stream == "monochrome" else "RGB")
                images[stream].append(np.array(image))

    # Bright pixels identify the illuminated part of the target against the black sky.
    lit_masks = [clean.max(axis=2) > 25 for clean in images["clean"]]
    visible = [i for i, lit in enumerate(lit_masks) if lit.sum() > 10]
    assert len({images["clean"][i].tobytes() for i in visible}) >= 2, "Expected two distinct visible Vizard frames"
    last = visible[-1]
    assert not np.array_equal(images["clean"][last], images["degraded"][last])
    assert np.ptp(images["monochrome"][last]) > 25
    depth_silhouettes = set()
    for i in visible:
        depth = demo.decode_depth(images["depth"][i], float(frames[i]["depth_near_m"]),
                                  float(frames[i]["depth_far_m"]))
        surface = np.isfinite(depth)
        if not surface.any():  # Only the initial scene load can produce blank depth.
            assert not depth_silhouettes, f"Lost depth after scene initialization in {names[i]}"
            continue
        lit = lit_masks[i]
        # Allow shadows and pixel-edge differences between the two render passes.
        assert (lit & surface).sum() > 0.5 * (lit | surface).sum(), f"Misaligned depth in {names[i]}"
        assert depth[resolution // 2, resolution // 2] == pytest.approx(float(frames[i]["range_m"]), abs=5.0)  # [m]
        assert np.nanmax(depth) - np.nanmin(depth) > 1.0  # [m]
        depth_silhouettes.add(surface.tobytes())
    assert len(depth_silhouettes) >= 2, "Expected the depth silhouette to change as the target moves"
    assert (output_dir / "comparison.png").is_file()


@pytest.fixture
def fixed_scene(tmp_path, monkeypatch):
    """Schedule a native camera image source in place of the external renderer."""
    pixels = np.full((64, 64, 3), 128, dtype=np.uint8)
    pixels[24:40, 24:40] = 255
    source_path = tmp_path / "scene.png"
    Image.fromarray(pixels).save(source_path)
    source = camera.Camera()
    depth_source = camera.Camera()
    depth_source.ModelTag = "testDepthCamera"
    depth_pixels = np.full_like(pixels, 255)
    depth_pixels[24:40, 24:40] = [185, 10, 1]
    depth_path = tmp_path / "depth.png"
    Image.fromarray(depth_pixels).save(depth_path)
    sources = (source, depth_source)
    source.cameraID = 1
    source.filename = str(source_path)
    depth_source.cameraID = 2
    depth_source.filename = str(depth_path)
    camera_messages = []
    viz = SimpleNamespace(settings=SimpleNamespace(), opnavImageOutMsgs=[s.imageOutMsg for s in sources],
                          addCamMsgToModule=camera_messages.append, closeConnection=Mock(),
                          setCommunicationDeadline=Mock(), waitForConnection=lambda ms: time.sleep(ms / 1000))

    def use_fixed_scene(sim, task_name, *_args, **_kwargs):
        """Replace the external renderer with a scheduled BSK image source."""
        for producer in sources:
            sim.AddModelToTask(task_name, producer)
        return viz

    monkeypatch.setattr(demo.vizSupport, "enableUnityVisualization", use_fixed_scene)
    return SimpleNamespace(pixels=pixels, depth_source=depth_source, camera_messages=camera_messages, viz=viz)


def test_failed_launch_can_retry(tmp_path, monkeypatch, fixed_scene):
    """Reap failed renderers and reuse the same output path for a successful capture."""
    output = tmp_path / "capture"
    options = dict(mode="headless", duration=0.2, frame_interval=0.1,  # [s]
                   resolution=64, output_dir=output,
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
    scene_ticks = []

    def capture(sim):
        deadlines_at_capture.append(deadline.call_count)
        deadline.assert_called_with(timeout_ms)
        execute(sim)
        scene_ticks.append(fixed_scene.depth_source.CallCounts)

    monkeypatch.setattr(demo.SimulationBaseClass.SimBaseClass, "ExecuteSimulation", capture)
    result = demo.run(False, startup_timeout=timeout_ms / 1000, **options)
    assert deadlines_at_capture == [1, 2]
    assert scene_ticks == [3, 4]  # Ticks at 0, 0.05 and 0.1 s before capture, then at 0.2 s.
    assert result["bsk_request_times_s"] == pytest.approx([0.1, 0.2])  # [s]
    assert result["frame_times_s"] is result["bsk_request_times_s"]
    assert (output / "clean" / "frame_000001.png").is_file()
    assert (output / "flow.dot").is_file()


def test_flowchart_capture_paths(tmp_path):
    """Reject collisions before starting the renderer or creating capture files."""
    output = tmp_path / "capture.dot"
    for chart in (output / "comparison.png", output / "frames.csv",
                  output / "depth" / "frame_000001.png", output.with_suffix(".pdf")):
        with pytest.raises(ValueError, match="Flowchart conflicts"):
            demo.run(False, mode="headless", output_dir=output, flowchart=chart,
                     vizard_path=tmp_path / "missing-vizard")
    assert not output.exists()
    assert not demo._chart_in_capture(output.with_suffix(".svg"), output)


def test_missing_headless_frame(tmp_path, monkeypatch, fixed_scene):
    """A missing depth frame leaves a gap in every stream even when color is available."""
    source = fixed_scene.depth_source
    filename = source.filename
    execute = demo.SimulationBaseClass.SimBaseClass.ExecuteSimulation
    missing_ns = macros.sec2nano(2.0)  # [ns]

    def execute_with_gap(sim):
        fixed_scene.viz.setCommunicationDeadline.assert_called_once_with(1500)  # [ms]
        fixed_scene.viz.setCommunicationDeadline.reset_mock()
        source.filename = "" if sim.StopTime == missing_ns else filename
        return execute(sim)

    monkeypatch.setattr(demo.SimulationBaseClass.SimBaseClass, "ExecuteSimulation", execute_with_gap)
    output = tmp_path / "capture"
    with pytest.raises(RuntimeError, match=r"Incomplete headless capture\. Missing camera frames at 2\.0 s\.$"):
        demo.run(False, mode="headless", duration=3.0, frame_interval=1.0,  # [s]
                 resolution=64, output_dir=output, startup_timeout=1.5,  # [s]
                 blur=5, dark_current=0.25, salt_pepper=2.0, cosmic_rays=3.0)  # Width [pixel], scales [-]
    fixed_scene.viz.closeConnection.assert_called_once_with()
    with (output / "frames.csv").open(newline="", encoding="utf-8") as metadata:
        rows = list(csv.DictReader(metadata))
    assert [int(row["frame"]) for row in rows] == [1, 3]
    assert [float(row["bsk_request_time_s"]) for row in rows] == pytest.approx([1.0, 3.0])  # [s]
    for row in rows:
        assert int(row["box_blur_px"]) == 5  # [pixel]
        assert float(row["dark_current"]) == 0.25
        assert float(row["salt_pepper"]) == 2.0
        assert float(row["cosmic_rays"]) == 3.0
    for stream in ("clean", "degraded", "monochrome", "depth"):
        assert sorted(p.name for p in (output / stream).glob("*.png")) == ["frame_000001.png", "frame_000003.png"]


def test_capture_without_usable_depth(fixed_scene):
    """A run with visible color and only background depth reports the failed depth capture."""
    Image.fromarray(np.full_like(fixed_scene.pixels, 255)).save(fixed_scene.depth_source.filename)
    with pytest.raises(RuntimeError, match="No usable depth in any received frame"):
        demo.run(False, mode="headless", duration=0.4, frame_interval=0.2, resolution=64)  # [s]


@pytest.mark.scenarioTest
def test_inspection_geometry():
    """Run the demo dynamics and keep a nearby satellite in the camera field of view.

    Validation Test Description
    ---------------------------
    Run ten seconds without a renderer. Check the 40 m along-track formation
    relative to the camera's 2 m mounting offset while the servicer maintains
    camera pointing.

    Description of Variables Being Tested
    -------------------------------------
    Camera-to-target range remains within 1 mm of 38 m. The target center stays
    inside the camera field of view with a one-degree pointing-error bound.
    Native image processing is exercised separately using a known RGB image.
    """
    duration_s = 10.0  # [s]
    chart = simHelpers.getScenarioFigureFileName("scenarioCameraDemoMessageConnections", __file__)
    result = demo.run(False, mode="offline", duration=duration_s, flowchart=chart)
    assert "degradedInspectionCamera" in Path(chart).read_text(encoding="utf-8")
    np.testing.assert_allclose(result["time_s"], np.arange(1, 51) * 0.2)  # [s] Default request interval.
    expected_range_m = 38.0  # [m]
    range_tolerance_m = 1e-3  # [m]
    np.testing.assert_allclose(result["range_m"], expected_range_m, rtol=0, atol=range_tolerance_m)
    error_bound_deg = 1.0  # [deg]
    assert np.max(result["boresight_error_deg"]) < error_bound_deg
    assert np.max(result["boresight_error_deg"]) < np.rad2deg(result["field_of_view_rad"])/2
    assert result["frame_times_s"].size == 0
    assert all(result[key] is None for key in ("clean", "degraded", "monochrome", "depth_m"))


def test_camera_frames(tmp_path):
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
    source.cameraID = 1
    depth_source = camera.Camera()
    depth_source.filename = str(source_path)
    depth_source.cameraID = 2
    filtered = camera.Camera()
    filtered.imageInMsg.subscribeTo(source.imageOutMsg)
    time_ns = macros.sec2nano(0.2)  # [ns]
    source.UpdateState(time_ns)
    depth_source.UpdateState(time_ns)
    filtered.UpdateState(time_ns)
    clean_payload = source.imageOutMsg.read()
    degraded_payload = filtered.imageOutMsg.read()
    depth_payload = depth_source.imageOutMsg.read()
    frames = demo.synchronized_frames(clean_payload, degraded_payload, depth_payload, time_ns)
    assert clean_payload.timeTag == degraded_payload.timeTag == time_ns
    assert clean_payload.cameraID == degraded_payload.cameraID == 1
    assert demo.synchronized_frames(clean_payload, degraded_payload, depth_payload, 2*time_ns) is None

    # Overwrite the native producers' buffers with different pixels.
    Image.fromarray(255 - pixels).save(source_path)
    source.UpdateState(2*time_ns)
    depth_source.UpdateState(2*time_ns)
    filtered.UpdateState(2*time_ns)
    for image in frames:
        np.testing.assert_array_equal(image, pixels)
        assert image.dtype == np.uint8


def test_missing_and_mismatched_frames():
    """Ignore missing frames and reject mixed camera IDs or timestamps before decoding."""
    clean = messaging.CameraImageMsgPayload()
    degraded = messaging.CameraImageMsgPayload()
    depth = messaging.CameraImageMsgPayload()
    assert demo.decode_image(clean) is None
    request_ns = macros.sec2nano(0.2)  # [ns]
    assert demo.synchronized_frames(clean, degraded, depth, request_ns) is None
    clean.valid = degraded.valid = depth.valid = 1
    clean.cameraID = degraded.cameraID = 1
    depth.cameraID = 2
    clean.timeTag = depth.timeTag = request_ns
    degraded.timeTag = macros.sec2nano(0.4)  # [ns]
    with pytest.raises(RuntimeError, match="same frame"):
        demo.synchronized_frames(clean, degraded, depth, request_ns)
    degraded.timeTag = clean.timeTag
    degraded.cameraID = 2
    with pytest.raises(RuntimeError, match="same frame"):
        demo.synchronized_frames(clean, degraded, depth, request_ns)
    degraded.cameraID = clean.cameraID
    depth.timeTag = 0  # [ns] Previous depth frame still published.
    assert demo.synchronized_frames(clean, degraded, depth, request_ns) is None


def test_depth_decoding():
    """Decode all three channels, mask empty pixels, and catch color returned in No Display mode."""
    packed = np.array([[[1, 0, 0], [0, 1, 0], [0, 0, 1], [255, 255, 255]]], dtype=np.uint8)
    far_m = 51.0  # [m]
    np.testing.assert_allclose(demo.decode_depth(packed, 0.0, far_m),
                               [[0.2, 0.2 / 255, 0.2 / 255**2, np.nan]])
    assert np.isnan(demo.decode_depth(np.zeros_like(packed), 25.0, far_m)).all()  # [m]
    with pytest.raises(ValueError, match="Live Display"):
        demo.decode_depth(packed, 25.0, far_m)  # [m]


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
            np.testing.assert_array_equal(figure.axes[0].images[0].get_array(), pixels)
            depth = figure.axes[2].images[0].get_array()
            assert depth.mask[0, 0] and depth[32, 32] == pytest.approx(36.2822, abs=0.001)  # [m]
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
    interval_s = 4.1  # [s] Fractional interval on a dynamics tick.
    output_dir = tmp_path / "frames"
    demo.run(True, duration=4*interval_s, frame_interval=interval_s, resolution=64, gaussian=0, blur=0,
             salt_pepper=0, soft_blur=0, bloom_strength=0, output_dir=output_dir)
    color, depth = [msg.read() for msg in camera_messages]
    assert fixed_scene.viz.setCommunicationDeadline.call_count == len(displayed)
    fixed_scene.viz.closeConnection.assert_called_once_with()
    assert fixed_scene.viz.saveCameraImagesInVizard is False
    assert color.renderRate == depth.renderRate == 4_100_000_000  # [ns]
    assert (color.renderMode, depth.renderMode) == (0, 1)
    for field in ("parentName", "cameraPos_B", "sigma_CB", "fieldOfView", "resolution"):
        np.testing.assert_equal(getattr(color, field), getattr(depth, field))

    initial, noisy, optical, restored = displayed
    np.testing.assert_array_equal(initial, pixels[:, :, 0])
    assert np.mean(np.abs(noisy.astype(float) - initial)) > 1.0
    np.testing.assert_array_equal(optical, demo.camera_views(pixels, pixels, **optical_settings)[2])
    np.testing.assert_array_equal(restored, initial)

    with (output_dir / "frames.csv").open(newline="", encoding="utf-8") as metadata:
        rows = list(csv.DictReader(metadata))
    columns = ["gaussian", "soft_blur_px", "bloom_strength", "bloom_radius_px", "bloom_threshold"]
    initial_settings = [0, 0, 0, 5.0, 0.65]  # Noise/gain/threshold [-], blur/radius [pixel]
    np.testing.assert_allclose([float(row["bsk_request_time_s"]) for row in rows], np.arange(1, 5)*interval_s)
    np.testing.assert_allclose([[float(row[name]) for name in columns] for row in rows],
                               [initial_settings, [noise, *initial_settings[1:]],
                                [0, 3.0, 1.5, 8.0, 0.4], initial_settings])


@pytest.mark.parametrize("arguments", [
    {"frame_interval": 0.15, "duration": 0.3},  # [s] Falls between dynamics ticks.
    {"blur": 2},  # [pixel] Even filter width
])
def test_invalid_settings(arguments):
    """Reject unsupported capture timing and filter inputs before opening a socket."""
    with pytest.raises(ValueError):
        demo.run(False, mode="offline", **arguments)
