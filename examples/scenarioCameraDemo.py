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

r"""
Overview
--------
This scenario demonstrates imaging a nearby satellite with a spacecraft-mounted
camera, based on :ref:`scenarioFormationBasic`. The target satellite follows
the same circular Earth orbit, 40 m ahead of a reaction-wheel-controlled
servicer. Hill-frame guidance points the servicer's camera along track.
Vizard renders the target using the textured Aura spacecraft model from
:ref:`scenarioDataToViz`. The camera's 20-degree field of view gives a close
view of the spacecraft bus. The long solar array can extend beyond the frame.
The target dynamics use the demo's rigid-body model.
Vizard's fixed directional light illuminates the target. Near-zero ambient
light keeps surfaces facing away from the light in deep shadow.
The demo compares synthetic camera images and sensor effects; it does not
use the images for relative-orbit control or attitude feedback.

Vizard renders two instrument cameras with the same position, orientation,
field of view, resolution, and BSK request times. The left panel shows the raw
color image from camera 1. The center panel uses the same image, adds sensor
noise, blur, and highlight bloom, and converts it to monochrome. The right
panel shows the depth map returned by camera 2. A surface in shadow can be
hard to see in color while still appearing clearly in depth.

.. warning::

   Vizard 2.4 uses Unity's real-time rasterizer. To compute shadows without
   tracing a ray toward the light for each camera pixel, Unity renders a
   `shadow map <https://docs.unity3d.com/6000.0/Documentation/Manual/shadow-mapping.html>`_
   that stores surface depths as seen from the light.

   The target can fill the instrument camera's frame yet cover only a few
   pixels in the shadow map. As a solar panel's edge moves between those
   samples, its shadow can appear to ripple or jump even when the panel is
   rigid. Narrowing the camera's field of view can magnify this artifact.
   Check the spacecraft attitude history before interpreting a moving shadow
   as target motion.

   Thin features can also flicker as they move between image pixels. Highlight
   brightness depends on the scene lighting and the spacecraft model's materials.
   Predicting detector counts or signal-to-noise ratio requires calibrated
   scene radiance, optics, and detector response.

Simulation message flow
-----------------------
The diagram is generated from the configured Basilisk message subscriptions.
Follow the two spacecraft state outputs into ``vizMessenger``, which sends the
scene to Vizard. The returned image on ``opnavImageOutMsgs[0]`` supplies the
clean view and feeds ``degradedInspectionCamera``, the Basilisk :ref:`camera`
module used for the monochrome view. The second camera uses ``renderMode=1``
and returns packed depth on ``opnavImageOutMsgs[1]``. Python copies all image
buffers before the next simulation step and displays replies for the same BSK
request time. Recording a ``CameraImageMsgPayload`` alone does not retain its pixels.

.. figure:: /_images/Scenarios/scenarioCameraDemoMessageConnections.svg
   :align: center
   :class: bsk-message-flow
   :alt: Basilisk message connections for spacecraft dynamics, attitude control,
         Vizard, and the camera filter.

   Message connections in the inspection task. Dashed arrows identify
   the vehicle, reaction wheel, and camera configuration messages. The graph
   shows module subscriptions. Python reads the depth and filtered images
   directly, so those reads have no arrows. Click ``opnavImageOutMsgs[0]``
   to highlight the connection to ``degradedInspectionCamera``.

Running the demo
----------------
Build Basilisk with ``--vizInterface True --opNav True`` (see :ref:`configureBuild`)
and install :ref:`Vizard <vizardDownload>`. The comparison window uses Pillow,
SciPy, and Matplotlib with a GUI backend.

#. Activate the Basilisk Python environment and run the demo from the repository root::

       python examples/scenarioCameraDemo.py

   Basilisk prints the connection address and waits for Vizard.

#. Open Vizard. For Earth's atmosphere and high-resolution textures in Vizard
   2.4, install the optional HD Materials bundle from the Vizard download page
   and let it load at the startup screen before connecting. The base installation
   can stream camera images on its own.

#. Choose **Live**. In **Socket address**, enter the address printed by the
   script (default ``tcp://127.0.0.1:5556``). Select **Receive & reply** for
   two-way DirectComm, choose **Live display** and click **Connect**.
   If playback is paused, press Play to start the camera stream.

The default run advances the dynamics every 0.1 s (10 Hz) and requests a pair
of 512 x 512 images every 0.2 s (5 Hz), for 600 pairs in 120 s of simulation
time. Each pair is separated by two dynamics steps.

Set ``--frame-interval`` to a multiple of 0.1 s and choose a ``--duration``
that is a multiple of that interval. For example, ``--frame-interval 1``
requests one image pair per simulated second.
Wall-clock throughput depends on the renderer and display.
Close the comparison window to stop early. After the run, the final
three views stay visible until the window is closed.

The comparison window includes sliders for noise strength, soft blur, bloom
strength, bloom spread, and bloom threshold. Changes appear in the center
monochrome panel on the next captured frame.
``Reset effects`` restores the command-line starting values. Controls become
inactive when the simulation finishes. With ``--output-dir``, each row in
``frames.csv`` records ``bsk_request_time_s`` and the five slider settings used
for that frame. It also includes the fixed camera parameters ``box_blur_px``
(``--blur``), ``dark_current``, ``salt_pepper``, and ``cosmic_rays``.
With ``--no-show``, all settings remain at their command-line values.

Examples::

    # Save camera and depth PNGs, request times, and the comparison figure.
    python examples/scenarioCameraDemo.py --output-dir /tmp/inspection

    # For an unattended headless capture, let the script launch Vizard.
    python examples/scenarioCameraDemo.py --mode headless \
        --vizard /Applications/Vizard.app --no-show --duration 10 \
        --output-dir /tmp/inspection-headless

    # Increase degradation; these are camera-module filter parameters.
    python examples/scenarioCameraDemo.py --gaussian 8 --blur 5 --salt-pepper 10 --cosmic-rays 3

    # Exaggerate soft focus and bright-highlight glow for a demonstration.
    python examples/scenarioCameraDemo.py \
        --soft-blur 2.5 --bloom-strength 1.5 --bloom-radius 8 --bloom-threshold 0.45

    # Disable the extra Python effects while keeping the native camera filters.
    python examples/scenarioCameraDemo.py --soft-blur 0 --bloom-strength 0

    # Check dynamics and camera geometry without connecting to Vizard.
    python examples/scenarioCameraDemo.py --mode offline --duration 10

For unattended capture, use all three options in the headless example above.

- ``--mode headless`` checks for missing frames. When the demo launches Vizard,
  this mode adds ``-batchmode`` to run Vizard without its display window.
- ``--vizard PATH`` launches Vizard and connects it using ``-directComm``.
  Without this option, both ``live`` and ``headless`` wait for you to connect
  Vizard manually.
- ``--no-show`` hides the Python comparison window and sliders. You can
  still save the comparison image with ``--output-dir``.

``--mode offline`` runs the dynamics without connecting to Vizard.
Batch rendering requires a graphics device and uses the same instrument
camera renderer as **Live Display**. For a manual connection, choose **Live Display**.
Vizard 2.4's **No Display** renderer returns ordinary color for depth requests.
The demo leaves Vizard's periodic screenshots off. Use ``--output-dir`` to
save the images returned to Basilisk in the directory you choose.

The output directory must be empty or new. The demo starts writing on the
first valid frame, so a failed launch can be retried with the same directory.
Use a separate name such as ``--flowchart /tmp/inspection/flow.svg`` for the
message graph. A missing extension or ``.svg`` uses the built-in SVG renderer.
Other formats such as ``.pdf`` and ``.png`` use Graphviz. The graph and any
Graphviz DOT source must have paths distinct from
``frames.csv``, ``comparison.png``, and the numbered stream images.
In headless mode, missing frames leave gaps in the PNG and CSV frame numbers.
The demo saves the frames it received, reports the missing simulation times,
and exits with an error. Blank depth images during scene loading count as
received frames. If the entire capture contains no usable depth, the demo
reports an error after saving the received frames.

When you start Vizard manually, Basilisk allows 30 s for the connection
and the first scene acknowledgement. Each capture also has a 30 s wall-clock limit.
With ``--vizard``, Basilisk prepares the comparison window and DirectComm
socket before launching Vizard. Startup and the first camera frame share
the first 30 s. Each subsequent capture gets a fresh 30 s.
Use ``--startup-timeout SECONDS`` to adjust the limit in either case.
If Vizard stops responding, the demo closes the connection and reports
the timeout. It closes the Vizard application only if it launched it.

Camera comparison window
------------------------
Compare the solar panel's outline across the raw color, degraded monochrome,
and depth views. The depth color scale is fixed across frames and gives the
distance in meters along the camera's optical axis. Black denotes background
with no surface inside the depth camera's clipping planes.

.. figure:: /_images/static/scenarioCameraDemo.jpg
   :align: center
   :width: 100%
   :alt: Aura in raw color on the left, monochrome in the middle, and
         color-coded depth in meters on the right, with live sliders below.

   Color, monochrome, and decoded depth at 20 s in a run with ``--frame-interval 5``.

The time above the panels and ``bsk_request_time_s`` in the CSV give the
simulation time at which Basilisk requested the images. Vizard replies with
pixels and supplies no separate time for the rendered pose. Consecutive requests
can return identical color and depth images even while the simulated target
attitude changes. The demo retains these repeated frames and their request times.

Reading the depth map
---------------------
Vizard 2.4 displays camera 2's packed depth bytes as RGB colors, which gives
the satellite a striped appearance. The Python window decodes those bytes and
shows depth in meters. You can leave both Vizard panels open or close
**Servicer Instrument Camera 2** with the **×** in its title bar.

The depth camera clips the scene at 25 m and 50 m, bracketing the nominal
38 m camera-to-target-center range. Each valid pixel measures depth to the
visible surface. This can differ from the range to the target center shown
above the panels. Depth comes from scene geometry and is independent of the
brightness and sensor effects in the other views.

With ``--output-dir``, ``depth/`` contains Vizard's original RGB-packed depth
PNGs. The three channels encode one depth value. Use ``decode_depth`` with
the clipping distances from ``frames.csv`` to recover meters. White
background pixels decode to ``NaN``. For example::

    from pathlib import Path
    import numpy as np
    from PIL import Image
    from examples.scenarioCameraDemo import decode_depth

    frame = Path("/tmp/inspection/depth/frame_000003.png")
    with Image.open(frame) as image:
        depth_m = decode_depth(np.array(image.convert("RGB")), near_m=25.0, far_m=50.0)  # [m]

See :ref:`vizardSettings` for Vizard's depth encoding and precision limits.

Image effects
-------------
The default soft focus and restrained bloom approximate the appearance of
monochrome rendezvous/inspection imagery. ``blur`` is the native camera's box
filter width; ``soft_blur`` is an additional Gaussian standard deviation,
both in pixels. ``bloom_threshold`` is normalized linear-light luminance;
``bloom_radius`` is the Gaussian halo standard deviation in pixels, and
``bloom_strength`` scales the added halo. Bloom is extracted from the clean
scene so hot pixels and cosmic rays do not become optical glare sources.

The Python effects assume the incoming RGB image is sRGB and perform blur,
halo addition, and luminance weighting in linear light. The monochrome image
is stored as a single-channel 8-bit PNG and displayed on a fixed black/white
scale, with no per-frame contrast stretching. The ``clean/``, ``monochrome/``,
and ``depth/`` directories use matching frame filenames. The intermediate
degraded color image is also available in ``degraded/``.

Vizard's exposed camera post-processing parameters configure depth of field;
this script implements its adjustable bloom in Python after image return.
Both the clean Vizard frame (``viz.opnavImageOutMsgs[0]``) and the native
camera filter output (``degraded_camera.imageOutMsg``) are Basilisk
``CameraImageMsg`` messages. Python decodes these into arrays and applies the
remaining effects for display and export. The monochrome view shares the
degraded color frame's noise realization. Blur and bloom are illustrative
approximations of soft focus and highlight spread. Calibrated spectral response,
exposure-integrated motion blur, and detector charge overflow would require
additional sensor models.
"""

import argparse
import csv
import ctypes
import io
import re
import subprocess
import sys
import time
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

from Basilisk import hasBuildFeature
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError
from Basilisk.fswAlgorithms import attTrackingError, hillPoint, mrpFeedback, rwMotorTorque
from Basilisk.simulation import reactionWheelStateEffector, simpleNav, spacecraft
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import SimulationBaseClass, macros, orbitalMotion
from Basilisk.utilities import simIncludeGravBody, simIncludeRW, vizSupport


_COLOR_CAMERA_ID = 1
_DEPTH_CAMERA_ID = 2
_STREAM_NAMES = ("clean", "degraded", "monochrome", "depth")
_DYNAMICS_STEP_S = 0.1  # [s]
_DEFAULT_FRAME_INTERVAL_S = 0.2  # [s] 5 Hz
_DEPTH_CLIP_M = (25.0, 50.0)  # [m] Bracket the target around its nominal 38 m range.


def _chart_in_capture(chart, output):
    """Check diagram destinations for collisions and identify charts saved with a capture."""
    if chart is None or output is None:
        return False

    def path_key(path):
        # macOS commonly uses case-insensitive volumes with case-sensitive pathlib comparisons.
        path = path.resolve()
        return Path(str(path).casefold()) if sys.platform in ("darwin", "win32") else path

    output = path_key(output)
    in_capture = False
    destinations = [chart] if chart.suffix.lower() in (".svg", ".dot") else [chart, chart.with_suffix(".dot")]
    for destination in destinations:
        path = path_key(destination)
        if path == output or path in output.parents:
            raise ValueError(f"Flowchart conflicts with the capture directory: {destination}")
        if path.is_relative_to(output):
            in_capture = True
            parts = path.relative_to(output).parts
            root = parts[0]
            stream_output = root in _STREAM_NAMES and (
                len(parts) == 1 or re.fullmatch(r"frame_[0-9]{6,}\.png", parts[1])
            )
            if root in ("frames.csv", "comparison.png") or stream_output:
                raise ValueError(f"Flowchart conflicts with a capture output: {destination}")
    return in_capture


def decode_image(payload):
    """Copy a valid encoded BSK image into an owning RGB NumPy array.

    :param payload: Fresh ``CameraImageMsgPayload`` from a live native producer.
    :return: RGB image, or ``None`` for an invalid or empty payload.

    The pointer belongs to the producing module. Call this before advancing
    the simulation or destroying that module. ``imageType`` is not a raw-array
    shape: Vizard and the camera module send encoded PNG bytes.
    """
    if not payload.valid or payload.imageBufferLength <= 0 or not payload.imagePointer:
        return None
    encoded = ctypes.string_at(int(payload.imagePointer), payload.imageBufferLength)
    with Image.open(io.BytesIO(encoded)) as decoded:
        return np.array(decoded.convert("RGB"))


def synchronized_frames(clean_payload, degraded_payload, depth_payload, request_time_ns):
    """Copy the color, filtered color, and packed depth replies for this BSK request time."""
    if (not clean_payload.valid or not degraded_payload.valid or not depth_payload.valid
            or clean_payload.timeTag != request_time_ns or depth_payload.timeTag != request_time_ns):
        return None
    if (clean_payload.timeTag != degraded_payload.timeTag
            or clean_payload.cameraID != degraded_payload.cameraID):
        raise RuntimeError("Clean and degraded camera messages do not describe the same frame.")
    if clean_payload.cameraID != _COLOR_CAMERA_ID or depth_payload.cameraID != _DEPTH_CAMERA_ID:
        raise RuntimeError("Expected color camera ID 1 and depth camera ID 2.")
    frames = tuple(decode_image(payload) for payload in (clean_payload, degraded_payload, depth_payload))
    if any(frame is None for frame in frames):
        raise RuntimeError("A valid camera message contains no image data.")
    if any(frame.shape != frames[0].shape for frame in frames[1:]):
        raise RuntimeError("Color, filtered color, and depth image dimensions differ.")
    return frames


def decode_depth(packed_rgb, near_m, far_m):
    """Decode a Vizard RGB depth PNG to optical-axis depth in meters, with NaN for the background."""
    # A cleared render texture can arrive while Vizard loads the scene.
    if not packed_rgb.any():
        return np.full(packed_rgb.shape[:2], np.nan)
    # A color frame from Vizard's No Display renderer can also be a valid RGB PNG.
    # Check the most significant digit against the requested near plane before decoding.
    if packed_rgb[:, :, 0].min() < np.floor(255 * near_m / far_m):
        raise ValueError("Depth pixels fall in front of the near clipping plane. "
                         "Select Receive & Reply and Live Display in Vizard to stream instrument-camera depth.")
    # Vizard packs linear depth in base 255, most significant digit first.
    red, green, blue = packed_rgb.astype(np.float64).transpose(2, 0, 1)
    depth_m = (red + (green + blue / 255.0) / 255.0) * (far_m / 255.0)
    depth_m[depth_m >= far_m] = np.nan
    return depth_m


def _validate_image_effects(soft_blur, bloom_strength, bloom_radius, bloom_threshold):
    """Reject invalid widths, gains, and normalized highlight thresholds."""
    parameters = [soft_blur, bloom_strength, bloom_radius, bloom_threshold]
    if not np.isfinite(parameters).all() or min(parameters) < 0:
        raise ValueError("image-effect parameters must be finite and nonnegative")
    if bloom_radius <= 0 or bloom_threshold > 1:
        raise ValueError("bloom_radius must be positive and bloom_threshold must be between 0 and 1")


def camera_views(
    clean,
    degraded,
    *,
    soft_blur=1.2,  # [pixel] Gaussian standard deviation
    bloom_strength=0.6,  # [-] Additive highlight-halo gain
    bloom_radius=5.0,  # [pixel] Gaussian halo standard deviation
    bloom_threshold=0.65,  # [-] Normalized linear-light luminance
):
    """Create synchronized clean, softened color, and monochrome image views.

    :param clean: Unmodified Vizard RGB uint8 image.
    :param degraded: Matching native camera RGB uint8 image.
    :param soft_blur: Additional Gaussian standard deviation in pixels.
    :param bloom_strength: Nonnegative halo gain; zero disables bloom.
    :param bloom_radius: Positive Gaussian halo standard deviation in pixels.
    :param bloom_threshold: Highlight threshold in normalized linear luminance.
    :return: Tuple of the original clean array, processed RGB uint8 array, and
        a single-channel monochrome uint8 array. Inputs are never modified.

    The color and monochrome views use the same degraded frame and scene-only
    bloom. Linear-light operations assume sRGB input. The monochrome view uses
    Rec. 709 luminance weights and the same sRGB display transfer function.
    """
    _validate_image_effects(soft_blur, bloom_strength, bloom_radius, bloom_threshold)
    if (clean.shape != degraded.shape or clean.ndim != 3 or clean.shape[2] != 3
            or clean.dtype != np.uint8 or degraded.dtype != np.uint8):
        raise ValueError("clean and degraded must be matching RGB uint8 arrays")

    def to_linear(pixels):
        """Decode normalized sRGB to linear light."""
        encoded = pixels.astype(np.float32)/255.0
        return np.where(encoded <= 0.04045, encoded/12.92, ((encoded + 0.055)/1.055)**2.4)

    def to_uint8(linear):
        """Encode clipped linear light to 8-bit sRGB display values."""
        clipped = np.clip(linear, 0.0, 1.0)
        encoded = np.where(clipped <= 0.0031308, 12.92*clipped, 1.055*clipped**(1/2.4) - 0.055)
        return np.rint(255.0*encoded).astype(np.uint8)

    luminance_weights = np.array([0.2126, 0.7152, 0.0722], dtype=np.float32)  # [-]
    processed = to_linear(degraded)
    if soft_blur > 0:
        # A zero channel-axis width keeps the RGB channels independent.
        processed = gaussian_filter(processed, sigma=(soft_blur, soft_blur, 0), mode="reflect")
    if bloom_strength > 0:
        scene = to_linear(clean)
        luminance = scene @ luminance_weights
        excess = np.maximum(luminance - bloom_threshold, 0.0)
        highlight_fraction = np.divide(excess, luminance, out=np.zeros_like(excess), where=luminance > 0)
        highlights = scene*highlight_fraction[:, :, np.newaxis]
        halo = gaussian_filter(highlights, sigma=(bloom_radius, bloom_radius, 0), mode="constant")
        processed += bloom_strength*halo
    # Convert before RGB channel clipping so each sensor view saturates independently.
    monochrome = to_uint8(processed @ luminance_weights)
    return clean, to_uint8(processed), monochrome


def _add_effect_sliders(figure, settings):
    """Add live controls that update the pending settings between camera frames.

    :param figure: Matplotlib figure with its bottom third reserved for controls.
    :param settings: Mutable dictionary containing the five adjustable values.
    :return: Slider dictionary and reset button. Keep both alive for the window's
        lifetime; widget callbacks update settings without touching native models.
    """
    # BSK plotting defaults may enable automatic tight layout. This window uses
    # fixed control axes, which must retain their reserved space on every draw.
    figure.set_layout_engine("none")
    specifications = [
        ("gaussian", "Noise strength", 0.0, 20.0),  # [-]
        ("soft_blur", "Soft blur [px]", 0.0, 6.0),  # [pixel] Gaussian sigma
        ("bloom_strength", "Bloom strength", 0.0, 3.0),  # [-]
        ("bloom_radius", "Bloom spread [px]", 0.5, 15.0),  # [pixel] Gaussian sigma
        ("bloom_threshold", "Bloom threshold", 0.0, 1.0),  # [-]
    ]
    sliders = {}
    for index, (name, label, minimum, maximum) in enumerate(specifications):
        # Accommodate valid command-line values outside the usual demo ranges.
        initial = settings[name]
        minimum, maximum = min(minimum, initial), max(maximum, initial)
        left = 0.15 if index % 2 == 0 else 0.66
        bottom = 0.265 - 0.075*(index // 2)
        axis = figure.add_axes([left, bottom, 0.27, 0.025])
        slider = Slider(axis, label, minimum, maximum, valinit=initial, valfmt="%1.2f")

        def update(value, parameter=name):
            """Queue one slider value for the next frame's settings snapshot."""
            settings[parameter] = float(value)

        slider.on_changed(update)
        sliders[name] = slider

    button = Button(figure.add_axes([0.71, 0.105, 0.17, 0.045]), "Reset effects")

    def reset(_event):
        """Restore each slider's starting value, including its pending setting."""
        for slider in sliders.values():
            slider.reset()

    button.on_clicked(reset)
    return sliders, button


def _create_comparison_figure(figure, resolution, settings, show_images):
    """Prepare the color, monochrome and depth panels and optional live controls."""
    axes = figure.subplots(1, 3)
    figure.canvas.manager.set_window_title("BSK nearby satellite camera demo")
    blank = np.zeros((resolution, resolution, 3), dtype=np.uint8)
    clean_artist = axes[0].imshow(blank, interpolation="nearest")
    mono_artist = axes[1].imshow(blank[:, :, 0], cmap="gray", interpolation="nearest", vmin=0, vmax=255)
    depth_artist = axes[2].imshow(np.full(blank.shape[:2], np.nan),
                                  cmap=plt.get_cmap("viridis").with_extremes(bad="black"),
                                  interpolation="nearest", vmin=_DEPTH_CLIP_M[0], vmax=_DEPTH_CLIP_M[1])
    depth_scale = axes[2].inset_axes([0.08, -0.09, 0.84, 0.025])
    figure.colorbar(depth_artist, cax=depth_scale, orientation="horizontal")
    for axis, title in zip(axes, ["Clean color | Vizard", "Monochrome | sensor effects",
                                  "Depth [m] | Vizard"]):
        axis.set_title(title)
        axis.set_axis_off()
    status = figure.suptitle("Waiting for Vizard camera frames")
    controls = None
    if show_images:
        figure.subplots_adjust(left=0.03, right=0.98, bottom=0.39, top=0.9, wspace=0.08)
        sliders, reset_button = _add_effect_sliders(figure, settings)
        control_status = figure.text(0.5, 0.04, "Slider changes apply to the next frame.", ha="center")
        controls = sliders, reset_button, control_status
        plt.show(block=False)
    else:
        figure.text(0.5, 0.045,
                    f"Noise scale {settings['gaussian']:g} | box blur {settings['blur']} px | "
                    f"soft blur sigma {settings['soft_blur']:g} px | bloom gain {settings['bloom_strength']:g}, "
                    f"sigma {settings['bloom_radius']:g} px, threshold {settings['bloom_threshold']:g}\n"
                    f"Dark-current scale {settings['dark_current']:g} | bad-pixel scale {settings['salt_pepper']:g} | "
                    f"cosmic rays {settings['cosmic_rays']:g}", ha="center")
        # Reserve space below the inset depth scale for both lines of capture settings.
        figure.tight_layout(rect=(0, 0.20, 1, 0.95))
    return (clean_artist, mono_artist, depth_artist), status, controls


def _save_frame(output_path, frame_number, results, packed_depth, settings):
    """Save the current frame and append its metadata, retaining gaps in the request sequence."""
    first_frame = len(results["bsk_request_times_s"]) == 1
    if first_frame:
        output_path.mkdir(parents=True, exist_ok=True)
        for name in _STREAM_NAMES:
            (output_path / name).mkdir()

    # Preserve Vizard's original packed depth bytes for quantitative use.
    images = (results["clean"], results["degraded"], results["monochrome"], packed_depth)
    filename = f"frame_{frame_number:06d}.png"
    for name, pixels in zip(_STREAM_NAMES, images):
        Image.fromarray(pixels).save(output_path / name / filename)

    row = {
        "frame": frame_number, "bsk_request_time_s": results["bsk_request_times_s"][-1],
        "camera_id": _COLOR_CAMERA_ID, "range_m": results["range_m"][-1],
        "boresight_error_deg": results["boresight_error_deg"][-1],
        "gaussian": settings["gaussian"], "soft_blur_px": settings["soft_blur"],
        "bloom_strength": settings["bloom_strength"], "bloom_radius_px": settings["bloom_radius"],
        "bloom_threshold": settings["bloom_threshold"], "depth_camera_id": _DEPTH_CAMERA_ID,
        "depth_near_m": _DEPTH_CLIP_M[0], "depth_far_m": _DEPTH_CLIP_M[1],
        "box_blur_px": settings["blur"], "dark_current": settings["dark_current"],
        "salt_pepper": settings["salt_pepper"], "cosmic_rays": settings["cosmic_rays"],
    }
    with (output_path / "frames.csv").open("x" if first_frame else "a", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=row.keys())
        if first_frame:
            writer.writeheader()
        writer.writerow(row)


def _launch_vizard(path, mode, port):
    """Launch the supplied Vizard executable or macOS application bundle."""
    executable = Path(path).expanduser().resolve()
    if executable.suffix.lower() == ".app":
        executable = executable / "Contents" / "MacOS" / "Vizard"
    if not executable.is_file():
        raise FileNotFoundError(f"Vizard executable not found: {executable}")
    command = [str(executable)]
    if mode == "headless":
        command.append("-batchmode")
    command.extend(["-directComm", f"tcp://127.0.0.1:{port}"])
    return subprocess.Popen(command)


def _wait_for_vizard(viz, renderer, port, deadline):
    """Wait for the launched renderer to answer the queued DirectComm request."""
    poll_interval = 0.1  # [s]
    while renderer.poll() is None:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"Vizard did not complete the handshake on port {port} before the startup deadline.")
        wait_ms = max(1, round(1000 * min(poll_interval, remaining)))  # [ms]
        if viz.waitForConnection(wait_ms):
            return
    raise RuntimeError(f"Vizard exited with status {renderer.returncode} before connecting on port {port}.")


def _setup_formation(sim, task_name):
    """Set up the two spacecraft and the servicer's Hill-frame pointing control.

    Return both spacecraft, the wheel effector, and the configuration messages.
    Keeping the messages alive also lets the flowchart show their subscriptions.
    """
    servicer = spacecraft.Spacecraft()
    servicer.ModelTag = "Servicer"
    servicer.hub.mHub = 750.0  # [kg]
    inertia = np.diag([900.0, 800.0, 600.0])  # [kg*m^2]
    servicer.hub.IHubPntBc_B = inertia.tolist()
    target = spacecraft.Spacecraft()
    target.ModelTag = "TargetSatellite"
    target.hub.mHub = 350.0  # [kg]
    target.hub.IHubPntBc_B = np.diag([600.0, 650.0, 450.0]).tolist()  # [kg*m^2]
    servicer.syncDynamicsIntegration(target)
    sim.AddModelToTask(task_name, servicer, 100)
    sim.AddModelToTask(task_name, target, 100)
    gravity = simIncludeGravBody.gravBodyFactory()
    earth = gravity.createEarth()
    earth.isCentralBody = True
    gravity.addBodiesTo(servicer)
    gravity.addBodiesTo(target)

    elements = orbitalMotion.ClassicElements()
    elements.a = 10000000.0  # [m]
    elements.e = 0.0  # [-]
    elements.i = np.deg2rad(33.3)  # [rad]
    elements.Omega = np.deg2rad(48.2)  # [rad]
    elements.omega = np.deg2rad(90.0)  # [rad]
    elements.f = 0.0  # [rad]
    position_N, velocity_N = orbitalMotion.elem2rv(earth.mu, elements)
    servicer.hub.r_CN_NInit = position_N
    servicer.hub.v_CN_NInit = velocity_N
    separation_m = 40.0  # [m] Along-track arc length
    elements.f += separation_m/elements.a
    target_position_N, target_velocity_N = orbitalMotion.elem2rv(earth.mu, elements)
    target.hub.r_CN_NInit = target_position_N
    target.hub.v_CN_NInit = target_velocity_N
    target.hub.sigma_BNInit = [0.0, -0.1, 0.2]  # [-] MRP
    target.hub.omega_BN_BInit = [0.01, -0.03, -0.03]  # [rad/s]

    radial_N = position_N/np.linalg.norm(position_N)
    normal_N = np.cross(position_N, velocity_N)
    normal_N /= np.linalg.norm(normal_N)
    dcm_HN = np.array([radial_N, np.cross(normal_N, radial_N), normal_N])
    sigma_R0R = np.array([np.tan(np.pi/8), 0.0, 0.0])  # [-] MRP: 90 deg offset
    dcm_BN = rbk.MRP2C(-sigma_R0R) @ dcm_HN
    servicer.hub.sigma_BNInit = rbk.C2MRP(dcm_BN)
    mean_motion = np.sqrt(earth.mu/elements.a**3)
    servicer.hub.omega_BN_BInit = dcm_BN @ (mean_motion*normal_N)

    wheel_factory = simIncludeRW.rwFactory()
    wheel_momentum = 50.0  # [N*m*s]
    wheel_speeds = [100.0, 200.0, 300.0]  # [RPM]
    for axis, speed in zip(np.eye(3), wheel_speeds):
        wheel_factory.create("Honeywell_HR16", axis.tolist(),
                             maxMomentum=wheel_momentum, Omega=speed,
                             RWModel=messaging.BalancedWheels)
    wheels = reactionWheelStateEffector.ReactionWheelStateEffector()
    wheel_factory.addToSpacecraft("servicerWheels", wheels, servicer)
    sim.AddModelToTask(task_name, wheels, 90)

    navigation = simpleNav.SimpleNav()
    navigation.ModelTag = "servicerNavigation"
    navigation.scStateInMsg.subscribeTo(servicer.scStateOutMsg)
    guidance = hillPoint.hillPoint()
    guidance.ModelTag = "inspectionHillPoint"
    guidance.transNavInMsg.subscribeTo(navigation.transOutMsg)
    tracking = attTrackingError.attTrackingError()
    tracking.ModelTag = "inspectionTrackingError"
    tracking.sigma_R0R = sigma_R0R
    tracking.attRefInMsg.subscribeTo(guidance.attRefOutMsg)
    tracking.attNavInMsg.subscribeTo(navigation.attOutMsg)
    vehicle_msg = messaging.VehicleConfigMsg().write(
        messaging.VehicleConfigMsgPayload(ISCPntB_B=inertia.flatten().tolist())
    )
    wheel_msg = wheel_factory.getConfigMessage()
    control = mrpFeedback.mrpFeedback()
    control.ModelTag = "inspectionAttitudeControl"
    control.K = 3.5  # [N*m] Gain multiplying dimensionless MRP error
    control.P = 30.0  # [N*m*s] Angular-rate feedback gain
    control.Ki = -1.0  # [N*m] Negative value disables integral feedback
    control.guidInMsg.subscribeTo(tracking.attGuidOutMsg)
    control.vehConfigInMsg.subscribeTo(vehicle_msg)
    control.rwParamsInMsg.subscribeTo(wheel_msg)
    control.rwSpeedsInMsg.subscribeTo(wheels.rwSpeedOutMsg)
    motor = rwMotorTorque.rwMotorTorque()
    motor.ModelTag = "inspectionWheelTorques"
    motor.controlAxes_B = np.eye(3).flatten().tolist()
    motor.vehControlInMsg.subscribeTo(control.cmdTorqueOutMsg)
    motor.rwParamsInMsg.subscribeTo(wheel_msg)
    wheels.rwMotorCmdInMsg.subscribeTo(motor.rwMotorTorqueOutMsg)
    for model, priority in [(navigation, 80), (guidance, 70), (tracking, 60),
                            (control, 50), (motor, 40)]:
        sim.AddModelToTask(task_name, model, priority)

    return servicer, target, wheels, {"vehicleConfigMsg": vehicle_msg, "rwConfigMsg": wheel_msg}


def run(
    show_images=True,
    *,
    mode="live",
    duration=120.0,  # [s]
    frame_interval=_DEFAULT_FRAME_INTERVAL_S,
    resolution=512,
    vizard_path=None,
    startup_timeout=30.0,  # [s]
    port=5556,
    output_dir=None,
    flowchart=None,
    gaussian=2.0,  # [-] Native camera noise scaling parameter
    blur=3,  # [pixel] Box-filter width
    dark_current=0.0,  # [-] Native camera dark-current scaling parameter
    salt_pepper=0.5,  # [-] Native camera bad-pixel scaling parameter
    cosmic_rays=0.0,  # [-] Native camera cosmic-ray parameter
    soft_blur=1.2,  # [pixel] Additional Gaussian standard deviation
    bloom_strength=0.6,  # [-] Additive highlight-halo gain
    bloom_radius=5.0,  # [pixel] Gaussian halo standard deviation
    bloom_threshold=0.65,  # [-] Normalized linear-light luminance
):
    """Run the inspection simulation and display/save three camera views.

    :param show_images: Display live sliders and images, then retain the final window.
    :param mode: ``live`` for interactive capture, ``headless`` for missing-frame checks
        and batch rendering on automatic launch, or ``offline`` for dynamics only.
    :param duration: Simulation duration in seconds; a multiple of frame_interval.
    :param frame_interval: BSK request interval in multiples of 0.1 s, default 0.2 s.
    :param resolution: Width and height of the square camera image in pixels.
    :param vizard_path: Executable or macOS application bundle to launch. With no path,
        both capture modes wait for a manual connection.
    :param startup_timeout: Wall-clock seconds per capture. The first deadline includes
        automatic launch or begins after a manual connection.
    :param port: Local Vizard DirectComm TCP port.
    :param output_dir: Optional empty/new directory for PNGs and frame metadata.
    :param flowchart: Optional message diagram path. Defaults to SVG when no extension is given.
    :param gaussian: Nonnegative native camera Gaussian-noise parameter.
    :param blur: Zero to disable, or a positive odd box-filter width in pixels.
    :param dark_current: Nonnegative native camera dark-current parameter.
    :param salt_pepper: Nonnegative native camera bad-pixel parameter.
    :param cosmic_rays: Nonnegative native camera cosmic-ray parameter.
    :param soft_blur: Additional Gaussian standard deviation in pixels.
    :param bloom_strength: Nonnegative highlight-halo gain; zero disables bloom.
    :param bloom_radius: Positive Gaussian halo standard deviation in pixels.
    :param bloom_threshold: Highlight threshold in normalized linear luminance.
    :return: Dictionary containing geometry histories, BSK request times for received
        frames (``bsk_request_times_s``, also available as ``frame_times_s``), and the
        last clean/degraded RGB, monochrome, and decoded ``depth_m`` arrays.
        Pixel histories are streamed to disk when ``output_dir`` is supplied.
    """
    if mode not in ("live", "headless", "offline"):
        raise ValueError("mode must be live, headless, or offline")
    if not np.isfinite([duration, frame_interval]).all() or frame_interval < _DYNAMICS_STEP_S:
        raise ValueError(f"duration and frame_interval must be finite and frame_interval "
                         f"must be at least {_DYNAMICS_STEP_S:g} s")
    step_ns = macros.sec2nano(_DYNAMICS_STEP_S)
    frame_ns = macros.sec2nano(frame_interval)
    duration_ns = macros.sec2nano(duration)
    if frame_ns % step_ns or duration_ns < frame_ns or duration_ns % frame_ns:
        raise ValueError(f"frame_interval must be a multiple of {_DYNAMICS_STEP_S:g} s and "
                         "duration a positive multiple of frame_interval")
    if not isinstance(resolution, int) or resolution < 8:
        raise ValueError("resolution must be an integer >= 8 pixels")
    if not isinstance(blur, int) or blur < 0 or (blur > 0 and blur % 2 == 0):
        raise ValueError("blur must be zero or a positive odd integer")
    filters = [gaussian, dark_current, salt_pepper, cosmic_rays]
    if not np.isfinite(filters).all() or min(filters) < 0:
        raise ValueError("camera degradation parameters must be finite and nonnegative")
    _validate_image_effects(soft_blur, bloom_strength, bloom_radius, bloom_threshold)
    if not isinstance(port, int) or not 1 <= port <= 65535:
        raise ValueError("port must be an integer from 1 to 65535")
    if mode == "offline" and (vizard_path is not None or output_dir is not None):
        raise ValueError("offline mode does not launch Vizard or save images")
    if not 0 < startup_timeout <= np.iinfo(np.int32).max / 1000:
        raise ValueError("startup_timeout must be positive and fit in a signed 32-bit millisecond interval")
    timeout_ms = int(np.ceil(startup_timeout * 1000))  # [ms]

    output_path = Path(output_dir).expanduser().resolve() if output_dir else None
    if output_path and output_path.exists() and any(output_path.iterdir()):
        raise FileExistsError(f"Output directory must be empty: {output_path}")
    if flowchart is not None:
        flowchart = Path(flowchart).expanduser().resolve()
        if not flowchart.suffix:
            flowchart = flowchart.with_suffix(".svg")
    chart_in_capture = _chart_in_capture(flowchart, output_path)

    for feature in ("vizInterface", "opNav"):
        if not hasBuildFeature(feature):
            raise RuntimeError(f"This demo requires Basilisk built with {feature} enabled.")
    from Basilisk.simulation import camera, vizInterface

    sim = SimulationBaseClass.SimBaseClass()
    task_name = "inspectionTask"
    process = sim.CreateNewProcess("inspectionProcess")
    # Vizard initializes ground tracks from two scene states. If the first regular
    # tick requests an image, send one earlier state before waiting for that image.
    initial_step_ns = step_ns // 2 if mode != "offline" and frame_ns == step_ns else step_ns
    process.addTask(sim.CreateNewTask(task_name, initial_step_ns))

    servicer, target, wheels, config_messages = _setup_formation(sim, task_name)

    # Give both Vizard cameras the same view of the target.
    viz = vizSupport.enableUnityVisualization(
        sim, task_name, [servicer, target],
        rwEffectorList=[wheels, None],
        liveStream=mode != "offline",
        # saveFile=__file__,
    )
    aura = vizInterface.CustomModel()
    aura.modelPath = str(Path(__file__).resolve().parent / "dataForExamples" / "Aura_27.obj")
    aura.simBodiesToModify = vizInterface.StringVector([target.ModelTag])
    aura.rotation = np.deg2rad([180.0, 0.0, -90.0]).tolist()  # [rad] Align the mesh to the target body axes.
    aura.scale = [1.0, 1.0, 1.0]
    aura.shader = 1  # Unity Standard Shader
    viz.settings.customModelList = vizInterface.CustomModelConfig([aura])
    viz.reqComAddress = "127.0.0.1"
    viz.reqPortNumber = str(port)
    viz.startupTimeoutMs = timeout_ms
    viz.deferConnection = vizard_path is not None
    viz.saveCameraImagesInVizard = False
    viz.settings.skyBox = "black"
    viz.settings.ambient = 0.01  # [-] Scene ambient light
    viz.settings.spacecraftShadowBrightness = 0.0  # [-] Disable ambient fill on spacecraft
    viz.settings.sunIntensity = 2.0  # [-] Directional-light intensity multiplier
    viz.settings.orbitLinesOn = -1
    viz.settings.trueTrajectoryLinesOn = -1
    viz.settings.viewCameraViewHUD = 1
    camera_position_B = np.array([0.0, 0.0, 2.0])  # [m]
    camera_geometry = dict(
        parentName=servicer.ModelTag,
        fieldOfView=np.deg2rad(20.0),  # [rad]
        resolution=[resolution, resolution],
        cameraPos_B=camera_position_B.tolist(), sigma_CB=[0.0, 0.0, 0.0],
        skyBox="black", postProcessingOn=-1, showHUDElementsInImage=-1,
    )
    camera_config, camera_msg = vizSupport.createCameraConfigMsg(viz, cameraID=_COLOR_CAMERA_ID, **camera_geometry)
    depth_config, depth_msg = vizSupport.createCameraConfigMsg(
        viz, cameraID=_DEPTH_CAMERA_ID, renderMode=1,
        depthMapClippingPlanes=list(_DEPTH_CLIP_M), **camera_geometry)
    for config, msg in ((camera_config, camera_msg), (depth_config, depth_msg)):
        config.isOn = 1
        config.renderRate = frame_ns  # [ns] Same integer interval as the capture loop.
        msg.write(config)
    degraded_camera = camera.Camera()
    degraded_camera.ModelTag = "degradedInspectionCamera"
    degraded_camera.imageInMsg.subscribeTo(viz.opnavImageOutMsgs[0])
    degraded_camera.gaussian = gaussian
    degraded_camera.blurParam = blur
    degraded_camera.darkCurrent = dark_current
    degraded_camera.saltPepper = salt_pepper
    degraded_camera.cosmicRays = cosmic_rays
    # Run after vizMessenger (default priority -1) to process its frame in the same tick.
    sim.AddModelToTask(task_name, degraded_camera, -10)

    def save_flowchart():
        """Write the configured message graph to its requested destination."""
        sim.ShowMessageConnectionFigure(
            renderer="svg" if flowchart.suffix.lower() == ".svg" else "graphviz",
            fileName=str(flowchart),
            graphvizFormat=flowchart.suffix.lstrip("."),
            extraMessages={**config_messages,
                           "cameraConfigMsg": camera_msg, "depthCameraConfigMsg": depth_msg},
            includeUnlinked=False,
        )

    if flowchart is not None and not chart_in_capture:
        save_flowchart()
    results = {"time_s": [], "range_m": [], "boresight_error_deg": [],
               "target_sigma": [], "bsk_request_times_s": [], "clean": None,
               "degraded": None, "monochrome": None, "depth_m": None, "field_of_view_rad": camera_config.fieldOfView}
    effect_settings = {"gaussian": gaussian, "blur": blur, "dark_current": dark_current,
                       "salt_pepper": salt_pepper, "cosmic_rays": cosmic_rays, "soft_blur": soft_blur,
                       "bloom_strength": bloom_strength, "bloom_radius": bloom_radius,
                       "bloom_threshold": bloom_threshold}
    figure = None
    controls = None
    last_frame_effects = None
    renderer = None
    has_usable_depth = False
    missing_times_ns = []
    stopped_by_user = False
    try:
        if mode != "offline":
            print(f"Vizard connection: -directComm tcp://127.0.0.1:{port}", flush=True)
            if show_images or output_path:
                figure = plt.figure(figsize=(15, 8) if show_images else (15, 6))
                artists, status, controls = _create_comparison_figure(figure, resolution, effect_settings, show_images)

        sim.InitializeSimulation()
        if vizard_path is not None:
            deadline = time.monotonic() + startup_timeout
            viz.setCommunicationDeadline(timeout_ms)
            renderer = _launch_vizard(vizard_path, mode, port)
            _wait_for_vizard(viz, renderer, port, deadline)
        for frame_number, stop_ns in enumerate(range(frame_ns, duration_ns + 1, frame_ns), start=1):
            if figure is not None and show_images and not plt.fignum_exists(figure.number):
                stopped_by_user = True
                break
            if renderer is not None and renderer.poll() is not None:
                raise RuntimeError(f"Vizard exited with status {renderer.returncode}.")
            # Only automatic launch shares its startup deadline with the first frame.
            if mode != "offline" and (renderer is None or results["bsk_request_times_s"]):
                viz.setCommunicationDeadline(timeout_ms)
            # GUI callbacks run between simulation chunks. Freeze one set of
            # values for native noise, Python image effects, and exported metadata.
            frame_effects = effect_settings.copy()
            degraded_camera.gaussian = frame_effects["gaussian"]
            sim.ConfigureStopTime(stop_ns)
            try:
                sim.ExecuteSimulation()
            except BasiliskError as error:
                if renderer is not None and renderer.poll() is not None:
                    raise RuntimeError(f"Vizard exited with status {renderer.returncode} during capture.") from error
                raise
            if frame_number == 1 and initial_step_ns != step_ns:
                process.updateTaskPeriod(task_name, step_ns)
            servicer_state = servicer.scStateOutMsg.read()
            target_state = target.scStateOutMsg.read()
            dcm_BN = rbk.MRP2C(servicer_state.sigma_BN)
            relative_B = dcm_BN @ (np.array(target_state.r_BN_N) - servicer_state.r_BN_N)
            camera_relative_B = relative_B - camera_position_B
            range_m = np.linalg.norm(camera_relative_B)
            error_deg = np.rad2deg(np.arccos(np.clip(camera_relative_B[2]/range_m, -1.0, 1.0)))
            results["time_s"].append(stop_ns*macros.NANO2SEC)
            results["range_m"].append(range_m)
            results["boresight_error_deg"].append(error_deg)
            results["target_sigma"].append(target_state.sigma_BN)
            if mode == "offline":
                continue
            clean_payload = viz.opnavImageOutMsgs[0].read()
            degraded_payload = degraded_camera.imageOutMsg.read()
            depth_payload = viz.opnavImageOutMsgs[1].read()
            frames = synchronized_frames(clean_payload, degraded_payload, depth_payload, stop_ns)
            if mode == "headless" and frames is None:
                missing_times_ns.append(stop_ns)
            elif frames is not None:
                last_frame_effects = frame_effects
                request_time_s = stop_ns*macros.NANO2SEC
                results["bsk_request_times_s"].append(request_time_s)
                clean, filtered, packed_depth = frames
                clean, degraded, mono = camera_views(clean, filtered, soft_blur=frame_effects["soft_blur"],
                                                      bloom_strength=frame_effects["bloom_strength"],
                                                      bloom_radius=frame_effects["bloom_radius"],
                                                      bloom_threshold=frame_effects["bloom_threshold"])
                depth_m = decode_depth(packed_depth, *_DEPTH_CLIP_M)
                has_usable_depth = has_usable_depth or np.isfinite(depth_m).any()
                results.update(clean=clean, degraded=degraded, monochrome=mono, depth_m=depth_m)
                if output_path:
                    _save_frame(output_path, frame_number, results, packed_depth, frame_effects)
                if figure is not None:
                    for artist, pixels in zip(artists, (clean, mono, depth_m)):
                        artist.set_data(pixels)
                    status.set_text(f"BSK request time = {request_time_s:.1f} s | frame {frame_number} | "
                                    f"camera range = {range_m:.1f} m")
                    if show_images:
                        figure.canvas.draw_idle()
            if figure is not None and show_images:
                plt.pause(0.001)  # [s] Service GUI events between simulation chunks

        if mode == "live" and not results["bsk_request_times_s"] and not stopped_by_user:
            raise RuntimeError("No camera frames received. Check Vizard playback and the camera configuration.")
        if controls is not None:
            sliders, reset_button, control_status = controls
            for name, slider in sliders.items():
                if last_frame_effects is not None:
                    slider.set_val(last_frame_effects[name])
                slider.set_active(False)
            reset_button.set_active(False)
            control_status.set_text("Simulation stopped. Controls show the last frame's settings; close to exit.")
        if output_path and figure is not None and results["bsk_request_times_s"]:
            figure.savefig(output_path / "comparison.png", dpi=150)
            if chart_in_capture:
                save_flowchart()
        capture_errors = []
        if missing_times_ns:
            times = ", ".join(f"{ns * macros.NANO2SEC:.1f} s" for ns in missing_times_ns)
            capture_errors.append(f"Incomplete headless capture. Missing camera frames at {times}.")
        if results["bsk_request_times_s"] and not has_usable_depth:
            capture_errors.append("No usable depth in any received frame. "
                                  "Check the Vizard depth camera and its clipping planes.")
        if capture_errors:
            raise RuntimeError(" ".join(capture_errors))
        print(f"Finished: received color and depth at {len(results['bsk_request_times_s'])} BSK request times.", flush=True)
        if figure is not None and show_images and plt.fignum_exists(figure.number):
            plt.show(block=True)
    finally:
        if mode != "offline":
            viz.closeConnection()
        if figure is not None:
            plt.close(figure)
        if renderer is not None and renderer.poll() is None:
            renderer.terminate()
            try:
                renderer.wait(timeout=5.0)  # [s]
            except subprocess.TimeoutExpired:
                renderer.kill()
                renderer.wait()
    for key in ("time_s", "range_m", "boresight_error_deg", "target_sigma", "bsk_request_times_s"):
        results[key] = np.asarray(results[key])
    results["frame_times_s"] = results["bsk_request_times_s"]
    return results


def main():
    """Parse command-line settings and run the camera inspection demo."""
    parser = argparse.ArgumentParser(
        description="View a nearby satellite in raw color, degraded monochrome, and depth."
    )
    parser.add_argument("--mode", choices=("live", "headless", "offline"), default="live",
                        help="Use live capture (default), headless capture with missing-frame checks and "
                             "batch rendering when launched with --vizard, or offline dynamics only")
    parser.add_argument("--vizard", dest="vizard_path", metavar="PATH",
                        help="Launch this executable or macOS .app bundle. Without it, live and headless "
                             "capture wait for a manual Vizard connection")
    parser.add_argument("--startup-timeout", type=float, default=30.0,  # [s]
                        help="Seconds per capture, including automatic startup for the first frame (default: 30)")
    parser.add_argument("--port", type=int, default=5556, help="Local Vizard DirectComm port")
    parser.add_argument("--duration", type=float, default=120.0, help="Simulation duration [s]")  # [s]
    parser.add_argument("--frame-interval", type=float, default=_DEFAULT_FRAME_INTERVAL_S,
                        help=f"BSK request interval in multiples of {_DYNAMICS_STEP_S:g} s (default: %(default)g s)")
    parser.add_argument("--resolution", type=int, default=512, help="Square image width/height [pixel]")
    parser.add_argument("--gaussian", type=float, default=2.0, help="Native Gaussian-noise parameter")  # [-]
    parser.add_argument("--blur", type=int, default=3, help="Odd box-filter width; 0 disables [pixel]")  # [pixel]
    parser.add_argument("--dark-current", type=float, default=0.0, help="Native dark-current parameter")  # [-]
    parser.add_argument("--salt-pepper", type=float, default=0.5, help="Native bad-pixel parameter")  # [-]
    parser.add_argument("--cosmic-rays", type=float, default=0.0, help="Native cosmic-ray parameter")  # [-]
    parser.add_argument("--soft-blur", type=float, default=1.2, help="Gaussian blur sigma [pixel]")  # [pixel]
    parser.add_argument("--bloom-strength", type=float, default=0.6, help="Halo gain; 0 disables bloom")  # [-]
    parser.add_argument("--bloom-radius", type=float, default=5.0, help="Gaussian halo sigma [pixel]")  # [pixel]
    parser.add_argument("--bloom-threshold", type=float, default=0.65, help="Linear highlight threshold [0, 1]")  # [-]
    parser.add_argument("--output-dir", type=Path, help="Save camera and packed depth PNGs, frames.csv, and comparison.png")
    parser.add_argument("--flowchart", type=Path, metavar="FILE", help="Save the message graph, e.g. flow.svg")
    parser.add_argument("--no-show", dest="show_images", action="store_false",
                        help="Hide the Python comparison window and sliders in either capture mode")
    arguments = parser.parse_args()
    run(**vars(arguments))


if __name__ == "__main__":
    main()
