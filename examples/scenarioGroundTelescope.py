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

"""
Overview
--------

A spacecraft passes above the horizon for nearly 14 minutes, yet the telescope
tracks it for only about 5 minutes. This example shows how sunlight, the
direction of the Sun and the time needed to slew the mount shorten an
observing window.

Run the example from ``basilisk/examples`` to display the figure. When you
close the plot window, the script prints the times of the state changes
and the reasons the mount waits.

.. code-block:: bash

    python3 scenarioGroundTelescope.py

Simulation setup
----------------

The default pass starts at 01:35 UTC on January 1, 2025, at a station near
Boulder, Colorado. The simulation runs for 1200 s with a 0.05 s time step.
SPICE supplies Earth's orientation and the Sun's position. ``DemoTarget``
constructs a circular low Earth orbit with a radius of 7000 km so that the
spacecraft moves away from the Sun in the station's sky and enters Earth's
shadow during the pass. All positions use Earth-centered J2000 axes.

At each time step, :ref:`groundLocation <groundLocation>` computes the
target's azimuth, elevation and angular rates. It grants access when the
target is above the horizon. The :ref:`eclipse <eclipse>` module computes
the fraction of the solar disk visible from the spacecraft.

The :ref:`groundOpticalVisibility <groundOpticalVisibility>` module opens
the optical gate when all three conditions hold.

* The Sun is at least 12 degrees below the station's horizon.
* The target is at least 30 degrees from the Sun as seen from the station.
* At least 99 percent of the solar disk is visible from the spacecraft.

The :ref:`groundTelescope <groundTelescope>` mount needs both access and an
open optical gate to move. It can slew at up to 0.1 rad/s on each axis.
Once the pointing and angular rate errors are within tolerance, it reports
``TRACKING``.

Recording the pass
------------------

The script schedules the models and their recorders on a single task.
Higher priorities run first, so the mount uses the current access and
visibility messages. The recorders run last and sample the same time step.

For published outputs, use a message recorder such as
``telescope.azimuthOutMsg.recorder()``. For diagnostics available through
getters, use a module logger such as ``telescope.logger(["status", "reason"])``.
The script calls ``ExecuteSimulation()`` once, then reads the recorded
histories and uses the recorder timestamps for the time axis.

Reading the pass
----------------

The left column compares the mount and target directions. The plot shows
the target azimuth nearest the mount within its travel limits. On longer
runs, a break in the target line marks a change of one whole turn in the
plotted angle. The right column shows the three optical conditions and the
intervals when the target is above the horizon, the optical gate is open
and the mount is tracking.

.. image:: /_images/Scenarios/scenarioGroundTelescope1.svg
   :align: center
   :width: 100%
   :alt: The telescope begins slewing after target rise and stops tracking at eclipse entry, well before the target sets.

* **173 s** — The spacecraft rises. The station is dark enough, but the
  target is still too close to the Sun in the sky.
* **292 s** — The Sun separation reaches 30 degrees. The mount starts
  slewing and the pointing error drops rapidly.
* **316 s** — The mount acquires the target and starts tracking.
* **622 s** — Earth begins to obscure enough of the Sun to close the
  optical gate. The mount holds its last angles while the target continues
  to move, so the plotted pointing error grows again.
* **998 s** — The spacecraft sets below the horizon.

To see how partial eclipse affects the end of the observing window, run
the example again with a lower illumination threshold.

.. code-block:: python

    import scenarioGroundTelescope

    scenarioGroundTelescope.run(show_plots=True, min_illumination_fraction=0.6)
"""

import math
from contextlib import contextmanager

import matplotlib.pyplot as plt
import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import eclipse, groundLocation
from Basilisk.simulation.groundOpticalVisibility import GroundOpticalVisibility
from Basilisk.simulation.groundTelescope import GroundTelescope
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody

DEFAULT_STATION_LATITUDE = math.radians(40.015)  # [rad] Boulder-area station
DEFAULT_STATION_LONGITUDE = math.radians(-105.2705)  # [rad] east-positive longitude


class DemoTarget(sysModel.SysModel):
    """Publish an analytic circular target in a fixed inertial orbit plane.

    The initial plane uses the station and SPICE Sun geometry to construct a
    near-overhead pass heading away from the Sun. It is a synthetic target,
    not the ephemeris of an actual cataloged spacecraft.
    """

    def __init__(self, latitude, longitude, initial_phase):
        super().__init__()
        self.ModelTag = "demoTarget"
        self.spacecraftOutMsg = messaging.SCStatesMsg()
        self.earthInMsg = messaging.SpicePlanetStateMsgReader()
        self.sunInMsg = messaging.SpicePlanetStateMsgReader()
        self.initialPhase = initial_phase  # [rad] position within the fixed orbit plane
        self.stationUpFixed = np.array(
            [
                math.cos(latitude) * math.cos(longitude),
                math.cos(latitude) * math.sin(longitude),
                math.sin(latitude),
            ]
        )  # [-] spherical station normal in IAU_EARTH coordinates
        self.radial = None
        self.tangent = None

    def Reset(self, CurrentSimNanos):
        """Reconstruct the fixed orbit plane at the first scheduled update.

        :param CurrentSimNanos: Simulation time [ns].
        """
        self.radial = None
        self.tangent = None

    def UpdateState(self, CurrentSimNanos):
        """Write target state after SPICE has published the current states.

        :param CurrentSimNanos: Current simulation time [ns].
        """
        if self.radial is None:
            if not (
                self.earthInMsg.isLinked()
                and self.sunInMsg.isLinked()
                and self.earthInMsg.isWritten()
                and self.sunInMsg.isWritten()
            ):
                raise ValueError("Schedule SPICE before DemoTarget")
            earth = self.earthInMsg()
            up = np.array(earth.J20002Pfix).T @ self.stationUpFixed
            sun = np.array(self.sunInMsg().PositionVector) - np.array(
                earth.PositionVector
            )
            sun /= np.linalg.norm(sun)
            tangent = -(sun - np.dot(sun, up) * up)
            length = np.linalg.norm(tangent)
            if length < 1e-10:
                raise ValueError("Choose an epoch away from solar zenith or nadir")
            self.tangent = tangent / length
            normal = np.cross(up, self.tangent)
            cross_track = math.radians(2.0)  # [rad] avoid an exact zenith crossing
            self.radial = math.cos(cross_track) * up + math.sin(cross_track) * normal
        now = CurrentSimNanos * 1e-9  # [s]
        radius = 7000e3  # [m]
        mu = 3.986004418e14  # [m^3/s^2]
        phase = self.initialPhase + math.sqrt(mu / radius**3) * now  # [rad]
        speed = math.sqrt(mu / radius)  # [m/s]
        state = messaging.SCStatesMsgPayload()
        state.r_BN_N = (
            radius * (math.cos(phase) * self.radial + math.sin(phase) * self.tangent)
        ).tolist()  # [m]
        state.v_BN_N = (
            speed * (-math.sin(phase) * self.radial + math.cos(phase) * self.tangent)
        ).tolist()  # [m/s]
        self.spacecraftOutMsg.write(state, CurrentSimNanos, self.moduleID)


@contextmanager
def spice_ephemeris(utc_start):
    """Load registered SPICE kernels and release them even if execution fails.

    :param utc_start: Start epoch as a SPICE-compatible UTC string.
    """
    factory = simIncludeGravBody.gravBodyFactory()
    try:
        spice = factory.createSpiceInterface(
            time=utc_start,
            spicePlanetNames=["earth", "sun"],
            spicePlanetFrames=["IAU_EARTH", "IAU_SUN"],
        )
        if not spice.SPICELoaded:
            raise RuntimeError("Required SPICE kernels could not be loaded")
        spice.zeroBase = "earth"
        spice.referenceBase = "J2000"
        yield spice
    finally:
        factory.unloadSpiceKernels()


def run(show_plots=True, **kwargs):
    """Simulate the pass and return the figure used in the example documentation.

    :param show_plots: Display the figure interactively if true.
    :param kwargs: Optional settings accepted by :func:`run_with_diagnostics`.
    :return: Dictionary mapping the documentation figure name to the Matplotlib figure.
    """
    _, _, figure = run_with_diagnostics(show_plots, **kwargs)
    plt.close(figure)
    return {"scenarioGroundTelescope1": figure}


def run_with_diagnostics(
    show_plots=True,
    *,
    duration=1200.0,  # [s]
    step=0.05,  # [s]
    min_illumination_fraction=0.99,  # [-]
    utc_start="2025 JAN 01 01:35:00.000 (UTC)",
    station_latitude=DEFAULT_STATION_LATITUDE,
    station_longitude=DEFAULT_STATION_LONGITUDE,
    station_altitude=1600.0,  # [m] above the spherical reference surface
    initial_phase=-0.6,  # [rad] start before rise; negative is the approach side
):
    """Simulate the pass and retain the telescope and time histories for analysis.

    :param show_plots: Display the plot interactively if true.
    :param duration: Positive run duration [s], an integer multiple of step.
    :param step: Positive task period [s], rounded to the nearest nanosecond.
    :param min_illumination_fraction: Minimum unocculted Sun disk fraction [-].
    :param utc_start: Start epoch as a SPICE-compatible UTC string.
    :param station_latitude: Spherical station latitude [rad].
    :param station_longitude: Station longitude, positive east [rad].
    :param station_altitude: Station altitude above the spherical surface [m].
    :param initial_phase: Initial target phase in its fixed orbit plane [rad].
    :return: Telescope model, log dictionary and Matplotlib figure. The log
        contains one sample per task update, including the initial time,
        and a ``configuration`` entry describing the pass.
    """
    if not all(math.isfinite(value) and value > 0 for value in (duration, step)):
        raise ValueError("Duration and step must be positive and finite")
    step_ns = macros.sec2nano(step)
    if step_ns == 0:
        raise ValueError("Task period rounds to zero nanoseconds")
    intervals = round(duration / step)
    if intervals < 1 or not math.isclose(intervals * step, duration, abs_tol=1e-9):
        raise ValueError("Duration must be an integer multiple of step")
    if (
        not all(
            math.isfinite(x)
            for x in (station_latitude, station_longitude, station_altitude)
        )
        or not -math.pi / 2 <= station_latitude <= math.pi / 2
        or station_altitude <= -6378.137e3
    ):  # [m] station radius must be positive
        raise ValueError("Invalid spherical station location")
    if not math.isfinite(initial_phase):
        raise ValueError("Initial target phase must be finite")

    sim = SimulationBaseClass.SimBaseClass()
    task_name = "groundTelescopeTask"
    process = sim.CreateNewProcess("groundTelescopeProcess")
    process.addTask(sim.CreateNewTask(task_name, step_ns))

    # Schedule the producers first, then the optical gate and the mount.
    with spice_ephemeris(utc_start) as spice:
        earth_msg, sun_msg = spice.planetStateOutMsgs
        sim.AddModelToTask(task_name, spice, 50)

        target = DemoTarget(station_latitude, station_longitude, initial_phase)
        target.earthInMsg.subscribeTo(earth_msg)
        target.sunInMsg.subscribeTo(sun_msg)
        sim.AddModelToTask(task_name, target, 40)

        station = groundLocation.GroundLocation()
        station.ModelTag = "stationGeometry"
        station.planetRadius = 6378.137e3  # [m]
        station.minimumElevation = 0.0  # [rad] horizon-only geometric access
        station.specifyLocation(station_latitude, station_longitude, station_altitude)
        station.planetInMsg.subscribeTo(earth_msg)
        station.addSpacecraftToModel(target.spacecraftOutMsg)
        sim.AddModelToTask(task_name, station, 30)

        eclipse_model = eclipse.Eclipse()
        eclipse_model.ModelTag = "targetEclipse"
        eclipse_model.sunInMsg.subscribeTo(sun_msg)
        eclipse_model.addPlanetToModel(earth_msg)
        eclipse_model.addSpacecraftToModel(target.spacecraftOutMsg)
        sim.AddModelToTask(task_name, eclipse_model, 30)

        visibility = GroundOpticalVisibility()
        visibility.setMinIlluminationFraction(min_illumination_fraction)
        visibility.groundStateInMsg.subscribeTo(station.currentGroundStateOutMsg)
        visibility.targetStateInMsg.subscribeTo(target.spacecraftOutMsg)
        visibility.sunInMsg.subscribeTo(sun_msg)
        visibility.eclipseInMsg.subscribeTo(eclipse_model.eclipseOutMsgs[0])
        sim.AddModelToTask(task_name, visibility, 20)

        telescope = GroundTelescope()
        telescope.setAzimuthLimits([-2 * math.pi, 2 * math.pi])  # [rad]
        telescope.accessInMsg.subscribeTo(station.accessOutMsgs[0])
        telescope.visibilityInMsg.subscribeTo(visibility.visibilityOutMsg)
        sim.AddModelToTask(task_name, telescope, 10)

        # Record the published messages at the task rate.
        access_rec = station.accessOutMsgs[0].recorder()
        azimuth_rec = telescope.azimuthOutMsg.recorder()
        elevation_rec = telescope.elevationOutMsg.recorder()
        gate_rec = visibility.visibilityOutMsg.recorder()
        sun_rec = sun_msg.recorder()
        earth_rec = earth_msg.recorder()

        # Log the remaining diagnostics through the modules' getters.
        mount_log = telescope.logger(["status", "reason"])
        optical_log = visibility.logger(
            [
                "sunElevation",
                "sunSeparation",
                "illuminationFraction",
                "phaseAngle",
                "darkEnough",
                "sunSeparated",
                "illuminatedEnough",
                "inputsValid",
                "reason",
            ]
        )
        # The default priority places all recorders after the mount.
        for recorder in (
            access_rec,
            azimuth_rec,
            elevation_rec,
            gate_rec,
            sun_rec,
            earth_rec,
            mount_log,
            optical_log,
        ):
            sim.AddModelToTask(task_name, recorder)

        sim.InitializeSimulation()
        sim.ConfigureStopTime(intervals * step_ns)  # [ns] Use the rounded task period.
        sim.ExecuteSimulation()

    # All recorders sample the same task, starting at simulation time zero.
    histories = {
        "time": access_rec.times() / 1_000_000_000,  # [s]
        "azimuth": azimuth_rec.theta,
        "elevation": elevation_rec.theta,
        "azimuth_rate": azimuth_rec.thetaDot,
        "elevation_rate": elevation_rec.thetaDot,
        "target_azimuth": access_rec.azimuth,
        "target_elevation": access_rec.elevation,
        "has_access": access_rec.hasAccess.astype(bool),
        "visible": gate_rec.deviceStatus.astype(bool),
        "status": mount_log.status,
        "reason": mount_log.reason,
        "sun_elevation": optical_log.sunElevation,
        "sun_separation": optical_log.sunSeparation,
        "illumination_fraction": optical_log.illuminationFraction,
        "phase_angle": optical_log.phaseAngle,
        "dark_enough": optical_log.darkEnough,
        "sun_separated": optical_log.sunSeparated,
        "illuminated_enough": optical_log.illuminatedEnough,
        "inputs_valid": optical_log.inputsValid,
        "visibility_reason": optical_log.reason,
        "sun_position": sun_rec.PositionVector,
        "earth_dcm": earth_rec.J20002Pfix,
    }
    log = {name: values.tolist() for name, values in histories.items()}

    # Plot the separation even while the mount is waiting and getPointingError() is NaN.
    mount_angles = zip(log["azimuth"], log["elevation"])
    target_angles = zip(log["target_azimuth"], log["target_elevation"])
    log["error"] = list(
        map(GroundTelescope.angularSeparation, mount_angles, target_angles)
    )
    log["configuration"] = {
        "utc_start": utc_start,
        "station_latitude": station_latitude,
        "station_longitude": station_longitude,
        "station_altitude": station_altitude,
        "initial_phase": initial_phase,
        "duration": log["time"][-1],
        "step": step_ns / 1_000_000_000,
        "reference_frame": "J2000",
        "origin": "earth",
        "earth_fixed_frame": "IAU_EARTH",
    }
    figure = _plot_pass(log, telescope, visibility)
    if show_plots:
        plt.show(block=True)
    return telescope, log, figure


def _plot_pass(log, telescope, visibility):
    """Plot the recorded mount motion and the optical thresholds for this pass."""
    figure, grid = plt.subplots(4, 2, figsize=(15, 10), sharex=True)
    azimuth_axis, elevation_axis, error_axis, state_axis = grid[:, 0]
    sun_axis, illumination_axis, separation_axis, windows_axis = grid[:, 1]
    time = log["time"]  # [s]

    # Compare equivalent azimuths on each pass. The station's original angle
    # is always reachable within this example's travel range of +/- one turn.
    azimuth = np.asarray(log["target_azimuth"])  # [rad]
    turns = np.rint((log["azimuth"] - azimuth) / math.tau)
    nearest = azimuth + turns * math.tau  # [rad]
    lower, upper = telescope.getAzimuthLimits()  # [rad]
    target_azimuth = np.where((lower <= nearest) & (nearest <= upper), nearest, azimuth)

    # Break the line at a change of turn without dropping any recorded samples.
    breaks = np.flatnonzero(np.abs(np.diff(target_azimuth)) > math.pi) + 1
    azimuth_axis.plot(time, np.degrees(log["azimuth"]), label="Mount")
    azimuth_axis.plot(
        np.insert(time, breaks, np.nan),
        np.insert(np.degrees(target_azimuth), breaks, np.nan),
        "--",
        label="Target",
    )
    azimuth_axis.set_ylabel("Azimuth [deg]")
    azimuth_axis.legend(loc="lower right")

    elevation_axis.plot(time, np.degrees(log["elevation"]), label="Mount")
    elevation_axis.plot(time, np.degrees(log["target_elevation"]), "--", label="Target")
    elevation_axis.axhline(0.0, linestyle=":", color="tab:red", label="Horizon")
    elevation_axis.set_ylabel("Elevation [deg]")
    elevation_axis.legend(loc="upper left")

    error_axis.plot(time, np.degrees(log["error"]))
    error_axis.set_ylabel("Pointing error [deg]")

    for axis, values, limit, label in (
        (
            sun_axis,
            np.degrees(log["sun_elevation"]),
            math.degrees(visibility.getMaxSunElevation()),
            "Sun elevation [deg]",
        ),
        (
            illumination_axis,
            log["illumination_fraction"],
            visibility.getMinIlluminationFraction(),
            "Sunlight fraction [-]",
        ),
        (
            separation_axis,
            np.degrees(log["sun_separation"]),
            math.degrees(visibility.getMinSunSeparation()),
            "Sun separation [deg]",
        ),
    ):
        axis.plot(time, values)
        axis.axhline(limit, linestyle="--", color="tab:red", label="Threshold")
        axis.set_ylabel(label)
        axis.legend(loc="best")

    # Give overlapping intervals separate rows so the slew time is visible.
    windows = {
        "Above horizon": log["has_access"],
        "Optical gate": log["visible"],
        "Tracking": np.array(log["status"]) == "TRACKING",
    }
    # An interval still open at the last sample ends at the simulation stop time.
    edge_times = np.append(time, time[-1])  # [s]
    for row, active in enumerate(windows.values()):
        edges = np.flatnonzero(np.diff(active, prepend=False, append=False))
        starts, stops = edge_times[edges].reshape(-1, 2).T  # [s]
        windows_axis.barh(row, stops - starts, left=starts, height=0.6)
    windows_axis.set_yticks(range(len(windows)), list(windows))
    windows_axis.set_ylim(len(windows) - 0.5, -0.5)
    windows_axis.grid(axis="x", alpha=0.3)

    states = ["IDLE", "WAITING", "SLEWING", "TRACKING"]
    state_axis.step(time, [states.index(state) for state in log["status"]], where="post")
    state_axis.set_yticks(range(len(states)), states)
    state_axis.set_ylim(-0.2, 3.2)
    state_axis.set_ylabel("Mount state")
    for axis in grid[-1]:
        axis.set_xlabel("Simulation time [s]")
    figure.suptitle("Ground telescope: access, optical visibility, and eclipse")
    figure.tight_layout()
    return figure


if __name__ == "__main__":
    model, diagnostics, _ = run_with_diagnostics(show_plots=True)
    previous = None
    for time, status, reason in zip(
        diagnostics["time"], diagnostics["status"], diagnostics["reason"]
    ):
        if (status, reason) != previous:
            print(f"{time:7.2f} s: {status} ({reason or 'available'})")
            previous = status, reason
    print(f"Final mount state is {model.getStatus()}.")
    print(f"Access input linked = {model.accessInMsg.isLinked()}")
