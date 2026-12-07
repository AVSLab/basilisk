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

"""Track a circular LEO target until real eclipse geometry closes visibility.

Earth orientation and the Sun position come from SPICE at a fixed UTC epoch.
A fixed station near Boulder Colorado starts with the Sun about 20 degrees below its
horizon. An analytic target starts below the horizon, rises into an observing
window, enters Earth's shadow, and sets during the 1200-second default run.
All positions use Earth-centered J2000 axes.
Run directly to display tracking and observing-condition diagnostics.
"""

import math
from collections import defaultdict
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


def run(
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
    """Return the telescope, diagnostic logs, and matplotlib figure.

    :param show_plots: Display the plot interactively if true.
    :param duration: Positive run duration [s], an integer multiple of step.
    :param step: Positive task period [s], rounded to the nearest nanosecond.
    :param min_illumination_fraction: Minimum unocculted Sun disk fraction [-].
    :param utc_start: Start epoch as a SPICE-compatible UTC string.
    :param station_latitude: Spherical station latitude [rad].
    :param station_longitude: Station longitude, positive east [rad].
    :param station_altitude: Station altitude above the spherical surface [m].
    :param initial_phase: Initial target phase in its fixed orbit plane [rad].
    :return: Telescope model, log dictionary, and figure.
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
    with spice_ephemeris(utc_start) as spice:
        return _run(
            show_plots,
            intervals,
            step_ns,
            min_illumination_fraction,
            utc_start,
            station_latitude,
            station_longitude,
            station_altitude,
            initial_phase,
            spice,
        )


def _run(
    show_plots,
    intervals,
    step_ns,
    min_illumination_fraction,
    utc_start,
    station_latitude,
    station_longitude,
    station_altitude,
    initial_phase,
    spice,
):
    """Execute the connected scenario while its SPICE kernels remain loaded."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("groundTelescopeProcess")
    process.addTask(sim.CreateNewTask("groundTelescopeTask", step_ns))
    earth_msg, sun_msg = spice.planetStateOutMsgs
    target = DemoTarget(station_latitude, station_longitude, initial_phase)
    target.earthInMsg.subscribeTo(earth_msg)
    target.sunInMsg.subscribeTo(sun_msg)
    station = groundLocation.GroundLocation()
    station.ModelTag = "stationGeometry"
    station.planetRadius = 6378.137e3  # [m]
    station.minimumElevation = 0.0  # [rad] horizon-only geometric access
    station.specifyLocation(station_latitude, station_longitude, station_altitude)
    station.planetInMsg.subscribeTo(earth_msg)
    station.addSpacecraftToModel(target.spacecraftOutMsg)

    eclipse_model = eclipse.Eclipse()
    eclipse_model.ModelTag = "targetEclipse"
    eclipse_model.sunInMsg.subscribeTo(sun_msg)
    eclipse_model.addPlanetToModel(earth_msg)
    eclipse_model.addSpacecraftToModel(target.spacecraftOutMsg)

    visibility = GroundOpticalVisibility()
    visibility.minIlluminationFraction = min_illumination_fraction
    visibility.groundStateInMsg.subscribeTo(station.currentGroundStateOutMsg)
    visibility.targetStateInMsg.subscribeTo(target.spacecraftOutMsg)
    visibility.sunInMsg.subscribeTo(sun_msg)
    visibility.eclipseInMsg.subscribeTo(eclipse_model.eclipseOutMsgs[0])

    telescope = GroundTelescope()
    telescope.azimuthLimits = [-2 * math.pi, 2 * math.pi]  # [rad]
    telescope.accessInMsg.subscribeTo(station.accessOutMsgs[0])
    telescope.visibilityInMsg.subscribeTo(visibility.visibilityOutMsg)
    # Larger priorities execute first: states, geometry, visibility, then mount.
    sim.AddModelToTask("groundTelescopeTask", spice, 50)
    sim.AddModelToTask("groundTelescopeTask", target, 40)
    sim.AddModelToTask("groundTelescopeTask", station, 30)
    sim.AddModelToTask("groundTelescopeTask", eclipse_model, 30)
    sim.AddModelToTask("groundTelescopeTask", visibility, 20)
    sim.AddModelToTask("groundTelescopeTask", telescope, 10)
    sim.InitializeSimulation()
    log = defaultdict(list)
    for index in range(intervals + 1):
        now_ns = index * step_ns
        sim.ConfigureStopTime(now_ns)
        sim.ExecuteSimulation()
        access = station.accessOutMsgs[0].read()
        cosine = math.sin(telescope.angles[1]) * math.sin(access.elevation) + math.cos(
            telescope.angles[1]
        ) * math.cos(access.elevation) * math.cos(telescope.angles[0] - access.azimuth)
        sky_error = math.acos(max(-1.0, min(1.0, cosine)))  # [rad]
        log["time"].append(now_ns / 1_000_000_000)
        log["azimuth"].append(telescope.angles[0])
        log["elevation"].append(telescope.angles[1])
        log["target_azimuth"].append(access.azimuth)
        log["target_elevation"].append(access.elevation)
        log["status"].append(telescope.status)
        log["error"].append(sky_error)
        log["azimuth_rate"].append(telescope.rates[0])
        log["elevation_rate"].append(telescope.rates[1])
        log["reason"].append(telescope.reason)
        log["has_access"].append(bool(access.hasAccess))
        log["visible"].append(visibility.visible)
        log["sun_elevation"].append(visibility.sunElevation)
        log["sun_separation"].append(visibility.sunSeparation)
        log["illumination_fraction"].append(visibility.illuminationFraction)
        log["phase_angle"].append(visibility.phaseAngle)
        log["dark_enough"].append(visibility.darkEnough)
        log["sun_separated"].append(visibility.sunSeparated)
        log["illuminated_enough"].append(visibility.illuminatedEnough)
        log["inputs_valid"].append(visibility.inputsValid)
        log["visibility_reason"].append(visibility.reason)
        log["sun_position"].append(list(sun_msg.read().PositionVector))
        log["earth_dcm"].append(np.array(earth_msg.read().J20002Pfix).tolist())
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
    figure, grid = plt.subplots(4, 2, figsize=(15, 10), sharex=True)
    # Tracking in the left column; optical conditions and gates in the right.
    axes = (
        grid[0, 0],  # Azimuth
        grid[1, 0],  # Elevation
        grid[2, 0],  # Pointing error
        grid[0, 1],  # Sun elevation
        grid[1, 1],  # Illumination
        grid[2, 1],  # Sun separation
        grid[3, 1],  # Access and visibility gates
        grid[3, 0],  # Mount state
    )
    for axis, name in zip(axes[:2], ("azimuth", "elevation")):
        axis.plot(log["time"], np.degrees(log[name]), label="Mount")
        axis.plot(
            log["time"],
            np.degrees(np.unwrap(log["target_" + name])),
            "--",
            label="Target",
        )
        axis.set_ylabel(name.title() + " [deg]")
        if name == "elevation":
            axis.axhline(0.0, linestyle=":", color="tab:red", label="Horizon")
        axis.legend()
    axes[2].plot(log["time"], np.degrees(log["error"]))
    axes[2].set_ylabel("Pointing error [deg]")
    for axis, key, threshold, label, angular in (
        (
            axes[3],
            "sun_elevation",
            visibility.maxSunElevation,
            "Sun elevation [deg]",
            True,
        ),
        (
            axes[4],
            "illumination_fraction",
            visibility.minIlluminationFraction,
            "Sunlight fraction [-]",
            False,
        ),
        (
            axes[5],
            "sun_separation",
            visibility.minSunSeparation,
            "Sun separation [deg]",
            True,
        ),
    ):
        values = np.degrees(log[key]) if angular else log[key]
        limit = math.degrees(threshold) if angular else threshold
        axis.plot(log["time"], values)
        axis.axhline(limit, linestyle="--", color="tab:red", label="Threshold")
        axis.set_ylabel(label)
        axis.legend(loc="best")
    for key, label in (("has_access", "Above horizon"), ("visible", "Optical gate")):
        axes[6].step(log["time"], log[key], where="post", label=label)
    axes[6].step(
        log["time"],
        [state == "TRACKING" for state in log["status"]],
        where="post",
        linestyle=":",
        label="Tracking",
    )
    axes[6].set_ylabel("Gate / state [-]")
    axes[6].set_yticks([0, 1], ["False", "True"])
    axes[6].legend(loc="best")
    states = ["IDLE", "WAITING", "SLEWING", "TRACKING"]
    axes[7].step(
        log["time"], [states.index(state) for state in log["status"]], where="post"
    )
    axes[7].set_yticks(range(len(states)), states)
    axes[7].set_ylim(-0.2, 3.2)
    axes[7].set_ylabel("Mount state")
    for axis in grid[-1]:
        axis.set_xlabel("Simulation time [s]")
    figure.suptitle("Ground telescope: access, optical visibility, and eclipse")
    figure.tight_layout()
    if show_plots:
        # Keep GUI windows alive even when an interactive runner enables ion().
        plt.show(block=True)
    return telescope, dict(log), figure


if __name__ == "__main__":
    model, diagnostics, _ = run(show_plots=True)
    previous = None
    for time, status, reason in zip(
        diagnostics["time"], diagnostics["status"], diagnostics["reason"]
    ):
        if (status, reason) != previous:
            print(f"{time:7.2f} s: {status} ({reason or 'available'})")
            previous = status, reason
    print(
        f"Final status: {model.status}; access linked: {model.accessInMsg.isLinked()}"
    )
