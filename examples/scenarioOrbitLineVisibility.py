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

"""Show selected :ref:`orbit lines and ground tracks <vizardLineVisibility>` in Vizard 2.5.

Two imaging satellites orbit Earth with 100 resident space objects (RSOs).
In Planet View the imagers use 3D models at twice their factory size.
The RSOs stay small gray sprites at any zoom
because each has ``alwaysShowAsSprite = True``. Only the imagers start with
orbit lines and ground tracks.

1. Uncomment ``saveFile=__file__,`` and run this example. Open
   ``examples/_VizFiles/scenarioOrbitLineVisibility_UnityViz.bin`` in Vizard.
2. At 10 minutes, Imager 1 shows an orange osculating orbit and its ground
   track. Imager 2 shows the simulated trajectory and its ground track in blue.
3. Move the time slider past 15 minutes. The two imagers swap line types.
   Move back to see the original selection.
4. Pause playback and hover over a gray circle to check the RSO's name.
   Right-click it (or Control-click on macOS) and choose **Osculating orbit** then **Show**.
   Turn the orbit lines off and on under **View**. The selected RSO keeps
   its orbit. Choose **Use script** for that orbit to hide it again.
5. Under **File > Settings > General > Model Size**, change **Spacecraft in
   Planet View** from ``2.0`` to ``1.0``. Both imagers shrink to half their
   previous size. The gray circles keep their size.
6. Double-click a gray circle to focus the camera on it. The RSO stays a
   sprite even in close-up. Compare it with the 3D model of an imager.
"""

import math

from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simHelpers, simIncludeGravBody, vizSupport


def run():
    """Propagate a mixed fleet for 30 minutes and switch the selected lines halfway through."""
    sim = SimulationBaseClass.SimBaseClass()
    task = "orbitTask"
    step = 10.0  # [s]
    sim.CreateNewProcess("orbitProcess").addTask(sim.CreateNewTask(task, macros.sec2nano(step)))
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createEarth()
    earth.isCentralBody = True
    # Keep both imagers on the near side of Earth in Vizard's initial view during the handoff.
    imager_orbits = ((9900e3, 150, 25), (10600e3, 92, 76))  # Radius [m], phase [deg], inclination [deg]
    fleet = []
    for index in range(102):
        vehicle = spacecraft.Spacecraft()
        vehicle.ModelTag = f"Imager {index + 1}" if index < 2 else f"RSO {index - 1}"
        vehicle.hub.mHub = 100.0  # [kg]
        vehicle.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d([50, 0, 0, 0, 50, 0, 0, 0, 50])  # [kg m^2]
        if index < len(imager_orbits):
            radius, phase_deg, inclination_deg = imager_orbits[index]
        else:
            radius = 7600e3 + (index % 7) * 320e3  # [m]
            phase_deg = 150 + 137.5 * index  # [deg]
            inclination_deg = 25 + (index * 51) % 130  # [deg]
        speed = math.sqrt(earth.mu / radius)  # [m/s]
        phase = math.radians(phase_deg)
        inclination = math.radians(inclination_deg)
        radial = math.cos(phase)
        along = math.sin(phase)
        cosine = math.cos(inclination)
        sine = math.sin(inclination)
        vehicle.hub.r_CN_NInit = [radius * radial, radius * along * cosine, radius * along * sine]  # [m]
        vehicle.hub.v_CN_NInit = [-speed * along, speed * radial * cosine, speed * radial * sine]  # [m/s]
        bodies.addBodiesTo(vehicle)
        sim.AddModelToTask(task, vehicle)
        fleet.append(vehicle)

    if vizSupport.vizFound:
        viz = vizSupport.enableUnityVisualization(
            sim, task, fleet,
            # saveFile=__file__,
        )
        viz.settings.mainCameraTarget = "earth"
        viz.settings.showSpacecraftAsSprites = -1  # Use 3D models for the imagers.
        viz.settings.spacecraftPlanetViewSizeFactor = 2.0  # [-] Double the imagers in Planet View.
        viz.settings.showSpacecraftLabels = -1
        viz.settings.defaultSpacecraftSprite = vizSupport.setSprite("CIRCLE", "gray", size=1)
        for index in range(len(imager_orbits), len(fleet)):
            viz.scData[index].alwaysShowAsSprite = True

        viz.settings.spacecraftOrbitLineWidth = 2.0  # [-]
        # Only the two imagers opt into the line displays below.
        viz.settings.orbitLinesOn = -1
        viz.settings.trueTrajectoryLinesOn = -1
        viz.settings.showOsculatingGroundTrackLines = -1
        viz.settings.showTruePathGroundTrackLines = -1
        for index, color in enumerate(("orange", "deepskyblue")):
            imager = viz.scData[index]
            imager.spacecraftSprite = vizSupport.setSprite("SQUARE", color, size=4)
            imager.showLabel = 1
            rgba = vizSupport.vizInterface.IntVector(vizSupport.toRGBA255(color))
            imager.oscOrbitLineColor = rgba
            imager.trueTrajectoryLineColor = rgba
            imager.groundTrackLineColor = rgba

    sim.InitializeSimulation()
    for interval in range(2):
        if vizSupport.vizFound:
            # Select one imager's osculating orbit and the other imager's true trajectory.
            for index in range(2):
                imager = viz.scData[index]
                imager.showOsculatingOrbitLine = 1 if index == interval else -1
                imager.showOsculatingGroundTrack = imager.showOsculatingOrbitLine
                imager.showTrueTrajectoryLine = 1 if index != interval else -1
                imager.showTrueTrajectoryGroundTrack = imager.showTrueTrajectoryLine
        sim.ConfigureStopTime(macros.min2nano(15 * (interval + 1)))  # [ns]
        sim.ExecuteSimulation()


if __name__ == "__main__":
    run()
