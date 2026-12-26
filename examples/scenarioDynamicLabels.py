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

"""Display changing spacecraft health and a selected ground target in Vizard 2.5.

Uncomment the ``saveFile`` argument to record 90 seconds. Leave both label
groups off. Site 17 and the battery reading remain visible. A simulated
reaction wheel warning appears on SDA_4 from 30 to 60 seconds. Seek backward
to replay the warning. Double-click SDA_4 to inspect the sensor in close-up.

The battery and fault values are illustrative. No fault is injected into the
dynamics. The other ground targets provide a dense background for testing
individual label selection.
"""

import math

from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simHelpers, simIncludeGravBody, vizSupport


def addTargets(viz, earth):
    """Distribute 6,000 markers across Earth, highlighting one near the initial camera view.

    :param viz: Visualization interface.
    :param earth: Earth's gravity body.
    """
    count = 6000
    for index in range(1, count + 1):
        selected = index == 17
        z = 1 - 2 * (index - 0.5) / count  # [-]
        longitude = index * math.pi * (3 - math.sqrt(5))  # [rad]
        if selected:
            z = 0.1  # [-]
            longitude = math.radians(184)  # [rad]
        horizontal = math.sqrt(1 - z * z)
        normal = [horizontal * math.cos(longitude), horizontal * math.sin(longitude), z]
        vizSupport.addLocation(
            viz, f"Site {index}", earth.displayName,
            r_GP_P=[earth.radEquator * x for x in normal],  # [m]
            gHat_P=normal, markerScale=2.5 if selected else 0.26,  # [-]
            color="springgreen" if selected else "steelblue", showLabel=1 if selected else 0,
        )


def run():
    """Propagate six spacecraft and update their displayed telemetry every second."""
    sim = SimulationBaseClass.SimBaseClass()
    task = "orbitTask"
    step = 1  # [s]
    sim.CreateNewProcess("orbitProcess").addTask(sim.CreateNewTask(task, macros.sec2nano(step)))
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createEarth()
    earth.isCentralBody = True
    radius = 12500e3  # [m]
    speed = math.sqrt(earth.mu / radius)  # [m/s]
    fleet = []
    for index in range(6):
        vehicle = spacecraft.Spacecraft()
        vehicle.ModelTag = f"SDA_{index + 1}"
        vehicle.hub.mHub = 100.0  # [kg]
        inertia = [50.0, 0, 0, 0, 50.0, 0, 0, 0, 50.0]  # [kg m^2]
        vehicle.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(inertia)
        angle = math.radians(60 * index - 30)  # [rad]
        along = -math.sin(angle) / math.sqrt(2)
        tangent = -math.cos(angle) / math.sqrt(2)
        vehicle.hub.r_CN_NInit = [radius * along, radius * along, -radius * math.cos(angle)]  # [m]
        vehicle.hub.v_CN_NInit = [speed * tangent, speed * tangent, speed * math.sin(angle)]  # [m/s]
        bodies.addBodiesTo(vehicle)
        sim.AddModelToTask(task, vehicle)
        fleet.append(vehicle)

    if vizSupport.vizFound:
        sensor = vizSupport.vizInterface.GenericSensor()
        sensor.r_SB_B = [0.0, 1.0, 1.0]  # [m]
        sensor.normalVector = [0.0, 0.0, 1.0]  # [-]
        sensor.fieldOfView.push_back(math.radians(15))  # [rad]
        sensor.showLabel = 1
        viz = vizSupport.enableUnityVisualization(
            sim, task, fleet,
            # saveFile=__file__,
            genericSensorList=[None, None, None, [sensor], None, None],
            spriteList=[
                vizSupport.setSprite("CIRCLE", "midnightblue", edgeColor="deepskyblue", size=5)
                for _ in fleet
            ],
        )
        viz.settings.mainCameraTarget = "earth"
        viz.settings.showSpacecraftAsSprites = 1
        viz.settings.showSpacecraftLabels = -1
        viz.settings.showLocationLabels = -1
        viz.settings.showLocationCommLines = -1
        viz.settings.orbitLinesOn = 1
        viz.settings.trueTrajectoryLinesOn = -1
        addTargets(viz, earth)
        battery = viz.scData[1]
        battery.showLabel = 1
        battery.statusColor = vizSupport.toRGBA255("cyan")
        wheel = viz.scData[3]
        wheel.statusColor = vizSupport.toRGBA255("orange")

    sim.InitializeSimulation()
    duration = 90  # [s]
    faultStart, faultEnd = 30, 60  # [s]
    for now in range(step, duration + 1, step):
        if vizSupport.vizFound:
            battery.statusText = f"Battery {77 - now // 9}%"
            fault = faultStart <= now < faultEnd
            wheel.statusText = "RW friction" if fault else ""
            wheel.showLabel = 1 if fault else 0
            sensor.label = "Camera suspended" if fault else "Camera ready"
            if now in (faultStart, faultEnd):
                vizSupport.changeLocation(viz, "Site 17", label="Site 17 · Tracking" if fault else "")
        sim.ConfigureStopTime(macros.sec2nano(now))
        sim.ExecuteSimulation()


if __name__ == "__main__":
    run()
