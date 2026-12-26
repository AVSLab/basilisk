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


"""Distinguish ground station access from data transfer in Vizard.

The two stations have overlapping fields of view. Four spacecraft pass
through both cones, but only Relay and Survey participate. Relay shows
access to both stations and highlights its scheduled contact with North.
Survey shows a line to South only while active. The other two spacecraft
illustrate individual suppression and inheritance of the fleet setting.

To record this example, uncomment ``saveFile`` and run
``python3 examples/scenarioLocationLinks.py``. Open
``examples/_VizFiles/scenarioLocationLinks_UnityViz.bin`` in Vizard 2.5
and press Play. In Earth view, zoom toward the two stations. At 20 seconds
Relay downlinks to North in green. At 40 seconds Survey also receives from
South in cyan. At 60 seconds Survey switches to bidirectional traffic in
yellow and Relay goes idle. At 80 seconds all traffic stops. The sequence
repeats once. The rates are scripted to illustrate the display. They do
not simulate a radio or compute link budgets.

See :ref:`vizardLocationLinks` for the visibility modes and message conventions.

.. image:: /_images/static/vizard-location-links.png
   :alt: Relay downlinks to North, Survey receives from South and Relay has idle access to South
   :align: center
   :width: 90 %
"""

import math

from Basilisk.architecture import messaging
from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simHelpers, simIncludeGravBody, vizSupport


def run():
    """Propagate four spacecraft and schedule two independent station contacts."""
    sim = SimulationBaseClass.SimBaseClass()
    task = "orbitTask"
    step = 0.5  # [s]
    sim.CreateNewProcess("orbitProcess").addTask(sim.CreateNewTask(task, macros.sec2nano(step)))
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createEarth()
    earth.isCentralBody = True
    radius = 12500e3  # [m]
    speed = math.sqrt(earth.mu / radius)  # [m/s]
    longitude = math.radians(69)  # [rad]
    x, y = math.cos(longitude), math.sin(longitude)

    def radial(latitude):
        """Return the unit radial vector at a latitude in radians."""
        return [x * math.cos(latitude), y * math.cos(latitude), math.sin(latitude)]

    fleet = []
    phases = [15, -19, 30, -34]  # [deg]
    for name, phase in zip(("Relay", "Survey", "Scout", "Spare"), phases):
        vehicle = spacecraft.Spacecraft()
        vehicle.ModelTag = name
        vehicle.hub.mHub = 100.0  # [kg]
        inertia = [50.0, 0, 0, 0, 50.0, 0, 0, 0, 50.0]  # [kg m^2]
        vehicle.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(inertia)
        latitude = math.radians(phase)  # [rad]
        vehicle.hub.r_CN_NInit = [radius * n for n in radial(latitude)]  # [m]
        vehicle.hub.v_CN_NInit = [speed * n for n in radial(latitude + math.pi / 2)]  # [m/s]
        bodies.addBodiesTo(vehicle)
        sim.AddModelToTask(task, vehicle)
        fleet.append(vehicle)

    if vizSupport.vizFound:
        viz = vizSupport.enableUnityVisualization(
            sim, task, fleet,
            # saveFile=__file__,
            spriteList=[vizSupport.setSprite("CIRCLE", color, size=4)
                        for color in ("springgreen", "deepskyblue", "silver", "silver")],
        )
        viz.settings.mainCameraTarget = "earth"
        viz.settings.showSpacecraftAsSprites = 1
        viz.settings.showSpacecraftLabels = 1
        viz.settings.orbitLinesOn = -1
        viz.settings.trueTrajectoryLinesOn = -1
        viz.settings.showLocationLabels = 1
        viz.settings.showLocationCones = -1
        viz.settings.linesAndFramesLineWidth = 6.0  # [-]
        viz.settings.showLocationCommLines = -1
        viz.scData[0].showLocationCommLines = 1  # Show access and highlight activity.
        viz.scData[1].showLocationCommLines = 2  # Only show active transfers.
        viz.scData[2].showLocationCommLines = -1  # Always hide Scout's lines.
        # Spare inherits the fleet setting.
        stationLatitudes = [10, -10]  # [deg]
        for name, angle in zip(("North", "South"), stationLatitudes):
            normal = radial(math.radians(angle))
            vizSupport.addLocation(
                viz, stationName=name, parentBodyName=earth.displayName,
                r_GP_P=[earth.radEquator * n for n in normal],  # [m]
                gHat_P=normal, fieldOfView=math.radians(160),  # [rad]
                color="white", markerScale=1.5,  # [-]
            )
        relayRate = messaging.DataNodeUsageMsg()
        vizSupport.addLocationLink(viz, 0, "North", dataNodeInMsg=relayRate)
        survey = vizSupport.addLocationLink(viz, 1, "South")

    sim.InitializeSimulation()
    interval = 20  # [s]
    for slot in range(10):
        now = slot * interval  # [s]
        if vizSupport.vizFound:
            phase = slot % 5
            sample = messaging.DataNodeUsageMsgPayload()
            sample.baudRate = -2e6 if phase in (1, 2) else 0.0  # [bit/s]
            relayRate.write(sample, macros.sec2nano(now))
            survey.state = (0, 0, 2, 3, 0)[phase]
        sim.ConfigureStopTime(macros.sec2nano(now + interval - step))
        sim.ExecuteSimulation()


if __name__ == "__main__":
    run()
