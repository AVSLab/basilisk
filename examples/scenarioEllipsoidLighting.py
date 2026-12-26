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


"""Compare illuminated and flat-color ellipsoids in Vizard 2.5.

Four bskSat spacecraft fly in formation on the same circular Earth orbit.
Each spacecraft has a translucent ellipsoid. The lighting and grid choices
are independent. All four use the same scripted green, amber and red status
sequence so the effect of lighting is easy to compare.

Uncomment ``saveFile``, run ``python3 examples/scenarioEllipsoidLighting.py``
and open ``examples/_VizFiles/scenarioEllipsoidLighting_UnityViz.bin``.
Press Play and zoom out slightly if the formation extends past the window.
From left to right, the initial view shows lit, unlit, lit with a grid and
unlit with a grid. Each fill has 35% opacity. The color changes every
1000 seconds of simulation time. This example uses Vizard's default
directional sunlight. Compare the green state at 500 seconds with the
same state at 3500 seconds, when the spacecraft are in Earth's shadow.

Set ``shape.unlit = True`` to use flat color. See :ref:`vizardEllipsoids`
for the complete settings.

.. image:: /_images/static/vizard-ellipsoid-lighting.png
   :alt: Four bskSat spacecraft, from left to right lit, unlit, lit with grid and unlit with grid
   :align: center
   :width: 100 %
"""

import math

from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simHelpers, simIncludeGravBody, vizSupport


def run():
    """Propagate four spacecraft and cycle their common status color twice."""
    sim = SimulationBaseClass.SimBaseClass()
    task = "orbitTask"
    step = 10.0  # [s]
    sim.CreateNewProcess("orbitProcess").addTask(sim.CreateNewTask(task, macros.sec2nano(step)))
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createEarth()
    earth.isCentralBody = True
    radius = 11000e3  # [m]
    speed = math.sqrt(earth.mu / radius)  # [m/s]
    phase = math.radians(130.0)  # [rad]
    spacing = 9.0  # [m]
    names = ("Lit", "Unlit", "Lit grid", "Unlit grid")
    fleet = []
    for i, name in enumerate(names):
        vehicle = spacecraft.Spacecraft()
        vehicle.ModelTag = name
        vehicle.hub.mHub = 100.0  # [kg]
        vehicle.hub.sigma_BNInit = [-0.12, -0.16, 0.07]  # [-] Tilt the array toward the initial view.
        inertia = [50.0, 0, 0, 0, 50.0, 0, 0, 0, 50.0]  # [kg m^2]
        vehicle.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(inertia)
        angle = phase + (i - 1) * spacing / radius  # [rad]
        x, y = math.cos(angle), math.sin(angle)
        vehicle.hub.r_CN_NInit = [radius * x, radius * y, 0]  # [m]
        vehicle.hub.v_CN_NInit = [-speed * y, speed * x, 0]  # [m/s]
        bodies.addBodiesTo(vehicle)
        sim.AddModelToTask(task, vehicle)
        fleet.append(vehicle)

    if vizSupport.vizFound:
        from Basilisk.simulation import vizInterface

        # Keep the four Python objects alive while vizInterface uses them.
        shapes = []
        for i in range(len(fleet)):
            shape = vizInterface.Ellipsoid()
            shape.isOn = 1
            shape.useBodyFrame = -1  # Hill frame
            shape.position = [0, 0, 0]  # [m]
            shape.semiMajorAxes = [4.2, 4.1, 3.5]  # [m]
            shape.showGridLines = 1 if i >= 2 else -1
            shape.unlit = i in (1, 3)
            shapes.append(shape)

        viz = vizSupport.enableUnityVisualization(
            sim, task, fleet,
            # saveFile=__file__,
            ellipsoidList=[[shape] for shape in shapes],
        )
        viz.settings.mainCameraTarget = "Unlit"
        viz.settings.showSpacecraftAsSprites = -1
        viz.settings.showSpacecraftLabels = -1
        viz.settings.spacecraftCSon = -1
        viz.settings.spacecraftShadowBrightness = 0.18  # [-]
        viz.settings.orbitLinesOn = -1
        viz.settings.trueTrajectoryLinesOn = -1

    sim.InitializeSimulation()
    interval = 1000.0  # [s]
    for slot, color in enumerate(("#14C878", "#FFAE19", "#D50032") * 2):
        if vizSupport.vizFound:
            rgba = vizSupport.toRGBA255(color, alpha=0.35)  # [-]
            for shape in shapes:
                shape.color = vizInterface.IntVector(rgba)
        stop = (slot + 1) * interval - step  # [s]
        sim.ConfigureStopTime(macros.sec2nano(stop))
        sim.ExecuteSimulation()


if __name__ == "__main__":
    run()
