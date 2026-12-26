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


"""Illustrate scheduled observations with Vizard spacecraft sprites.

The observer and six targets share a circular Earth orbit. A simple round-robin
schedule supplies observations every 15 seconds. It assumes successful acquisition
and does not model a sensor or estimate uncertainty. Fill indicates target priority.
The outline is green for the first 30 seconds, orange for the next 30 seconds,
and blinks orange from 60 seconds until the next observation.

To save a recording, uncomment the ``saveFile`` argument and run
``python3 examples/scenarioSpriteObservation.py``. Open the resulting
``examples/_VizFiles/scenarioSpriteObservation_UnityViz.bin`` in Vizard 2.5+.
The recording opens in Earth view. Press Play and watch the white square.
Every 15 seconds the observer switches between sizes 10 and 20. The six
targets inherit the global size of 6. At 90 seconds, Target 2 changes from
normal priority (violet) to high priority (blue).

To resize a spacecraft while the simulation runs, set ``size`` in a
``vizSupport.spriteStyle()`` message. Each write replaces the previous style.
Omit ``size`` to return to the global size. See :ref:`vizardSpriteStyles` for
a short example.

.. image:: /_images/static/vizard-sprite-observation.png
   :alt: Six targets and a square observer in a polar orbit around Earth
   :align: center
   :width: 90 %
"""

import math

from Basilisk.architecture import messaging
from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simHelpers, simIncludeGravBody, vizSupport


def targetStyle(age, highPriority):
    """Encode priority and elapsed time since observation.

    :param age: Seconds since the last successful observation.
    :param highPriority: Select blue for high priority or violet for normal priority.
    :return: A complete sprite appearance message payload.
    """
    freshLimit = 30  # [s]
    alertLimit = 60  # [s]
    return vizSupport.spriteStyle(
        "dodgerblue" if highPriority else "mediumpurple",
        edgeColor="springgreen" if age < freshLimit else "orange",
        edgeWidth=3.5,  # [px]
        edgeBlinkHz=1.75 if age >= alertLimit else 0.0,  # [Hz]
    )


def run():
    """Propagate seven spacecraft through two observation cycles.

    :return: Final observation ages in seconds, in target order.
    """
    sim = SimulationBaseClass.SimBaseClass()
    task = "orbitTask"
    step = 0.5  # [s]
    sim.CreateNewProcess("orbitProcess").addTask(sim.CreateNewTask(task, macros.sec2nano(step)))
    bodies = simIncludeGravBody.gravBodyFactory()
    earth = bodies.createEarth()
    earth.isCentralBody = True
    radius = 12500e3  # [m]
    speed = math.sqrt(earth.mu / radius)  # [m/s]
    phases = [0, -108, -72, -36, 36, 72, 108]  # [deg]
    fleet = []
    for index, phase in enumerate(phases):
        vehicle = spacecraft.Spacecraft()
        vehicle.ModelTag = f"Target {index}" if index else "Observer"
        vehicle.hub.mHub = 100.0  # [kg]
        inertia = [50.0, 0, 0, 0, 50.0, 0, 0, 0, 50.0]  # [kg m^2]
        vehicle.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(inertia)
        angle = math.radians(phase)  # [rad]
        # A polar plane shows the whole constellation in the default Earth view.
        along = -math.sin(angle) / math.sqrt(2)
        tangent = -math.cos(angle) / math.sqrt(2)
        vehicle.hub.r_CN_NInit = [radius * along, radius * along, -radius * math.cos(angle)]  # [m]
        vehicle.hub.v_CN_NInit = [speed * tangent, speed * tangent, speed * math.sin(angle)]  # [m/s]
        bodies.addBodiesTo(vehicle)
        sim.AddModelToTask(task, vehicle)
        fleet.append(vehicle)

    interval = 15  # [s]
    ages = [i * interval for i in range(len(fleet) - 1)]  # [s]
    highPriority = [True, False, True, False, True, False]
    if vizSupport.vizFound:
        styles = [messaging.VizSpriteStyleMsg() for _ in ages]
        observerStyle = messaging.VizSpriteStyleMsg()
        observer = vizSupport.setSprite("SQUARE", "white", size=10)  # [-]
        targets = [vizSupport.setSprite("CIRCLE", "dodgerblue" if high else "mediumpurple") for high in highPriority]
        viz = vizSupport.enableUnityVisualization(
            sim, task, fleet,
            # saveFile=__file__,
            spriteList=[observer, *targets],
            spriteStyleInMsgList=[observerStyle.addSubscriber(), *(msg.addSubscriber() for msg in styles)],
        )
        viz.settings.mainCameraTarget = "earth"
        viz.settings.spacecraftSpriteSize = 6  # [-] Default for all six targets.
        viz.settings.showSpacecraftAsSprites = 1
        viz.settings.showSpacecraftLabels = 1
        viz.settings.orbitLinesOn = 1
        viz.settings.trueTrajectoryLinesOn = -1

    sim.InitializeSimulation()
    for slot in range(2 * len(ages)):
        now = slot * interval  # [s]
        if slot:
            ages = [age + interval for age in ages]  # [s]
            ages[ages.index(max(ages))] = 0  # [s]
        if slot == len(ages):
            highPriority[1] = True
        if vizSupport.vizFound:
            # Only size changes between the two complete observer styles.
            observerSize = 10 if slot % 2 == 0 else 20  # [-]
            observerStyle.write(
                vizSupport.spriteStyle("white", edgeColor="deepskyblue", size=observerSize),
                macros.sec2nano(now),
            )
            for i, age in enumerate(ages):
                styles[i].write(targetStyle(age, highPriority[i]), macros.sec2nano(now))
        sim.ConfigureStopTime(macros.sec2nano(now + interval - step))
        sim.ExecuteSimulation()
    return ages


if __name__ == "__main__":
    run()
