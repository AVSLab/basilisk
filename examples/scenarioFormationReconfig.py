#
#  ISC License
#
#  Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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


r"""
Overview
--------
A deputy uses three burns to change its orbit relative to a chief spacecraft.
The target specifies six differences in orbital elements. Both spacecraft
start on eccentric orbits, so a burn's effect depends on where it occurs.
This script is found in the folder ``basilisk/examples`` and executed by using::

      python3 scenarioFormationReconfig.py

The simulation layout is shown in the following illustration.
Every 2 s, :ref:`spacecraftReconfig` uses the latest :ref:`simpleNav`
translation estimates from both spacecraft to schedule the deputy's burns.
The thruster set reads each command before the deputy advances past its
start time. A 50 ms dynamics step resolves the fractional second at the
end of each burn. For example, the last command lasts about 2.65 s.
The two parallel 22 N nozzles should deliver about 117 N s of impulse,
or 0.23 m/s of velocity change for the 500 kg deputy.

The thruster set runs before the deputy, so each nozzle message reports
the force from the previous step. For a command at 4458 s, the deputy
first experiences thrust during the step ending at 4458.05 s. The nozzle
message first shows that thrust at 4458.10 s. This one-step delay affects
only telemetry.

.. image:: /_images/static/test_scenarioFormationReconfig.svg
    :align: center

Illustration of Simulation Results
----------------------------------
::

    run(show_plots=True, useRefAttitude=False)

Without a separate pointing reference the deputy only needs to align
its thrust axis for each burn. Time is measured in chief orbits.

.. image:: /_images/Scenarios/scenarioFormationReconfig10.svg
   :align: center

.. image:: /_images/Scenarios/scenarioFormationReconfig20.svg
   :align: center

The third figure shows the measured deputy-minus-chief element differences minus the commanded
differences. Zero marks the target in each panel. The semimajor axis difference is normalized
by the chief's semimajor axis. Its error and the eccentricity error are shown in parts per
million (ppm). The four angular errors are shown in microradians. The burns reduce all six
errors over the maneuver, with a small residual remaining at the end.

.. image:: /_images/Scenarios/scenarioFormationReconfig30.svg
   :align: center

::

    run(show_plots=True, useRefAttitude=True)

With inertial pointing enabled, the deputy slews away from the reference
for each burn and returns to it afterward. Compare the additional peaks
in attitude error with the first case.

.. image:: /_images/Scenarios/scenarioFormationReconfig11.svg
   :align: center

.. image:: /_images/Scenarios/scenarioFormationReconfig21.svg
   :align: center

.. image:: /_images/Scenarios/scenarioFormationReconfig31.svg
   :align: center
"""


from copy import copy
import math
import os

import matplotlib.pyplot as plt
import numpy as np
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import attTrackingError
from Basilisk.fswAlgorithms import inertial3D
from Basilisk.fswAlgorithms import mrpFeedback
from Basilisk.fswAlgorithms import spacecraftReconfig
from Basilisk.simulation import extForceTorque
from Basilisk.simulation import simpleNav
from Basilisk.simulation import spacecraft
from Basilisk.simulation import thrusterDynamicEffector
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros
from Basilisk.utilities import orbitalMotion
from Basilisk.utilities import simIncludeGravBody
from Basilisk.utilities import simIncludeThruster
from Basilisk.utilities import vizSupport
from Basilisk.utilities import simHelpers

fileName = os.path.basename(os.path.splitext(__file__)[0])


def run(show_plots, useRefAttitude):
    """Reconfigure the deputy orbit relative to the chief.

    :param show_plots: Display the figures.
    :param useRefAttitude: Track an inertial reference between burns.
    :return: A dictionary mapping figure names to Matplotlib figures.
    """
    scSim = SimulationBaseClass.SimBaseClass()

    # ----- dynamics ----- #
    dynProcessName = "dynProcess"
    dynTaskName = "dynTask"
    dynProcess = scSim.CreateNewProcess(dynProcessName, 2)
    dynTimeStep = macros.sec2nano(0.05)  # [ns]
    dynProcess.addTask(scSim.CreateNewTask(dynTaskName, dynTimeStep))

    # sc
    scObject = spacecraft.Spacecraft()
    scObject2 = spacecraft.Spacecraft()
    scObject.ModelTag = "scObject"
    scObject2.ModelTag = "scObject2"

    I = [900., 0., 0.,
         0., 800., 0.,
         0., 0., 600.]
    scObject.hub.mHub = 500.0
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]
    scObject.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(I)
    scObject2.hub.mHub = 500.0
    scObject2.hub.r_BcB_B = [[0.0], [0.0], [0.0]]
    scObject2.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(I)

    scSim.AddModelToTask(dynTaskName, scObject, 2)
    scSim.AddModelToTask(dynTaskName, scObject2, 2)

    # grav
    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createEarth()
    earth.isCentralBody = True
    mu = earth.mu
    gravFactory.addBodiesTo(scObject)
    gravFactory.addBodiesTo(scObject2)

    # thruster
    thrusterEffector2 = thrusterDynamicEffector.ThrusterDynamicEffector()
    scSim.AddModelToTask(dynTaskName, thrusterEffector2, 3)
    thFactory2 = simIncludeThruster.thrusterFactory()
    # Two parallel nozzles point along the body diagonal.
    for _ in range(2):
        thFactory2.create('MOOG_Monarc_22_6', [0.0, 0.0, 0.0], [1.0, 1.0, 1.0], useMinPulseTime=False)
    thFactory2.addToSpacecraft(scObject2.ModelTag, thrusterEffector2, scObject2)

    # extObj
    extFTObject2 = extForceTorque.ExtForceTorque()
    extFTObject2.ModelTag = "externalDisturbance2"
    scObject2.addDynamicEffector(extFTObject2)
    scSim.AddModelToTask(dynTaskName, extFTObject2, 3)

    # simple nav
    simpleNavObject = simpleNav.SimpleNav()
    simpleNavObject2 = simpleNav.SimpleNav()
    simpleNavObject.scStateInMsg.subscribeTo(scObject.scStateOutMsg)
    simpleNavObject2.scStateInMsg.subscribeTo(scObject2.scStateOutMsg)
    scSim.AddModelToTask(dynTaskName, simpleNavObject, 1)
    scSim.AddModelToTask(dynTaskName, simpleNavObject2, 1)

    # ----- fsw ----- #
    fswProcessName = "fswProcess"
    fswTaskName = "fswTask"
    fswProcess = scSim.CreateNewProcess(fswProcessName, 1)
    fswTimeStep = macros.sec2nano(2.0)  # [ns]
    fswProcess.addTask(scSim.CreateNewTask(fswTaskName, fswTimeStep))

    # VehicleConfigFswMsg
    vehicleConfigOut2 = messaging.VehicleConfigMsgPayload(
        ISCPntB_B=I,
        massSC=scObject2.hub.mHub,
    )
    vcMsg = messaging.VehicleConfigMsg().write(vehicleConfigOut2)

    # inertial 3D target attitude
    inertial3DObj = inertial3D.inertial3D()
    inertial3DObj.ModelTag = "inertial_3D2"
    inertial3DObj.sigma_R0N = [1.0, 0.0, 0.0]
    scSim.AddModelToTask(fswTaskName, inertial3DObj, 11)

    # Use the same nozzle locations, directions and force limits in both tasks.
    fswThrConfMsg = thFactory2.getConfigMessage()

    # spacecraftReconfig
    spacecraftReconfigModule = spacecraftReconfig.spacecraftReconfig()
    spacecraftReconfigModule.ModelTag = "spacecraftReconfig"
    spacecraftReconfigModule.chiefTransInMsg.subscribeTo(simpleNavObject.transOutMsg)
    spacecraftReconfigModule.deputyTransInMsg.subscribeTo(simpleNavObject2.transOutMsg)
    if useRefAttitude:
        spacecraftReconfigModule.attRefInMsg.subscribeTo(inertial3DObj.attRefOutMsg)
    spacecraftReconfigModule.thrustConfigInMsg.subscribeTo(fswThrConfMsg)
    spacecraftReconfigModule.vehicleConfigInMsg.subscribeTo(vcMsg)
    thrusterEffector2.cmdsInMsg.subscribeTo(spacecraftReconfigModule.onTimeOutMsg)
    spacecraftReconfigModule.mu = mu
    spacecraftReconfigModule.attControlTime = 400  # [s]
    # Normalized semimajor axis and eccentricity differences [-], then four angle differences [rad].
    spacecraftReconfigModule.targetClassicOED = [0.0000, 0.0001, 0.0002, -0.0001, -0.0002, -0.0003]
    scSim.AddModelToTask(fswTaskName, spacecraftReconfigModule, 10)

    # att_Error
    attError = attTrackingError.attTrackingError()
    attError.ModelTag = "attError"
    scSim.AddModelToTask(fswTaskName, attError, 9)
    attError.attRefInMsg.subscribeTo(spacecraftReconfigModule.attRefOutMsg)
    attError.attNavInMsg.subscribeTo(simpleNavObject2.attOutMsg)

    # MRP_FeedBack
    mrpControl = mrpFeedback.mrpFeedback()
    mrpControl.ModelTag = "mrpFeedback"
    scSim.AddModelToTask(fswTaskName, mrpControl, 8)
    mrpControl.guidInMsg.subscribeTo(attError.attGuidOutMsg)
    mrpControl.vehConfigInMsg.subscribeTo(vcMsg)
    extFTObject2.cmdTorqueInMsg.subscribeTo(mrpControl.cmdTorqueOutMsg)
    mrpControl.K = 10
    mrpControl.Ki = 0.0002
    mrpControl.P = 50.0
    mrpControl.integralLimit = 2. / mrpControl.Ki * 0.1

    # ----- Setup spacecraft initial states ----- #
    oe = orbitalMotion.ClassicElements()
    oe.a = 11000*1e3  # meters
    oe.e = 0.4
    oe.i = 60.0 * macros.D2R
    oe.Omega = 90 * macros.D2R
    oe.omega = 60 * macros.D2R
    M = 40 * macros.D2R
    E = orbitalMotion.M2E(M, oe.e)
    oe.f = orbitalMotion.E2f(E, oe.e)
    rN, vN = orbitalMotion.elem2rv(mu, oe)
    scObject.hub.r_CN_NInit = rN  # m
    scObject.hub.v_CN_NInit = vN  # m/s
    scObject.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]  # sigma_BN_B
    scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # rad/s - omega_BN_B

    # Keep the chief's elements unchanged for the orbital clock.
    oe2 = copy(oe)
    oe2.a = oe.a * (1 + 0.0003)  # [m]
    oe2.e -= 0.0002  # [-]
    oe2.i += 0.0001  # [rad]
    oe2.Omega += 0.0004  # [rad]
    oe2.omega -= 0.0001  # [rad]
    M2 = M + 0.0002  # [rad]
    E2 = orbitalMotion.M2E(M2, oe2.e)
    oe2.f = orbitalMotion.E2f(E2, oe2.e)
    rN2, vN2 = orbitalMotion.elem2rv(mu, oe2)
    scObject2.hub.r_CN_NInit = rN2  # m
    scObject2.hub.v_CN_NInit = vN2  # m/s
    scObject2.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]  # sigma_BN_B
    scObject2.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # rad/s - omega_BN_B

    # ----- log ----- #
    orbit_period = 2*math.pi/math.sqrt(mu/oe.a**3)
    simulationTime = orbit_period*1.1
    simulationTime = macros.sec2nano(simulationTime)
    numDataPoints = 1000
    samplingTime = simHelpers.samplingTime(simulationTime, fswTimeStep, numDataPoints)
    dataLog = scObject.scStateOutMsg.recorder(samplingTime)
    dataLog2 = scObject2.scStateOutMsg.recorder(samplingTime)
    attErrLog = attError.attGuidOutMsg.recorder(samplingTime)
    scSim.AddModelToTask(dynTaskName, dataLog)
    scSim.AddModelToTask(dynTaskName, dataLog2)
    scSim.AddModelToTask(fswTaskName, attErrLog)  # Record after attTrackingError writes at this tick.

    # if this scenario is to interface with the BSK Viz, uncomment the following lines
    # to save the BSK data to a file, uncomment the saveFile line below
    viz = vizSupport.enableUnityVisualization(scSim, dynTaskName, [scObject, scObject2]
                                              # , saveFile=fileName
                                             )

    # ----- execute sim ----- #
    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(simulationTime)
    scSim.ExecuteSimulation()

    # ----- pull ----- #
    pos = dataLog.r_BN_N
    vel = dataLog.v_BN_N
    pos2 = dataLog2.r_BN_N
    vel2 = dataLog2.v_BN_N
    attErr = attErrLog.sigma_BR
    timeData = dataLog.times()*macros.NANO2SEC/orbit_period

    # ----- plot ----- #
    # classic orbital element difference (figure1)
    plt.figure(1, clear=True)
    oed = np.empty((len(pos[:, 0]), 6))
    for i in range(0, len(pos[:, 0])):
        oe_tmp = orbitalMotion.rv2elem(mu, pos[i], vel[i])
        oe2_tmp = orbitalMotion.rv2elem(mu, pos2[i], vel2[i])
        oed[i, 0] = (oe2_tmp.a - oe_tmp.a)/oe_tmp.a
        oed[i, 1] = oe2_tmp.e - oe_tmp.e
        oed[i, 2] = oe2_tmp.i - oe_tmp.i
        oed[i, 3] = oe2_tmp.Omega - oe_tmp.Omega
        oed[i, 4] = oe2_tmp.omega - oe_tmp.omega
        E_tmp = orbitalMotion.f2E(oe_tmp.f, oe_tmp.e)
        E2_tmp = orbitalMotion.f2E(oe2_tmp.f, oe2_tmp.e)
        oed[i, 5] = orbitalMotion.E2M(E2_tmp, oe2_tmp.e) - orbitalMotion.E2M(E_tmp, oe_tmp.e)
        for j in range(3, 6):
            if(oed[i, j] > math.pi):
                oed[i, j] = oed[i, j] - 2*math.pi
            if(oed[i, j] < -math.pi):
                oed[i, j] = oed[i, j] + 2*math.pi
    labels = (r"$\Delta a/a$", r"$\Delta e$", r"$\Delta i$", r"$\Delta\Omega$", r"$\Delta\omega$", r"$\Delta M$")
    for values, label in zip(oed.T, labels):
        plt.plot(timeData, values * 1e6, label=label)  # [ppm] or [µrad]
    plt.legend(ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1))
    plt.xlabel("Time [chief orbits]")
    plt.ylabel("Offset [ppm or µrad]")
    plt.tight_layout()
    figureList = {}
    pltName = fileName + "1" + str(int(useRefAttitude))
    figureList[pltName] = plt.figure(1)
    # attitude control error (figure2)
    plt.figure(2, clear=True)
    plt.plot(attErrLog.times() * macros.NANO2SEC / orbit_period, attErr)
    plt.legend(["x", "y", "z"])
    plt.xlabel("Time [chief orbits]")
    plt.ylabel("Attitude error (MRP)")
    pltName = fileName + "2" + str(int(useRefAttitude))
    figureList[pltName] = plt.figure(2)

    tracking_error = oed - spacecraftReconfigModule.targetClassicOED
    angular_error = tracking_error[:, 2:]
    tracking_error[:, 2:] = np.arctan2(np.sin(angular_error), np.cos(angular_error))
    fig, axes = plt.subplots(3, 2, sharex=True, figsize=(8, 7), constrained_layout=True)
    fig.suptitle("Relative orbital-element tracking errors")
    elements = (("Normalized semimajor axis", "ppm"), ("Eccentricity", "ppm"),
                ("Inclination", "µrad"), ("Right ascension of the ascending node", "µrad"),
                ("Argument of periapsis", "µrad"), ("Mean anomaly", "µrad"))
    for ax, error, (name, unit) in zip(axes.flat, tracking_error.T, elements):
        ax.plot(timeData, error * 1e6)  # dimensionless to ppm, radians to microradians
        ax.axhline(0.0, color="0.45", linestyle="--", linewidth=0.8, zorder=0)
        ax.set_title(name)
        ax.set_ylabel(unit)
        ax.margins(x=0)
    fig.supxlabel("Time [chief orbits]")
    figureList[f"{fileName}3{int(useRefAttitude)}"] = fig

    if(show_plots):
        plt.show()
    plt.close("all")

    return figureList

if __name__ == "__main__":
    run(
        show_plots = True,  # show_plots
        useRefAttitude = True  # useRefAttitude
    )
