#
#  ISC License
#
#  Copyright (c) 2021, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

Three spacecraft orbit Earth in formation. Each follows a pointing
reference between maneuvers and turns its single nozzle into position
for each orbit correction. Run the example from
``examples/MultiSatBskSim/scenariosMultiSat`` with::

    python3 scenario_StationKeepingMultiSat.py

Dynamics and control
--------------------

This example uses the dynamics and flight software from
:ref:`scenario_AttGuidMultiSat`. Set ``stationKeeping`` to ``"ON"`` for each
spacecraft that should maneuver. :ref:`spacecraftReconfig` temporarily
replaces the pointing reference to align the thrust axis for a burn.
After the burn it passes the original pointing reference through again.

Dynamics advances each spacecraft every 0.2 s. At each 1 s control tick,
flight software uses the current navigation data to plan the next burn.
:ref:`BSK_MultiSatFsw` gets the nozzle geometry and thrust limits from
the same factory that built the thrusters in :ref:`BSK_MultiSatDynamics`.

One shared 1 Hz task runs after all spacecraft finish their flight
software updates. Each thruster set reads its command for the next
interval and publishes the force from the completed dynamics step.
Vizard runs last in the same task so it sees all three nozzle updates.

The task runs in a separate process so it stays active when a spacecraft
enters ``standby``. Standby suspends attitude control and station keeping.
A burn already in progress finishes at its scheduled cutoff, even if
the pointing mode changes. The example switches modes between burns.

The shared task also records the attitude reference, tracking error and
wheel torque commands every 10 s. These samples stay aligned with the
navigation data even when standby disables the attitude control tasks.

The plots sample applied thrust and fuel mass at 5 Hz. For spacecraft 1's
first burn, commanded at 2633 s, the first nonzero force sample is at
2633.2 s. The next Vizard frame shows the burn at 2634 s.

Choosing a chief
----------------

With ``relativeNavigation=False``, spacecraft 0 is the chief and only
spacecraft 1 and 2 maneuver. With ``relativeNavigation=True``, all three
maneuver relative to the formation barycenter. Each burn then also
moves the reference used by the other spacecraft.

For small offsets, choose target element differences :math:`\Delta oe_i`
whose mass-weighted sum vanishes. This keeps the targets consistent
with the barycenter to first order.

.. math::

    \sum_i m_i\,\Delta oe_i = 0

For example, spacecraft 0 and 1 start with equal masses and request
opposite eccentricity offsets of -0.005 and +0.005. Spacecraft 2
requests zero eccentricity offset.

Illustration of Simulation Results
----------------------------------

The attitude, power and propulsion plots show spacecraft 1. The orbit
plots show the formation with spacecraft 0 as chief::

    run(showPlots=True, numberSpacecraft=3, relativeNavigation=False)

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_attitude.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_rate.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_attitudeTrackingError.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_trackingErrorRate.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_attitudeReference.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_rateReference.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_rwMotorTorque.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_rwSpeeds.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_orbits.svg
   :align: center

In the Hill frame, spacecraft 0 stays at the origin. The curves trace
spacecraft 1 and 2 relative to this moving reference.

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_relativeOrbits.svg
   :align: center

Spacecraft 1 starts with nearly the same eccentricity as the chief.
The first two burns bring the eccentricity difference close to the
requested +0.005. A smaller residual remains in the mean anomaly.

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_oeDifferences.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_power.svg
   :align: center

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_fuel.svg
   :align: center

Each drop in fuel mass corresponds to a burn at full thrust (116 N).
The final burn lasts about 12 s. Sampling fuel and thrust at the dynamics
rate resolves this short correction.

.. image:: /_images/Scenarios/scenario_StationKeepingMultiSat_thrustPercentage.svg
   :align: center

"""

import copy
# Get current file path
import inspect
import math
import os
import sys

import numpy as np
from Basilisk.architecture import messaging
# Import utilities
from Basilisk.utilities import orbitalMotion, macros, vizSupport, RigidBodyKinematics as rbk

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

# Import master classes: simulation base class and scenario base class
sys.path.append(path + '/../')
sys.path.append(path + '/../modelsMultiSat')
sys.path.append(path + '/../plottingMultiSat')
from BSK_MultiSatMasters import BSKSim, BSKScenario
import BSK_EnvironmentEarth
import BSK_MultiSatDynamics
import BSK_MultiSatFsw

# Import plotting files for your scenario
import BSK_MultiSatPlotting as plt


class scenario_StationKeepingFormationFlying(BSKSim, BSKScenario):
    def __init__(self, numberSpacecraft, relativeNavigation):
        super(scenario_StationKeepingFormationFlying, self).__init__(
            numberSpacecraft, relativeNavigation=relativeNavigation,
            fswRate=1, dynRate=0.2, envRate=1, relNavRate=1)  # [s]
        self.name = 'scenario_StationKeepingFormationFlying'

        self.set_EnvModel(BSK_EnvironmentEarth)
        self.set_DynModel([BSK_MultiSatDynamics] * numberSpacecraft)
        self.set_FswModel([BSK_MultiSatFsw] * numberSpacecraft)

        # Run after all FSW processes (priority 100), even when a spacecraft is in standby.
        self.thrusterTaskName = "thrusterTask"
        thrusterProc = self.CreateNewProcess("ThrusterProcess", 50)
        thrusterProc.addTask(self.CreateNewTask(self.thrusterTaskName, macros.sec2nano(self.fswRate)))
        for model in self.DynModels:
            self.AddModelToTask(self.thrusterTaskName, model.thrusterDynamicEffector, 1)

        # declare empty class variables
        self.snTransLog = []
        self.snAttLog = []
        self.attErrorLog = []
        self.attRefLog = []
        self.rwMotorLog = []
        self.rwSpeedLog = []
        self.spLog = []
        self.psLog = []
        self.pmLog = []
        self.rwLogs = [[] for _ in range(self.numberSpacecraft)]
        self.fuelLog = []
        self.thrustLog = []
        self.chiefTransLog = None

        # declare empty containers for orbital elements
        self.oe = []

        # Set initial conditions and record the relevant messages
        self.configure_initial_conditions()
        self.log_outputs(relativeNavigation)

        if vizSupport.vizFound:
            self.vizPanels = []
            for model in self.DynModels:
                batteryPanel = vizSupport.vizInterface.GenericStorage()
                batteryPanel.label = "Battery"
                batteryPanel.units = "Ws"
                batteryPanel.color = vizSupport.vizInterface.IntVector(vizSupport.toRGBA255("red") + vizSupport.toRGBA255("lightgreen"))
                batteryPanel.thresholds = vizSupport.vizInterface.IntVector([20])
                batteryInMsg = messaging.PowerStorageStatusMsgReader()
                batteryInMsg.subscribeTo(model.powerMonitor.batPowerOutMsg)
                batteryPanel.batteryStateInMsg = batteryInMsg

                tankPanel = vizSupport.vizInterface.GenericStorage()
                tankPanel.label = "Tank"
                tankPanel.units = "kg"
                tankPanel.color = vizSupport.vizInterface.IntVector(vizSupport.toRGBA255("cyan"))
                tankInMsg = messaging.FuelTankMsgReader()
                tankInMsg.subscribeTo(model.fuelTankStateEffector.fuelTankOutMsg)
                tankPanel.fuelTankStateInMsg = tankInMsg

                self.vizPanels.append([batteryPanel, tankPanel])

            # Sample all spacecraft after the final thruster update.
            viz = vizSupport.enableUnityVisualization(
                self, self.thrusterTaskName, [model.scObject for model in self.DynModels],
                # saveFile=__file__,
                rwEffectorList=[model.rwStateEffector for model in self.DynModels],
                thrEffectorList=[[model.thrusterDynamicEffector] for model in self.DynModels],
                genericStorageList=self.vizPanels,
            )
            viz.settings.showSpacecraftLabels = True
            viz.settings.orbitLinesOn = 2  # show osculating relative orbit trajectories
            viz.settings.mainCameraTarget = "sat-1"
            viz.liveSettings.relativeOrbitChief = "sat-0"  # set the chief for relative orbit trajectory
            for model in self.DynModels:
                vizSupport.setInstrumentGuiSetting(viz, spacecraftName=model.scObject.ModelTag,
                                                   showGenericStoragePanel=True)

    def configure_initial_conditions(self):
        EnvModel = self.get_EnvModel()
        DynModels = self.get_DynModel()

        # Configure initial conditions for spacecraft 0
        self.oe.append(orbitalMotion.ClassicElements())
        self.oe[0].a = 1.4*EnvModel.planetRadius  # meters
        self.oe[0].e = 0.2
        self.oe[0].i = 45.0 * macros.D2R
        self.oe[0].Omega = 48.2 * macros.D2R
        self.oe[0].omega = 347.8 * macros.D2R
        self.oe[0].f = 85.3 * macros.D2R
        rN, vN = orbitalMotion.elem2rv(EnvModel.mu, self.oe[0])
        orbitalMotion.rv2elem(EnvModel.mu, rN, vN)
        DynModels[0].scObject.hub.r_CN_NInit = rN  # m   - r_CN_N
        DynModels[0].scObject.hub.v_CN_NInit = vN  # m/s - v_CN_N
        DynModels[0].scObject.hub.sigma_BNInit = [[0.1], [0.6], [-0.8]]  # sigma_BN_B
        DynModels[0].scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # rad/s - omega_BN_B

        # Configure initial conditions for spacecraft 1
        self.oe.append(copy.deepcopy(self.oe[0]))
        self.oe[1].f *= 1.001
        rN2, vN2 = orbitalMotion.elem2rv(EnvModel.mu, self.oe[1])
        orbitalMotion.rv2elem(EnvModel.mu, rN2, vN2)
        DynModels[1].scObject.hub.r_CN_NInit = rN2  # m   - r_CN_N
        DynModels[1].scObject.hub.v_CN_NInit = vN2  # m/s - v_CN_N
        DynModels[1].scObject.hub.sigma_BNInit = [[0.1], [0.6], [-0.8]]  # sigma_BN_B
        DynModels[1].scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # rad/s - omega_BN_B

        # Configure initial conditions for spacecraft 2
        self.oe.append(copy.deepcopy(self.oe[0]))
        self.oe[2].f *= 0.999
        rN3, vN3 = orbitalMotion.elem2rv(EnvModel.mu, self.oe[2])
        orbitalMotion.rv2elem(EnvModel.mu, rN3, vN3)
        DynModels[2].scObject.hub.r_CN_NInit = rN3  # m   - r_CN_N
        DynModels[2].scObject.hub.v_CN_NInit = vN3  # m/s - v_CN_N
        DynModels[2].scObject.hub.sigma_BNInit = [[0.1], [0.6], [-0.8]]  # sigma_BN_B
        DynModels[2].scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # rad/s - omega_BN_B

    def log_outputs(self, relativeNavigation):
        # Process outputs
        DynModels = self.get_DynModel()
        FswModels = self.get_FswModel()

        # Set the sampling time
        self.samplingTime = macros.sec2nano(10)  # [ns]

        # Log the barycenter's position and velocity
        if relativeNavigation:
            self.chiefTransLog = self.relativeNavigationModule.transOutMsg.recorder(self.samplingTime)
            self.AddModelToTask(self.relativeNavigationTaskName, self.chiefTransLog)

        # Loop through every spacecraft
        for spacecraft in range(self.numberSpacecraft):

            # log the navigation messages
            self.snTransLog.append(DynModels[spacecraft].simpleNavObject.transOutMsg.recorder(self.samplingTime))
            self.snAttLog.append(DynModels[spacecraft].simpleNavObject.attOutMsg.recorder(self.samplingTime))
            self.AddModelToTask(DynModels[spacecraft].taskName, self.snTransLog[spacecraft])
            self.AddModelToTask(DynModels[spacecraft].taskName, self.snAttLog[spacecraft])

            # Sample after FSW on the shared task so standby leaves no gaps in the plots.
            self.attRefLog.append(FswModels[spacecraft].attRefMsg.recorder(self.samplingTime))
            self.attErrorLog.append(FswModels[spacecraft].attGuidMsg.recorder(self.samplingTime))
            self.rwMotorLog.append(
                FswModels[spacecraft].rwMotorTorque.rwMotorTorqueOutMsg.recorder(self.samplingTime))
            self.AddModelToTask(self.thrusterTaskName, self.attRefLog[spacecraft])
            self.AddModelToTask(self.thrusterTaskName, self.attErrorLog[spacecraft])
            self.AddModelToTask(self.thrusterTaskName, self.rwMotorLog[spacecraft])

            # log the RW wheel speed information
            self.rwSpeedLog.append(DynModels[spacecraft].rwStateEffector.rwSpeedOutMsg.recorder(self.samplingTime))
            self.AddModelToTask(DynModels[spacecraft].taskName, self.rwSpeedLog[spacecraft])

            # Record the applied wheel torques.
            for item in range(DynModels[spacecraft].numRW):
                self.rwLogs[spacecraft].append(DynModels[spacecraft].rwStateEffector.rwOutMsgs[item].recorder(self.samplingTime))
                self.AddModelToTask(DynModels[spacecraft].taskName, self.rwLogs[spacecraft][item])

            # log the remaining power modules
            self.spLog.append(DynModels[spacecraft].solarPanel.nodePowerOutMsg.recorder(self.samplingTime))
            self.psLog.append(DynModels[spacecraft].powerSink.nodePowerOutMsg.recorder(self.samplingTime))
            self.pmLog.append(DynModels[spacecraft].powerMonitor.batPowerOutMsg.recorder(self.samplingTime))
            self.AddModelToTask(DynModels[spacecraft].taskName, self.spLog[spacecraft])
            self.AddModelToTask(DynModels[spacecraft].taskName, self.psLog[spacecraft])
            self.AddModelToTask(DynModels[spacecraft].taskName, self.pmLog[spacecraft])

            # Sample fuel and applied force after every 0.2 s dynamics step.
            model = DynModels[spacecraft]
            self.fuelLog.append(model.fuelTankStateEffector.fuelTankOutMsg.recorder())
            self.thrustLog.append(model.thrusterDynamicEffector.logger("forceExternal_B"))
            self.AddModelToTask(model.taskName, self.fuelLog[spacecraft])
            self.AddModelToTask(model.taskName, self.thrustLog[spacecraft])

    def pull_outputs(self, showPlots, relativeNavigation, spacecraftIndex):
        # Process outputs
        DynModels = self.get_DynModel()
        EnvModel = self.get_EnvModel()

        #
        #   Retrieve the logged data
        #
        dataUsReq = self.rwMotorLog[spacecraftIndex].motorTorque
        dataSigmaBR = self.attErrorLog[spacecraftIndex].sigma_BR
        dataOmegaBR = self.attErrorLog[spacecraftIndex].omega_BR_B
        dataSigmaBN = self.snAttLog[spacecraftIndex].sigma_BN
        dataOmegaBN_B = self.snAttLog[spacecraftIndex].omega_BN_B
        dataOmegaRW = self.rwSpeedLog[spacecraftIndex].wheelSpeeds
        dataSigmaRN = self.attRefLog[spacecraftIndex].sigma_RN
        dataOmegaRN_N = self.attRefLog[spacecraftIndex].omega_RN_N
        dataFuelMass = self.fuelLog[spacecraftIndex].fuelMass

        dataRW = [log.u_current for log in self.rwLogs[spacecraftIndex]]

        # Each spacecraft has one nozzle, so the force magnitude is its thrust.
        thrust = self.thrustLog[spacecraftIndex]
        thrustTime = thrust.times() * macros.NANO2MIN
        maxThrust = DynModels[spacecraftIndex].thrusterDynamicEffector.thrusterData[0].MaxThrust
        thrustFraction = np.linalg.norm(thrust.forceExternal_B, axis=1) / maxThrust

        # Save power info
        supplyData = self.spLog[spacecraftIndex].netPower
        sinkData = self.psLog[spacecraftIndex].netPower
        netData = self.pmLog[spacecraftIndex].currentNetPower

        # Retrieve the time info
        timeLineSetMin = self.snTransLog[spacecraftIndex].times() * macros.NANO2MIN
        timeLineSetSec = self.snTransLog[spacecraftIndex].times() * macros.NANO2SEC

        # Compute the number of time steps of the simulation
        simLength = len(timeLineSetMin)

        # Convert the reference attitude rate into body frame components
        dataOmegaRN_B = []
        for i in range(simLength):
            dcmBN = rbk.MRP2C(dataSigmaBN[i, :])
            dataOmegaRN_B.append(dcmBN.dot(dataOmegaRN_N[i, :]))
        dataOmegaRN_B = np.array(dataOmegaRN_B)

        # Extract position and velocity information for all spacecraft
        r_BN_N = [log.r_BN_N for log in self.snTransLog]
        v_BN_N = [log.v_BN_N for log in self.snTransLog]

        # Extract position and velocity information of the chief
        if relativeNavigation:
            dataChiefPosition = self.chiefTransLog.r_BN_N
            dataChiefVelocity = self.chiefTransLog.v_BN_N
        else:
            dataChiefPosition = r_BN_N[0]
            dataChiefVelocity = v_BN_N[0]

        # Spacecraft 0 is a deputy only when the barycenter is the chief.
        firstDeputy = 0 if relativeNavigation else 1
        dr = []
        for i in range(firstDeputy, self.numberSpacecraft):
            states = zip(dataChiefPosition, dataChiefVelocity, r_BN_N[i], v_BN_N[i])
            dr.append(np.array([orbitalMotion.rv2hill(rc, vc, rd, vd)[0] for rc, vc, rd, vd in states]))

        # Compute the orbital element differences between the spacecraft and the chief
        oed = np.empty((simLength, 6))
        for i in range(simLength):
            oe_tmp = orbitalMotion.rv2elem(EnvModel.mu, dataChiefPosition[i], dataChiefVelocity[i])
            oe2_tmp = orbitalMotion.rv2elem(EnvModel.mu, r_BN_N[spacecraftIndex][i], v_BN_N[spacecraftIndex][i])
            oed[i, 0] = (oe2_tmp.a - oe_tmp.a) / oe_tmp.a
            oed[i, 1] = oe2_tmp.e - oe_tmp.e
            oed[i, 2] = oe2_tmp.i - oe_tmp.i
            oed[i, 3] = oe2_tmp.Omega - oe_tmp.Omega
            oed[i, 4] = oe2_tmp.omega - oe_tmp.omega
            E_tmp = orbitalMotion.f2E(oe_tmp.f, oe_tmp.e)
            E2_tmp = orbitalMotion.f2E(oe2_tmp.f, oe2_tmp.e)
            oed[i, 5] = orbitalMotion.E2M(E2_tmp, oe2_tmp.e) - orbitalMotion.E2M(E_tmp, oe_tmp.e)
            for j in range(3, 6):
                if oed[i, j] > math.pi:
                    oed[i, j] = oed[i, j] - 2 * math.pi
                if oed[i, j] < -math.pi:
                    oed[i, j] = oed[i, j] + 2 * math.pi

        # Compute the orbit period
        T = 2*math.pi*math.sqrt(self.oe[spacecraftIndex].a ** 3 / EnvModel.mu)

        #
        # Plot results
        #
        plt.clear_all_plots()

        plt.plot_attitude(timeLineSetMin, dataSigmaBN, 1)
        plt.plot_rate(timeLineSetMin, dataOmegaBN_B, 2)
        plt.plot_attitude_error(timeLineSetMin, dataSigmaBR, 3)
        plt.plot_rate_error(timeLineSetMin, dataOmegaBR, 4)
        plt.plot_attitude_reference(timeLineSetMin, dataSigmaRN, 5)
        plt.plot_rate_reference(timeLineSetMin, dataOmegaRN_B, 6)
        plt.plot_rw_motor_torque(timeLineSetMin, dataUsReq, dataRW, DynModels[spacecraftIndex].numRW, 7)
        plt.plot_rw_speeds(timeLineSetMin, dataOmegaRW, DynModels[spacecraftIndex].numRW, 8)
        plt.plot_orbits(r_BN_N, self.numberSpacecraft, 9)
        plt.plot_relative_orbits(dr, self.numberSpacecraft, 10, firstDeputy=firstDeputy)
        plt.plot_orbital_element_differences(timeLineSetSec / T, oed, 11)
        plt.plot_power(timeLineSetMin, netData, supplyData, sinkData, 12)
        plt.plot_fuel(thrustTime, dataFuelMass, 13)
        plt.plot_thrust_percentage(thrustTime, [thrustFraction], 1, 14)

        figureList = {}
        if showPlots:
            plt.show_all_plots()
        else:
            fileName = os.path.basename(os.path.splitext(__file__)[0])
            figureNames = ["attitude", "rate", "attitudeTrackingError", "trackingErrorRate", "attitudeReference",
                           "rateReference", "rwMotorTorque", "rwSpeeds", "orbits", "relativeOrbits", "oeDifferences",
                           "power", "fuel", "thrustPercentage"]
            figureList = plt.save_all_plots(fileName, figureNames)

        # close the plots being saved off to avoid over-writing old and new figures
        plt.clear_all_plots()

        return figureList


def runScenario(scenario, relativeNavigation):
    """Run the two pointing modes with spacecraft 0 or the barycenter as chief.

    :param scenario: Configured three-spacecraft simulation.
    :param relativeNavigation: Use the formation barycenter as chief.
    """
    EnvModel = scenario.get_EnvModel()

    # Configure initial FSW attitude modes
    scenario.FSWModels[0].modeRequest = "sunPointing"
    scenario.FSWModels[1].modeRequest = "inertialPointing"
    scenario.FSWModels[2].modeRequest = "locationPointing"

    # Configure station keeping module
    for spacecraft in range(scenario.numberSpacecraft):
        if relativeNavigation:
            scenario.relativeNavigationModule.addSpacecraftToModel(
                scenario.DynModels[spacecraft].simpleNavObject.transOutMsg,
                scenario.DynModels[spacecraft].simpleMassPropsObject.vehicleConfigOutMsg)
            scenario.FSWModels[spacecraft].spacecraftReconfig.chiefTransInMsg.subscribeTo(
                scenario.relativeNavigationModule.transOutMsg)
        else:
            scenario.FSWModels[spacecraft].spacecraftReconfig.chiefTransInMsg.subscribeTo(
                scenario.DynModels[0].simpleNavObject.transOutMsg)

    # Configure the relative navigation module
    if relativeNavigation:
        scenario.relativeNavigationModule.useOrbitalElements = False
        scenario.relativeNavigationModule.mu = EnvModel.mu

    # Set up the station keeping requirements
    if relativeNavigation:
        scenario.FSWModels[0].stationKeeping = "ON"
        scenario.FSWModels[0].spacecraftReconfig.targetClassicOED = [0.0000, -0.005, -0.001, 0.0000, 0.0000, 0.000]
    scenario.FSWModels[1].stationKeeping = "ON"
    scenario.FSWModels[1].spacecraftReconfig.targetClassicOED = [0.0000, 0.005, 0.0000, 0.0000, 0.0000, -0.003]
    scenario.FSWModels[2].stationKeeping = "ON"
    scenario.FSWModels[2].spacecraftReconfig.targetClassicOED = [0.0000, 0.000, 0.001, 0.0000, 0.0000, 0.003]

    # Initialize simulation
    scenario.InitializeSimulation()

    # Configure run time and execute simulation
    simulationTime = macros.hour2nano(2.)
    scenario.ConfigureStopTime(simulationTime)
    scenario.ExecuteSimulation()

    # Reconfigure FSW attitude modes
    scenario.FSWModels[0].modeRequest = "locationPointing"
    scenario.FSWModels[1].modeRequest = "sunPointing"
    scenario.FSWModels[2].modeRequest = "inertialPointing"

    # Execute the simulation
    scenario.ConfigureStopTime(2 * simulationTime)
    scenario.ExecuteSimulation()


def run(showPlots, numberSpacecraft, relativeNavigation):
    """Run the station-keeping example.

    :param showPlots: Display the figures.
    :param numberSpacecraft: Use three spacecraft for the configured formation.
    :param relativeNavigation: Use the barycenter as chief if true and spacecraft 0 otherwise.
    :return: A dictionary of figures when running without display, otherwise an empty dictionary.
    """

    # Configure a scenario in the base simulation
    TheScenario = scenario_StationKeepingFormationFlying(numberSpacecraft, relativeNavigation)
    runScenario(TheScenario, relativeNavigation)
    figureList = TheScenario.pull_outputs(showPlots, relativeNavigation, 1)

    return figureList


if __name__ == "__main__":
    run(showPlots=True,
        numberSpacecraft=3,
        relativeNavigation=False
        )
