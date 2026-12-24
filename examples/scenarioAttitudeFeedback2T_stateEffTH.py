#
#  ISC License
#
#  Copyright (c) 2022, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

This example uses the two tasks and control law from :ref:`scenarioAttitudeFeedback2T_TH`.
At each 0.5 s control tick, navigation uses the latest completed spacecraft state.
Flight software runs first so :ref:`thrusterStateEffector` reads each command at its
write time, after the spacecraft has completed the preceding step.

The state effector models a first-order response with a 1 s time
constant. It averages the force over each 0.1 s dynamics step, including
pulses shorter than the step. The RKF78 integrator uses this force when
advancing the spacecraft. The last plot samples the instantaneous force
at each control tick, just before the new command takes effect.

Illustration of Simulation Results
----------------------------------

::

    run(show_plots=True, useDVThrusters=False)

The eight normally off attitude thrusters control all three axes.
Compare the last two plots. A short pulse begins to open a nozzle,
and the force decays gradually after the command ends.

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH10.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH20.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH30.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH40.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH50.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH60.svg
   :align: center


::

    run(show_plots=True, useDVThrusters=True)

The six normally on delta-v thrusters control only the x and y axes.
The first two 2 s requests hold the nozzles on during startup. Later
0.55 s requests also cover a full 0.5 s control period. Each new
command replaces the previous one. The force approaches 22 N per
nozzle between reductions in thrust.

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH11.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH21.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH31.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH41.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH51.svg
   :align: center

.. image:: /_images/Scenarios/scenarioAttitudeFeedback2T_stateEffTH61.svg
   :align: center

"""

#
# Basilisk Scenario Script and Integrated Test
#
# Purpose:  Integrated test of the spacecraft(), extForceTorque, simpleNav(), thrusterStateEffector() and
#           mrpFeedback() modules. Illustrates how thrusters detumble a spacecraft in orbit.
# Author: João Vaz Carneiro
# Creation Date:  July 27, 2022
#

import os

import matplotlib.pyplot as plt
import numpy as np
# import message declarations
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import attTrackingError
from Basilisk.fswAlgorithms import inertial3D
# import FSW Algorithm related support
from Basilisk.fswAlgorithms import mrpFeedback
from Basilisk.fswAlgorithms import thrFiringSchmitt
from Basilisk.fswAlgorithms import thrForceMapping
from Basilisk.simulation import extForceTorque
from Basilisk.simulation import simpleNav
# import simulation related support
from Basilisk.simulation import spacecraft
from Basilisk.simulation import svIntegrators
from Basilisk.simulation import thrusterStateEffector
# import general simulation support files
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros
from Basilisk.utilities import orbitalMotion
from Basilisk.utilities import simIncludeGravBody
from Basilisk.utilities import simIncludeThruster
# attempt to import vizard
from Basilisk.utilities import vizSupport
from Basilisk.utilities import simHelpers

fileName = os.path.basename(os.path.splitext(__file__)[0])


# Plotting functions
def plot_attitude_error(timeDataFSW, dataSigmaBR):
    """Plot the attitude errors."""
    plt.figure(1)
    for idx in range(3):
        plt.plot(timeDataFSW, dataSigmaBR[:, idx],
                 color=simHelpers.getLineColor(idx, 3),
                 label=r'$\sigma_' + str(idx) + r'$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel(r'Attitude Error $\sigma_{B/R}$')


def plot_rate_error(timeDataFSW, dataOmegaBR):
    """Plot the body angular velocity tracking errors."""
    plt.figure(2)
    for idx in range(3):
        plt.plot(timeDataFSW, dataOmegaBR[:, idx],
                 color=simHelpers.getLineColor(idx, 3),
                 label=r'$\omega_{BR,' + str(idx) + r'}$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel('Rate Tracking Error [rad/s] ')


def plot_requested_torque(timeDataFSW, dataLr):
    """Plot the commanded attitude control torque."""
    plt.figure(3)
    for idx in range(3):
        plt.step(timeDataFSW, dataLr[:, idx], where="post",
                 color=simHelpers.getLineColor(idx, 3),
                 label='$L_{r,' + str(idx) + '}$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel(r'Control Torque $L_r$ [Nm]')


def plot_thrForce(timeDataFSW, dataMap, numTh):
    """Plot the requested change in thrust from each nozzle's base state."""
    plt.figure(4)
    for idx in range(numTh):
        plt.step(timeDataFSW, dataMap[:, idx], where="post",
                 color=simHelpers.getLineColor(idx, numTh),
                 label=f"TH{idx + 1}")
    plt.legend(ncol=4, loc="best")
    plt.xlabel('Time [min]')
    plt.ylabel(r'Requested $\Delta F$ [N]')


def plot_OnTimeRequest(timeDataFSW, dataSchm, numTh):
    """Plot the thruster on time requests."""
    plt.figure(5)
    for idx in range(numTh):
        plt.step(timeDataFSW, dataSchm[:, idx], where="post",
                 color=simHelpers.getLineColor(idx, numTh),
                 label=f"TH{idx + 1}")
    plt.legend(ncol=4, loc="best")
    plt.xlabel('Time [min]')
    plt.ylabel('Requested on-time [s]')


def plot_trueThrForce(timeDataFSW, dataMap, numTh):
    """Plot the instantaneous nozzle forces."""
    plt.figure(6)
    for idx in range(numTh):
        plt.plot(timeDataFSW, dataMap[:, idx],
                 color=simHelpers.getLineColor(idx, numTh),
                 label=f"TH{idx + 1}")
    plt.legend(ncol=4, loc="best")
    plt.xlabel('Time [min]')
    plt.ylabel('Nozzle thrust [N]')


def run(show_plots, useDVThrusters):
    """Run attitude control with pulsed thrusters.

    :param show_plots: Display the figures.
    :param useDVThrusters: Use six normally on DV thrusters in place of eight normally off ACS thrusters.
    :return: The figure dictionary.
    """

    # Create simulation variable names
    dynTaskName = "dynTask"
    dynProcessName = "dynProcess"

    fswTaskName = "fswTask"
    fswProcessName = "fswProcess"

    #  Create a sim module as an empty container
    scSim = SimulationBaseClass.SimBaseClass()

    # set the simulation time variable used later on
    simulationTime = macros.min2nano(10.)

    #
    #  create the simulation process
    #
    # Publish the command before the thruster reads it at the same tick.
    dynProcess = scSim.CreateNewProcess(dynProcessName, 1)
    fswProcess = scSim.CreateNewProcess(fswProcessName, 2)

    # create the dynamics task and specify the integration update time
    simTimeStep = macros.sec2nano(0.1)  # [ns]
    dynProcess.addTask(scSim.CreateNewTask(dynTaskName, simTimeStep))
    fswTimeStep = macros.sec2nano(0.5)  # [ns]
    fswProcess.addTask(scSim.CreateNewTask(fswTaskName, fswTimeStep))

    #
    #   setup the simulation tasks/objects
    #

    # initialize spacecraft object and set properties
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "bsk-Sat"
    # define the simulation inertia
    I = [900., 0., 0.,
         0., 800., 0.,
         0., 0., 600.]
    scObject.hub.mHub = 750.0  # kg - spacecraft mass
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]  # m - position vector of body-fixed point B relative to CM
    scObject.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(I)

    # add spacecraft object to the simulation process
    scSim.AddModelToTask(dynTaskName, scObject)

    # clear prior gravitational body and SPICE setup definitions
    gravFactory = simIncludeGravBody.gravBodyFactory()

    # setup Earth Gravity Body
    earth = gravFactory.createEarth()
    earth.isCentralBody = True  # ensure this is the central gravitational body
    mu = earth.mu

    # attach gravity model to spacecraft
    gravFactory.addBodiesTo(scObject)

    # setup extForceTorque module
    # the control torque is read in through the messaging system
    extFTObject = extForceTorque.ExtForceTorque()
    extFTObject.ModelTag = "externalDisturbance"
    extFTObject.extTorquePntB_B = [[0.25], [-0.25], [0.1]]
    scObject.addDynamicEffector(extFTObject)
    scSim.AddModelToTask(dynTaskName, extFTObject)

    # add the simple Navigation sensor module.  This sets the SC attitude, rate, position
    # velocity navigation message
    sNavObject = simpleNav.SimpleNav()
    sNavObject.ModelTag = "SimpleNavigation"
    scSim.AddModelToTask(fswTaskName, sNavObject)

    # Each row pairs a body-frame position [m] with a thrust direction [-].
    if useDVThrusters:
        # Six parallel nozzles on a hexagon of radius 0.95 m.
        thrusterType = 'MOOG_Monarc_22_6'
        nozzles = [
            ([0, 0.95, -1.1], [0.0, 0.0, 1.0]),
            ([0.8227241335952166, 0.4750000000000003, -1.1], [0.0, 0.0, 1.0]),
            ([0.8227241335952168, -0.47499999999999976, -1.1], [0.0, 0.0, 1.0]),
            ([0, -0.95, -1.1], [0.0, 0.0, 1.0]),
            ([-0.8227241335952165, -0.4750000000000004, -1.1], [0.0, 0.0, 1.0]),
            ([-0.822724133595217, 0.4749999999999993, -1.1], [0.0, 0.0, 1.0]),
        ]
    else:
        # Four pairs of attitude thrusters above and below the body xy-plane.
        thrusterType = 'MOOG_Monarc_1'
        nozzles = [
            ([0.03874945160902288, -1.206182747348013, 0.85245], [-0.7071067811865476, 0.7071067811865475, 0.0]),
            ([0.03874945160902288, -1.206182747348013, -0.85245], [-0.7071067811865476, 0.7071067811865475, 0.0]),
            ([-0.038749451609022656, -1.206182747348013, 0.85245], [0.7071067811865475, 0.7071067811865476, 0.0]),
            ([-0.038749451609022656, -1.206182747348013, -0.85245], [0.7071067811865475, 0.7071067811865476, 0.0]),
            ([-0.03874945160902288, 1.206182747348013, 0.85245], [0.7071067811865476, -0.7071067811865475, 0.0]),
            ([-0.03874945160902288, 1.206182747348013, -0.85245], [0.7071067811865476, -0.7071067811865475, 0.0]),
            ([0.038749451609022656, 1.206182747348013, 0.85245], [-0.7071067811865475, -0.7071067811865476, 0.0]),
            ([0.038749451609022656, 1.206182747348013, -0.85245], [-0.7071067811865475, -0.7071067811865476, 0.0]),
        ]

    # Create the thruster set in the dynamics task.
    thrusterSet = thrusterStateEffector.ThrusterStateEffector()
    scSim.AddModelToTask(dynTaskName, thrusterSet)

    # set the integrator to a variable time step of 7th-8th order
    integratorObject = svIntegrators.svIntegratorRKF78(scObject)
    scObject.setIntegrator(integratorObject)

    # Make a fresh thruster factory instance, this is critical to run multiple times
    thFactory = simIncludeThruster.thrusterFactory()

    for pos_B, dir_B in nozzles:
        thFactory.create(thrusterType, pos_B, dir_B, cutoffFrequency=1.0)  # [1/s]

    # get number of thruster devices
    numTh = thFactory.getNumOfDevices()

    # create thruster object container and tie to spacecraft object
    thrModelTag = "ACSThrusterDynamics"
    thFactory.addToSpacecraft(thrModelTag, thrusterSet, scObject)

    #
    #   setup the FSW algorithm tasks
    #

    # setup inertial3D guidance module
    inertial3DObj = inertial3D.inertial3D()
    inertial3DObj.ModelTag = "inertial3D"
    inertial3DObj.sigma_R0N = [0., 0., 0.]  # set the desired inertial orientation
    scSim.AddModelToTask(fswTaskName, inertial3DObj)

    # setup the attitude tracking error evaluation module
    attError = attTrackingError.attTrackingError()
    attError.ModelTag = "attErrorInertial3D"
    scSim.AddModelToTask(fswTaskName, attError)

    # setup the MRP Feedback control module
    mrpControl = mrpFeedback.mrpFeedback()
    mrpControl.ModelTag = "mrpFeedback"
    scSim.AddModelToTask(fswTaskName, mrpControl)
    mrpControl.K = 3.5 * 10.0
    mrpControl.Ki = 0.0002  # make value negative to turn off integral feedback
    mrpControl.P = 30.0 * 10.0
    mrpControl.integralLimit = 2. / mrpControl.Ki * 0.1

    # setup the thruster force mapping module
    thrForceMappingObj = thrForceMapping.thrForceMapping()
    thrForceMappingObj.ModelTag = "thrForceMapping"
    scSim.AddModelToTask(fswTaskName, thrForceMappingObj)

    if useDVThrusters:
        controlAxes_B = [1, 0, 0,
                         0, 1, 0]
        thrForceMappingObj.thrForceSign = -1
    else:
        controlAxes_B = [1, 0, 0,
                         0, 1, 0,
                         0, 0, 1]
        thrForceMappingObj.thrForceSign = +1
    thrForceMappingObj.controlAxes_B = controlAxes_B

    # setup the Schmitt trigger thruster firing logic module
    thrFiringSchmittObj = thrFiringSchmitt.thrFiringSchmitt()
    thrFiringSchmittObj.ModelTag = "thrFiringSchmitt"
    scSim.AddModelToTask(fswTaskName, thrFiringSchmittObj)
    thrFiringSchmittObj.thrMinFireTime = 0.002  # [s]
    thrFiringSchmittObj.level_on = .75
    thrFiringSchmittObj.level_off = .25
    if useDVThrusters:
        thrFiringSchmittObj.baseThrustState = 1

    #
    #   Setup data logging before the simulation is initialized
    #

    mrpTorqueLog = mrpControl.cmdTorqueOutMsg.recorder()
    attErrorLog = attError.attGuidOutMsg.recorder()
    thrMapLog = thrForceMappingObj.thrForceCmdOutMsg.recorder()
    thrTrigLog = thrFiringSchmittObj.onTimeOutMsg.recorder()
    for log in (mrpTorqueLog, attErrorLog, thrMapLog, thrTrigLog):
        scSim.AddModelToTask(fswTaskName, log)

    thrForceLog = [msg.recorder(fswTimeStep) for msg in thrusterSet.thrusterOutMsgs]
    for log in thrForceLog:
        scSim.AddModelToTask(dynTaskName, log)

    # create FSW simulation messages
    #

    # create the FSW vehicle configuration message

    # use the same inertia in the FSW algorithm as in the simulation
    vehicleConfigOut = messaging.VehicleConfigMsgPayload(ISCPntB_B=I)
    vcMsg = messaging.VehicleConfigMsg().write(vehicleConfigOut)

    # Use the same nozzle geometry and maximum thrust in FSW and dynamics.
    fswThrConfigMsg = thFactory.getConfigMessage()

    #   set initial Spacecraft States
    #
    # setup the orbit using classical orbit elements
    oe = orbitalMotion.ClassicElements()
    oe.a = 10000000.0  # meters
    oe.e = 0.01
    oe.i = 33.3 * macros.D2R
    oe.Omega = 48.2 * macros.D2R
    oe.omega = 347.8 * macros.D2R
    oe.f = 85.3 * macros.D2R
    rN, vN = orbitalMotion.elem2rv(mu, oe)
    scObject.hub.r_CN_NInit = rN  # m   - r_CN_N
    scObject.hub.v_CN_NInit = vN  # m/s - v_CN_N
    scObject.hub.sigma_BNInit = [[0.1], [0.2], [-0.3]]  # sigma_BN_B
    scObject.hub.omega_BN_BInit = [[0.001], [-0.01], [0.03]]  # rad/s - omega_BN_B

    # connect messages
    sNavObject.scStateInMsg.subscribeTo(scObject.scStateOutMsg)
    attError.attNavInMsg.subscribeTo(sNavObject.attOutMsg)
    attError.attRefInMsg.subscribeTo(inertial3DObj.attRefOutMsg)
    mrpControl.guidInMsg.subscribeTo(attError.attGuidOutMsg)
    mrpControl.vehConfigInMsg.subscribeTo(vcMsg)
    thrForceMappingObj.cmdTorqueInMsg.subscribeTo(mrpControl.cmdTorqueOutMsg)
    thrForceMappingObj.thrConfigInMsg.subscribeTo(fswThrConfigMsg)
    thrForceMappingObj.vehConfigInMsg.subscribeTo(vcMsg)
    thrFiringSchmittObj.thrConfInMsg.subscribeTo(fswThrConfigMsg)
    thrFiringSchmittObj.thrForceInMsg.subscribeTo(thrForceMappingObj.thrForceCmdOutMsg)
    thrusterSet.cmdsInMsg.subscribeTo(thrFiringSchmittObj.onTimeOutMsg)

    # if this scenario is to interface with the BSK Viz, uncomment the following lines
    if vizSupport.vizFound:
        viz = vizSupport.enableUnityVisualization(scSim, dynTaskName,  scObject
                                                  # , saveFile=fileName
                                                  , thrEffectorList=thrusterSet
                                                  , thrColors=vizSupport.toRGBA255("red")
                                                  )
        vizSupport.setActuatorGuiSetting(viz, showThrusterLabels=True)

    #
    #   initialize Simulation
    #
    scSim.InitializeSimulation()

    #
    #   configure a simulation stop time and execute the simulation run
    #
    scSim.ConfigureStopTime(simulationTime)
    scSim.ExecuteSimulation()

    #
    #   retrieve the logged data
    #
    dataLr = mrpTorqueLog.torqueRequestBody
    dataSigmaBR = attErrorLog.sigma_BR
    dataOmegaBR = attErrorLog.omega_BR_B
    dataMap = thrMapLog.thrForce[:, :numTh]
    dataSchm = thrTrigLog.OnTimeRequest[:, :numTh]
    dataThrust = np.column_stack([log.thrustForce for log in thrForceLog])

    #   plot the results
    #
    timeDataFSW = attErrorLog.times() * macros.NANO2MIN
    plt.close("all")  # clears out plots from earlier test runs

    plot_attitude_error(timeDataFSW, dataSigmaBR)
    plot_rate_error(timeDataFSW, dataOmegaBR)
    plot_requested_torque(timeDataFSW, dataLr)
    plot_thrForce(timeDataFSW, dataMap, numTh)
    plot_OnTimeRequest(timeDataFSW, dataSchm, numTh)
    plot_trueThrForce(timeDataFSW, dataThrust, numTh)
    figureList = {f"{fileName}{i}{int(useDVThrusters)}": plt.figure(i) for i in range(1, 7)}

    if show_plots:
        plt.show()

    # close the plots being saved off to avoid over-writing old and new figures
    plt.close("all")

    return figureList


#
# This statement below ensures that the unit test scrip can be run as a
# stand-along python script
#
if __name__ == "__main__":
    run(
        True,  # show_plots
        False,  # useDVThrusters
    )
