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

This script shows how to unload four reaction wheels using a set of eight
thrusters. The spacecraft orbits Earth under point-mass gravity, as in
:ref:`scenarioMomentumDumpingMuJoCo`. The net wheel momentum initially
exceeds the 80 N m s target.

- :ref:`thrMomentumManagement` checks the wheel momentum once after each reset.
  The initial threshold is infinite so the first check requests no impulse.
  The script sets the target and resets the module before the 10 s update.
- :ref:`thrForceMapping` maps the requested angular momentum change to nozzle
  impulses about the spacecraft center of mass. Setting ``angErrThresh`` above
  :math:`\pi` disables force scaling for this impulse calculation.
- :ref:`thrMomentumDumping` starts its control clock at zero and commands at
  most one second of firing per control period. A nonzero request at zero
  would already be eligible at 1 s.

At a shared tick, the 1 Hz flight software task runs first. Navigation uses
the initial state at zero and the most recently completed spacecraft state
thereafter, one 10 ms dynamics step behind the command time.

The 100 Hz dynamics task advances the spacecraft to the current tick before
the wheel and thruster effectors read the commands for the next interval.
:ref:`thrusterDynamicEffector` also publishes the completed step's nozzle
loads. A command at 10 s first appears in the force history at 10.01 s.

The script is found in the folder ``basilisk/examples`` and executed by using::

      python3 scenarioMomentumDumping.py

Illustration of Simulation Results
----------------------------------

The spacecraft starts at the desired attitude. As the wheels restore pointing
after the firings, the norm of their vector sum settles from 114.56 N m s to
about 80.01 N m s. Each wheel stores its spin inertia times its speed
along its spin axis. The dashed curve is the magnitude of the vector
sum in the body frame. It can rise between firings as the wheels
correct the attitude. Attitude motion and fractional pulse cutoffs
leave a small residual after the single momentum request.

.. image:: /_images/Scenarios/scenarioMomentumDumping3.svg
   :align: center

.. image:: /_images/Scenarios/scenarioMomentumDumping1.svg
   :align: center

Thrusters 2, 4, 6 and 8 fire for a full second at 10 s and deliver the
remaining impulse at 110 s. With ``maxCounterValue`` set to 99, one firing
period and 99 idle periods give 100 s between starts. The plots show the
requested impulse and the force for each active nozzle.

The impulse request is held after the initial check. The on-time commands
split it into two firings. For example, nozzle 2 needs 7.06 N s at 5 N,
so it fires for 1 s and then about 0.41 s.

.. image:: /_images/Scenarios/scenarioMomentumDumping5.svg
   :align: center

.. image:: /_images/Scenarios/scenarioMomentumDumping6.svg
   :align: center

Each column below starts a new firing. The dashed line marks the requested
cutoff. The force samples show the load at the end of each 10 ms step.
A pulse that ends inside a step still contributes to the integrated motion
even if the force is zero by the end of that step.

.. image:: /_images/Scenarios/scenarioMomentumDumping7.svg
   :align: center

"""

import os

import matplotlib.pyplot as plt
import numpy as np
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import (mrpFeedback, attTrackingError, inertial3D, rwMotorTorque,
                                    thrMomentumManagement, thrForceMapping, thrMomentumDumping)
from Basilisk.simulation import (reactionWheelStateEffector, thrusterDynamicEffector, simpleNav, spacecraft)
from Basilisk.utilities import (
    SimulationBaseClass,
    macros,
    orbitalMotion,
    simIncludeGravBody,
    simIncludeRW,
    simIncludeThruster,
    vizSupport,
)
from Basilisk.utilities import simHelpers

fileName = os.path.basename(os.path.splitext(__file__)[0])


def run(show_plots):
    """Run the scenario and return its figures.

    :param show_plots: Display the figures.
    :return: The figure dictionary.
    """

    # Create simulation variable names
    fswTask = "fswTask"
    dynTask = "dynTask"
    simProcessName = "simProcess"

    #  Create a sim module as an empty container
    scSim = SimulationBaseClass.SimBaseClass()

    #  create the simulation process
    dynProcess = scSim.CreateNewProcess(simProcessName)

    # create the dynamics task and specify the simulation time and integration update time
    simulationTime = macros.min2nano(5)  # [ns]
    simulationTimeStepFsw = macros.sec2nano(1)  # [ns]
    simulationTimeStepDyn = macros.sec2nano(0.01)  # [ns]
    # Publish commands before the dynamics task samples them at the same tick.
    dynProcess.addTask(scSim.CreateNewTask(fswTask, simulationTimeStepFsw), 2)
    dynProcess.addTask(scSim.CreateNewTask(dynTask, simulationTimeStepDyn), 1)

    #
    # setup the simulation tasks/objects
    #

    # initialize spacecraft object and set properties
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "Max-SC"

    # add spacecraft object to the simulation process
    scSim.AddModelToTask(dynTask, scObject, 1)

    # Model Earth as a point mass.
    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createEarth()
    earth.isCentralBody = True
    gravFactory.addBodiesTo(scObject)

    # setup the orbit using classical orbit elements
    oe = orbitalMotion.ClassicElements()
    oe.a = 7000. * 1000      # meters
    oe.e = 0.0001
    oe.i = 33.3 * macros.D2R
    oe.Omega = 148.2 * macros.D2R
    oe.omega = 347.8 * macros.D2R
    oe.f = 335 * macros.D2R
    rN, vN = orbitalMotion.elem2rv(earth.mu, oe)

    # To set the spacecraft initial conditions, the following initial position and velocity variables are set:
    scObject.hub.r_CN_NInit = rN                          # m   - r_BN_N
    scObject.hub.v_CN_NInit = vN                          # m/s - v_BN_N
    scObject.hub.sigma_BNInit = [0, 0., 0.]              # MRP set to customize initial inertial attitude
    scObject.hub.omega_BN_BInit = [[0.], [0.], [0.]]      # rad/s - omega_CN_B

    # define the simulation inertia
    I = [1700,  0.,    0.,
         0.,    1700,  0.,
         0.,    0.,    1800]
    scObject.hub.mHub = 2500  # kg - spacecraft mass
    r_CB_B = [0.0, 0.0, 1.28]  # [m] Center of mass relative to point B
    scObject.hub.r_BcB_B = r_CB_B
    scObject.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(I)

    #
    # add RW devices
    #
    # Make RW factory instance
    rwFactory = simIncludeRW.rwFactory()

    # store the RW dynamical model type
    varRWModel = messaging.BalancedWheels

    # create each RW by specifying the RW type, the spin axis gsHat, plus optional arguments
    c = 2**(-0.5)
    RW1 = rwFactory.create('Honeywell_HR16', [c, 0, c], maxMomentum=100., Omega=4000.  # RPM
                           , RWModel=varRWModel)
    RW2 = rwFactory.create('Honeywell_HR16', [0, c, c], maxMomentum=100., Omega=2000.  # RPM
                           , RWModel=varRWModel)
    RW3 = rwFactory.create('Honeywell_HR16', [-c, 0, c], maxMomentum=100., Omega=3500.  # RPM
                           , RWModel=varRWModel)
    RW4 = rwFactory.create('Honeywell_HR16', [0, -c, c], maxMomentum=100., Omega=0.  # RPM
                           , RWModel=varRWModel)

    numRW = rwFactory.getNumOfDevices()
    RW = [RW1, RW2, RW3, RW4]

    # create RW object container and tie to spacecraft object
    rwStateEffector = reactionWheelStateEffector.ReactionWheelStateEffector()
    rwStateEffector.ModelTag = "RW_cluster"
    rwFactory.addToSpacecraft(rwStateEffector.ModelTag, rwStateEffector, scObject)

    # Complete the previous interval before accepting new motor commands.
    scSim.AddModelToTask(dynTask, rwStateEffector)

    # Setup the FSW RW configuration message.
    fswRwParamMsg = rwFactory.getConfigMessage()

    # create arrays for thrusters' locations and directions
    a = 1.0  # [m]
    b = 1.28  # [m]
    location = [
        [-a, -a,  b],
        [ a, -a, -b],
        [ a, -a,  b],
        [ a,  a, -b],
        [ a,  a,  b],
        [-a,  a, -b],
        [-a,  a,  b],
        [-a, -a, -b]
    ]
    direction = [
        [ 1,  0,  0],
        [-1,  0,  0],
        [ 0,  1,  0],
        [ 0, -1,  0],
        [-1,  0,  0],
        [ 1,  0,  0],
        [ 0, -1,  0],
        [ 0,  1,  0]
    ]

    # Publish the completed step's nozzle loads for the recorders and Vizard.
    thrusterSet = thrusterDynamicEffector.ThrusterDynamicEffector()
    scSim.AddModelToTask(dynTask, thrusterSet)

    # Make a fresh thruster factory instance, this is critical to run multiple times
    thFactory = simIncludeThruster.thrusterFactory()

    # create the thruster devices by specifying the thruster type and its location and direction
    for pos_B, dir_B in zip(location, direction):
        thFactory.create('MOOG_Monarc_5', pos_B, dir_B, MaxThrust=5.0)  # [N]

    # get number of thruster devices
    numTh = thFactory.getNumOfDevices()

    # create thruster object container and tie to spacecraft object
    thrModelTag = "ACSThrusterDynamics"
    thFactory.addToSpacecraft(thrModelTag, thrusterSet, scObject)

    # Sample the latest spacecraft state before guidance, including the reset state at zero.
    sNavObject = simpleNav.SimpleNav()
    sNavObject.ModelTag = "SimpleNavigation"
    scSim.AddModelToTask(fswTask, sNavObject)

    # Setup the FSW thruster configuration message.
    fswThrConfigMsg = thFactory.getConfigMessage()

    #
    #   setup the FSW algorithm tasks
    #

    # setup inertial3D guidance module
    inertial3DObj = inertial3D.inertial3D()
    inertial3DObj.ModelTag = "inertial3D"
    scSim.AddModelToTask(fswTask, inertial3DObj)
    inertial3DObj.sigma_R0N = [0., 0., 0.]  # set the desired inertial orientation

    # setup the attitude tracking error evaluation module
    attError = attTrackingError.attTrackingError()
    attError.ModelTag = "attErrorInertial3D"
    scSim.AddModelToTask(fswTask, attError)

    # setup the MRP Feedback control module
    mrpControl = mrpFeedback.mrpFeedback()
    mrpControl.ModelTag = "mrpFeedback"
    scSim.AddModelToTask(fswTask, mrpControl)
    decayTime = 10.0  # [s]
    xi = 1.0  # [-] Damping ratio.
    mrpControl.Ki = -1  # make value negative to turn off integral feedback
    mrpControl.P = 3*np.max(I)/decayTime
    mrpControl.K = (mrpControl.P/xi)*(mrpControl.P/xi)/np.max(I)
    mrpControl.integralLimit = 2. / mrpControl.Ki * 0.1

    controlAxes_B = [1, 0, 0, 0, 1, 0, 0, 0, 1]

    # add module that maps the Lr control torque into the RW motor torques
    rwMotorTorqueObj = rwMotorTorque.rwMotorTorque()
    rwMotorTorqueObj.ModelTag = "rwMotorTorque"
    scSim.AddModelToTask(fswTask, rwMotorTorqueObj)
    # Make the RW control all three body axes
    rwMotorTorqueObj.controlAxes_B = controlAxes_B

    # Momentum dumping configuration
    thrDesatControl = thrMomentumManagement.thrMomentumManagement()
    thrDesatControl.ModelTag = "thrMomentumManagement"
    scSim.AddModelToTask(fswTask, thrDesatControl)
    thrDesatControl.hs_min = np.inf  # [N m s] Inhibit dumping during the initial coast.

    # setup the thruster force mapping module
    thrForceMappingObj = thrForceMapping.thrForceMapping()
    thrForceMappingObj.ModelTag = "thrForceMapping"
    scSim.AddModelToTask(fswTask, thrForceMappingObj)
    thrForceMappingObj.controlAxes_B = controlAxes_B
    thrForceMappingObj.thrForceSign = 1
    thrForceMappingObj.angErrThresh = 3.15  # [rad] Above pi to disable force scaling.

    # setup the thruster momentum dumping module
    thrDump = thrMomentumDumping.thrMomentumDumping()
    thrDump.ModelTag = "thrDump"
    scSim.AddModelToTask(fswTask, thrDump)
    thrDump.maxCounterValue = 99  # One firing period plus 99 idle periods between starts.
    thrDump.thrMinFireTime = 0.02  # [s]

    #
    # create simulation messages
    #

    # create the FSW vehicle configuration message
    # use the same inertia in the FSW algorithm as in the simulation
    vehicleConfigOut = messaging.VehicleConfigMsgPayload(ISCPntB_B=I, CoM_B=r_CB_B)
    vcMsg = messaging.VehicleConfigMsg().write(vehicleConfigOut)

    # if this scenario is to interface with the BSK Viz, uncomment the following lines
    if vizSupport.vizFound:
        viz = vizSupport.enableUnityVisualization(scSim, dynTask, scObject
                                                  # , saveFile=fileName
                                                  , rwEffectorList=rwStateEffector
                                                  , thrEffectorList=thrusterSet
                                                  )
        vizSupport.setActuatorGuiSetting(viz, viewRWPanel=True,
                                         viewRWHUD=True,
                                         viewThrusterPanel=True,
                                         viewThrusterHUD=True
                                         )

    # link messages
    sNavObject.scStateInMsg.subscribeTo(scObject.scStateOutMsg)
    attError.attNavInMsg.subscribeTo(sNavObject.attOutMsg)
    attError.attRefInMsg.subscribeTo(inertial3DObj.attRefOutMsg)
    mrpControl.guidInMsg.subscribeTo(attError.attGuidOutMsg)
    mrpControl.vehConfigInMsg.subscribeTo(vcMsg)
    mrpControl.rwParamsInMsg.subscribeTo(fswRwParamMsg)
    mrpControl.rwSpeedsInMsg.subscribeTo(rwStateEffector.rwSpeedOutMsg)
    rwMotorTorqueObj.rwParamsInMsg.subscribeTo(fswRwParamMsg)
    rwMotorTorqueObj.vehControlInMsg.subscribeTo(mrpControl.cmdTorqueOutMsg)
    rwStateEffector.rwMotorCmdInMsg.subscribeTo(rwMotorTorqueObj.rwMotorTorqueOutMsg)
    thrDesatControl.rwSpeedsInMsg.subscribeTo(rwStateEffector.rwSpeedOutMsg)
    thrDesatControl.rwConfigDataInMsg.subscribeTo(fswRwParamMsg)
    thrForceMappingObj.cmdTorqueInMsg.subscribeTo(thrDesatControl.deltaHOutMsg)
    thrForceMappingObj.thrConfigInMsg.subscribeTo(fswThrConfigMsg)
    thrForceMappingObj.vehConfigInMsg.subscribeTo(vcMsg)
    thrDump.thrusterConfInMsg.subscribeTo(fswThrConfigMsg)
    thrDump.deltaHInMsg.subscribeTo(thrDesatControl.deltaHOutMsg)
    thrDump.thrusterImpulseInMsg.subscribeTo(thrForceMappingObj.thrForceCmdOutMsg)
    thrusterSet.cmdsInMsg.subscribeTo(thrDump.thrusterOnTimeOutMsg)


    #
    #   Setup data logging before the simulation is initialized
    #
    # Record the tracking error and commands at the FSW rate.
    attErrorLog = attError.attGuidOutMsg.recorder()
    deltaHLog = thrDesatControl.deltaHOutMsg.recorder()
    thrMapLog = thrForceMappingObj.thrForceCmdOutMsg.recorder()
    onTimeLog = thrDump.thrusterOnTimeOutMsg.recorder()
    for log in (attErrorLog, deltaHLog, thrMapLog, onTimeLog):
        scSim.AddModelToTask(fswTask, log)

    # Sample each completed dynamics step to resolve the short firings.
    rwSpeedLog = rwStateEffector.rwSpeedOutMsg.recorder()
    scSim.AddModelToTask(dynTask, rwSpeedLog)
    thrLog = [msg.recorder() for msg in thrusterSet.thrusterOutMsgs]
    for log in thrLog:
        scSim.AddModelToTask(dynTask, log)

    # initialize Simulation:  This function runs the self_init()
    # cross_init() and reset() routines on each module.
    scSim.InitializeSimulation()

    # Stop one control period early so the next momentum check runs at 10 s.
    dumpStart = macros.sec2nano(10.0)  # [ns]
    scSim.ConfigureStopTime(dumpStart - simulationTimeStepFsw)
    scSim.ExecuteSimulation()
    thrDesatControl.hs_min = 80.0  # [N m s]
    thrDesatControl.Reset(scSim.TotalSim.CurrentNanos)

    scSim.ConfigureStopTime(simulationTime)
    scSim.ExecuteSimulation()

    dataSigmaBR = attErrorLog.sigma_BR
    dataOmegaBR = attErrorLog.omega_BR_B
    dataDH = deltaHLog.torqueRequestBody
    impulse = thrMapLog.thrForce[-1, :numTh]
    dataOnTime = onTimeLog.OnTimeRequest[:, :numTh]
    dataThr = np.column_stack([log.thrustForce for log in thrLog])

    # Sum the wheel momenta as vectors in the body frame before taking the norm.
    spinAxes_B = np.array([rw.gsHat_B for rw in RW]).reshape(numRW, 3)
    wheelMomentum = rwSpeedLog.wheelSpeeds[:, :numRW] * np.array([rw.Js for rw in RW])
    netMomentum_B = wheelMomentum @ spinAxes_B

    fswSeconds = onTimeLog.times() * macros.NANO2SEC
    dynSeconds = thrLog[0].times() * macros.NANO2SEC
    timeData = fswSeconds / 60  # [min]
    timeDataDyn = dynSeconds / 60  # [min]

    figureList = {}
    figureList[fileName + "1"] = plot_attitude_error(timeData, dataSigmaBR)
    figureList[fileName + "2"] = plot_rate_error(timeData, dataOmegaBR)
    figureList[fileName + "3"] = plot_rw_momenta(timeDataDyn, wheelMomentum, netMomentum_B, thrDesatControl.hs_min)
    figureList[fileName + "4"] = plot_DH(timeData, dataDH)
    figureList[fileName + "5"] = plot_thrImpulse(impulse)
    figureList[fileName + "6"] = plot_OnTimeRequest(fswSeconds, dataOnTime)
    figureList[fileName + "7"] = plot_thrForce(dynSeconds, dataThr, fswSeconds, dataOnTime)

    if show_plots:
        plt.show()

    # close the plots being saved off to avoid over-writing old and new figures
    plt.close("all")

    return figureList


# Plotting RW functions
def plot_attitude_error(timeData, dataSigmaBR):
    """Plot the attitude errors."""
    fig = plt.figure(1, clear=True)
    for idx in range(3):
        plt.plot(timeData, dataSigmaBR[:, idx],
                 color=simHelpers.getLineColor(idx, 3),
                 label=r'$\sigma_' + str(idx) + r'$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel(r'Attitude Error $\sigma_{B/R}$')
    return fig


def plot_rate_error(timeData, dataOmegaBR):
    """Plot the body angular velocity rate tracking errors."""
    fig = plt.figure(2, clear=True)
    for idx in range(3):
        plt.plot(timeData, dataOmegaBR[:, idx],
                 color=simHelpers.getLineColor(idx, 3),
                 label=r'$\omega_{BR,' + str(idx+1) + r'}$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel('Rate Tracking Error (rad/s) ')
    return fig


def plot_rw_momenta(timeData, wheelMomentum, netMomentum_B, target):
    """Plot the RW momenta."""
    numRW = wheelMomentum.shape[1]
    totMomentumNorm = np.linalg.norm(netMomentum_B, axis=1)
    fig = plt.figure(3, clear=True)
    for idx in range(numRW):
        plt.plot(timeData, wheelMomentum[:, idx],
                 color=simHelpers.getLineColor(idx, numRW),
                 label=r'$H_{' + str(idx+1) + r'}$')
    plt.plot(timeData, totMomentumNorm, '--',
             label=r'$\|H\|$')
    plt.axhline(target, color="0.4", linestyle=":", label="Target")
    plt.legend(ncol=3, loc="upper right")
    plt.xlabel('Time [min]')
    plt.ylabel('Wheel momentum [N m s]')
    return fig


def plot_DH(timeData, dataDH):
    """Plot the requested momentum change."""
    fig = plt.figure(4, clear=True)
    for idx in range(3):
        plt.step(timeData, dataDH[:, idx], where="post",
                 color=simHelpers.getLineColor(idx, 3),
                 label=r'$\Delta H_{' + str(idx+1) + r'}$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [min]')
    plt.ylabel(r'Requested $\Delta H$ [N m s]')
    return fig


def plot_thrImpulse(impulse):
    """Show how the requested impulse is distributed among the nozzles."""
    fig, ax = plt.subplots()
    ax.bar(np.arange(1, len(impulse) + 1), impulse)
    ax.set_xlabel("Nozzle number")
    ax.set_ylabel("Requested impulse [N s]")
    return fig


def plot_OnTimeRequest(fswTime, onTime):
    """Show how successive commands add up to the total on-time per nozzle."""
    fig, ax = plt.subplots()
    nozzles = np.arange(1, onTime.shape[1] + 1)
    total = np.zeros(len(nozzles))
    for pulse in np.flatnonzero(np.any(onTime > 0, axis=1)):
        ax.bar(nozzles, onTime[pulse], bottom=total, label=f"Start at {fswTime[pulse]:g} s")
        total += onTime[pulse]
    if np.any(total):
        ax.legend(loc="upper left")
    ax.set_xlabel("Nozzle number")
    ax.set_ylabel("Requested on-time [s]")
    return fig


def plot_thrForce(dynTime, force, fswTime, onTime):
    """Compare the sampled thrust with the commanded cutoff for each pulse."""
    pulses = np.flatnonzero(np.any(onTime > 0, axis=1))
    if pulses.size == 0:
        fig, ax = plt.subplots()
        ax.plot(dynTime, force)
        ax.set(xlabel="Time [s]", ylabel="Nozzle thrust [N]", title="No firing requested")
        return fig

    nozzles = np.flatnonzero(np.any(onTime > 0, axis=0))
    fig, axes = plt.subplots(len(nozzles), len(pulses), sharex=True, sharey=True, squeeze=False,
                             figsize=(8, 5), constrained_layout=True)
    for col, pulse in enumerate(pulses):
        elapsed = dynTime - fswTime[pulse]
        window = (elapsed >= -0.05) & (elapsed <= onTime.max() + 0.05)  # [s]
        axes[0, col].set_title(f"Start at {fswTime[pulse]:g} s")
        for row, nozzle in enumerate(nozzles):
            ax = axes[row, col]
            ax.step(elapsed[window], force[window, nozzle], where="pre")
            ax.axvline(onTime[pulse, nozzle], color="0.4", linestyle="--")
            axes[row, 0].set_ylabel(f"TH{nozzle + 1} [N]")
    fig.supxlabel("Time since command [s]")
    return fig


if __name__ == "__main__":
    run(True)
