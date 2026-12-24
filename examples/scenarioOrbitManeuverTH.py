#
#  ISC License
#
#  Copyright (c) 2024, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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
This example uses two finite burns to raise a low Earth orbit toward a
24-hour circular orbit. Velocity pointing keeps the thrust axis along
the direction of motion. The 3000 N nozzle raises apogee and the 420 N
nozzle raises perigee near the top of the transfer orbit.

Use the impulsive velocity changes from :ref:`scenarioHohmann` to estimate
the command duration for a spacecraft of constant mass :math:`m` with
maximum thrust :math:`F`.

.. math::

    t_{\mathrm{on}} = \frac{m\,\Delta v}{F}

:ref:`thrusterStateEffector` models the rise and decay of thrust. With a
first-order response, the impulse delivered during shutdown makes up for
the impulse lost during startup. The center of the impulse shifts later
by one time constant, 10 s here.

The burn times can fall between 2 s spacecraft updates. The thruster set
reads each time-stamped command before the spacecraft integrates the step
containing the burn start. The state effector averages the response over
that step for the RKF45 integrator and publishes the instantaneous force
at its end.

After the first command ends, the example allows 15 thrust time constants
for shutdown before predicting apogee. The second command starts half a
burn duration plus one time constant before apogee. This centers the
delivered impulse on the predicted apogee.

The script is found in the folder ``basilisk/examples`` and executed by using::

      python3 scenarioOrbitManeuverTH.py

Illustration of Simulation Results
----------------------------------

::

    run(show_plots=True)

.. image:: /_images/Scenarios/scenarioOrbitManeuverTH1.svg
   :align: center

During a finite burn the velocity direction changes as the spacecraft
moves along its orbit. The impulsive estimate therefore leaves the final
orbit slightly eccentric (about 0.017). Its semimajor axis is about
41,180 km, roughly 1,060 km short of the 24-hour target.

.. image:: /_images/Scenarios/scenarioOrbitManeuverTH2.svg
   :align: center

.. image:: /_images/Scenarios/scenarioOrbitManeuverTH3.svg
    :align: center

"""

#
# Basilisk Scenario Script and Integrated Test
#
# Purpose:  Integrated test of the spacecraft(), extForceTorque, velocityPoint(), simpleNav(),
#           attTrackingError(), thrusterStateEffector() and mrpFeedback() modules.  Illustrates
#           a 6-DOF spacecraft pointing itself in the velocity direction and using thrusters to
#           perform a Hohmann Transfer.
# Author:   William Schwend
# Creation Date:  Sep. 09, 2024
#

import os

import matplotlib.pyplot as plt
import numpy as np
# import message declarations
from Basilisk.architecture import messaging
# import FSW Algorithm related support
from Basilisk.fswAlgorithms import attTrackingError
from Basilisk.fswAlgorithms import mrpFeedback
from Basilisk.fswAlgorithms import velocityPoint
from Basilisk.simulation import extForceTorque
from Basilisk.simulation import simpleNav
# import simulation related support
from Basilisk.simulation import spacecraft
from Basilisk.simulation import svIntegrators
from Basilisk.simulation import thrusterStateEffector
# import general simulation support files
from Basilisk.utilities import simHelpers
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros
from Basilisk.utilities import orbitalMotion
from Basilisk.utilities import simIncludeGravBody
from Basilisk.utilities import simIncludeThruster
# attempt to import vizard
from Basilisk.utilities import vizSupport

fileName = os.path.basename(os.path.splitext(__file__)[0])


def run(show_plots):
    """Run the finite-burn transfer.

    :param show_plots: Display the figures.
    :return: The figure dictionary.
    """

    # Create simulation variable names
    simTaskName = "simTask"
    simProcessName = "simProcess"

    #  Create a sim module as an empty container
    scSim = SimulationBaseClass.SimBaseClass()

    #
    #  create the simulation process
    #
    dynProcess = scSim.CreateNewProcess(simProcessName)

    # create the dynamics task and specify the integration update time
    simulationTimeStep = macros.sec2nano(2.0)  # [ns]
    dynProcess.addTask(scSim.CreateNewTask(simTaskName, simulationTimeStep))

    #
    #   setup the simulation tasks/objects
    #

    # initialize spacecraft object and set properties
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "bsk-Sat"
    I = [900., 0., 0.,
         0., 800., 0.,
         0., 0., 600.]
    scObject.hub.mHub = 750.0  # kg - spacecraft mass
    scObject.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(I)

    # add spacecraft object to the simulation process
    scSim.AddModelToTask(simTaskName, scObject)

    # setup Gravity Body
    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createEarth()
    earth.isCentralBody = True  # ensure this is the central gravitational body
    mu = earth.mu

    # attach gravity model to spacecraft
    gravFactory.addBodiesTo(scObject)

    #
    #   initialize Spacecraft States with initialization variables
    #

    # setup the orbit using classical orbit elements
    oe = orbitalMotion.ClassicElements()
    rLEO = 7000. * 1000  # meters
    targetPeriod = 24.0 * 3600  # [s]
    targetRadius = (mu * (targetPeriod / (2 * np.pi))**2)**(1 / 3)  # [m]
    oe.a = rLEO
    oe.e = 0.0001
    oe.i = 0.0 * macros.D2R
    oe.Omega = 48.2 * macros.D2R
    oe.omega = 347.8 * macros.D2R
    oe.f = 85.3 * macros.D2R
    rN, vN = orbitalMotion.elem2rv(mu, oe)
    scObject.hub.r_CN_NInit = rN  # m - r_CN_N
    scObject.hub.v_CN_NInit = vN  # m - v_CN_N
    scObject.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]  # sigma_BN_B
    scObject.hub.omega_BN_BInit = [[0.0], [0.03], [0.01]]  # rad/s - omega_BN_B

    # set the simulation time
    n = np.sqrt(mu / oe.a / oe.a / oe.a)
    P = 2. * np.pi / n
    firstStart = macros.sec2nano(0.25 * P)  # [ns]

    # setup extForceTorque module
    # the control torque is read in through the messaging system
    extFTObject = extForceTorque.ExtForceTorque()
    extFTObject.ModelTag = "externalTorque"
    scObject.addDynamicEffector(extFTObject)
    scSim.AddModelToTask(simTaskName, extFTObject)

    # add the simple Navigation sensor module.  This sets the SC attitude, rate, position
    # velocity navigation message
    sNavObject = simpleNav.SimpleNav()
    sNavObject.ModelTag = "SimpleNavigation"
    scSim.AddModelToTask(simTaskName, sNavObject)
    sNavObject.scStateInMsg.subscribeTo(scObject.scStateOutMsg)

    # create the set of thruster in the dynamics task
    thrusterSet = thrusterStateEffector.ThrusterStateEffector()
    # Read the burn start time before integrating the step that contains it.
    scSim.AddModelToTask(simTaskName, thrusterSet, 1)

    # set the integrator to a variable time step of 4th-5th order
    integratorObject = svIntegrators.svIntegratorRKF45(scObject)
    scObject.setIntegrator(integratorObject)

    # Make a fresh thruster factory instance, this is critical to run multiple times
    thFactory = simIncludeThruster.thrusterFactory()

    # Both nozzles point along the same body axis.
    location = [0, 0, 1]  # [m]
    direction = [0, 0, 1]
    maxThrustTH1, maxThrustTH2 = 3000.0, 420.0  # [N]
    responseTime = 10.0  # [s] First-order thrust time constant.
    for thrust in (maxThrustTH1, maxThrustTH2):
        thFactory.create('Blank_Thruster', location, direction, cutoffFrequency=1.0 / responseTime,
                         MaxThrust=thrust, areaNozzle=0.046759, steadyIsp=318.0)  # [N], [m^2], [s]

    # create thruster object container and tie to spacecraft object
    thrModelTag = "GTOThrusterDynamics"
    thFactory.addToSpacecraft(thrModelTag, thrusterSet, scObject)

    # Configure thruster on-time message
    onTimeCmd = messaging.THRArrayOnTimeCmdMsgPayload(OnTimeRequest=[0, 0])

    thrOnTimeMsg = messaging.THRArrayOnTimeCmdMsg().write(onTimeCmd)
    thrusterSet.cmdsInMsg.subscribeTo(thrOnTimeMsg)

    #
    #   Setup the FSW algorithm tasks
    #

    # setup velocityPoint guidance module
    attGuidance = velocityPoint.velocityPoint()
    attGuidance.ModelTag = "velocityPoint"
    attGuidance.transNavInMsg.subscribeTo(sNavObject.transOutMsg)
    attGuidance.mu = mu
    scSim.AddModelToTask(simTaskName, attGuidance)

    # setup the attitude tracking error evaluation module
    attError = attTrackingError.attTrackingError()
    attError.ModelTag = "attErrorVelocityPoint"
    scSim.AddModelToTask(simTaskName, attError)
    attError.sigma_R0R = [np.tan(np.pi/8), 0,  0]
    attError.attRefInMsg.subscribeTo(attGuidance.attRefOutMsg)
    attError.attNavInMsg.subscribeTo(sNavObject.attOutMsg)

    # setup the MRP Feedback control module
    mrpControl = mrpFeedback.mrpFeedback()
    mrpControl.ModelTag = "mrpFeedback"
    scSim.AddModelToTask(simTaskName, mrpControl)
    mrpControl.guidInMsg.subscribeTo(attError.attGuidOutMsg)
    mrpControl.K = 3.5
    mrpControl.Ki = -1.0  # make value negative to turn off integral feedback
    mrpControl.P = 30.0
    mrpControl.integralLimit = 2. / mrpControl.Ki * 0.1

    # connect torque command to external torque effector
    extFTObject.cmdTorqueInMsg.subscribeTo(mrpControl.cmdTorqueOutMsg)

    #
    #   Setup data logging before the simulation is initialized
    #
    dataRec = scObject.scStateOutMsg.recorder()
    scSim.AddModelToTask(simTaskName, dataRec)
    thrustLogs = [msg.recorder() for msg in thrusterSet.thrusterOutMsgs]
    for log in thrustLogs:
        scSim.AddModelToTask(simTaskName, log)

    # create the FSW vehicle configuration message
    # use the same inertia in the FSW algorithm as in the simulation
    vehicleConfigOut = messaging.VehicleConfigMsgPayload(ISCPntB_B=I)
    vcMsg = messaging.VehicleConfigMsg().write(vehicleConfigOut)

    mrpControl.vehConfigInMsg.subscribeTo(vcMsg)


    # if this scenario is to interface with the BSK Viz, uncomment the following lines
    if vizSupport.vizFound:
        viz = vizSupport.enableUnityVisualization(scSim, simTaskName,  scObject
                                                  # , saveFile=fileName
                                                  , thrEffectorList=thrusterSet
                                                  , thrColors=vizSupport.toRGBA255("red")
                                                  )
        vizSupport.setActuatorGuiSetting(viz, showThrusterLabels=True)

    #
    #   initialize Simulation
    #
    scSim.InitializeSimulation()
    scSim.SetProgressBar(True)

    # Coast for a quarter orbit while aligning the thrust axis with the velocity.
    scSim.ConfigureStopTime(firstStart)
    scSim.ExecuteSimulation()

    # Estimate the first burn from the impulsive Hohmann transfer.
    state = scObject.scStateOutMsg.read()
    radius = np.linalg.norm(state.r_BN_N)
    speed = np.linalg.norm(state.v_BN_N)
    transferAxis = (radius + targetRadius) / 2
    transferSpeed = np.sqrt(mu * targetRadius / (transferAxis * radius))
    firstDuration = (transferSpeed - speed) * scObject.hub.mHub / maxThrustTH1  # [s]
    onTimeCmd.OnTimeRequest = [firstDuration, 0]
    thrOnTimeMsg.write(onTimeCmd, time=firstStart)

    # Allow the thrust to decay before estimating apogee from the new orbit.
    scSim.ConfigureStopTime(firstStart + macros.sec2nano(firstDuration + 15 * responseTime))
    scSim.ExecuteSimulation()
    state = scObject.scStateOutMsg.read()
    transfer = orbitalMotion.rv2elem(mu, np.array(state.r_BN_N), np.array(state.v_BN_N))
    meanMotion = np.sqrt(mu / transfer.a**3)
    eccentricAnomaly = orbitalMotion.f2E(transfer.f, transfer.e)
    meanAnomaly = orbitalMotion.E2M(eccentricAnomaly, transfer.e)
    timeToApogee = (np.pi - meanAnomaly) / meanMotion  # [s]
    apogeeTime = scSim.TotalSim.CurrentNanos + macros.sec2nano(timeToApogee)

    # At apogee the velocity is transverse, so its magnitude is h / r.
    apogeeRadius = transfer.rApoap
    apogeeSpeed = np.linalg.norm(np.cross(state.r_BN_N, state.v_BN_N)) / apogeeRadius
    circularSpeed = np.sqrt(mu / apogeeRadius)
    secondDuration = (circularSpeed - apogeeSpeed) * scObject.hub.mHub / maxThrustTH2  # [s]

    # Start early enough to center the delivered impulse on apogee.
    secondStart = apogeeTime - macros.sec2nano(secondDuration / 2 + responseTime)
    onTimeCmd.OnTimeRequest = [0, secondDuration]
    thrOnTimeMsg.write(onTimeCmd, time=secondStart)

    # Continue for an eighth of a circular orbit after the command ends.
    coastTime = 0.25 * np.pi * apogeeRadius / circularSpeed  # [s]
    scSim.ConfigureStopTime(secondStart + macros.sec2nano(secondDuration + coastTime))
    scSim.ExecuteSimulation()

    posData = dataRec.r_BN_N
    thrust = np.column_stack([log.thrustForce for log in thrustLogs])
    timeHours = dataRec.times() * macros.NANO2HOUR

    #
    #   plot the results
    #
    # draw the inertial position vector components
    plt.close("all")  # clears out plots from earlier test runs
    plt.figure(1)
    fig = plt.gcf()
    ax = fig.gca()
    ax.ticklabel_format(useOffset=False, style='plain')
    for idx in range(3):
        plt.plot(timeHours, posData[:, idx] / 1000.,
                 color=simHelpers.getLineColor(idx, 3),
                 label='$r_{BN,' + str(idx) + '}$')
    plt.legend(loc='lower right')
    plt.xlabel('Time [h]')
    plt.ylabel('Inertial Position [km]')
    figureList = {}
    pltName = fileName + "1"
    figureList[pltName] = plt.figure(1)

    plt.figure(2)
    plt.plot(timeHours, np.linalg.norm(posData, axis=1) / 1000, label="Orbital radius")  # [km]
    plt.axhline(targetRadius / 1000, color="0.4", linestyle="--", label="24-hour target")  # [km]
    plt.legend()
    plt.xlabel('Time [h]')
    plt.ylabel('Radius [km]')
    figureList[fileName + "2"] = plt.figure(2)

    plt.figure(3)
    plt.plot(timeHours, thrust[:, 0], label="Transfer burn")
    plt.plot(timeHours, thrust[:, 1], label="Circularization burn")
    plt.axvline(apogeeTime * macros.NANO2HOUR, color="0.4", linestyle="--", label="Predicted apogee")
    plt.legend(loc="upper center")
    plt.xlabel('Time [h]')
    plt.ylabel('Nozzle thrust [N]')
    pltName = fileName + "3"
    figureList[pltName] = plt.figure(3)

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
    )
