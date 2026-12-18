# ISC License
#
# Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

import gc
import inspect
import os
import warnings

import matplotlib.pyplot as plt
import numpy as np
import pytest
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError
from Basilisk.simulation import fuelTank
from Basilisk.simulation import gravityEffector
from Basilisk.simulation import linearSpringMassDamper
from Basilisk.simulation import prescribedMotionStateEffector
from Basilisk.simulation import sphericalPendulum
from Basilisk.simulation import spacecraft
from Basilisk.simulation import thrusterDynamicEffector, thrusterStateEffector
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import deprecated
from Basilisk.utilities import macros
from Basilisk.utilities import simIncludeThruster
from Basilisk.utilities import simHelpers

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))


def _usesExpiredDeprecation(accessor, message):
    """Return true if deprecated public access has reached the urgent warning phase."""
    expectedWarnings = (deprecated.BSKDeprecationWarning, deprecated.BSKUrgentDeprecationWarning)
    with pytest.warns(expectedWarnings, match=message) as warningList:
        accessor()
    return any(issubclass(w.category, deprecated.BSKUrgentDeprecationWarning) for w in warningList)


def _configureTankGeometry(tankModel):
    if hasattr(tankModel, "radiusTankInit"):
        tankModel.radiusTankInit = 1.0  # [m]
    if hasattr(tankModel, "lengthTank"):
        tankModel.lengthTank = 1.0  # [m]


def _buildAttachedSloshModel(sloshConstructor, wiring):
    """Build a tank with one attached slosh particle under a given registration wiring.

    ``wiring`` selects the order the effectors reach Spacecraft: "tankFirst" is the
    supported order, "sloshFirst" reverses it, and "sloshUnregistered" attaches the
    particle to the tank without ever adding it to Spacecraft. Returns the objects so
    the caller keeps them alive for the duration of the simulation.
    """
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("testProcess")
    taskName = "testTask"
    process.addTask(
        simulation.CreateNewTask(taskName, macros.sec2nano(0.1))
    )  # [s]

    dynamics = spacecraft.Spacecraft()
    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    tankModel.propMassInit = 20.0  # [kg]
    tankModel.radiusTankInit = 0.5  # [m]
    tank.setTankModel(tankModel)

    slosh = sloshConstructor()
    slosh.massInit = 5.0  # [kg]
    tank.pushFuelSloshParticle(slosh)

    if wiring == "sloshFirst":
        dynamics.addStateEffector(slosh)
        dynamics.addStateEffector(tank)
    elif wiring == "tankFirst":
        dynamics.addStateEffector(tank)
        dynamics.addStateEffector(slosh)
    elif wiring == "sloshUnregistered":
        dynamics.addStateEffector(tank)
    else:
        raise ValueError(f"unknown wiring {wiring}")

    simulation.AddModelToTask(taskName, tank)
    simulation.AddModelToTask(taskName, dynamics)
    return simulation, dynamics, tank, slosh


@pytest.mark.parametrize(
    "sloshConstructor",
    [
        linearSpringMassDamper.LinearSpringMassDamper,
        sphericalPendulum.SphericalPendulum,
    ],
)
def test_attachedSloshRequiresTankFirst(sloshConstructor):
    """Reject attached fuel slosh registered before its owning tank."""
    simulation, _dynamics, _tank, _slosh = _buildAttachedSloshModel(
        sloshConstructor, "sloshFirst"
    )
    with pytest.raises(
        BasiliskError,
        match="FuelTank must be added to Spacecraft before",
    ):
        simulation.InitializeSimulation()


@pytest.mark.parametrize(
    "sloshConstructor",
    [
        linearSpringMassDamper.LinearSpringMassDamper,
        sphericalPendulum.SphericalPendulum,
    ],
)
def test_attachedSloshRequiresSpacecraftRegistration(sloshConstructor):
    """Reject attached fuel slosh that never registers states with Spacecraft."""
    simulation, _dynamics, _tank, _slosh = _buildAttachedSloshModel(
        sloshConstructor, "sloshUnregistered"
    )
    with pytest.raises(
        BasiliskError,
        match="never added to Spacecraft",
    ):
        simulation.InitializeSimulation()


@pytest.mark.parametrize(
    "sloshConstructor",
    [
        linearSpringMassDamper.LinearSpringMassDamper,
        sphericalPendulum.SphericalPendulum,
    ],
)
def test_repeatedInitializationKeepsAttachedSloshValid(sloshConstructor):
    """Re-initializing a correctly ordered tank and slosh must not trip the guard."""
    simulation, _dynamics, _tank, _slosh = _buildAttachedSloshModel(
        sloshConstructor, "tankFirst"
    )
    simulation.InitializeSimulation()
    simulation.InitializeSimulation()


@pytest.mark.parametrize("updateOnly", [True, False])
def test_prescribedMotionRejectsVariableMassTank(updateOnly):
    """Reject variable-mass state effectors nested under prescribed motion."""
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("testProcess")
    taskName = "testTask"
    process.addTask(
        simulation.CreateNewTask(taskName, macros.sec2nano(0.1))
    )  # [s]

    dynamics = spacecraft.Spacecraft()
    prescribedBody = (
        prescribedMotionStateEffector.PrescribedMotionStateEffector()
    )
    prescribedBody.setMass(10.0)  # [kg]
    prescribedBody.setIPntPc_P(np.diag([2.0, 3.0, 4.0]))  # [kg*m^2]

    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    tankModel.propMassInit = 20.0  # [kg]
    tankModel.radiusTankInit = 0.5  # [m]
    tank.setTankModel(tankModel)
    tank.setFuelLeakRate(0.1)  # [kg/s]
    tank.setUpdateOnly(updateOnly)
    prescribedBody.addStateEffector(tank)
    dynamics.addStateEffector(prescribedBody)

    simulation.AddModelToTask(taskName, tank)
    simulation.AddModelToTask(taskName, prescribedBody)
    simulation.AddModelToTask(taskName, dynamics)
    with pytest.raises(
        BasiliskError,
        match="does not support nested variable-mass",
    ):
        simulation.InitializeSimulation()


@pytest.mark.parametrize(
    "sloshConstructor",
    [
        linearSpringMassDamper.LinearSpringMassDamper,
        sphericalPendulum.SphericalPendulum,
    ],
)
@pytest.mark.parametrize("updateOnly", [True, False])
def test_attachedSloshReportsComponentRates(sloshConstructor, updateOnly):
    """Verify attached tank and slosh retained-property derivatives.

    Coupled-depletion accelerations are regression baselines recorded from the
    current implementation, not analytic variable-mass truth values. The
    coupled-depletion rate still omits the mass-flow source first moments.
    """
    dynamics, tank, slosh = _initializeAttachedSlosh(
        sloshConstructor,
        updateOnly,
        leakRate=1.0,
    )

    tankMassRate = -0.8  # [kg/s]
    sloshMassRate = -0.2  # [kg/s]
    np.testing.assert_allclose(
        tank.effProps.mEffDot,
        tankMassRate,
        rtol=0.0,
        atol=1.0e-15,
    )
    np.testing.assert_allclose(
        slosh.fuelMassDot,
        sloshMassRate,
        rtol=0.0,
        atol=1.0e-15,
    )
    reportedMassRate = np.asarray(
        dynamics.dynManager.getPropertyReference("mDot_SC")
    ).reshape(-1)
    np.testing.assert_allclose(
        reportedMassRate,
        [-1.0],
        rtol=0.0,
        atol=1.0e-15,
    )

    offset_B = np.array([0.6, -0.3, 0.2])  # [m]
    totalMass = 125.0  # [kg]
    centerOfMass_B = 25.0*offset_B/totalMass  # [m]
    expectedCenterOfMassPrime_B = (
        -offset_B/totalMass + centerOfMass_B/totalMass
    )  # [m/s]
    centerOfMassPrime_B = np.asarray(
        dynamics.dynManager.getPropertyReference("centerOfMassPrimeSC")
    ).reshape(3)
    np.testing.assert_allclose(
        centerOfMassPrime_B,
        expectedCenterOfMassPrime_B,
        rtol=1.0e-14,
        atol=1.0e-16,
    )

    offsetTilde = np.array(
        [
            [0.0, -offset_B[2], offset_B[1]],
            [offset_B[2], 0.0, -offset_B[0]],
            [-offset_B[1], offset_B[0], 0.0],
        ]
    )  # [m]
    expectedSloshInertiaRate_B = (
        -sloshMassRate*offsetTilde@offsetTilde
    )  # [kg*m^2/s]
    np.testing.assert_allclose(
        np.asarray(slosh.effProps.IEffPrimePntB_B),
        expectedSloshInertiaRate_B,
        rtol=1.0e-14,
        atol=1.0e-16,
    )

    if updateOnly:
        control, _, _ = _initializeAttachedSlosh(
            sloshConstructor,
            updateOnly=True,
            leakRate=0.0,
        )
        np.testing.assert_allclose(
            _hubStateDerivatives(dynamics),
            _hubStateDerivatives(control),
            rtol=0.0,
            atol=1.0e-13,
        )
    else:
        if isinstance(
            slosh,
            linearSpringMassDamper.LinearSpringMassDamper,
        ):
            expectedVelocityDerivative_N = np.array(
                [
                    0.00440480657192980,
                    0.00124386704106702,
                    -0.00089226309734675,
                ]
            )  # [m/s^2]
            expectedRateDerivative_B = np.array(
                [
                    0.00337915307437880,
                    0.00416556431825436,
                    0.00444682568256779,
                ]
            )  # [rad/s^2]
        else:
            expectedVelocityDerivative_N = np.array(
                [
                    0.00527105039614227,
                    0.00102237938234717,
                    -0.00073415691683492,
                ]
            )  # [m/s^2]
            expectedRateDerivative_B = np.array(
                [
                    0.00337533072997688,
                    0.00425076546666240,
                    0.00457131641985391,
                ]
            )  # [rad/s^2]
        hubStateDerivatives = _hubStateDerivatives(dynamics)
        np.testing.assert_allclose(
            hubStateDerivatives[:3],
            expectedVelocityDerivative_N,
            rtol=1.0e-13,
            atol=1.0e-15,
        )
        np.testing.assert_allclose(
            hubStateDerivatives[3:],
            expectedRateDerivative_B,
            rtol=1.0e-13,
            atol=1.0e-15,
        )


def _initializeAttachedSlosh(sloshConstructor, updateOnly, leakRate):
    """Initialize a tank and stationary attached slosh at one offset."""
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("testProcess")
    taskName = "testTask"
    process.addTask(
        simulation.CreateNewTask(taskName, macros.sec2nano(0.1))
    )  # [s]

    dynamics = spacecraft.Spacecraft()
    dynamics.hub.mHub = 100.0  # [kg]
    dynamics.hub.r_BcB_B = [[0.0], [0.0], [0.0]]  # [m]
    dynamics.hub.IHubPntBc_B = np.diag(
        [80.0, 90.0, 100.0]
    )  # [kg*m^2]
    dynamics.hub.omega_BN_BInit = [[0.1], [-0.2], [0.15]]  # [rad/s]

    offset_B = np.array([0.6, -0.3, 0.2])  # [m]
    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    tankModel.propMassInit = 20.0  # [kg]
    tankModel.radiusTankInit = 0.5  # [m]
    tankModel.r_TcT_TInit = [[0.0], [0.0], [0.0]]  # [m]
    tank.setTankModel(tankModel)
    tank.setR_TB_B(offset_B)
    tank.setFuelLeakRate(leakRate)
    tank.setUpdateOnly(updateOnly)

    slosh = sloshConstructor()
    slosh.massInit = 5.0  # [kg]
    if isinstance(
        slosh,
        linearSpringMassDamper.LinearSpringMassDamper,
    ):
        slosh.k = 1.0  # [N/m]
        slosh.c = 0.0  # [N*s/m]
        slosh.r_PB_B = offset_B
        slosh.pHat_B = [1.0, 0.0, 0.0]
        slosh.rhoInit = 0.0  # [m]
        slosh.rhoDotInit = 0.0  # [m/s]
    else:
        slosh.pendulumRadius = 0.5  # [m]
        slosh.d = offset_B - np.array([0.5, 0.0, 0.0])  # [m]
        slosh.D = np.zeros((3, 3))  # [N*s/m]
        slosh.phiDotInit = 0.0  # [rad/s]
        slosh.thetaDotInit = 0.0  # [rad/s]

    tank.pushFuelSloshParticle(slosh)
    dynamics.addStateEffector(tank)
    dynamics.addStateEffector(slosh)
    simulation.AddModelToTask(taskName, tank)
    simulation.AddModelToTask(taskName, dynamics)
    simulation.InitializeSimulation()
    return dynamics, tank, slosh


def _hubStateDerivatives(dynamics):
    """Return translational and angular hub accelerations."""
    velocityDerivative_N = np.asarray(
        dynamics.dynManager.getStateObject(
            dynamics.hub.nameOfHubVelocity
        ).getStateDeriv()
    ).reshape(3)
    rateDerivative_B = np.asarray(
        dynamics.dynManager.getStateObject(
            dynamics.hub.nameOfHubOmega
        ).getStateDeriv()
    ).reshape(3)
    return np.concatenate((velocityDerivative_N, rateDerivative_B))


@pytest.mark.parametrize("thrusterConstructor", [thrusterDynamicEffector.ThrusterDynamicEffector,
                                                 thrusterStateEffector.ThrusterStateEffector])
def test_massDepletionTest(show_plots, thrusterConstructor):
    """Module Unit Test"""
    # The __tracebackhide__ setting influences pytest showing of tracebacks:
    # the mrp_steering_tracking() function will not be shown unless the
    # --fulltrace command line option is specified.
    __tracebackhide__ = True

    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"

    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    #   Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    testProcessRate = macros.sec2nano(0.1)  # [s]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # add thruster devices
    thFactory = simIncludeThruster.thrusterFactory()
    nozzle = thFactory.create(
        'TEST_Thruster',
        [1, 0, 0],  # location in B-frame
        [0, 1, 0]  # direction in B-frame
    )

    # create thruster object container and tie to spacecraft object
    thrustersEffector = thrusterConstructor()
    thFactory.addToSpacecraft("Thrusters", thrustersEffector, scObject)

    unitTestSim.fuelTankStateEffector = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    unitTestSim.fuelTankStateEffector.setTankModel(tankModel)
    initialFuelMass = 40.0  # [kg]
    tankModel.propMassInit = initialFuelMass
    tankModel.r_TcT_TInit = [[0.0], [0.0], [0.0]]
    unitTestSim.fuelTankStateEffector.setR_TB_B([[0.0], [0.0], [0.0]])  # [m]
    tankModel.radiusTankInit = 46.0 / 2.0 / 3.2808399 / 12.0

    # Add tank
    scObject.addStateEffector(unitTestSim.fuelTankStateEffector)
    unitTestSim.fuelTankStateEffector.addThrusterSet(thrustersEffector)

    # set thruster commands
    ThrustMessage = messaging.THRArrayOnTimeCmdMsgPayload()
    ThrustMessage.OnTimeRequest = [9.9]
    thrCmdMsg = messaging.THRArrayOnTimeCmdMsg().write(ThrustMessage)
    thrustersEffector.cmdsInMsg.subscribeTo(thrCmdMsg)

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, unitTestSim.fuelTankStateEffector)
    unitTestSim.AddModelToTask(unitTaskName, thrustersEffector)
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    unitTestSim.earthGravBody = gravityEffector.GravBodyData()
    unitTestSim.earthGravBody.planetName = "earth_planet_data"
    unitTestSim.earthGravBody.mu = 0.3986004415E+15  # meters
    unitTestSim.earthGravBody.isCentralBody = True

    scObject.gravField.gravBodies = spacecraft.GravBodyVector([unitTestSim.earthGravBody])

    dataLog = scObject.scStateOutMsg.recorder()
    fuelLog = unitTestSim.fuelTankStateEffector.fuelTankOutMsg.recorder()
    thrLog = thrustersEffector.thrusterOutMsgs[0].recorder()
    unitTestSim.AddModelToTask(unitTaskName, dataLog)
    unitTestSim.AddModelToTask(unitTaskName, fuelLog)
    unitTestSim.AddModelToTask(unitTaskName, thrLog)

    scObject.hub.mHub = 750.0
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]
    scObject.hub.IHubPntBc_B = [[900.0, 0.0, 0.0], [0.0, 800.0, 0.0], [0.0, 0.0, 600.0]]
    scObject.hub.r_CN_NInit = [[-4020338.690396649], [7490566.741852513], [5248299.211589362]]
    scObject.hub.v_CN_NInit = [[-5199.77710904224], [-3436.681645356935], [1041.576797498721]]
    scObject.hub.sigma_BNInit = [[0.1], [0.2], [-0.3]]
    scObject.hub.omega_BN_BInit = [[0.001], [-0.01], [0.03]]

    scObjectLog = scObject.logger(["totOrbAngMomPntN_N", "totRotAngMomPntC_N", "totRotEnergy"])
    unitTestSim.AddModelToTask(unitTaskName, scObjectLog)

    unitTestSim.InitializeSimulation()

    posRef = scObject.dynManager.getStateObject(scObject.hub.nameOfHubPosition)
    sigmaRef = scObject.dynManager.getStateObject(scObject.hub.nameOfHubSigma)

    stopTime = 60.0 * 10.0
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()
    orbAngMom_N = simHelpers.addTimeColumn(scObjectLog.times(), scObjectLog.totOrbAngMomPntN_N)
    rotAngMom_N = simHelpers.addTimeColumn(scObjectLog.times(), scObjectLog.totRotAngMomPntC_N)
    rotEnergy = simHelpers.addTimeColumn(scObjectLog.times(), scObjectLog.totRotEnergy)

    thrust = thrLog.thrustForce_B
    thrustPercentage = thrLog.thrustFactor
    fuelMass = fuelLog.fuelMass
    fuelMassDot = fuelLog.fuelMassDot

    plt.close("all")
    plt.figure(1)
    plt.plot(orbAngMom_N[:, 0] * 1e-9, orbAngMom_N[:, 1] - orbAngMom_N[0, 1], orbAngMom_N[:, 0] * 1e-9,
             orbAngMom_N[:, 2] - orbAngMom_N[0, 2], orbAngMom_N[:, 0] * 1e-9, orbAngMom_N[:, 3] - orbAngMom_N[0, 3])
    plt.title("Change in Orbital Angular Momentum")
    plt.figure(2)
    plt.plot(rotAngMom_N[:, 0] * 1e-9, rotAngMom_N[:, 1] - rotAngMom_N[0, 1], rotAngMom_N[:, 0] * 1e-9,
             rotAngMom_N[:, 2] - rotAngMom_N[0, 2], rotAngMom_N[:, 0] * 1e-9, rotAngMom_N[:, 3] - rotAngMom_N[0, 3])
    plt.title("Change in Rotational Angular Momentum")
    plt.figure(3)
    plt.plot(rotEnergy[:, 0] * 1e-9, rotEnergy[:, 1] - rotEnergy[0, 1])
    plt.title("Change in Rotational Energy")
    plt.figure(4)
    plt.plot(thrLog.times() * 1e-9, thrust[:, 0], thrLog.times() * 1e-9, thrust[:, 1], thrLog.times() * 1e-9,
             thrust[:, 2])
    plt.xlim([0, 20])
    plt.ylim([0, 1])
    plt.title("Thrust")
    plt.figure(5)
    plt.plot(thrLog.times() * 1e-9, thrustPercentage)
    plt.xlim([0, 20])
    plt.ylim([0, 1.1])
    plt.title("Thrust Percentage")
    plt.figure(6)
    plt.plot(fuelLog.times() * 1e-9, fuelMass)
    plt.xlim([0, 20])
    plt.title("Fuel Mass")
    plt.figure(7)
    plt.plot(fuelLog.times() * 1e-9, fuelMassDot)
    plt.xlim([0, 20])
    plt.title("Fuel Mass Dot")

    if show_plots:
        plt.show()
        plt.close('all')

    dataPos = posRef.getState()
    dataSigma = sigmaRef.getState()
    dataPos = [[dataPos[0][0], dataPos[1][0], dataPos[2][0]]]
    dataSigma = [[dataSigma[0][0], dataSigma[1][0], dataSigma[2][0]]]

    if thrustersEffector.__class__.__name__ == "ThrusterDynamicEffector":
        # Independent rigid-body RK4 solution with a spherical tank, firing for exactly 99 steps of 0.1 s.
        truePos = [[-6781593.40204449, 4946868.591289942, 5486741.668009688]]  # [m]
        trueSigma = [[0.14452488441899955, -0.06254923357190151, 0.2981276828920145]]  # [-]
    elif thrustersEffector.__class__.__name__ == "ThrusterStateEffector":
        # Independent rigid-body RK4 integration with a spherical tank and an analytical mean
        # thrust factor on each 0.1 s step. The command lasts 99 steps, followed by decay.
        truePos = [[-6781593.410989843, 4946868.603752743, 5486741.682411057]]  # [m]
        trueSigma = [[0.14449260587831467, -0.06236676373143761, 0.29775801036475097]]  # [-]
        # Independent continuous reference at 600 s. DOP853 (rtol 4e-14) integrated the two-body
        # orbit, Euler and MRP equations and tank mass, with I = I_hub + 2 m_fuel R^2 / 5.
        # Evaluate the exponential response at every stage and restart at the 9.9 s cutoff.
        continuous_position = [-6781593.410976425, 4946868.603745209, 5486741.682401986]  # [m]
        continuous_sigma = [0.1444926092113733, -0.06236673813195796, 0.2977580169166005]  # [-]
        position_error = np.linalg.norm(np.asarray(dataPos[0]) - continuous_position)
        attitude_error = np.linalg.norm(rbk.MRP2PRV(rbk.subMRP(dataSigma[0], continuous_sigma)))
        assert position_error < 3e-5  # [m] for the 0.1 s spacecraft period
        assert attitude_error < 1.5e-7  # [rad]

    # After complete shutdown, both models deliver the nominal thrust times commanded on-time.
    impulse = nozzle.MaxThrust * ThrustMessage.OnTimeRequest[0]
    expected_mass = initialFuelMass - impulse / (9.80665 * nozzle.steadyIsp)  # [kg], g0 [m/s^2]
    np.testing.assert_allclose(fuelMass[-1], expected_mass, rtol=0, atol=1e-11)  # [kg]

    np.testing.assert_allclose(dataPos, truePos, rtol=0, atol=1e-3, err_msg="Thruster position not equal")  # [m]

    for i in range(0, len(trueSigma)):
        # check a vector values
        np.testing.assert_allclose(dataSigma[i], trueSigma[i], rtol=1e-4, err_msg="Thruster attitude not equal")

    # target value computed from MaxThrust / (EARTH_GRAV * steadyIsp)
    np.testing.assert_allclose(fuelMassDot[100], -0.000403404216123, rtol=1e-3,
                               err_msg="Thruster mass depletion not ramped up")
    np.testing.assert_allclose(fuelMassDot[-1], 0, rtol=1e-12, err_msg="Thruster mass depletion not ramped down")


@pytest.mark.parametrize("sloshMass", [0.0, 10.0, 40.0])
def test_leakyTank(sloshMass):
    """A leaking tank sheds mDot*t from the vehicle, whatever share of it fuel slosh carries."""
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    #   Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    testProcessRate = macros.sec2nano(0.1)  # [s]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # Make Fuel Tank
    unitTestSim.fuelTankStateEffector = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    unitTestSim.fuelTankStateEffector.setTankModel(tankModel)
    initialFuelMass = 40.0  # [kg]
    tankModel.propMassInit = initialFuelMass

    # Add tank
    scObject.addStateEffector(unitTestSim.fuelTankStateEffector)

    # Carry part of the propellant outside the tank, in an attached fuel slosh particle
    particle = None
    if sloshMass > 0.0:
        particle = linearSpringMassDamper.LinearSpringMassDamper()
        particle.k = 100.0  # [N/m]
        particle.c = 1.0  # [N*s/m]
        particle.r_PB_B = [[0.0], [0.0], [0.0]]  # [m]
        particle.pHat_B = [[1.0], [0.0], [0.0]]
        particle.rhoInit = 0.0  # [m]
        particle.rhoDotInit = 0.0  # [m/s]
        particle.massInit = sloshMass  # [kg]
        unitTestSim.fuelTankStateEffector.pushFuelSloshParticle(particle)
        scObject.addStateEffector(particle)
    totalPropellant = initialFuelMass + sloshMass  # [kg]

    # Make the tank leaky
    leakRate = 1e-5  # [kg/s]
    unitTestSim.fuelTankStateEffector.setFuelLeakRate(leakRate)

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, unitTestSim.fuelTankStateEffector)
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    fuelLog = unitTestSim.fuelTankStateEffector.fuelTankOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, fuelLog)
    unitTestSim.InitializeSimulation()

    stopTime = 1000.0  # [s]
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()

    fuelMass = fuelLog.fuelMass
    fuelMassDot = fuelLog.fuelMassDot

    expectedTankMassRate = (
        -leakRate*initialFuelMass/totalPropellant
    )  # [kg/s]
    assert np.allclose(fuelMassDot, expectedTankMassRate, rtol=1e-6)

    # The tank drains only its share of the flow, so its mass follows
    # m(t) = m(0) * (1 - mDot*t/totalPropellant), which is m(0) - mDot*t when it carries it all.
    expectedTankMass = initialFuelMass * (1.0 - leakRate * stopTime / totalPropellant)  # [kg]
    assert np.isclose(fuelMass[-1], expectedTankMass, rtol=1e-6)

    # Whatever the split, the vehicle sheds exactly mDot*t.
    finalTankMass = scObject.dynManager.getStateObject(
        unitTestSim.fuelTankStateEffector.getNameOfMassState()).getState()[0][0]
    finalSloshMass = 0.0 if particle is None else scObject.dynManager.getStateObject(
        particle.nameOfMassState).getState()[0][0]
    shed = totalPropellant - (finalTankMass + finalSloshMass)  # [kg]
    assert np.isclose(shed, leakRate * stopTime, rtol=1e-6)


@pytest.mark.parametrize("dynamic", [False, True], ids=["state", "dynamic"])
@pytest.mark.parametrize("firing", [False, True], ids=["idle", "cancel-leak"])
@pytest.mark.parametrize("with_slosh", [False, True])
def test_initial_mount_with_leak_change(dynamic, firing, with_slosh):
    """Only the newly available nozzle contributes to the initial hub velocity correction."""
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = (100.0 * np.eye(3)).tolist()  # [kg*m^2]
    sc.hub.v_CN_NInit = [0, 1, 0]  # [m/s]
    mount = messaging.SCStatesMsg()
    if dynamic:
        thrusters = thrusterDynamicEffector.ThrusterDynamicEffector()
        nozzle = thrusterDynamicEffector.THRSimConfig()
    else:
        thrusters = thrusterStateEffector.ThrusterStateEffector()
        nozzle = thrusterStateEffector.THRSimConfig()
    nozzle.thrDir_B = [1, 0, 0]  # [-]
    nozzle.thrLoc_B = [0, 0, 0]  # [m]
    nozzle.MaxThrust = 2.0  # [N]
    nozzle.steadyIsp = 220.0  # [s]
    thrusters.addThruster(nozzle, mount)
    if dynamic:
        sc.addDynamicEffector(thrusters)
    else:
        thrusters.kappaInit = messaging.DoubleVector([float(firing)])  # [-]
        sc.addStateEffector(thrusters)
    tank = fuelTank.FuelTank()
    model = fuelTank.FuelTankModelConstantVolume()
    model.propMassInit = 20.0  # [kg]
    model.radiusTankInit = 0.5  # [m]
    tank.setTankModel(model)
    tank.setR_TB_B([0, 1.5, 0])  # [m]
    tank.addThrusterSet(thrusters)
    sc.addStateEffector(tank)
    particle_mass = 5.0 if with_slosh else 0.0  # [kg]
    if with_slosh:
        particle = linearSpringMassDamper.LinearSpringMassDamper()
        particle.massInit = particle_mass
        particle.r_PB_B = [0, 0.75, 0]  # [m]
        particle.pHat_B = [1, 0, 0]  # [-]
        particle.k = 1.0  # [N/m]
        tank.pushFuelSloshParticle(particle)
        sc.addStateEffector(particle)

    flow = nozzle.MaxThrust / (9.80665 * nozzle.steadyIsp) if firing else 0.0  # [kg/s]
    payload = messaging.MassFlowRateMsgPayload()
    payload.massFlowRate = flow
    leak = messaging.MassFlowRateMsg().write(payload, 0)
    tank.fuelLeakRateInMsg.subscribeTo(leak)
    thrusters.Reset(0)
    if dynamic and firing:
        cmd = messaging.THRArrayOnTimeCmdMsgPayload()
        cmd.OnTimeRequest = [10.0]  # [s]
        thrusters.cmdsInMsg.subscribeTo(messaging.THRArrayOnTimeCmdMsg().write(cmd, 0))
        thrusters.UpdateState(0)
    sc.Reset(0)
    initial_hub_speed = sc.scStateOutMsg.read().v_BN_N[1]
    payload.massFlowRate = 0.0 if firing else 0.1  # [kg/s]
    leak.write(payload, 0)
    mount.write(messaging.SCStatesMsgPayload(), 0)
    sc.UpdateState(0)
    fuel_mass = model.propMassInit + particle_mass
    fuel_center = (model.propMassInit * 1.5 + particle_mass * 0.75) / fuel_mass  # [m]
    scale = fuel_center * sc.hub.mHub / (sc.hub.mHub + fuel_mass)**2  # [m/kg]
    state = sc.scStateOutMsg.read()
    assert thrusters.mDotTotal == pytest.approx(flow)
    assert state.v_BN_N[1] == pytest.approx(initial_hub_speed + flow * scale, rel=0, abs=1e-15)
    assert state.v_CN_N[1] == pytest.approx(initial_hub_speed - payload.massFlowRate * scale, rel=0, abs=1e-15)
    np.testing.assert_array_equal(state.TotalAccumDV_CN_N, np.zeros(3))


def test_leakyTankInputMessageOverridesSetter():
    """Module Unit Test"""
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    #   Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    testProcessRate = macros.sec2nano(0.1)  # [s]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # Make Fuel Tank
    unitTestSim.fuelTankStateEffector = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    unitTestSim.fuelTankStateEffector.setTankModel(tankModel)
    initialFuelMass = 40.0  # [kg]
    tankModel.propMassInit = initialFuelMass

    # Add tank
    scObject.addStateEffector(unitTestSim.fuelTankStateEffector)

    # Make the tank leaky using the input message to override the configured value
    configuredLeakRate = 1.0e-5  # [kg/s]
    messageLeakRate = 2.0e-5  # [kg/s]
    unitTestSim.fuelTankStateEffector.setFuelLeakRate(configuredLeakRate)
    leakRateMsgPayload = messaging.MassFlowRateMsgPayload()
    leakRateMsgPayload.massFlowRate = messageLeakRate
    leakRateMsg = messaging.MassFlowRateMsg().write(leakRateMsgPayload)
    unitTestSim.fuelTankStateEffector.fuelLeakRateInMsg.subscribeTo(leakRateMsg)

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, unitTestSim.fuelTankStateEffector)
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    fuelLog = unitTestSim.fuelTankStateEffector.fuelTankOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, fuelLog)
    unitTestSim.InitializeSimulation()

    stopTime = 1000.0  # [s]
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()

    fuelMass = fuelLog.fuelMass
    fuelMassDot = fuelLog.fuelMassDot

    assert np.allclose(fuelMassDot, -messageLeakRate, rtol=1e-6)
    assert np.isclose(fuelMass[-1], initialFuelMass - stopTime * messageLeakRate, rtol=1e-6)


@pytest.mark.parametrize("tankModelConstructor", [fuelTank.FuelTankModelConstantVolume,
                                                  fuelTank.FuelTankModelConstantDensity,
                                                  fuelTank.FuelTankModelEmptying,
                                                  fuelTank.FuelTankModelUniformBurn,
                                                  fuelTank.FuelTankModelCentrifugalBurn])
def test_leakyTankRunsOutOfFuel(tankModelConstructor):
    """Module Unit Test"""
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    #   Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    testProcessRate = macros.sec2nano(0.1)  # [s]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # Make Fuel Tank
    unitTestSim.fuelTankStateEffector = fuelTank.FuelTank()
    tankModel = tankModelConstructor()
    _configureTankGeometry(tankModel)
    unitTestSim.fuelTankStateEffector.setTankModel(tankModel)
    initialFuelMass = 1.0e-4  # [kg]
    tankModel.propMassInit = initialFuelMass

    # Add tank
    scObject.addStateEffector(unitTestSim.fuelTankStateEffector)

    # Make the tank leaky
    leakRate = 1.0e-5  # [kg/s]
    unitTestSim.fuelTankStateEffector.setFuelLeakRate(leakRate)

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, unitTestSim.fuelTankStateEffector)
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    fuelLog = unitTestSim.fuelTankStateEffector.fuelTankOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, fuelLog)
    unitTestSim.InitializeSimulation()

    stopTime = 20.0  # [s]
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()

    fuelMass = fuelLog.fuelMass
    fuelMassDot = fuelLog.fuelMassDot
    fuelMassTolerance = 1e-14  # [kg]
    fuelMassDotTolerance = 1e-14  # [kg/s]

    assert np.all(np.isfinite(fuelMass))
    assert np.all(np.isfinite(fuelMassDot))
    assert np.all(fuelMass >= -fuelMassTolerance)
    assert np.isclose(fuelMass[-1], 0.0, atol=fuelMassTolerance)
    assert np.isclose(fuelMassDot[-1], 0.0, atol=fuelMassDotTolerance)
    assert np.any(np.isclose(fuelMassDot, -leakRate, rtol=1e-6))


@pytest.mark.parametrize(
    "sloshConstructor",
    [
        linearSpringMassDamper.LinearSpringMassDamper,
        sphericalPendulum.SphericalPendulum,
    ],
)
def test_attachedSloshMassClampsAtEmpty(sloshConstructor):
    """Clamp attached slosh mass when a depletion step crosses zero."""
    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("testProcess")
    taskName = "testTask"
    timeStep = 1.0  # [s]
    process.addTask(
        simulation.CreateNewTask(taskName, macros.sec2nano(timeStep))
    )

    dynamics = spacecraft.Spacecraft()
    dynamics.hub.mHub = 100.0  # [kg]
    dynamics.hub.IHubPntBc_B = np.diag(
        [80.0, 90.0, 100.0]
    )  # [kg*m^2]

    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    tankModel.propMassInit = 1.0e-4  # [kg]
    tankModel.radiusTankInit = 0.5  # [m]
    tank.setTankModel(tankModel)
    tank.setFuelLeakRate(1.0e-4)  # [kg/s]

    slosh = sloshConstructor()
    slosh.massInit = 2.5e-5  # [kg]
    if isinstance(
        slosh,
        linearSpringMassDamper.LinearSpringMassDamper,
    ):
        slosh.k = 1.0  # [N/m]
        slosh.c = 0.0  # [N*s/m]
        slosh.r_PB_B = np.zeros(3)  # [m]
        slosh.pHat_B = [1.0, 0.0, 0.0]
        slosh.rhoInit = 0.0  # [m]
        slosh.rhoDotInit = 0.0  # [m/s]
    else:
        slosh.pendulumRadius = 0.5  # [m]
        slosh.d = np.array([-0.5, 0.0, 0.0])  # [m]
        slosh.D = np.zeros((3, 3))  # [N*s/m]
        slosh.phiDotInit = 0.0  # [rad/s]
        slosh.thetaDotInit = 0.0  # [rad/s]

    tank.pushFuelSloshParticle(slosh)
    dynamics.addStateEffector(tank)
    dynamics.addStateEffector(slosh)
    simulation.AddModelToTask(taskName, tank)
    simulation.AddModelToTask(taskName, dynamics)
    simulation.InitializeSimulation()

    stopTime = 3.0  # [s]
    simulation.ConfigureStopTime(macros.sec2nano(stopTime))
    simulation.ExecuteSimulation()

    tankMass = dynamics.dynManager.getStateObject(
        tank.getNameOfMassState()
    ).getState()[0][0]
    sloshMass = dynamics.dynManager.getStateObject(
        slosh.nameOfMassState
    ).getState()[0][0]
    massTolerance = 1.0e-14  # [kg]

    assert np.isclose(tankMass, 0.0, atol=massTolerance)
    assert np.isclose(sloshMass, 0.0, atol=massTolerance)
    assert np.isclose(slosh.effProps.mEff, 0.0, atol=massTolerance)
    assert np.all(np.isfinite(_hubStateDerivatives(dynamics)))


@pytest.mark.parametrize("tankModelConstructor", [fuelTank.FuelTankModelConstantVolume,
                                                  fuelTank.FuelTankModelConstantDensity,
                                                  fuelTank.FuelTankModelEmptying,
                                                  fuelTank.FuelTankModelUniformBurn,
                                                  fuelTank.FuelTankModelCentrifugalBurn])
def test_tankModelOutlivesPythonReference(tankModelConstructor):
    """Regression test for issue #282.

    The tank model is created in Python and handed to the FuelTank via
    setTankModel(). Because the model is now held by a std::shared_ptr, dropping
    the only Python reference must NOT free the underlying C++ object: the tank
    co-owns it. Before the shared_ptr conversion the C++ member was a raw pointer,
    so this sequence left a dangling pointer (undefined behaviour). Here we drop
    the Python reference (del + gc.collect()) before the simulation runs and
    assert the model still drives correct, finite depletion results.
    """
    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProcessRate = macros.sec2nano(0.1)  # [s]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    unitTestSim.fuelTankStateEffector = fuelTank.FuelTank()
    tankModel = tankModelConstructor()
    _configureTankGeometry(tankModel)
    tankModel.propMassInit = 1.0e-4  # [kg]
    unitTestSim.fuelTankStateEffector.setTankModel(tankModel)

    # Drop the only Python reference to the model before the sim runs. With a
    # raw pointer this orphaned the C++ object; with shared_ptr the tank keeps it.
    del tankModel
    gc.collect()

    scObject.addStateEffector(unitTestSim.fuelTankStateEffector)
    leakRate = 1.0e-5  # [kg/s]
    unitTestSim.fuelTankStateEffector.setFuelLeakRate(leakRate)

    unitTestSim.AddModelToTask(unitTaskName, unitTestSim.fuelTankStateEffector)
    unitTestSim.AddModelToTask(unitTaskName, scObject)

    fuelLog = unitTestSim.fuelTankStateEffector.fuelTankOutMsg.recorder()
    unitTestSim.AddModelToTask(unitTaskName, fuelLog)
    unitTestSim.InitializeSimulation()

    stopTime = 20.0  # [s]
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()

    fuelMass = fuelLog.fuelMass
    fuelMassDot = fuelLog.fuelMassDot

    # If the model had been freed, these would be garbage / NaN or the sim would crash.
    assert np.all(np.isfinite(fuelMass))
    assert np.all(np.isfinite(fuelMassDot))
    assert np.any(np.isclose(fuelMassDot, -leakRate, rtol=1e-6))


def test_deprecatedPublicVariables():
    """Module Unit Test"""
    tank = fuelTank.FuelTank()

    dcm_TB = np.eye(3)
    r_TB_B = [[1.0], [2.0], [3.0]]  # [m]
    fuelLeakRate = 2.0e-5  # [kg/s]
    nameOfMassState = "fuelTankMassDeprecated"
    expiredDeprecation = False

    expiredDeprecation |= _usesExpiredDeprecation(
        lambda: setattr(tank, "nameOfMassState", nameOfMassState),
        "setNameOfMassState"
    )
    assert tank.getNameOfMassState() == nameOfMassState
    expiredDeprecation |= _usesExpiredDeprecation(lambda: getattr(tank, "nameOfMassState"), "getNameOfMassState")

    expiredDeprecation |= _usesExpiredDeprecation(lambda: setattr(tank, "dcm_TB", dcm_TB), "setDcm_TB")
    np.testing.assert_allclose(tank.getDcm_TB(), dcm_TB, rtol=1e-15)
    expiredDeprecation |= _usesExpiredDeprecation(lambda: getattr(tank, "dcm_TB"), "getDcm_TB")

    expiredDeprecation |= _usesExpiredDeprecation(lambda: setattr(tank, "r_TB_B", r_TB_B), "setR_TB_B")
    np.testing.assert_allclose(tank.getR_TB_B(), r_TB_B, rtol=1e-15)
    expiredDeprecation |= _usesExpiredDeprecation(lambda: getattr(tank, "r_TB_B"), "getR_TB_B")

    expiredDeprecation |= _usesExpiredDeprecation(lambda: setattr(tank, "updateOnly", False), "setUpdateOnly")
    assert tank.getUpdateOnly() is False
    expiredDeprecation |= _usesExpiredDeprecation(lambda: getattr(tank, "updateOnly"), "getUpdateOnly")

    expiredDeprecation |= _usesExpiredDeprecation(
        lambda: setattr(tank, "fuelLeakRate", fuelLeakRate),
        "setFuelLeakRate"
    )
    assert tank.getFuelLeakRate() == pytest.approx(fuelLeakRate)
    expiredDeprecation |= _usesExpiredDeprecation(lambda: getattr(tank, "fuelLeakRate"), "getFuelLeakRate")

    if expiredDeprecation:
        warnings.warn(
            "The cutoff date for deprecated FuelTank public variable access has passed. "
            "Remove the deprecated direct Python access to nameOfMassState, dcm_TB, r_TB_B, "
            "updateOnly, and fuelLeakRate from fuelTank.i and update this compatibility test.",
            UserWarning,
            stacklevel=1
        )


def test_depletionTorqueFollowsTankMounting():
    """A rotated, offset, depleting tank must spin a resting hub up about r_TB_B x dcm_TB^T k3."""
    dcm_TB = rbk.MRP2C([0.15, -0.25, 0.1])
    r_TB_B = np.array([0.6, 0.0, 0.4])  # [m]

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProc = unitTestSim.CreateNewProcess("TestProcess")
    testProc.addTask(unitTestSim.CreateNewTask("unitTask", macros.sec2nano(0.1)))

    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    scObject.hub.mHub = 500.0  # [kg]
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]  # [m]
    # isotropic keeps the torque axis an eigenvector, so the hub rate holds exactly on it
    scObject.hub.IHubPntBc_B = [[300.0, 0.0, 0.0], [0.0, 300.0, 0.0], [0.0, 0.0, 300.0]]  # [kg*m^2]
    scObject.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]
    scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # [rad/s]

    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelEmptying()
    tankModel.propMassInit = 200.0  # [kg]
    tankModel.r_TcT_TInit = [[0.0], [0.0], [0.0]]  # [m]
    tankModel.radiusTankInit = 0.5  # [m]
    tank.setTankModel(tankModel)
    tank.setDcm_TB(dcm_TB.tolist())
    tank.setR_TB_B(r_TB_B.reshape(3, 1).tolist())
    tank.setUpdateOnly(False)
    tank.setFuelLeakRate(1.0)  # [kg/s]

    scObject.addStateEffector(tank)
    unitTestSim.AddModelToTask("unitTask", scObject)
    unitTestSim.AddModelToTask("unitTask", tank)
    dataLog = scObject.scStateOutMsg.recorder()
    unitTestSim.AddModelToTask("unitTask", dataLog)

    unitTestSim.InitializeSimulation()
    unitTestSim.ConfigureStopTime(macros.sec2nano(20.0))
    unitTestSim.ExecuteSimulation()

    omega_BN_B = np.array(dataLog.omega_BN_B)[-1]  # [rad/s]
    k3_B = dcm_TB.transpose() @ np.array([0.0, 0.0, 1.0])
    expectedAxis = np.cross(r_TB_B, k3_B)
    expectedAxis /= np.linalg.norm(expectedAxis)
    np.testing.assert_allclose(omega_BN_B / np.linalg.norm(omega_BN_B), -expectedAxis, atol=1e-6)

    # Regression value after independently validating the emptying-model derivatives by finite differences.
    np.testing.assert_allclose(
        np.linalg.norm(omega_BN_B),
        2.6449538196e-04,  # [rad/s]
        rtol=1e-5,
        err_msg="depletion torque magnitude not equal")


def test_depletionTorqueUsesCurrentMassFlowRate():
    """A ramping leak must drive the depletion torque from the current mass-flow rate, not the
    previous integrator substep's, so an offset emptying tank under a time-varying flow reaches a
    hub rate the stale substep rate would miss."""
    dcm_TB = rbk.MRP2C([0.15, -0.25, 0.1])
    r_TB_B = np.array([0.6, 0.0, 0.4])  # [m]
    dt = 0.1  # [s]

    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProc = unitTestSim.CreateNewProcess("TestProcess")
    testProc.addTask(unitTestSim.CreateNewTask("unitTask", macros.sec2nano(dt)))

    scObject = spacecraft.Spacecraft()
    scObject.ModelTag = "spacecraftBody"
    scObject.hub.mHub = 500.0  # [kg]
    scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]  # [m]
    # isotropic keeps the torque axis an eigenvector, so the hub rate holds exactly on it
    scObject.hub.IHubPntBc_B = [[300.0, 0.0, 0.0], [0.0, 300.0, 0.0], [0.0, 0.0, 300.0]]  # [kg*m^2]
    scObject.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]
    scObject.hub.omega_BN_BInit = [[0.0], [0.0], [0.0]]  # [rad/s]

    tank = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelEmptying()
    tankModel.propMassInit = 300.0  # [kg]
    tankModel.r_TcT_TInit = [[0.0], [0.0], [0.0]]  # [m]
    tankModel.radiusTankInit = 0.5  # [m]
    tank.setTankModel(tankModel)
    tank.setDcm_TB(dcm_TB.tolist())
    tank.setR_TB_B(r_TB_B.reshape(3, 1).tolist())
    tank.setUpdateOnly(False)

    # Drive the leak rate from an input message so it can be ramped across the run
    leakPayload = messaging.MassFlowRateMsgPayload()
    leakMsg = messaging.MassFlowRateMsg()
    tank.fuelLeakRateInMsg.subscribeTo(leakMsg)

    scObject.addStateEffector(tank)
    unitTestSim.AddModelToTask("unitTask", scObject)
    unitTestSim.AddModelToTask("unitTask", tank)
    dataLog = scObject.scStateOutMsg.recorder()
    unitTestSim.AddModelToTask("unitTask", dataLog)

    unitTestSim.InitializeSimulation()

    # Linearly ramp the leak rate as mDot(t) = 1 + 0.5 t [kg/s], rewriting the message each step so the
    # tank mass rate changes over time and the substep lag in the mDot term becomes observable.
    baseRate = 1.0  # [kg/s]
    rampRate = 0.5  # [kg/s^2]
    stopTime = 15.0  # [s]
    for step in range(int(round(stopTime / dt))):
        leakPayload.massFlowRate = baseRate + rampRate * step * dt  # [kg/s]
        leakMsg.write(leakPayload)
        unitTestSim.ConfigureStopTime(macros.sec2nano((step + 1) * dt))
        unitTestSim.ExecuteSimulation()

    omega_BN_B = np.array(dataLog.omega_BN_B)[-1]  # [rad/s]
    k3_B = dcm_TB.transpose() @ np.array([0.0, 0.0, 1.0])
    expectedAxis = np.cross(r_TB_B, k3_B)
    expectedAxis /= np.linalg.norm(expectedAxis)
    np.testing.assert_allclose(omega_BN_B / np.linalg.norm(omega_BN_B), -expectedAxis, atol=1e-6)

    # Regression value after independently validating the emptying-model derivatives by finite differences.
    np.testing.assert_allclose(
        np.linalg.norm(omega_BN_B),
        1.5818171569e-03,  # [rad/s]
        rtol=1e-5,
        err_msg="depletion torque did not use the current mass-flow rate")


if __name__ == "__main__":
    test_massDepletionTest(True, thrusterDynamicEffector.ThrusterDynamicEffector)
    test_deprecatedPublicVariables()
