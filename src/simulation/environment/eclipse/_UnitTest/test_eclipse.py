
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

#
# Eclipse Condition Unit Test
#
# Purpose:  Test the proper function of the Eclipse environment module.
#           This is done by comparing computed expected illumination factors in
#           particular eclipse conditions to what is simulated
# Author:   Patrick Kenneally
# Creation Date:  May. 31, 2017
#

import os
import numpy as np

import pytest
import datetime
from Basilisk import __path__
from Basilisk.simulation import eclipse
from Basilisk.simulation import spacecraft
from Basilisk.simulation import planetEphemeris
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros
from Basilisk.utilities import orbitalMotion
from Basilisk.utilities import simIncludeGravBody
from Basilisk.utilities import unitTestSupport
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError
from Basilisk.architecture.messaging import EclipseMsgPayload

bskPath = __path__[0]

path = os.path.dirname(os.path.abspath(__file__))

# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail(True)
@pytest.mark.parametrize("eclipseCondition, planet", [
("partial", "earth"), ("full", "earth"), ("none", "earth"), ("annular", "earth"),
("partial", "mars"), ("full", "mars"), ("none", "mars"), ("annular", "mars")])
def test_unitEclipse(show_plots, eclipseCondition, planet):
    """
**Test Description and Success Criteria**

The unit test validates the internal aspects of the Basilisk eclipse module by comparing simulated output with \
expected output. It validates the computation of a illumination factor for total eclipse, partial eclipse,annular eclipse, \
and no eclipse scenarios. The test is designed to analyze one type at a time for both Earth and Mars and is then \
repeated for all three.

Earth is set as the zero base for all eclipse types to test it as the occulting body. For full, partial, and \
no eclipse cases, orbital elements describing the spacecraft states are then converted to Cartesian vectors. \
These orbital elements vary for each eclipse type since the Sun and planet states are fixed. The conversion is \
made using the orbitalMotion elem2rv function, where the inputs are six orbital elements (a, e, i, Omega, omega, f) \
and the outputs are Cartesian position and velocity vectors. For the annular eclipse case, the conversion is \
avoided and a Cartesian position vector is initially provided instead. The vectors are then passed into \
spacecraft and, subsequently, the eclipse module through the Basilisk messaging system.

Testing the no eclipse case with Mars as the occulting body is the same as the Earth no eclipse test, except \
Mars is set as the zero base. The Mars full, partial, and annular eclipse cases, however, are like the Earth \
annular case where Cartesian vectors are, instead, the initial inputs. Since the test is performed as a single \
step process, the velocity is not necessarily needed as an input, so only a position vector is provided \
for these cases.

The illumination factor obtained through the module is compared to the expected result, which is either trivial or \
calculated, depending on the eclipse type. Full eclipse and no eclipse illumination factors are compared without the \
need for computation, since they are just 0.0 and 1.0, respectively. The partial and annular eclipse illumination \
factors, however, vary between 0.0 and 1.0. The partial-eclipse references use 90-digit disk-overlap \
calculations for DE442 with the Mars center from MAR099S. In the annular cases the disk of the planet lies \
inside the solar disk, so the \
truth value is the visible fraction :math:`1 - (b/a)^2` of the solar disk, where :math:`a` and :math:`b` are the \
apparent radii of the Sun and the planet.


**Test Parameters:**

- ``eclipseCondition``: [string]
  defines if the eclipse is partial, full, none or annular
- ``planet``: [string]
  defines which planet to use.  Options include "earth" and "mars"


**Description of Variables Being Tested**

In each test scenario the illumination eclipse variable

    ``illuminationFactor``

is pulled from the log data and compared to expected truth values.

    """
    [testResults, testMessage] = unitEclipse(show_plots, eclipseCondition, planet)
    assert testResults < 1, testMessage


def test_unitEclipseCustom(show_plots):
    """
**Test Description and Success Criteria**

The unit test validates the internal aspects of the Basilisk eclipse module by comparing simulated output with \
expected output. It validates the computation of a illumination factor for total eclipse using a custom gravity body.

This unit test sets up a custom gravity body, the asteroid Bennu, using the planetEphemeris module (i.e. Spice \
is not used for this test.) An empty spice planet message is created for the sun. The spacecraft is set 500 m \
on the side of the asteroid opposite of the sun.

The illumination factor obtained through the module is compared to the expected result, which is trivial to compute.

**Description of Variables Being Tested**

In this test scenario the illumination eclipse variable

    ``illuminationFactor``

is pulled from the log data and compared to the expected truth value.

    """
    [testResults, testMessage] = unitEclipseCustom(show_plots)
    assert testResults < 1, testMessage


def unitEclipse(show_plots, eclipseCondition, planet):
    __tracebackhide__ = True

    testFailCount = 0
    testMessages = []
    testTaskName = "unitTestTask"
    testProcessName = "unitTestProcess"
    testTaskRate = macros.sec2nano(1)

    # Create a simulation container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    testProc = unitTestSim.CreateNewProcess(testProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(testTaskName, testTaskRate))

    # Set up first spacecraft
    scObject_0 = spacecraft.Spacecraft()
    scObject_0.ModelTag = "spacecraft"
    unitTestSim.AddModelToTask(testTaskName, scObject_0)

    # setup Gravity Bodies
    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createEarth()
    mars = gravFactory.createMars()
    if planet == "earth":
        earth.isCentralBody = True
    elif planet == "mars":
        mars.isCentralBody = True
    scObject_0.gravField.gravBodies = spacecraft.GravBodyVector(list(gravFactory.gravBodies.values()))

    # setup Spice interface for some solar system bodies
    timeInitString = "2021 MAY 04 07:47:48.965 (UTC)"
    # earth and mars must come first as with gravBodies
    gravFactory.createSpiceInterface(
        time=timeInitString, spicePlanetNames=["earth", "mars", "sun", "venus"]
    )

    if planet == "earth":
        if eclipseCondition == "full":
            gravFactory.spiceObject.zeroBase = "earth"
            # set up spacecraft 0 position and velocity for full eclipse
            oe = orbitalMotion.ClassicElements()
            r_0 = (500 + orbitalMotion.REQ_EARTH)  # km
            oe.a = r_0
            oe.e = 0.00001
            oe.i = 5.0 * macros.D2R
            oe.Omega = 48.2 * macros.D2R
            oe.omega = 0 * macros.D2R
            oe.f = 173 * macros.D2R
            r_N_0, v_N_0 = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH, oe)
            scObject_0.hub.r_CN_NInit = r_N_0 * 1000  # convert to meters
            scObject_0.hub.v_CN_NInit = v_N_0 * 1000  # convert to meters
        elif eclipseCondition == "partial":
            gravFactory.spiceObject.zeroBase = "earth"
            # set up spacecraft 0 position and velocity for full eclipse
            oe = orbitalMotion.ClassicElements()
            r_0 = (500 + orbitalMotion.REQ_EARTH)  # km
            oe.a = r_0
            oe.e = 0.00001
            oe.i = 5.0 * macros.D2R
            oe.Omega = 48.2 * macros.D2R
            oe.omega = 0 * macros.D2R
            oe.f = 107.5 * macros.D2R
            r_N_0, v_N_0 = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH, oe)
            scObject_0.hub.r_CN_NInit = r_N_0 * 1000  # convert to meters
            scObject_0.hub.v_CN_NInit = v_N_0 * 1000  # convert to meters
        elif eclipseCondition == "none":
            oe = orbitalMotion.ClassicElements()
            r_0 = 9959991.68982  # km
            oe.a = r_0
            oe.e = 0.00001
            oe.i = 5.0 * macros.D2R
            oe.Omega = 48.2 * macros.D2R
            oe.omega = 0 * macros.D2R
            oe.f = 107.5 * macros.D2R
            r_N_0, v_N_0 = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH, oe)
            scObject_0.hub.r_CN_NInit = r_N_0 * 1000  # convert to meters
            scObject_0.hub.v_CN_NInit = v_N_0 * 1000  # convert to meters
        elif eclipseCondition == "annular":
            gravFactory.spiceObject.zeroBase = "earth"
            scObject_0.hub.r_CN_NInit = [-326716535628.942, -287302983139.247, -124542549301.050]

    elif planet == "mars":
        if eclipseCondition == "full":
            gravFactory.spiceObject.zeroBase = "mars"
            scObject_0.hub.r_CN_NInit = [-2930233.55919119, 2567609.100747609, 41384.23366372246] # meters
        elif eclipseCondition == "partial":
            gravFactory.spiceObject.zeroBase = "mars"
            scObject_0.hub.r_CN_NInit = [-6050166.454829555, 2813822.447404055, 571725.5651779658] # meters
        elif eclipseCondition == "none":
            oe = orbitalMotion.ClassicElements()
            r_0 = 9959991.68982  # km
            oe.a = r_0
            oe.e = 0.00001
            oe.i = 5.0 * macros.D2R
            oe.Omega = 48.2 * macros.D2R
            oe.omega = 0 * macros.D2R
            oe.f = 107.5 * macros.D2R
            r_N_0, v_N_0 = orbitalMotion.elem2rv(orbitalMotion.MU_MARS, oe)
            scObject_0.hub.r_CN_NInit = r_N_0 * 1000  # convert to meters
            scObject_0.hub.v_CN_NInit = v_N_0 * 1000  # convert to meters
        elif eclipseCondition == "annular":
            gravFactory.spiceObject.zeroBase = "mars"
            scObject_0.hub.r_CN_NInit = [-427424601171.464, 541312532797.400, 259820030623.064]  # meters

    unitTestSim.AddModelToTask(testTaskName, gravFactory.spiceObject, -1)

    eclipseObject = eclipse.Eclipse()
    eclipseObject.addSpacecraftToModel(scObject_0.scStateOutMsg)
    eclipseObject.addPlanetToModel(gravFactory.spiceObject.planetStateOutMsgs[3])   # venus
    eclipseObject.addPlanetToModel(gravFactory.spiceObject.planetStateOutMsgs[1])   # mars
    eclipseObject.addPlanetToModel(gravFactory.spiceObject.planetStateOutMsgs[0])   # earth
    eclipseObject.sunInMsg.subscribeTo(gravFactory.spiceObject.planetStateOutMsgs[2])   # sun

    unitTestSim.AddModelToTask(testTaskName, eclipseObject)

    dataLog = eclipseObject.eclipseOutMsgs[0].recorder()
    unitTestSim.AddModelToTask(testTaskName, dataLog)

    unitTestSim.InitializeSimulation()

    # Execute the simulation for one time step
    unitTestSim.TotalSim.SingleStepProcesses()

    eclipseData_0 = dataLog.illuminationFactor
    # Obtain body position vectors to check with MATLAB

    errTol = 1E-12
    if planet == "earth":
        if eclipseCondition == "partial":
            truthilluminationFactor = 0.6231074168898388  # [-] Partial eclipse by Earth
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Earth partial eclipse condition")

        elif eclipseCondition == "full":
            truthilluminationFactor = 0.0
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Earth full eclipse condition")

        elif eclipseCondition == "none":
            truthilluminationFactor = 1.0
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Earth none eclipse condition")
        elif eclipseCondition == "annular":
            truthilluminationFactor = 0.9998502746611892  # [-] 1 - (b/a)^2
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Earth annular eclipse condition")

    elif planet == "mars":
        if eclipseCondition == "partial":
            truthilluminationFactor = 0.18745040074169365  # [-] Partial eclipse by Mars
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Mars partial eclipse condition")
        elif eclipseCondition == "full":
            truthilluminationFactor = 0.0
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Mars full eclipse condition")
        elif eclipseCondition == "none":
            truthilluminationFactor = 1.0
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Mars none eclipse condition")
        elif eclipseCondition == "annular":
            truthilluminationFactor = 0.9999575486261927  # [-] 1 - (b/a)^2
            if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
                testFailCount += 1
                testMessages.append("Illumination Factor failed for Mars annular eclipse condition")

    if testFailCount == 0:
        print("PASSED: " + planet + "-" + eclipseCondition)
        # return fail count and join into a single string all messages in the list
        # testMessage
    else:
        print(testMessages)

    print('The error tolerance for all tests is ' + str(errTol))

    #
    #  unload the SPICE libraries that were loaded by the spiceObject earlier
    #
    gravFactory.unloadSpiceKernels()

    return [testFailCount, ''.join(testMessages)]

def unitEclipseCustom(show_plots):
    __tracebackhide__ = True

    testFailCount = 0
    testMessages = []
    testTaskName = "unitTestTask"
    testProcessName = "unitTestProcess"
    testTaskRate = macros.sec2nano(1)

    # Create a simulation container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    testProc = unitTestSim.CreateNewProcess(testProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(testTaskName, testTaskRate))

    # Set up first spacecraft
    scObject_0 = spacecraft.Spacecraft()
    scObject_0.ModelTag = "spacecraft"
    unitTestSim.AddModelToTask(testTaskName, scObject_0)

    # setup Gravity Bodies
    gravFactory = simIncludeGravBody.gravBodyFactory()
    mu_bennu = 4.892
    custom = gravFactory.createCustomGravObject("custom", mu_bennu) # creates a custom grav object (bennu)
    scObject_0.gravField.gravBodies = spacecraft.GravBodyVector(list(gravFactory.gravBodies.values()))

    # Create the ephemeris data for the bodies
    # setup celestial object ephemeris module
    gravBodyEphem = planetEphemeris.PlanetEphemeris()
    gravBodyEphem.ModelTag = 'planetEphemeris'
    gravBodyEphem.setPlanetNames(planetEphemeris.StringVector(["custom"]))

    # Specify bennu orbit
    oeAsteroid = planetEphemeris.ClassicElements()
    oeAsteroid.a = 1.1259 * orbitalMotion.AU * 1000. # m
    oeAsteroid.e = 0.20373
    oeAsteroid.i = 6.0343 * macros.D2R
    oeAsteroid.Omega = 2.01820 * macros.D2R
    oeAsteroid.omega = 66.304 * macros.D2R
    oeAsteroid.f = 120.0 * macros.D2R

    gravBodyEphem.planetElements = planetEphemeris.classicElementVector([oeAsteroid])
    custom.planetBodyInMsg.subscribeTo(gravBodyEphem.planetOutMsgs[0])

    # Create an empty sun spice object
    sunPlanetStateMsgData = messaging.SpicePlanetStateMsgPayload()
    sunPlanetStateMsg = messaging.SpicePlanetStateMsg()
    sunPlanetStateMsg.write(sunPlanetStateMsgData)

    r_ast_N = np.array([-177862743954.6422, -25907896415.157013, -2074871174.236055])
    r_sc_N = r_ast_N + 500 * r_ast_N / np.linalg.norm(r_ast_N)
    scObject_0.hub.r_CN_NInit = r_sc_N

    unitTestSim.AddModelToTask(testTaskName, gravBodyEphem, -1)

    eclipseObject = eclipse.Eclipse()
    eclipseObject.addSpacecraftToModel(scObject_0.scStateOutMsg)
    eclipseObject.addPlanetToModel(gravBodyEphem.planetOutMsgs[0])  # custom
    eclipseObject.sunInMsg.subscribeTo(sunPlanetStateMsg)   # sun
    eclipseObject.rEqCustom = 282. # m

    unitTestSim.AddModelToTask(testTaskName, eclipseObject)

    dataLog = eclipseObject.eclipseOutMsgs[0].recorder()
    unitTestSim.AddModelToTask(testTaskName, dataLog)

    unitTestSim.InitializeSimulation()

    # Execute the simulation for one time step
    unitTestSim.TotalSim.SingleStepProcesses()

    eclipseData_0 = dataLog.illuminationFactor
    # Obtain body position vectors to check with MATLAB

    errTol = 1E-12
    truthilluminationFactor = 0.0
    if not unitTestSupport.isDoubleEqual(eclipseData_0[-1], truthilluminationFactor, errTol):
        testFailCount += 1
        testMessages.append("Illumination Factor failed for custom full eclipse condition")

    if testFailCount == 0:
        print("PASSED: custom-full")
        # return fail count and join into a single string all messages in the list
        # testMessage
    else:
        print(testMessages)

    print('The error tolerance for all tests is ' + str(errTol))

    return [testFailCount, ''.join(testMessages)]

def test_eclipse_uses_spacecraft_state_extrapolated_to_step_midpoint():
    """
**Test Description and Success Criteria**

The spacecraft state message read by the module was written at the end of the previous step, so the
illumination factor lags the interval it is applied to. The module therefore advances the spacecraft position
with its velocity by half of the message age.

A spacecraft is placed outside the Earth shadow, moving towards it fast enough that the position advanced
by half a step is inside the shadow. The state is given to one module with its velocity, written at the start
of the simulation and rewritten one step later, and to a second module as the already advanced position written at the current time. The two
illumination factors must match, and both must differ from a static spacecraft that does not move.

    """
    stepSeconds = 10.0  # [s]
    halfStepShift = np.array([0.0, -4.0e4, 0.0]) * stepSeconds / 2.0  # [m] v * dt / 2
    rStart = np.array([-7.0e6, 6.50e6, 0.0])  # [m] outside the penumbra, which extends ~35 km beyond the Earth radius

    scSim = SimulationBaseClass.SimBaseClass()
    proc = scSim.CreateNewProcess("p")
    proc.addTask(scSim.CreateNewTask("t", macros.sec2nano(stepSeconds)))

    sunPayload = messaging.SpicePlanetStateMsgPayload()
    sunPayload.PositionVector = [orbitalMotion.AU * 1000.0, 0.0, 0.0]  # [m]
    sunMsg = messaging.SpicePlanetStateMsg().write(sunPayload)
    planetPayload = messaging.SpicePlanetStateMsgPayload()
    planetPayload.PlanetName = "earth"
    planetMsg = messaging.SpicePlanetStateMsg().write(planetPayload)

    rewrites = []  # (message, payload, [ns] time of the rewrite one step later)

    def stateMsg(r, v, timeNanos):
        payload = messaging.SCStatesMsgPayload()
        payload.r_BN_N = r.tolist()
        payload.v_BN_N = v.tolist()
        msg = messaging.SCStatesMsg().write(payload, timeNanos)
        rewrites.append((msg, payload, timeNanos + macros.sec2nano(stepSeconds)))
        return msg

    withVelocity = stateMsg(rStart, np.array([0.0, -4.0e4, 0.0]), 0)
    advanced = stateMsg(rStart + halfStepShift, np.zeros(3), macros.sec2nano(stepSeconds))
    static = stateMsg(rStart, np.zeros(3), 0)

    recorders = []
    for scMsg in (withVelocity, advanced, static):
        module = eclipse.Eclipse()
        module.setExtrapolateScStateToStepMidpoint(True)
        module.addSpacecraftToModel(scMsg)
        module.addPlanetToModel(planetMsg)
        module.sunInMsg.subscribeTo(sunMsg)
        scSim.AddModelToTask("t", module)
        recorders.append(module.eclipseOutMsgs[0].recorder())
        scSim.AddModelToTask("t", recorders[-1])

    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(macros.sec2nano(stepSeconds))
    scSim.ExecuteSimulation()
    # the spacecraft rewrites its state one step later, so that the module observes the spacecraft task period
    for msg, payload, timeNanos in rewrites:
        msg.write(payload, timeNanos)
    scSim.ConfigureStopTime(macros.sec2nano(2 * stepSeconds))
    scSim.ExecuteSimulation()

    factorVelocity, factorAdvanced, factorStatic = (r.illuminationFactor[-1] for r in recorders)
    assert factorStatic == pytest.approx(1.0)
    assert factorAdvanced < 1.0
    assert factorVelocity == pytest.approx(factorAdvanced, abs=1e-12)


@pytest.mark.parametrize("boundaryFraction", [0.0, 0.999])  # [-]
@pytest.mark.parametrize("distanceBehindEarth", [1.5e9, 1.0e10])  # [m]
def test_annularEclipseIlluminationFactor(distanceBehindEarth, boundaryFraction):
    """
**Test Description and Success Criteria**

A spacecraft is placed beyond the tip of the umbra, which extends about 1.39e9 m behind the Earth,
so that the disk of the Earth lies entirely inside the solar disk. The spacecraft is either on the
Earth shadow axis or displaced laterally until the Earth disk nearly touches the edge of the solar disk,
which checks the annular branch selection just inside the annular/partial boundary. The Sun,
Earth and spacecraft states are written directly to messages, which makes the truth value independent
of Spice. Before running the simulation, the test asserts that the setup is annular, i.e. :math:`a > b` and
:math:`c < a - b`, where :math:`c` is the apparent angular separation of the Sun and Earth centers.

The illumination factor must equal the visible fraction of the solar disk, :math:`1 - (b/a)^2`, where
:math:`a` and :math:`b` are the apparent radii of the Sun and the Earth seen from the spacecraft, and not
the occulted fraction :math:`(b/a)^2`.

**Test Parameters:**

- ``distanceBehindEarth``: [m]
  distance of the spacecraft from the Earth along the shadow axis
- ``boundaryFraction``: [-]
  target value of :math:`c / (a - b)`, where 0 places the spacecraft on the shadow axis and values
  close to 1 place it just inside the annular/partial boundary

**Description of Variables Being Tested**

The ``illuminationFactor`` of the eclipse output message is compared to the analytic truth value.

    """
    sunDistance = orbitalMotion.AU * 1000.0  # [m]
    r_HN_N = np.array([sunDistance, 0.0, 0.0])  # [m]
    # small-angle lateral offset giving c = boundaryFraction * (a - b), with c ~ h * AU / (d * (AU + d))
    aAxis = np.arcsin(orbitalMotion.REQ_SUN * 1000.0 / (sunDistance + distanceBehindEarth))  # [rad]
    bAxis = np.arcsin(orbitalMotion.REQ_EARTH * 1000.0 / distanceBehindEarth)  # [rad]
    lateralOffset = (boundaryFraction * (aAxis - bAxis) * distanceBehindEarth
                     * (sunDistance + distanceBehindEarth) / sunDistance)  # [m]
    r_BN_N = np.array([-distanceBehindEarth, lateralOffset, 0.0])  # [m]

    # verify that the setup produces an annular eclipse before testing the illumination factor
    earthRadius = orbitalMotion.REQ_EARTH * 1000.0  # [m]
    r_HB_N = r_HN_N - r_BN_N  # [m]
    a = np.arcsin(orbitalMotion.REQ_SUN * 1000.0 / np.linalg.norm(r_HB_N))  # [rad]
    b = np.arcsin(earthRadius / np.linalg.norm(r_BN_N))  # [rad]
    c = np.arccos(np.clip(np.dot(-r_BN_N, r_HB_N) / (np.linalg.norm(r_BN_N) * np.linalg.norm(r_HB_N)),
                          -1.0, 1.0))  # [rad]
    assert a > b, "the apparent solar disk must be larger than the apparent Earth disk"
    assert c < a - b, "the apparent Earth disk must lie entirely inside the apparent solar disk"
    if boundaryFraction > 0.0:
        assert c > 0.99 * (a - b), "the apparent Earth disk must lie close to the edge of the apparent solar disk"

    scSim = SimulationBaseClass.SimBaseClass()
    proc = scSim.CreateNewProcess("p")
    proc.addTask(scSim.CreateNewTask("t", macros.sec2nano(1.0)))

    sunPayload = messaging.SpicePlanetStateMsgPayload()
    sunPayload.PositionVector = r_HN_N.tolist()  # [m]
    sunMsg = messaging.SpicePlanetStateMsg().write(sunPayload)
    planetPayload = messaging.SpicePlanetStateMsgPayload()
    planetPayload.PlanetName = "earth"
    planetMsg = messaging.SpicePlanetStateMsg().write(planetPayload)
    scPayload = messaging.SCStatesMsgPayload()
    scPayload.r_BN_N = r_BN_N.tolist()  # [m]
    scMsg = messaging.SCStatesMsg().write(scPayload)

    module = eclipse.Eclipse()
    module.addSpacecraftToModel(scMsg)
    module.addPlanetToModel(planetMsg)
    module.sunInMsg.subscribeTo(sunMsg)
    scSim.AddModelToTask("t", module)
    dataLog = module.eclipseOutMsgs[0].recorder()
    scSim.AddModelToTask("t", dataLog)

    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(0)
    scSim.ExecuteSimulation()

    truthIlluminationFactor = 1.0 - (b / a) ** 2  # [-]

    illuminationFactor = dataLog.illuminationFactor[-1]
    assert illuminationFactor == pytest.approx(truthIlluminationFactor, abs=1e-12)


@pytest.mark.parametrize("planet_position, expected", [
    ([999993679.4706187, 3601992.8113699565, 0.0], 0.9527438872831191),
    ([999989586.6835788, 4599984.544014549, 0.0], 0.9774618756925696),
    ([999984497.9029931, 5597971.695056517, 0.0], 0.9999977010514973),
    ([217392071.00718537, 2000.0070533225326, 0.0], 0.0012732393325285839),
    ([217389771.01232973, 1000000.0, 0.0], 0.6089977810442294),
    ([217382889.43943638, 1997978.917539052, 0.0], 0.9999620450256266),
    ([416572.5417065085, 998098.1231553757, 0.0], 5.377317289458809e-05),
    ([411986.0992195054, 1000000.0000000001, 0.0], 0.5004136231731278),
    ([407390.9739575249, 1001880.801436999, 0.0], 0.9999464357937793),
    ([108696035.50819269, 500005.29004788824, 0.0], 3.3458366113852195e-18),
])  # Planet position [m], visible fraction [-].
@pytest.mark.parametrize("perturbation", [-1, 0, 1])
def test_partial_eclipse_disk_overlap(planet_position, expected, perturbation):
    """Check disk overlap against 90-digit references without SPICE.

    Apparent planet radii of 0.001, 0.0046, and 1.18 rad bracket the Sun's
    0.0046 rad radius. Each set samples 0.1%, 50%, and 99.9% of the partial
    eclipse interval between internal and external tangency. References use
    the exact binary64 positions above and the disk-intersection area formula
    evaluated with 90-digit arithmetic. The last case adds a thin crescent
    just beyond internal contact. For each one-step perturbation, require
    absolute error at most 5e-13 and relative error at most 1%.
    """
    sun_position = [151087489356.38785, 0.0, 0.0]  # [m]
    position = np.asarray(planet_position)
    if perturbation:
        position = np.nextafter(position, np.copysign(np.inf, perturbation))
    actual = _disk_illumination(sun_position, custom=position.tolist())
    assert 0.0 <= actual <= 1.0
    assert actual == pytest.approx(expected, rel=0.0, abs=min(5e-13, 0.01 * expected))


def test_eclipse_internal_contact():
    """A common tangent along +x gives exact internal contact at y = 1e6 m."""
    sun = [155000000000.0, 695000000.0, 0.0]  # [m]
    radius = 1.0e6  # [m]
    for y in [np.nextafter(radius, 0.0), radius]:
        assert _disk_illumination(sun, custom=[1400000.0, y, 0.0]) == 0.0


def test_eclipse_crescent_transition():
    """Illumination must not drop as the crescent clears the roundoff guard."""
    sun = [155000000000.0, 695000000.0, 0.0]  # [m]
    # Sample both sides without assuming which input first clears the guard.
    offsets = [0.0, 1.0e-8, 1.23e-8, 1.25e-8, 1.5e-8, 0.001]  # [m]
    values = [_disk_illumination(sun, custom=[1400000.0, 1.0e6 + dy, 0.0]) for dy in offsets]
    assert np.all(np.diff(values) >= 0.0)
    # Disk intersection evaluated at 90 digits for the final binary64 position.
    assert values[-1] == pytest.approx(3.8301167607553485e-11, rel=0.01, abs=0.0)


def test_earth_shadow_in_lunar_orbit():
    """Earth eclipses a spacecraft 300 km above the lunar pole in either input order."""
    orbit_radius = (orbitalMotion.REQ_MOON + 300.0) * 1000.0  # [m]
    moon = [0.0, -orbit_radius, 0.0]  # [m]
    earth = [384400e3, -orbit_radius, 0.0]  # [m]
    sun = [earth[0] + orbitalMotion.AU * 1000.0, -orbit_radius, 0.0]  # [m]

    assert _disk_illumination(sun, moon=moon) == 1.0
    assert _disk_illumination(sun, earth=earth) == 0.0
    assert _disk_illumination(sun, moon=moon, earth=earth) == 0.0
    assert _disk_illumination(sun, earth=earth, moon=moon) == 0.0


def test_multiple_partial_eclipses():
    """When both disks cover part of the Sun, use the lower illumination fraction."""
    sun = [orbitalMotion.AU * 1000.0, 0.0, 0.0]  # [m]
    moon = [4.0e8, orbitalMotion.REQ_MOON * 1000.0, 0.0]  # [m]
    earth = [1.0e9, orbitalMotion.REQ_EARTH * 1000.0, 0.0]  # [m]
    moon_only = _disk_illumination(sun, moon=moon)
    earth_only = _disk_illumination(sun, earth=earth)

    assert 0.0 < earth_only < moon_only < 1.0
    assert _disk_illumination(sun, moon=moon, earth=earth) == earth_only
    assert _disk_illumination(sun, earth=earth, moon=moon) == earth_only


def test_body_beyond_sun():
    """A planet aligned behind the Sun cannot dim it."""
    sun = [orbitalMotion.AU * 1000.0, 0.0, 0.0]  # [m]
    venus = [2.5e11, 0.0, 0.0]  # [m]
    assert _disk_illumination(sun, venus=venus) == 1.0


def test_partial_eclipse_at_lunar_horizon():
    """The Moon covers part of the Sun at the local horizontal, 1 m above the surface."""
    sun = [orbitalMotion.AU * 1000.0, 0.0, 0.0]  # [m]
    moon = [0.0, orbitalMotion.REQ_MOON * 1000.0 + 1.0, 0.0]  # [m]
    # Disk intersection at a separation of pi/2, evaluated with 90-digit arithmetic.
    expected = 0.6459941567709671  # [-]
    assert _disk_illumination(sun, moon=moon) == pytest.approx(expected, abs=1e-10)


@pytest.mark.parametrize("custom_radius", [None, 0.0, np.nan, np.inf, -np.inf])  # [m]
def test_total_eclipse_does_not_mask_invalid_radius(custom_radius):
    """An invalid custom radius must raise an error in either registration order."""
    sun = [orbitalMotion.AU * 1000.0, 0.0, 0.0]  # [m]
    earth = [384400e3, 0.0, 0.0]  # [m]
    custom = [4.0e8, 1.0e8, 0.0]  # [m]
    with pytest.raises(BasiliskError, match="Invalid rEqCustom"):
        _disk_illumination(sun, custom_radius=custom_radius, earth=earth, custom=custom)
    with pytest.raises(BasiliskError, match="Invalid rEqCustom"):
        _disk_illumination(sun, custom_radius=custom_radius, custom=custom, earth=earth)


@pytest.mark.parametrize("unwritten", ["sunInMsg", "positionInMsgs[1]", "planetInMsgs[1]"])
@pytest.mark.parametrize("extrapolate", [False, True])
def test_unwritten_input(unwritten, extrapolate):
    """Distinguish an unwritten input from messages first written at time zero."""
    module = eclipse.Eclipse()
    module.setExtrapolateScStateToStepMidpoint(extrapolate)
    sun = messaging.SpicePlanetStateMsg()
    second_sc = messaging.SCStatesMsg()
    moon = messaging.SpicePlanetStateMsg()
    earth = messaging.SpicePlanetStateMsgPayload(PlanetName="earth", PositionVector=[384400e3, 0.0, 0.0])  # [m]
    module.sunInMsg.subscribeTo(sun)
    module.addSpacecraftToModel(messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload()))
    module.addSpacecraftToModel(second_sc)
    module.addPlanetToModel(messaging.SpicePlanetStateMsg().write(earth))
    module.addPlanetToModel(moon)
    module.Reset(0)

    if unwritten != "sunInMsg":
        sun.write(messaging.SpicePlanetStateMsgPayload(PositionVector=[orbitalMotion.AU * 1000.0, 0.0, 0.0]))  # [m]
    if unwritten != "positionInMsgs[1]":
        second_sc.write(messaging.SCStatesMsgPayload())
    if unwritten != "planetInMsgs[1]":
        moon.write(messaging.SpicePlanetStateMsgPayload(PlanetName="moon"))

    with pytest.raises(BasiliskError) as error:
        module.UpdateState(0)
    assert f"{unwritten} has not been written" in str(error.value)


def _disk_illumination(sun_position, custom_radius=1.0e6, **planets):  # [m]
    sun_payload = messaging.SpicePlanetStateMsgPayload()
    sun_payload.PositionVector = sun_position
    sun_msg = messaging.SpicePlanetStateMsg().write(sun_payload)
    spacecraft_msg = messaging.SCStatesMsg().write(messaging.SCStatesMsgPayload())

    module = eclipse.Eclipse()
    if custom_radius is not None:
        module.rEqCustom = custom_radius
    module.addSpacecraftToModel(spacecraft_msg)
    for name, position in planets.items():
        payload = messaging.SpicePlanetStateMsgPayload(PlanetName=name, PositionVector=position)
        module.addPlanetToModel(messaging.SpicePlanetStateMsg().write(payload))
    module.sunInMsg.subscribeTo(sun_msg)
    recorder = module.eclipseOutMsgs[0].recorder()
    module.Reset(0)
    recorder.Reset(0)
    module.UpdateState(0)
    recorder.UpdateState(0)

    return recorder.illuminationFactor[-1]


def test_shadow_vs_illumination_alias_and_deprecation_behavior():
    """
    Check aliasing and deprecation behavior for EclipseMsgPayload.

    If this test starts failing with a BSKUrgentDeprecationWarning (or the
    deprecation utility starts treating ``shadowFactor`` as an error), that is
    a signal that we have passed the deprecation deadline and should:

    * remove support for ``EclipseMsgPayload.shadowFactor``, and
    * remove this test (or update it to only check ``illuminationFactor``).
    """
    p = EclipseMsgPayload()

    # 1. Test Forward Direction (New -> Old)
    # Setting the new variable should update the old one silently (or logically).
    p.illuminationFactor = 0.8
    assert p.illuminationFactor == pytest.approx(0.8)

    # Reading the OLD variable (shadowFactor) triggers the warning.
    # We must catch it so it doesn't fail the "no warnings allowed" check.
    with pytest.warns(Warning, match=".*illuminationFactor.*"):
        val = p.shadowFactor
    assert val == pytest.approx(0.8)

    cutoff = datetime.date(2026, 12, 31)
    today = datetime.date.today()

    if today <= cutoff:
        # 2. Test Backward Direction (Old -> New)
        # Setting the deprecated name should emit a warning.
        with pytest.warns(Warning, match=r".*illuminationFactor.*"):
            p.shadowFactor = 0.5

        # Verify it updated the new variable
        assert p.illuminationFactor == pytest.approx(0.5)


if __name__ == "__main__":
    unitEclipse(False, "annular", "mars")
    test_annularEclipseIlluminationFactor(1.5e9, 0.0)  # [m], [-]
    unitEclipseCustom(False)
    test_shadow_vs_illumination_alias_and_deprecation_behavior()
