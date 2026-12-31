#
#  ISC License
#
#  Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

import gc
import os
import pytest
import time
import weakref

from Basilisk import hasBuildFeature
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError

mujocoEnabled = hasBuildFeature("mujoco")
pytestmark = pytest.mark.skipif(
    not mujocoEnabled,
    reason="Requires Basilisk built with --mujoco True",
)
if mujocoEnabled:
    from Basilisk.simulation import mujoco
    from Basilisk.simulation import NBodyGravity


from Basilisk.simulation import pointMassGravityModel
from Basilisk.simulation import sphericalHarmonicsGravityModel
from Basilisk.simulation import spiceInterface
from Basilisk.utilities import SimulationBaseClass
from Basilisk.utilities import macros, orbitalMotion
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.topLevelModules import pyswice
from Basilisk.utilities.pyswice_spk_utilities import spkRead
from Basilisk.utilities import simIncludeGravBody
from Basilisk.simulation import svIntegrators
from Basilisk.simulation import spacecraft
from Basilisk.utilities.supportDataTools.dataFetcher import get_path, DataFile
from Basilisk.utilities.supportDataTools.spiceKernels import DEFAULT_PLANETARY_KERNEL

import numpy as np
import matplotlib.pyplot as plt

from Basilisk import __path__

bskPath = __path__[0]

import inspect

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

TEST_FOLDER = os.path.dirname(__file__)
XML_PATH_BALL = f"{TEST_FOLDER}/test_ball.xml"
XML_PATH_DUMBBELL = f"{TEST_FOLDER}/test_dumbbell.xml"
EPHEMERIS_TEST_MU = 1.0e6  # [m^3/s^2]


def _point_mass():
    """Create the point mass used by the ephemeris tests."""
    model = pointMassGravityModel.PointMassGravityModel()
    model.muBody = EPHEMERIS_TEST_MU
    return model


@pytest.mark.parametrize("connection", ["direct", "factory", "override"])
def test_first_ephemeris_write(connection):
    """Reject an unwritten selected input, then accept its first sample at time zero."""
    gravity = NBodyGravity.NBodyGravity()
    gravity.ModelTag = "testGravity"
    ephemeris = messaging.SpicePlanetStateMsg()
    if connection == "direct":
        source = gravity.addGravitySource("source", _point_mass(), False)
    else:
        factory = simIncludeGravBody.gravBodyFactory()
        body = factory.createCustomGravObject("planet", EPHEMERIS_TEST_MU)
        source = gravity.addGravitySourceFromBody("source", body)
        if connection == "factory":
            body.planetBodyInMsg.subscribeTo(ephemeris)
        else:
            # A valid body sample at the origin must not mask an unwritten override.
            origin = messaging.SpicePlanetStateMsgPayload()
            body.planetBodyInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(origin))
    if connection != "factory":
        source.stateInMsg.subscribeTo(ephemeris)

    position = [1000.0, 0.0, 0.0]  # [m]
    target = _unit_mass_target(gravity, position)
    force = target.massFixedForceOutMsg.addSubscriber()
    gravity.Reset(0)
    input_name = "planetBodyInMsg" if connection == "factory" else "stateInMsg"
    error = f"{input_name}.*not been written.*testGravity.*'source'"
    with pytest.raises(BasiliskError, match=error):
        gravity.UpdateState(0)
    assert not force.isWritten()
    with pytest.raises(BasiliskError, match=error):
        gravity.computeAccelerationFromSource(source, position)
    with pytest.raises(BasiliskError, match=error):
        gravity.computeAccelerationOnTarget(target)

    sample = messaging.SpicePlanetStateMsgPayload()
    sample.PositionVector = [2000.0, 0.0, 0.0]  # [m]
    ephemeris.write(sample, 0)  # [ns]
    gravity.UpdateState(0)
    assert force.isWritten()
    np.testing.assert_allclose(force().force_S, [1.0, 0.0, 0.0])  # [N]
    expected = [1.0, 0.0, 0.0]  # [m/s^2]
    from_source = gravity.computeAccelerationFromSource(source, position)
    on_target = gravity.computeAccelerationOnTarget(target)
    np.testing.assert_allclose(np.ravel(from_source), expected)
    np.testing.assert_allclose(np.ravel(on_target), expected)


@pytest.mark.parametrize("identifier", ["long%name" * 40, "天" * 100])
def test_long_ephemeris_diagnostic(identifier):
    """Preserve the failure reason and complete model and source names in Python.

    :param identifier: Long ASCII or UTF-8 text used in both identifiers.
    """
    gravity = NBodyGravity.NBodyGravity()
    gravity.ModelTag = "module_" + identifier
    name = "source_" + identifier
    source = gravity.addGravitySource(name, _point_mass(), False)
    source.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg())
    position = [1000.0, 0.0, 0.0]  # [m]
    with pytest.raises(BasiliskError, match="stateInMsg has not been written") as error:
        gravity.computeAccelerationFromSource(source, position)
    assert gravity.ModelTag in str(error.value)
    assert name in str(error.value)

    source.stateInMsg.unsubscribe()
    other = gravity.addGravitySource("second", _point_mass(), False)
    other.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg())
    with pytest.raises(BasiliskError, match="no ephemeris input") as error:
        gravity.Reset(0)
    assert gravity.ModelTag in str(error.value)
    assert name in str(error.value)


def test_source_at_origin():
    """Accept a single unlinked source and a written all-zero ephemeris at the origin."""
    gravity = NBodyGravity.NBodyGravity()
    source = gravity.addGravitySource("source", _point_mass(), False)
    position = [1000.0, 0.0, 0.0]  # [m]
    target = _unit_mass_target(gravity, position)
    force = target.massFixedForceOutMsg.addSubscriber()
    gravity.Reset(0)
    gravity.UpdateState(0)
    expected = [-1.0, 0.0, 0.0]  # [N]
    np.testing.assert_allclose(force().force_S, expected)

    # Recheck the live connection without overwriting the last valid output on failure.
    ephemeris = messaging.SpicePlanetStateMsg()
    source.stateInMsg.subscribeTo(ephemeris)
    tick = macros.sec2nano(1.0)  # [ns]
    with pytest.raises(BasiliskError, match="not been written.*'source'"):
        gravity.UpdateState(tick)
    assert force.timeWritten() == 0  # [ns]
    np.testing.assert_allclose(force().force_S, expected)
    ephemeris.write(messaging.SpicePlanetStateMsgPayload(), tick)
    gravity.UpdateState(tick)
    assert force.timeWritten() == tick
    np.testing.assert_allclose(force().force_S, expected)


@pytest.mark.parametrize("registered_count", [0, 1, 2])
def test_standalone_source_query(registered_count):
    """Evaluate a standalone source independently of the registered gravity sources."""
    gravity = NBodyGravity.NBodyGravity()
    for i in range(registered_count):
        registered = gravity.addGravitySource(str(i), _point_mass(), False)
        sample = messaging.SpicePlanetStateMsgPayload()
        sample.PositionVector = [3000.0, 0.0, 0.0]  # [m]
        registered.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(sample))
    gravity.Reset(0)

    source = NBodyGravity.GravitySource()
    source.model = _point_mass()
    assert not source.isCentralBody
    position = [1000.0, 0.0, 0.0]  # [m]
    acceleration = gravity.computeAccelerationFromSource(source, position)
    np.testing.assert_allclose(np.ravel(acceleration), [-1.0, 0.0, 0.0])  # [m/s^2]

    ephemeris = messaging.SpicePlanetStateMsg()
    source.stateInMsg.subscribeTo(ephemeris)
    with pytest.raises(BasiliskError, match="stateInMsg.*not been written"):
        gravity.computeAccelerationFromSource(source, position)
    sample = messaging.SpicePlanetStateMsgPayload()
    sample.PositionVector = [2000.0, 0.0, 0.0]  # [m]
    ephemeris.write(sample, 0)  # [ns]
    acceleration = gravity.computeAccelerationFromSource(source, position)
    np.testing.assert_allclose(np.ravel(acceleration), [1.0, 0.0, 0.0])  # [m/s^2]


@pytest.mark.parametrize("from_body", [False, True], ids=["manual", "factory"])
def test_standalone_source_without_model(from_body):
    """Reject a missing model on the selected source before evaluating its field."""
    gravity = NBodyGravity.NBodyGravity()
    source = NBodyGravity.GravitySource()
    if from_body:
        factory = simIncludeGravBody.gravBodyFactory()
        body = factory.createCustomGravObject("planet", EPHEMERIS_TEST_MU)
        body.gravityModel = None
        source.gravBody = body
        source.model = _point_mass()  # The body's model takes precedence.

    position = [1000.0, 0.0, 0.0]  # [m]
    with pytest.raises(BasiliskError, match="without a gravity model"):
        gravity.computeAccelerationFromSource(source, position)


def test_standalone_factory_source_initialization():
    """Require explicit initialization of a standalone factory point mass with nonzero GM."""
    gravity = NBodyGravity.NBodyGravity()
    factory = simIncludeGravBody.gravBodyFactory()
    body = factory.createCustomGravObject("planet", EPHEMERIS_TEST_MU)
    source = NBodyGravity.GravitySource()
    source.gravBody = body
    position = [1000.0, 0.0, 0.0]  # [m]
    gravity.Reset(0)  # Only registered sources are initialized.
    with pytest.raises(BasiliskError, match="initBody"):
        gravity.computeAccelerationFromSource(source, position)

    body.initBody(gravity.moduleID)
    acceleration = gravity.computeAccelerationFromSource(source, position)
    np.testing.assert_allclose(np.ravel(acceleration), [-1.0, 0.0, 0.0])  # [m/s^2]

    # A deliberately disabled point mass is a valid configuration.
    body.mu = 0.0  # [m^3/s^2]
    body.initBody(gravity.moduleID)
    acceleration = gravity.computeAccelerationFromSource(source, position)
    np.testing.assert_array_equal(np.ravel(acceleration), np.zeros(3))


def test_standalone_polyhedral_source_initialization():
    """Reject a loaded polyhedral mesh until body initialization prepares it for evaluation."""
    gravity = NBodyGravity.NBodyGravity()
    factory = simIncludeGravBody.gravBodyFactory()
    body = factory.createCustomGravObject("eros", EPHEMERIS_TEST_MU)
    body.usePolyhedralGravityModel(str(get_path(DataFile.LocalGravData.eros007790)))
    source = NBodyGravity.GravitySource()
    source.gravBody = body
    position = [40000.0, 30000.0, 10000.0]  # [m]
    with pytest.raises(BasiliskError, match="not initialized"):
        gravity.computeAccelerationFromSource(source, position)

    body.initBody(gravity.moduleID)
    acceleration = gravity.computeAccelerationFromSource(source, position)
    assert np.dot(np.ravel(acceleration), position) < 0.0
    np.testing.assert_allclose(acceleration, body.poly.computeField(position))


def test_disabled_source_at_central_body():
    """A disabled source at the central body must contribute zero indirect acceleration."""
    gravity = NBodyGravity.NBodyGravity()
    factory = simIncludeGravBody.gravBodyFactory()
    central = factory.createCustomGravObject("central", EPHEMERIS_TEST_MU)
    central.isCentralBody = True
    disabled = factory.createCustomGravObject("disabled", 0.0)  # [m^3/s^2]
    origin = messaging.SpicePlanetStateMsg().write(messaging.SpicePlanetStateMsgPayload())
    for body in (central, disabled):
        source = gravity.addGravitySourceFromBody(body.planetName, body)
        source.stateInMsg.subscribeTo(origin)
    position = [1000.0, 0.0, 0.0]  # [m]
    target = _unit_mass_target(gravity, position)
    gravity.Reset(0)
    gravity.UpdateState(0)
    acceleration = gravity.computeAccelerationOnTarget(target)
    np.testing.assert_allclose(np.ravel(acceleration), [-1.0, 0.0, 0.0])  # [m/s^2]
    np.testing.assert_allclose(target.massFixedForceOutMsg.read().force_S, [-1.0, 0.0, 0.0])  # [N]


@pytest.mark.parametrize("model_type", ["point_mass", "spherical_harmonics", "polyhedral"])
def test_shared_gravity_model(model_type):
    """Reject conflicting model ownership before reset mutates the model.

    :param model_type: Built-in gravity model shared by two distinct bodies.
    """
    gravity = NBodyGravity.NBodyGravity()
    factory = simIncludeGravBody.gravBodyFactory()
    first = factory.createCustomGravObject("first", EPHEMERIS_TEST_MU)
    second = factory.createCustomGravObject("second", 2 * EPHEMERIS_TEST_MU)  # [m^3/s^2]
    if model_type == "spherical_harmonics":
        first.useSphericalHarmonicsGravityModel(str(get_path(DataFile.LocalGravData.GGM03S)), 0)
    elif model_type == "polyhedral":
        first.usePolyhedralGravityModel(str(get_path(DataFile.LocalGravData.eros007790)))
    second.gravityModel = first.gravityModel
    original_mu = first.gravityModel.muBody
    source = gravity.addGravitySourceFromBody("first", first)
    other = gravity.addGravitySourceFromBody("second", second)
    origin = messaging.SpicePlanetStateMsgPayload()
    source.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(origin))
    sample = messaging.SpicePlanetStateMsgPayload()
    sample.PositionVector = [3000.0, 0.0, 0.0]  # [m]
    other.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(sample))
    with pytest.raises(BasiliskError, match="cannot share.*first.*second"):
        gravity.Reset(0)
    assert first.gravityModel.muBody == original_mu

    # Direct queries must catch a different body's parameters outside the reset path.
    standalone = NBodyGravity.GravitySource()
    standalone.gravBody = first
    second.initBody(gravity.moduleID)
    position = [40000.0, 30000.0, 10000.0]  # [m]
    for entry in (standalone, source):
        with pytest.raises(BasiliskError, match="muBody.*first"):
            gravity.computeAccelerationFromSource(entry, position)

    second.usePointMassGravityModel()
    gravity.Reset(0)
    assert first.gravityModel.muBody == first.mu
    assert second.gravityModel.muBody == second.mu
    acceleration = gravity.computeAccelerationFromSource(source, position)
    np.testing.assert_allclose(acceleration, first.gravityModel.computeField(position))
    relative = np.subtract(position, sample.PositionVector)
    expected = -second.mu * relative / np.linalg.norm(relative)**3
    np.testing.assert_allclose(np.ravel(gravity.computeAccelerationFromSource(other, position)), expected)

    first.mu = 3 * EPHEMERIS_TEST_MU  # [m^3/s^2]
    with pytest.raises(BasiliskError, match="muBody.*first"):
        gravity.computeAccelerationFromSource(source, position)


@pytest.mark.parametrize("from_body", [False, True], ids=["manual", "same_body"])
def test_shared_model_without_conflicting_bodies(from_body):
    """Allow reuse when no second body can overwrite the model's parameters.

    :param from_body: Register one body twice or use one manually configured model.
    """
    gravity = NBodyGravity.NBodyGravity()
    if from_body:
        factory = simIncludeGravBody.gravBodyFactory()
        body = factory.createCustomGravObject("planet", EPHEMERIS_TEST_MU)
    else:
        model = _point_mass()

    origin = messaging.SpicePlanetStateMsg().write(messaging.SpicePlanetStateMsgPayload())
    for name in ("first", "second"):
        if from_body:
            source = gravity.addGravitySourceFromBody(name, body)
        else:
            source = gravity.addGravitySource(name, model, False)
        source.stateInMsg.subscribeTo(origin)
    gravity.Reset(0)
    position = [1000.0, 0.0, 0.0]  # [m]
    acceleration = gravity.computeAccelerationFromSource(gravity.getGravitySource("first"), position)
    np.testing.assert_allclose(np.ravel(acceleration), [-1.0, 0.0, 0.0])  # [m/s^2]


@pytest.mark.parametrize("change", ["missing", "replacement", "changed_mu", "zero_mu"])
def test_registered_model_change(change):
    """Preserve the last force after a model error and resume publication after reset.

    :param change: Change to the registered body after its first successful evaluation.
    """
    gravity = NBodyGravity.NBodyGravity()
    factory = simIncludeGravBody.gravBodyFactory()
    body = factory.createCustomGravObject("planet", EPHEMERIS_TEST_MU)
    source = gravity.addGravitySourceFromBody("source", body)
    position = [1000.0, 0.0, 0.0]  # [m]
    target = _unit_mass_target(gravity, position)
    force = target.massFixedForceOutMsg.addSubscriber()
    gravity.Reset(0)
    tick = macros.sec2nano(1.0)  # [ns]
    gravity.UpdateState(tick)
    expected = [-1.0, 0.0, 0.0]  # [N]
    np.testing.assert_allclose(force().force_S, expected)

    if change == "missing":
        body.gravityModel = None
    elif change == "replacement":
        body.usePointMassGravityModel()
    elif change == "changed_mu":
        body.mu = 2 * EPHEMERIS_TEST_MU  # [m^3/s^2]
    else:
        body.mu = 0.0  # [m^3/s^2]
    error = "without a gravity model" if change == "missing" else "muBody.*planet"
    with pytest.raises(BasiliskError, match=error):
        gravity.computeAccelerationFromSource(source, position)
    with pytest.raises(BasiliskError, match=error):
        gravity.computeAccelerationOnTarget(target)
    with pytest.raises(BasiliskError, match=error):
        gravity.UpdateState(2 * tick)
    assert force.timeWritten() == tick
    np.testing.assert_allclose(force().force_S, expected)

    if change == "missing":
        body.usePointMassGravityModel()
    gravity.Reset(2 * tick)
    gravity.UpdateState(2 * tick)
    assert force.timeWritten() == 2 * tick
    np.testing.assert_allclose(force().force_S, np.array(expected) * (body.mu / EPHEMERIS_TEST_MU))


@pytest.mark.parametrize("missing_central", [False, True])
def test_missing_source_ephemeris(missing_central):
    """A missing central or perturbing source must prevent every force write."""
    gravity = NBodyGravity.NBodyGravity()
    ready = gravity.addGravitySource("first", _point_mass(), not missing_central)
    sample = messaging.SpicePlanetStateMsgPayload()
    sample.PositionVector = [3000.0, 0.0, 0.0]  # [m]
    ready.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(sample))
    missing = gravity.addGravitySource("second", _point_mass(), missing_central)
    positions = [[1000.0, 0.0, 0.0], [1500.0, 0.0, 0.0]]  # [m]
    targets = [
        _unit_mass_target(gravity, position, str(i)) for i, position in enumerate(positions)
    ]
    forces = [target.massFixedForceOutMsg.addSubscriber() for target in targets]

    with pytest.raises(BasiliskError, match="no ephemeris input.*second"):
        gravity.Reset(0)
    missing.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg())
    gravity.Reset(0)
    with pytest.raises(BasiliskError, match="not been written.*second"):
        gravity.UpdateState(0)
    assert all(not force.isWritten() for force in forces)
    with pytest.raises(BasiliskError, match="not been written.*second"):
        gravity.computeAccelerationOnTarget(targets[0])
    missing.stateInMsg.unsubscribe()
    with pytest.raises(BasiliskError, match="no ephemeris input.*second"):
        gravity.computeAccelerationFromSource(missing, positions[0])
    with pytest.raises(BasiliskError, match="no ephemeris input.*second"):
        gravity.UpdateState(0)
    assert all(not force.isWritten() for force in forces)

    # A query for just the first source does not need the second sample.
    acceleration = gravity.computeAccelerationFromSource(ready, positions[0])
    np.testing.assert_allclose(np.ravel(acceleration), [0.25, 0.0, 0.0])  # [m/s^2]


def test_unwritten_ephemeris_stops_scene():
    """Verify that a missing ephemeris stops the first MuJoCo integration step.

    Validation Test Description
    ---------------------------
    Register a free body and a point mass with a linked, unwritten ephemeris.
    Attempt to advance the scene by one second.

    Test Parameter Discussion
    -------------------------
    The body starts at rest one kilometer from the origin with built-in gravity disabled.

    Description of Variables Being Tested
    ---------------------------------------
    The scene time, position and velocity must remain at their initial values,
    and the gravity module must leave the target force unwritten.
    """
    scene = mujoco.MJScene.fromFile(XML_PATH_BALL)
    gravity = NBodyGravity.NBodyGravity()
    scene.AddModelToDynamicsTask(gravity)
    source = gravity.addGravitySource("source", _point_mass(), False)
    source.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg())
    body = scene.getBody("ball")
    target = gravity.addGravityTarget("ball", body)
    force = target.massFixedForceOutMsg.addSubscriber()
    scene.Reset(0)
    position = [1000.0, 0.0, 0.0]  # [m]
    body.setPosition(position)
    step = 1.0  # [s]
    with pytest.raises(BasiliskError, match="not been written.*'source'"):
        scene.UpdateState(macros.sec2nano(step))
    assert not force.isWritten()
    assert scene.timeBeforeNanos == 0  # [ns]
    joint = body.getFreeJoint()
    final_position = joint.getTranslationPositionState().getState()
    final_velocity = joint.getTranslationVelocityState().getState()
    np.testing.assert_array_equal(np.ravel(final_position), position)
    np.testing.assert_array_equal(np.ravel(final_velocity), np.zeros(3))


def _unit_mass_target(gravity, position, name="target"):
    """Add an inertially aligned, unit-mass target at the given position in meters."""
    target = gravity.addGravityTarget(name)
    mass = messaging.SCMassPropsMsgPayload()
    mass.massSC = 1.0  # [kg]
    state = messaging.SCStatesMsgPayload()
    state.r_BN_N = position
    target.massPropertiesInMsg.subscribeTo(messaging.SCMassPropsMsg().write(mass))
    target.centerOfMassStateInMsg.subscribeTo(messaging.SCStatesMsg().write(state))
    return target


def _moving_source(position, velocity, tick):
    """Write a position-only ephemeris with x in meters and x velocity in meters per second."""
    state = messaging.SpicePlanetStateMsgPayload()
    state.PositionVector = [position, 0.0, 0.0]
    state.VelocityVector = [velocity, 0.0, 0.0]
    return messaging.SpicePlanetStateMsg().write(state, tick)


def test_moving_central_and_third_body():
    """Both terms of differential gravity use the source and origin at the evaluation epoch."""
    gravity = NBodyGravity.NBodyGravity()
    mu_c, mu_p = 1.0e6, 4.0e6  # [m^3/s^2]
    central = simIncludeGravBody.gravBodyFactory().createCustomGravObject("central", mu_c)
    central.isCentralBody = True
    central.planetBodyInMsg.subscribeTo(_moving_source(100.0, 7.0, macros.sec2nano(3.0)))
    gravity.addGravitySourceFromBody("central", central)
    model = pointMassGravityModel.PointMassGravityModel()
    model.muBody = mu_p
    other = gravity.addGravitySource("perturber", model, False)
    other.stateInMsg.subscribeTo(_moving_source(2300.0, -11.0, macros.sec2nano(5.0)))
    radius = 500.0  # [m] relative to the central body
    target = _unit_mass_target(gravity, [radius, 0.0, 0.0])
    force = target.massFixedForceOutMsg.addSubscriber()
    gravity.Reset(0)

    def expected(separation):
        return [-mu_c / radius**2 + mu_p / (separation - radius)**2 - mu_p / separation**2, 0.0, 0.0]

    for time in (8.0, 1.0, 8.0):  # [s] stages can run backward and repeat
        tick = macros.sec2nano(time)
        gravity.UpdateState(tick)
        separation = (2300.0 - 11.0 * (time - 5.0)) - (100.0 + 7.0 * (time - 3.0))  # [m]
        np.testing.assert_allclose(force().force_S, expected(separation), rtol=1e-13)
        assert force.timeWritten() == tick
    # The untimed public queries still use the messages as written.
    np.testing.assert_allclose(np.ravel(gravity.computeAccelerationOnTarget(target)), expected(2200.0), rtol=1e-13)
    direct = gravity.computeAccelerationFromSource(other, [0.0, 0.0, 0.0])
    np.testing.assert_allclose(np.ravel(direct), [mu_p / 2300.0**2, 0.0, 0.0], rtol=1e-13)


def test_same_tick_source_rewrite():
    """Retry a failed stage and refresh both target forces when the same sample tick is rewritten."""
    gravity = NBodyGravity.NBodyGravity()
    model = pointMassGravityModel.PointMassGravityModel()
    model.muBody = 1.0e6  # [m^3/s^2]
    source = gravity.addGravitySource("moving", model, False)
    ephemeris = messaging.SpicePlanetStateMsg()
    source.stateInMsg.subscribeTo(ephemeris)
    radii = (1000.0, 2000.0)  # [m]
    targets = [_unit_mass_target(gravity, [r, 0.0, 0.0], str(i)) for i, r in enumerate(radii)]
    gravity.Reset(0)

    state = messaging.SpicePlanetStateMsgPayload()
    speed = 10.0  # [m/s]
    dt = 1.0  # [s]
    state.VelocityVector = [speed, 0.0, 0.0]
    tick = macros.sec2nano(dt)  # [ns]
    forces = [target.massFixedForceOutMsg.addSubscriber() for target in targets]
    with pytest.raises(BasiliskError, match="stateInMsg.*not been written.*moving"):
        gravity.UpdateState(tick)
    assert all(not force.isWritten() for force in forces)

    for x in (0.0, 100.0):  # [m]
        state.PositionVector = [x, 0.0, 0.0]
        ephemeris.write(state, 0)
        gravity.UpdateState(tick)
        for target, force, radius in zip(targets, forces, radii):
            expected = -model.muBody / (radius - x - speed * dt)**2  # [N] for a unit mass
            assert force.timeWritten() == tick
            np.testing.assert_allclose(force().force_S, [expected, 0.0, 0.0], rtol=1e-13)

            # Untimed queries must use the written position even after a timed evaluation.
            raw = -model.muBody / (radius - x)**2  # [m/s^2]
            direct = gravity.computeAccelerationFromSource(source, [radius, 0.0, 0.0])
            total = gravity.computeAccelerationOnTarget(target)
            for acceleration in (direct, total):
                np.testing.assert_allclose(np.ravel(acceleration), [raw, 0.0, 0.0], rtol=1e-13)


def test_rotating_harmonic_source():
    """A held tesseral field rotates forward and backward from its non-identity sampled attitude."""
    gravity = NBodyGravity.NBodyGravity()
    model = sphericalHarmonicsGravityModel.SphericalHarmonicsGravityModel()
    model.muBody = 1.0e6  # [m^3/s^2]
    model.radEquator = 500.0  # [m]
    model.maxDeg = 2
    model.cBar = [[1.0], [0.0, 0.0], [0.0, 0.0, 0.02]]  # [-]
    model.sBar = [[0.0], [0.0, 0.0], [0.0, 0.0, 0.0]]
    source = gravity.addGravitySource("rotating", model, False)
    theta0, omega = 0.31, 0.12  # [rad], [rad/s]
    sample_time = 5.0  # [s]

    # Tilt the fixed frame so advancing the rotation on the wrong side changes the field.
    tilt = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])  # [-]

    def dcm(theta):
        c, s = np.cos(theta), np.sin(theta)
        return tilt @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])

    state = messaging.SpicePlanetStateMsgPayload()
    state.J20002Pfix = dcm(theta0).tolist()
    state.J20002Pfix_dot = (dcm(theta0) @ (omega * np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 0]]))).tolist()
    source.stateInMsg.subscribeTo(messaging.SpicePlanetStateMsg().write(state, macros.sec2nano(sample_time)))
    position = np.array([1000.0, 200.0, 50.0])  # [m]
    target = _unit_mass_target(gravity, position.tolist())
    force = target.massFixedForceOutMsg.addSubscriber()
    gravity.Reset(0)

    for time in (9.0, 1.0, sample_time):  # [s]
        gravity.UpdateState(macros.sec2nano(time))
        rotation = dcm(theta0 + omega * (time - sample_time))
        expected = rotation.T @ np.ravel(model.computeField((rotation @ position).tolist()))
        np.testing.assert_allclose(force().force_S, expected, rtol=1e-13)


@pytest.mark.parametrize(
    "solver, start, step",  # start and step in [ns]
    [
        ("SOSRI", 0, macros.sec2nano(1.0)),
        ("RK4", 126_230_400_000_000_003, 6),
        ("RK4", 0, 5),
        ("RK4", 126_230_400_000_000_003, 5),
        ("custom", 0, 5),
        ("custom", 126_230_400_000_000_003, 5),
        ("custom", 126_230_400_000_000_003, -5),
    ],
)
def test_gravity_at_scene_stages(solver, start, step):
    """Check gravity and callback ticks for signed, fractional, and out-of-step stages."""
    from Basilisk.architecture import sysModel

    scene = mujoco.MJScene("<mujoco/>")
    gravity = NBodyGravity.NBodyGravity()
    model = pointMassGravityModel.PointMassGravityModel()
    model.muBody = 1.0e6  # [m^3/s^2]
    source = gravity.addGravitySource("moving", model, False)
    speed = 10.0  # [m/s]
    radius = 1000.0  # [m]
    source.stateInMsg.subscribeTo(_moving_source(0.0, speed, start))
    target = _unit_mass_target(gravity, [radius, 0.0, 0.0])
    force = target.massFixedForceOutMsg.addSubscriber()
    samples = []

    class ForceProbe(sysModel.SysModel):
        def UpdateState(self, tick):
            assert force.timeWritten() == tick
            samples.append((tick, scene.getEvaluationTime(), list(force().force_S)))

    probe = ForceProbe()
    scene.AddModelToDynamicsTask(gravity, 2)
    scene.AddModelToDynamicsTask(probe, 1)
    if solver == "SOSRI":
        scene.AddModelToDiffusionDynamicsTask(gravity)
        scene.setIntegrator(svIntegrators.svStochasticIntegratorSOSRI(scene))
    elif solver == "custom":
        # Include stages on both sides of the interval as allowed by the public RK interface.
        fractions = (0.0, -0.25, 0.75, 1.25)
        scene.setIntegrator(svIntegrators.svIntegratorRungeKutta(
            scene, [[0, 0, 0, 0], [-0.25, 0, 0, 0], [0.75, 0, 0, 0], [1.25, 0, 0, 0]],
            [1, 0, 0, 0], fractions
        ))
    else:
        fractions = (0.0, 0.5, 0.5, 1.0)
    scene.Reset(start)
    scene.UpdateState(start + step)
    if solver == "SOSRI":
        assert any(tick == 0 and seconds < 0 for tick, seconds, _ in samples)
        offsets = [seconds for _, seconds, _ in samples]  # [s] start is zero
    else:
        assert len(samples) == len(fractions)
        offsets = []
        for fraction, (tick, seconds, _) in zip(fractions, samples):
            offset = fraction * step  # [ns]
            stage_tick = start + int(np.floor(offset))  # [ns]
            assert tick == max(0, stage_tick)
            assert seconds == start / 10**9 + fraction * (step * macros.NANO2SEC)
            # Gravity uses the whole tick when representable and signed stage time before launch.
            offsets.append((stage_tick - start if stage_tick >= 0 else offset) * macros.NANO2SEC)
    for dt, (_, _, actual) in zip(offsets, samples):
        expected = [-model.muBody / (radius - speed * dt)**2, 0.0, 0.0]  # [N]
        np.testing.assert_allclose(actual, expected, atol=0, rtol=3e-14)

    if solver == "SOSRI":
        scene.equationsOfMotionDiffusion(-0.25, 1.0)  # [s] diffusion callbacks also receive tick zero
        expected = -model.muBody / (radius + 0.25 * speed)**2  # [N]
        assert force().force_S[0] == pytest.approx(expected, rel=3e-14)
        gravity.UpdateState(0)
        assert force().force_S[0] == pytest.approx(-model.muBody / radius**2, rel=3e-14)


def test_borrowed_gravity_entries_retain_owner():
    gravity = NBodyGravity.NBodyGravity()
    gravity_model = pointMassGravityModel.PointMassGravityModel()
    source = gravity.addGravitySource(
        "earth", gravity_model, isCentralBody=True
    )
    target = gravity.addGravityTarget("spacecraft")
    fetched_source = gravity.getGravitySource("earth")
    fetched_target = gravity.getGravityTarget("spacecraft")
    gravity_ref = weakref.ref(gravity)

    del gravity
    gc.collect()

    assert gravity_ref() is not None
    assert source.isCentralBody
    assert fetched_source.isCentralBody
    assert target.massFixedForceOutMsg is not None
    assert fetched_target.massFixedForceOutMsg is not None

    del source, target, fetched_source, fetched_target
    gc.collect()
    assert gravity_ref() is None


@pytest.mark.parametrize("showPlots", [False])
def test_pointMass(showPlots):
    """Test that the gravity model with point-mass gravity conserves the
    initial orbital elements after two orbits.
    """

    # Orbital parameters for the body
    mu = 0.3986004415e15  # m**3/s**2

    oe = orbitalMotion.ClassicElements()
    rLEO = 7000.0 * 1000  # meters
    oe.a = rLEO
    oe.e = 0.0001
    oe.i = 33.3 * macros.D2R
    oe.Omega = 48.2 * macros.D2R
    oe.omega = 347.8 * macros.D2R
    oe.f = 85.3 * macros.D2R

    rN, vN = orbitalMotion.elem2rv(mu, oe)
    oe = orbitalMotion.rv2elem(mu, rN, vN)

    period = 2 * np.pi * np.sqrt(oe.a**3 / mu)  # s
    tf = 2 * period

    # Because we use an adaptive integrator we can set the
    # time step to be the final time, and let the adaptive
    # integrator pick the most efficient step
    dt = tf if not showPlots else tf / 100

    # Create simulation, process, and task
    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("test")
    dynProcess.addTask(scSim.CreateNewTask("test", macros.sec2nano(dt)))

    # Create the MJScene from a simple cannonball body
    scene = mujoco.MJScene.fromFile(XML_PATH_BALL)
    integ = svIntegrators.svIntegratorRKF78(scene)
    integ.setAbsoluteTolerance(1e-12)
    integ.setRelativeTolerance(1e-10)
    scene.setIntegrator(integ)
    scSim.AddModelToTask("test", scene)

    ### Create the NBodyGravity model
    # add model to the dynamics task of the scene
    gravity = NBodyGravity.NBodyGravity()
    scene.AddModelToDynamicsTask(gravity)

    # Create a point-mass gravity source
    gravityModel = pointMassGravityModel.PointMassGravityModel()
    gravityModel.muBody = mu
    gravity.addGravitySource("earth", gravityModel, True)

    # Create a gravity target from the mujoco body
    body: mujoco.MJBody = scene.getBody("ball")
    gravity.addGravityTarget("ball", body)

    # Create recorders for the state of the body
    bodyStateRecorder = body.getCenterOfMass().stateOutMsg.recorder()
    scSim.AddModelToTask("test", bodyStateRecorder)

    # Initialize sim
    scSim.InitializeSimulation()

    # Set initial the position and velocity of the body
    body.setPosition(rN)
    body.setVelocity(vN)

    # Add random attitude and attitude rate, which should have no impact
    body.setAttitude(rbk.euler1232MRP([np.pi / 2, np.pi / 6, np.pi / 4]))
    body.setAttitudeRate([0.3, 0.1, 0.2])  # rad/s

    # Run sim
    scSim.ConfigureStopTime(macros.sec2nano(tf))
    scSim.ExecuteSimulation()

    if showPlots:
        plt.figure()
        for i, l in enumerate(["x", "y", "z"]):
            plt.plot(
                bodyStateRecorder.times() * macros.NANO2SEC,
                bodyStateRecorder.r_BN_N[:, i],
                label=l,
            )
        plt.legend()
        plt.xlabel("Time [s]")
        plt.ylabel("Position [m]")

        plt.figure()
        plt.plot(bodyStateRecorder.r_BN_N[:, 0], bodyStateRecorder.r_BN_N[:, 1])
        plt.axis("equal")
        plt.xlabel("X-position [m]")
        plt.xlabel("Y-position [m]")

        plt.show()

    if True:
        oePost = orbitalMotion.rv2elem(
            mu, bodyStateRecorder.r_BN_N[-1, :], bodyStateRecorder.v_BN_N[-1, :]
        )

        for attr in ["a", "e", "i", "Omega", "omega"]:
            assert getattr(oePost, attr) == pytest.approx(getattr(oe, attr), 1e-4)


def test_factory_source_without_attitude():
    """Verify that a position-only factory ephemeris uses an inertial attitude.

    Validation Test Description
    ---------------------------
    A factory-created central gravity body receives a linked planet-state
    message containing position but leaving ``J20002Pfix`` at its all-zero
    default.  The test applies this source to a unit-mass MuJoCo body and
    compares the resulting force with point-mass gravity.

    Test Parameter Discussion
    -------------------------
    The source has a nonzero position in the ephemeris reference frame, while
    the MuJoCo body is initialized seven million meters from the central body.
    This exercises the central-body translation and the missing-attitude
    fallback through the shared ``GravBodyData`` path.

    Description of Variables Being Tested
    ---------------------------------------
    The test verifies that ``massFixedForceOutMsg.force_S`` is finite and
    equals the analytical point-mass force in the inertially aligned body frame.
    """
    timeStep = 1.0  # [s]
    gravitationalParameter = 0.3986004415e15  # [m^3/s^2]
    targetRadius = 7000.0 * 1000.0  # [m]
    sourcePosition_N = [1000.0 * 1000.0, 0.0, 0.0]  # [m]

    simulation = SimulationBaseClass.SimBaseClass()
    process = simulation.CreateNewProcess("factoryGravityProcess")
    process.addTask(
        simulation.CreateNewTask(
            "factoryGravityTask",
            macros.sec2nano(timeStep),
        )
    )

    sceneXml = """
    <mujoco>
        <worldbody>
            <body name="ball">
                <freejoint/>
                <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
            </body>
        </worldbody>
    </mujoco>
    """
    scene = mujoco.MJScene(sceneXml)
    scene.extraEoMCall = True
    simulation.AddModelToTask("factoryGravityTask", scene)

    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createCustomGravObject(
        "earth",
        gravitationalParameter,
    )
    earth.isCentralBody = True

    planetState = messaging.SpicePlanetStateMsgPayload()
    planetState.PositionVector = sourcePosition_N
    planetStateMsg = messaging.SpicePlanetStateMsg().write(planetState)
    earth.planetBodyInMsg.subscribeTo(planetStateMsg)

    gravity = gravFactory.addBodiesTo(scene)
    body = scene.getBody("ball")
    forceRecorder = gravity.getGravityTarget("ball").massFixedForceOutMsg.recorder()
    simulation.AddModelToTask("factoryGravityTask", forceRecorder)

    simulation.InitializeSimulation()
    body.setPosition([targetRadius, 0.0, 0.0])  # [m]
    simulation.ConfigureStopTime(0)
    simulation.ExecuteSimulation()

    expectedForce_S = np.array(
        [-gravitationalParameter / targetRadius**2, 0.0, 0.0]
    )  # [N]
    actualForce_S = forceRecorder.force_S[0]
    assert np.all(np.isfinite(actualForce_S))
    np.testing.assert_allclose(actualForce_S, expectedForce_S, rtol=1.0e-12, atol=0.0)


@pytest.mark.parametrize(
    "showPlots, initialAngularRate", [(False, False), (False, True)]
)
def test_dumbbell(showPlots, initialAngularRate):
    r"""Test gravity on a compound spacecraft made up of two point masses
    rigidly connected but separated by 200 m:

    .. code-block:: text

          _____
         /     \            <----------- 200 m ----------->
        | Earth |          O---------------@---------------O
         \_____/        'left'          'center'         'right'

    The 'left' body starts closer to the Earth. The 'right' body has the same
    mass as the 'left' body and starts further from the Earth. The 'left', 'right',
    and center of the Earth are initially located in the same line. 'center' is
    a "fictitious" (zero-mass) body that we can use to represent the center of
    mass of the spacecraft.

    If ``initialAngularRate`` is True, then the total configuration is given
    an angular velocity equal to 2pi over the period of the orbit, which means
    that the body will tend to rotate about its center once every time the
    spacecraft rotates about the Earth. If ``initialAngularRate`` is False, then
    no initial rotation rate is given

    We can check two things:

    - The center of mass of this spacecraft should maintain constant
      orbital parameters given that this is a point-mass problem and
      all bodies are rigidly connected.
    - The two bodies are far apart enough for the gravity gradient to
      be noticeable over an orbit. The gradient will tend to
      keep the line connecting the two masses parallel to the line connecting
      the Earth to the spacecraft (keep the spacecraft pointing towards Earth).

     - If ``initialAngularRate`` is True, then the initial angular rate
       is such that this pointing is also maintained. Since we have both
       the initial rate and gravity gradient favoring this alignment, we can
       expect the alignment to indeed be maintained exactly through the orbit.
     - If ``initialAngularRate`` is False, then alignment will not be maintained
       exactly, but the gradient is strong enough that we can expect the "inner"
       body to always remain closer to Earth than the "outer" body, since it feels
       a stronger gravity pull.
    """

    # Initial orbital parameters of the body: circular equatorial LEO orbit
    mu = 0.3986004415e15  # m**3/s**2

    oe = orbitalMotion.ClassicElements()
    rLEO = 7000.0 * 1000  # meters
    oe.a = rLEO
    oe.e = 0
    oe.i = 0
    oe.Omega = 0
    oe.omega = 0
    oe.f = 0

    rN, vN = orbitalMotion.elem2rv(mu, oe)
    oe = orbitalMotion.rv2elem(mu, rN, vN)

    period = 2 * np.pi * np.sqrt(oe.a**3 / mu)  # s

    # Integrate for an orbit, record 50 points through orbit
    tf = period * 1
    dt = period / 50

    # Create simulation, process, and task
    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("test")
    task = scSim.CreateNewTask("test", macros.sec2nano(dt))
    dynProcess.addTask(task)

    # Create MJScene, set adaptive integrator
    scene = mujoco.MJScene.fromFile(XML_PATH_DUMBBELL)
    scene.ModelTag = "mujocoScene"
    # We will be logging forces, so we need an extra call to the EoM after each integrator hop
    scene.extraEoMCall = True
    integ = svIntegrators.svIntegratorRKF78(scene)
    integ.setAbsoluteTolerance(1e-14)
    integ.setRelativeTolerance(1e-12)
    scene.setIntegrator(integ)
    scSim.AddModelToTask("test", scene)

    # Use a custom factory body to preserve the gravitational parameter defined
    # by this test. The factory applies gravity to every body in the scene.
    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createCustomGravObject("earth", mu)
    earth.isCentralBody = True
    gravity = gravFactory.addBodiesTo(scene)

    # Retrieve the gravity target that the factory created for each body.
    # Note that because 'center' has zero mass, no force should be
    # produced on this body.
    # Also, create recorders for the state of each body and for the
    # gravity force exerted on each body.
    bodies = ["left", "right", "center"]
    forceRecorders = {}
    bodyStateRecorders = {}
    for bodyName in bodies:
        body: mujoco.MJBody = scene.getBody(bodyName)
        target = gravity.getGravityTarget(bodyName)

        forceRecorders[bodyName] = target.massFixedForceOutMsg.recorder()
        scSim.AddModelToTask("test", forceRecorders[bodyName])

        bodyStateRecorders[bodyName] = body.getCenterOfMass().stateOutMsg.recorder()
        scSim.AddModelToTask("test", bodyStateRecorders[bodyName])

    # Initialize sim
    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(macros.sec2nano(tf))

    # Set the initial state of the spacecraft
    mainBody = scene.getBody("center")
    mainBody.setPosition(rN)
    mainBody.setVelocity(vN)
    mainBody.setAttitude(rbk.euler1232MRP([0, 0, 0]))
    mainBody.setAttitudeRate(
        [0, 0, 2 * np.pi / period if initialAngularRate else 0]
    )  # rad/s

    # Run sim
    scSim.ExecuteSimulation()

    if showPlots:
        center = bodyStateRecorders["center"].r_BN_N
        relative = (
            bodyStateRecorders["right"].r_BN_N - bodyStateRecorders["left"].r_BN_N
        )
        centerNormalized = center / np.linalg.norm(center, axis=1)[:, np.newaxis]
        relativeNormalized = relative / np.linalg.norm(relative, axis=1)[:, np.newaxis]
        angle = np.rad2deg(
            np.arccos(np.sum(centerNormalized * relativeNormalized, axis=1))
        )

        anomaly = np.rad2deg(np.arctan2(centerNormalized[:, 1], centerNormalized[:, 0]))
        anomaly[anomaly < 0] += 360

        plt.figure()
        plt.plot(anomaly, angle)
        plt.xlabel("True Anomaly [deg]")
        plt.ylabel("Angle between left->right vector and center position vector [deg]")
        plt.tight_layout()

        plt.figure()
        plt.plot(anomaly, np.rad2deg(bodyStateRecorders["center"].omega_BN_B[:, 2]))
        plt.plot(
            anomaly,
            np.rad2deg(2 * np.pi / period) * np.ones_like(anomaly),
            "k--",
            label=r"$\omega_{ref}=2\pi/T_{orbit}$",
        )
        plt.xlabel("True Anomaly [deg]")
        plt.ylabel("Attitude Rate along Z-axis [rad/s]")
        plt.tight_layout()

        plt.figure()
        for body in bodies:
            radius = np.linalg.norm(bodyStateRecorders[body].r_BN_N, axis=1)
            plt.plot(anomaly, radius, label=body)
        plt.xlabel("True Anomaly [deg]")
        plt.ylabel("Orbital Radius [m]")
        plt.legend()
        plt.tight_layout()

        plt.figure()
        for body in ["left", "right"]:
            plt.plot(
                anomaly,
                np.linalg.norm(forceRecorders[body].force_S, axis=1),
                label=body,
            )
        plt.xlabel("True Anomaly [deg]")
        plt.ylabel("Gravitational force acting on body [N]")
        plt.legend()
        plt.tight_layout()

        plt.figure()
        for bodyName in ["left", "right"]:
            plt.plot(
                bodyStateRecorders[bodyName].r_BN_N[:, 0],
                bodyStateRecorders[bodyName].r_BN_N[:, 1],
                label=bodyName,
            )
        plt.xlabel("X-position [m]")
        plt.xlabel("Y-position [m]")
        plt.legend()
        plt.axis("equal")
        plt.tight_layout()

        plt.show()

    if True:
        oePost = orbitalMotion.rv2elem(
            mu,
            bodyStateRecorders["center"].r_BN_N[-1, :],
            bodyStateRecorders["center"].v_BN_N[-1, :],
        )

        # The orbital parameters should be maintained through the orbit
        for attr in ["a", "e", "i"]:
            assert getattr(oePost, attr) == pytest.approx(getattr(oe, attr), 1e-4, 1e-8)

        # If the initial angular rate is set, we expect the gravity gradient to not
        # interfere with this rate (see function docstring), thus it must be
        # constant in time.
        if initialAngularRate:
            for i in range(bodyStateRecorders["center"].omega_BN_B.shape[0]):
                assert bodyStateRecorders["center"].omega_BN_B[i, 2] == pytest.approx(
                    2 * np.pi / period, 1e-6
                ), f"At time index {i}"

        # If no initial rate is given, we can still check that the inner body
        # is kept close to the Earth due to gravity gradient
        else:
            radius = {
                body: np.linalg.norm(bodyStateRecorders[body].r_BN_N, axis=1)
                for body in bodies
            }
            assert np.all(radius["left"] < radius["center"])
            assert np.all(radius["center"] < radius["right"])


def loadSatelliteTrajectory(utcCalInit: str, stopTimeSeconds: float, dtSeconds: float):
    """Loads the trajectory of a GPS satellite from SPICE kernels from the
    given date (``utcCalInit``), for ``stopTimeSeconds`` seconds, with the position
    reported every ``dtSeconds`` seconds."""

    planetary_path = get_path(DEFAULT_PLANETARY_KERNEL)
    naif0012_path = get_path(DataFile.EphemerisData.naif0012)
    kernels = [
        str(planetary_path),
        str(naif0012_path),
        path + "/gnss_221111_221123_v01.bsp",
    ]

    # load spice kernels
    for k in kernels:
        pyswice.furnsh_c(k)

    # initial time in UTC to ET
    etArray = pyswice.new_doubleArray(1)
    pyswice.str2et_c(utcCalInit, etArray)
    et0 = pyswice.doubleArray_getitem(etArray, 0)

    # times where the state should be recovered
    t = np.arange(0, stopTimeSeconds + dtSeconds, dtSeconds)

    # Get states
    state = np.zeros([t.size, 6])
    for i in range(t.size):
        et = et0 + t[i]
        tUtc = pyswice.et2utc_c(et, "C", 4, 1024, "Yo")
        state[i, :] = spkRead("-36585", tUtc, "J2000", "EARTH")

    # unload spice kernels
    for k in kernels:
        pyswice.unload_c(k)

    return state


@pytest.mark.parametrize(
    "showPlots, useSphericalHarmonics, useThirdBodies",
    [(False, False, False), (False, True, False), (False, True, True)],
)
def test_gps(showPlots: bool, useSphericalHarmonics: bool, useThirdBodies: bool):
    """Compares the trajectory produced by Basilisk with the true trajectory
    of a GPS satellite, as obtained from SPICE kernels.

    The ``useSphericalHarmonics`` and ``useThirdBodies`` entries can be used to
    tune the accuracy of the gravity model, and thus how close should the
    Basilisk result be to the SPICE data.

    The satellite state is initialized from SPICE, then propagated with Basilisk
    for 1 hour. The final state is expected to match the SPICE state at the time
    by:

    - < 300 m if point mass gravity is used.
    - < 30 m if spherical harmonics is used by no third-body effects.
    - < 30 m if spherical harmonics and third-body effects are considered.

    Note that the inclusion of third body effects seems to have no effect on the
    accuracy. Something that should be investigated further.
    """

    # initial date, simulation time, and time step
    utcCalInit = "2022 NOV 14 00:01:10"
    tf = 1 * 3600  # s
    dt = 1  # s

    # load trajectory from SPICE
    spiceSatelliteState = loadSatelliteTrajectory(utcCalInit, tf, dt)

    # Create simulation, process, and task
    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("test")
    dynProcess.addTask(scSim.CreateNewTask("test", macros.sec2nano(dt)))

    # Create MJScene (cannonball) and configure integrator
    scene = mujoco.MJScene.fromFile(XML_PATH_BALL)
    integ = svIntegrators.svIntegratorRKF78(scene)
    integ.setAbsoluteTolerance(1e-12)
    integ.setRelativeTolerance(1e-10)
    scene.setIntegrator(integ)
    scSim.AddModelToTask("test", scene)

    # Create the spice interface module, which reports the state of
    # planetary bodies
    spice = spiceInterface.SpiceInterface()
    spice.ModelTag = "SpiceInterface"
    spice.addPlanetNames(["earth", "moon", "sun"])
    spice.UTCCalInit = utcCalInit
    scene.AddModelToDynamicsTask(spice)

    # Create NBody Gravity
    gravity = NBodyGravity.NBodyGravity()
    scene.AddModelToDynamicsTask(gravity)

    # Create gravity sources (Earth, Moon, Sun)
    if useSphericalHarmonics:
        earthGravityModel = (
            sphericalHarmonicsGravityModel.SphericalHarmonicsGravityModel()
        )
        earthGravityModel.radEquator = 0.6378136300e7
        ggm03s_path = get_path(DataFile.LocalGravData.GGM03S)
        earthGravityModel.loadFromFile(str(ggm03s_path), 4)  # J4 should be plenty
    else:
        earthGravityModel = pointMassGravityModel.PointMassGravityModel()
    earthGravityModel.muBody = 0.3986004415e15
    earthGravitySource = gravity.addGravitySource(
        "earth", earthGravityModel, isCentralBody=True
    )
    earthGravitySource.stateInMsg.subscribeTo(spice.planetStateOutMsgs[0])

    if useThirdBodies:
        moonGravityModel = pointMassGravityModel.PointMassGravityModel()
        moonGravityModel.muBody = 4.902799e12
        moonGravitySource = gravity.addGravitySource(
            "moon", moonGravityModel, isCentralBody=False
        )
        moonGravitySource.stateInMsg.subscribeTo(spice.planetStateOutMsgs[1])

    if useThirdBodies:
        sunGravityModel = pointMassGravityModel.PointMassGravityModel()
        sunGravityModel.muBody = 1.32712440018e20
        sunGravitySource = gravity.addGravitySource(
            "sun", sunGravityModel, isCentralBody=False
        )
        sunGravitySource.stateInMsg.subscribeTo(spice.planetStateOutMsgs[2])

    # Create gravity target
    body: mujoco.MJBody = scene.getBody("ball")
    target = gravity.addGravityTarget("ball", body)

    # Create gravity force and body state recorders
    forceRecorder = target.massFixedForceOutMsg.recorder()
    scSim.AddModelToTask("test", forceRecorder)

    bodyStateRecorder = body.getCenterOfMass().stateOutMsg.recorder()
    scSim.AddModelToTask("test", bodyStateRecorder)

    # initialize sim
    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(macros.sec2nano(tf))

    # Initialize the body to the same position and velocity as the SPICE result
    body.setPosition(spiceSatelliteState[0, :3] * 1000)  # m
    body.setVelocity(spiceSatelliteState[0, 3:] * 1000)  # m

    # Run sim
    scSim.ExecuteSimulation()

    if showPlots:
        diff = np.linalg.norm(
            spiceSatelliteState[:, :3] * 1000 - bodyStateRecorder.r_BN_N, axis=1
        )
        t = bodyStateRecorder.times() * macros.NANO2SEC

        plt.figure()
        plt.plot(t, diff)
        plt.xlabel("Time [s]")
        plt.ylabel("Position diff between SPICE and Basilisk [m]")

        plt.figure()
        plt.plot(
            t,
            spiceSatelliteState[:, :3] * 1000,
            label=["SPICE x", "SPICE y", "SPICE z"],
        )
        plt.plot(t, bodyStateRecorder.r_BN_N, "--", label=["BSK x", "BSK y", "BSK z"])
        plt.legend()
        plt.xlabel("Time [s]")
        plt.ylabel("Position [m]")

        plt.show()

    lastSpice = spiceSatelliteState[-1, :3] * 1000
    lastBsk = bodyStateRecorder.r_BN_N[-1, :]

    # Depending on the gravity model used, we use a different tolerance
    if not useSphericalHarmonics:
        assert lastBsk == pytest.approx(lastSpice, abs=300)

    if useSphericalHarmonics and not useThirdBodies:
        assert lastBsk == pytest.approx(lastSpice, abs=30)

    if useSphericalHarmonics and useThirdBodies:
        assert lastBsk == pytest.approx(lastSpice, abs=30)


@pytest.mark.parametrize(
    "showPlots, useSpice, useSphericalHarmonics, useThirdBodies",
    [
        (False, False, False, False),
        (False, True, False, False),
        (False, True, True, False),
        (False, True, True, True),
    ],
)
def test_mujocoVsSpacecraft(
    showPlots: bool, useSpice: bool, useSphericalHarmonics: bool, useThirdBodies: bool
):
    """Tests that the same scenario (simple LEO orbit with only gravity)
    produces the same results when running with a ``spacecraft.Spacecraft``
    dynamical object and a ``mujoco.MJScene``.

    If ``showPlots`` is ``True``, the scenario is run for 24 hr and the
    differences are shown in plots. If it's ``False``, then the scenario
    is only run for 10 seconds and an assertion is raised if the results
    disagree on a very tight tolerances.
    """

    if useThirdBodies and not useSpice:
        raise RuntimeError("If using third bodies, we must use spice")

    # Initial time, final time, and time step
    # We run for 24hr only if we want to plot results
    utcCalInit = "2022 NOV 14 00:01:10"
    dt = 1  # s
    tf = 24 * 3600 if showPlots else 10  # s

    # initial state of the body
    mu = 0.3986004415e15  # m**3/s**2

    oe = orbitalMotion.ClassicElements()
    rLEO = 7000.0 * 1000  # meters
    oe.a = rLEO
    oe.e = 0.0001
    oe.i = 33.3 * macros.D2R
    oe.Omega = 48.2 * macros.D2R
    oe.omega = 347.8 * macros.D2R
    oe.f = 85.3 * macros.D2R

    rN, vN = orbitalMotion.elem2rv(mu, oe)

    # Configure the body names shared by the two simulation paths. Each path
    # receives its own factory so that models and ephemeris modules are not
    # shared across sequential simulations.
    bodies = ["earth"]
    if useThirdBodies:
        bodies.extend(["sun", "moon"])

    def createGravityFactory():
        """Create an independent factory with the requested gravity models."""
        factory = simIncludeGravBody.gravBodyFactory()
        gravBodies = factory.createBodies(bodies)
        gravBodies["earth"].isCentralBody = True
        if useSphericalHarmonics:
            ggm03s_path = get_path(DataFile.LocalGravData.GGM03S)
            gravBodies["earth"].useSphericalHarmonicsGravityModel(
                str(ggm03s_path), 4
            )
        return factory

    # A decorator that times how long the function takes and
    # prints it to the console
    def timed(fn):
        def wrap():
            tic = time.time()
            result = fn()
            toc = time.time()
            print(f"{fn.__name__} took {toc - tic} seconds")
            return result

        return wrap

    # NOTE: in the two simulation defined below we use the Euler integrator.
    # this is because, for the ``spacecraft`` dynamic object, the spice interface
    # is called once per task step, while for the mujoco dynamic object the
    # interface is called once per integrator step. Euler is the only integrator
    # where one integrator step is taken per task step, which allows us to
    # produce equivalent results.

    @timed
    def spacecraftSim():
        gravFactory = createGravityFactory()

        # Create sim, process, and task
        scSim = SimulationBaseClass.SimBaseClass()
        dynProcess = scSim.CreateNewProcess("test")
        dynProcess.addTask(scSim.CreateNewTask("test", macros.sec2nano(dt)))

        # Create spice interface and add to task
        if useSpice:
            gravFactory.createSpiceInterface(time=utcCalInit)
            gravFactory.spiceObject.zeroBase = "Earth"
            scSim.AddModelToTask("test", gravFactory.spiceObject, 10)

        # Create spacecraft
        scObject = spacecraft.Spacecraft()
        scObject.ModelTag = "spacecraftBody"
        integSc = svIntegrators.svIntegratorEuler(scObject)  # MUST BE EULER!
        scObject.setIntegrator(integSc)
        scSim.AddModelToTask("test", scObject, 9)

        gravFactory.addBodiesTo(scObject)

        # initialize spacecraft parameters
        scObject.hub.mHub = 100  # kg
        scObject.hub.r_BcB_B = [[0.0], [0.0], [0.0]]  # m
        scObject.hub.IHubPntBc_B = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]  # kg*m**2
        scObject.hub.r_CN_NInit = rN  # m
        scObject.hub.v_CN_NInit = vN  # m/s

        # Create recorder
        scStateRecorder = scObject.scStateOutMsg.recorder()
        scSim.AddModelToTask("test", scStateRecorder)

        # initialize and run sim
        scSim.InitializeSimulation()
        scSim.ConfigureStopTime(macros.sec2nano(tf))
        scSim.ExecuteSimulation()

        return scStateRecorder

    @timed
    def mujocoSim():
        gravFactory = createGravityFactory()

        # Create sim, process, and task
        scSim = SimulationBaseClass.SimBaseClass()
        dynProcess = scSim.CreateNewProcess("test")
        dynProcess.addTask(scSim.CreateNewTask("test", macros.sec2nano(dt)))

        # Create mujoco scene
        scene = mujoco.MJScene.fromFile(XML_PATH_BALL)
        scene.ModelTag = "mujocoScene"
        integScene = svIntegrators.svIntegratorEuler(scene)  # MUST BE EULER!
        scene.setIntegrator(integScene)
        scSim.AddModelToTask("test", scene)

        # MuJoCo evaluates gravity at integrator substeps, so its SPICE model
        # belongs in the scene dynamics task ahead of the factory-created
        # NBodyGravity model.
        if useSpice:
            gravFactory.createSpiceInterface(time=utcCalInit)
            gravFactory.spiceObject.zeroBase = "Earth"
            scene.AddModelToDynamicsTask(gravFactory.spiceObject, 75)

        gravFactory.addBodiesTo(scene)

        body: mujoco.MJBody = scene.getBody("ball")

        bodyStateRecorder = body.getCenterOfMass().stateOutMsg.recorder()
        scSim.AddModelToTask("test", bodyStateRecorder)

        scSim.InitializeSimulation()
        scSim.ConfigureStopTime(macros.sec2nano(tf))

        # Initialize mujoco body to the same position and velocity as the spacecraft
        body.setPosition(rN)
        body.setVelocity(vN)

        scSim.ExecuteSimulation()

        return bodyStateRecorder

    scStateRecorder = spacecraftSim()
    bodyStateRecorder = mujocoSim()

    if showPlots:
        t = bodyStateRecorder.times() * macros.NANO2SEC
        diff = np.linalg.norm(scStateRecorder.r_BN_N - bodyStateRecorder.r_BN_N, axis=1)

        plt.figure()
        plt.plot(t, diff)
        plt.xlabel("Time [s]")
        plt.ylabel("Position Difference ``Spacecraft`` vs. ``MJScene`` [m]")

        plt.figure()
        plt.plot(t, scStateRecorder.r_BN_N, label="Spacecraft")
        plt.plot(t, bodyStateRecorder.r_BN_N, "--", label="MJScene")
        plt.xlabel("Time [s]")
        plt.ylabel("Position [m]")

        plt.show()

    else:
        assert bodyStateRecorder.r_BN_N[-1, :] == pytest.approx(
            scStateRecorder.r_BN_N[-1, :], 1e-10
        )


if __name__ == "__main__":
    if True:
        showPlots: bool = False
        test_pointMass(showPlots)
        test_dumbbell(showPlots, True)
        test_dumbbell(showPlots, False)
        test_gps(showPlots, False, False)
        test_gps(showPlots, True, False)
        test_gps(showPlots, True, True)
        test_mujocoVsSpacecraft(showPlots, True, True, True)

    else:
        pytest.main([__file__])
