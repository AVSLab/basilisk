Executive Summary
-----------------
The ``NBodyGravity`` module computes gravitational forces on one or more targets due to one or more gravity sources
and applies those forces in a MuJoCo simulation. It supports arbitrary gravity models and
can be tied to MuJoCo sites or bodies for direct force application.

Message Interfaces
------------------
Messages are registered per source and per target via ``addGravitySource`` and ``addGravityTarget``.

.. bsk-module-io:: NBodyGravity

   input source.stateInMsg SpicePlanetStateMsgPayload
      Inertial position and velocity of the source, with optional planet-fixed orientation and its derivative.
      A linked input overrides the factory body's ``planetBodyInMsg``.

   input target.massPropertiesInMsg SCMassPropsMsgPayload
      Mass properties of the gravity target. One per registered target.

   input target.centerOfMassStateInMsg SCStatesMsgPayload
      Inertial state (position, velocity, attitude) of the target's center of mass. One per registered target.

   output target.massFixedForceOutMsg ForceAtSiteMsgPayload
      Output gravitational force expressed in the site frame. One per registered target.

Module Description
------------------
For each gravity target, the module accumulates the gravitational acceleration from all sources:

.. math::

   \mathbf{a} = \sum_k \mathbf{a}_k(\mathbf{r})

where :math:`\mathbf{a}_k` is the acceleration from source :math:`k` evaluated at the target's position
:math:`\mathbf{r}` in the inertial frame. The resulting force is

.. math::

   \mathbf{F} = m\,\mathbf{a}

and is published as a ``ForceAtSiteMsgPayload`` in the site frame.

If one source is designated as the central body, target positions are relative to it. For each other source,
the module subtracts the acceleration that source exerts on the central body from the acceleration it exerts
on the target.

Each source provides a ``GravityModel`` (e.g., point mass or spherical harmonics). Each target provides mass
properties and center-of-mass state via ``massPropertiesInMsg`` and ``centerOfMassStateInMsg``.

Source Ephemerides
------------------
During ``Reset()``, the module checks target connections and permits at most one central body.
A single registered source with no ephemeris connection is stationary at the origin. With multiple
registered sources, each must have an ephemeris connection. A direct call to
``computeAccelerationFromSource()`` treats an unlinked standalone source as stationary at the
origin regardless of how many other sources are registered.

The module uses ``stateInMsg`` when linked. Otherwise, a factory source uses its gravity body's
``planetBodyInMsg``. An unwritten ``stateInMsg`` still takes precedence over a written body message.

The first sample may arrive after ``Reset()``. Write it before the first gravity evaluation,
or schedule the publisher before the scene. A sample written at simulation time zero is valid.
If a selected input is unwritten, ``UpdateState()`` raises ``BasiliskError`` before publishing any
target force. The same requirement applies to every source used by ``computeAccelerationOnTarget()``
and to the requested source in ``computeAccelerationFromSource()``.

Gravity Model Initialization
----------------------------
Give each distinct ``GravBodyData`` its own gravity model. During ``Reset()``, the module
rejects a model shared by distinct registered bodies before initializing any model.
Initializing the same model from two bodies would overwrite the first body's parameters.
Multiple sources can still refer to the same body or share a manually configured model.

Initialization copies ``body.mu`` into the point-mass, spherical-harmonic, or polyhedral
model's ``muBody``. Direct queries and force updates raise ``BasiliskError`` if the selected
model is missing or its gravitational parameter differs from the body's. After changing
a registered body's model or parameters, call ``Reset()`` before the next evaluation.
A failed parameter check leaves the last published force and its timestamp unchanged.

To disable a point mass, set ``body.mu`` to zero and reinitialize it. A disabled point
mass contributes zero acceleration even at the central body's position. The same
ephemeris connection and first-write requirements still apply.

Standalone Acceleration Queries
-------------------------------
``Reset()`` initializes only registered sources. Before calling ``computeAccelerationFromSource()``
with a standalone ``GravitySource``, configure and initialize its gravity model. For a manually
configured point mass, set ``model.muBody`` on the point-mass model before assigning it to
``source.model``. For a factory body, call ``body.initBody(gravity.moduleID)`` after configuring
the body and again after changing its model or parameters.

The following example computes an acceleration of :math:`-1\,\mathrm{m/s^2}` along the X axis.

.. code-block:: python

   from Basilisk.simulation import NBodyGravity
   from Basilisk.utilities import simIncludeGravBody

   gravity = NBodyGravity.NBodyGravity()
   factory = simIncludeGravBody.gravBodyFactory()
   mu = 1.0e6  # [m^3/s^2]
   body = factory.createCustomGravObject("planet", mu)
   body.initBody(gravity.moduleID)
   source = NBodyGravity.GravitySource()
   source.gravBody = body
   position = [1000.0, 0.0, 0.0]  # [m]
   acceleration = gravity.computeAccelerationFromSource(source, position)  # [m/s^2]

Detailed Behavior
-----------------
At each dynamics evaluation, the module advances each source from its own message write time to the
integrator stage. Position uses the reported velocity. Orientation uses the angular velocity derived
from ``J20002Pfix`` and ``J20002Pfix_dot``. An omitted orientation defaults to inertial alignment.
The same source poses are used for every target and for the central-body acceleration. The module
then multiplies each target's acceleration by its mass and expresses the force in the site frame.

Stage times may precede the message epoch, including before simulation time zero with SOSRI.
At fixed Runge–Kutta stages with a representable timestamp, source ephemerides use the same
whole-nanosecond tick as the force message. For a 5 ns RK4 step, both middle stages therefore
sample the source 2 ns into the step. The target state is read as supplied for the integrator stage.
When scheduled outside a scene dynamics task, the module evaluates at its scheduled tick and
expects a target state for that tick.
The untimed helpers ``computeAccelerationFromSource()`` and ``computeAccelerationOnTarget()``
evaluate the ephemeris messages as written.

Module Assumptions and Limitations
----------------------------------
- The module computes forces at the target center of mass; torques due to gravity gradient are not modeled.
- Between ephemeris samples the source velocity and spin are constant. Choose the publisher rate
  to resolve changes in either quantity over the interval.
- Sources and targets are processed in alphabetical order by name.

Verification and Testing
------------------------
The module is verified in
``src/simulation/mujocoDynamics/NBodyGravity/_UnitTest/test_gravity.py``.
