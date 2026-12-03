
Executive Summary
-----------------

This class is an instantiation of the state effector class and implements an effector representing an oscillating
spring-mass-damper particle. This effector can attach directly to the spacecraft hub or to a
:ref:`prescribedMotionStateEffector`.

The module
:download:`PDF Description </../../src/simulation/dynamics/LinearSpringMassDamper/_Documentation/Basilisk-LINEARSPRINGMASSDAMPER-20180102.pdf>`
contains further information on this module's function,
how to run it, as well as testing.


Module Assumptions and Limitations
----------------------------------
The particle has one translational degree of freedom along the unit vector ``pHat_B``.
``rho`` measures displacement from the spring equilibrium point, and the spring and damping
forces are ``-k * rho`` and ``-c * rhoDot`` along that axis.

Prescribed-motion attachments support constant particle mass. Nested variable-mass effectors
are not supported: a particle whose mass is depleted through :ref:`fuelTank` must be attached
directly to :ref:`spacecraft`.


Message Connection Descriptions
-------------------------------
This state effector does not have any input or output messages.


Initialization and Reset
------------------------
``massInit`` must be finite and non-negative. Zero initial mass and depletion to zero during
integration remain supported. The initial-mass check runs before state registration during
spacecraft initialization, including when the effector is attached without being added to a
task. Invalid input raises ``BasiliskError``.

``Reset()`` repeats this configuration check without accessing parent states or changing
integrated displacement, velocity, or mass. In particular, it does not restore depleted mass
from ``massInit``. Initial values are applied during state registration.
See :ref:`effectorInitialization`.


User Guide
----------
For direct hub attachment, express ``pHat_B`` and ``r_PB_B`` in hub frame components and call
``scObject.addStateEffector(particle)``. The PDF description above covers this configuration.

Attachment to a Prescribed Body
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
The public variable names retain their direct-attachment spelling. For attachment to a prescribed motion
effector, the public variables are instead expressed in the prescribed body frame:

- ``pHat_B`` is the particle's linear displacement unit direction expressed in prescribed frame components.
- ``r_PB_B`` is the position vector from the prescribed body's origin to the particle's equilibrium
  point, expressed in prescribed frame components.
- ``rhoInit`` and ``rhoDotInit`` are the initial displacement and displacement rate relative
  to that equilibrium point along ``pHat_B``.

To move the prescribed parent, connect kinematic profiler messages to its ``prescribedTranslationInMsg``
and/or ``prescribedRotationInMsg`` as described in :ref:`prescribedMotionStateEffector`.
The particle's spring and damper motion remains dynamically coupled to the spacecraft while
the prescribed parent translates and rotates.
