
Executive Summary
-----------------

This class is an instantiation of the stateEffector abstract class and implements an effector representing a fuel tank.
This fuel tank has one state associated with it and is the mass of the fuel inside the tank. The module is a fuel tank
effector attached to a rigid body hub and has the following functions:

- Compute tank properties depending on the tank model being used
- Provides its contributions to the mass properties of the spacecraft
- Provides its contributions to the Backsubstitution matrices
- Computes its derivative for its mass flow rate using the vector of attached thrusters
- Provides its contributions to energy and momentum of the spacecraft

The module
:download:`PDF Description </../../src/simulation/dynamics/FuelTank/_Documentation/Basilisk-FUELTANK-20171203.pdf>`
contains further information on this module's computations.


Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg variable name is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.

.. bsk-module-io:: fuelTank
    :caption: Module I/O Messages

    output fuelTankOutMsg FuelTankMsgPayload
        fuel tank output message name
    input fuelLeakRateInMsg MassFlowRateMsgPayload
        optional fuel leak mass flow rate input message that overrides ``setFuelLeakRate()``

User Guide
----------
The fuel tank effector module must be passed a tank model

.. code-block:: python

    fuelTankEffector = fuelTank.FuelTank()
    tankModel = fuelTank.FuelTankModelConstantVolume()
    fuelTankEffector.setTankModel(tankModel)

Fuel tank configuration values should be set and read with the module setter and getter methods. Direct Python access to
the legacy public variables ``nameOfMassState``, ``dcm_TB``, ``r_TB_B``, ``updateOnly``, and ``fuelLeakRate`` is
deprecated and raises a deprecation warning.

The configurable values are:

- ``setNameOfMassState()`` / ``getNameOfMassState()``: optional state name used when registering the fuel tank mass
  state. Set this before simulation initialization if a custom state name is required.
- ``setDcm_TB()`` / ``getDcm_TB()``: direction cosine matrix from the body frame ``B`` to the tank frame ``T``.
- ``setR_TB_B()`` / ``getR_TB_B()``: position vector from the body-frame origin to the tank point, expressed in body-frame
  components in meters.
- ``setUpdateOnly()`` / ``getUpdateOnly()``: flag selecting update-only mass depletion. The default value is ``True``.
  Set this to ``False`` to include the additional mass-depletion Backsubstitution contributions.
- ``setFuelLeakRate()`` / ``getFuelLeakRate()``: positive fuel mass flow rate leaving the tank in kg/s. This leak rate is
  added to any attached thruster fuel consumption and reduces the reported fuel mass without applying force or torque to
  the spacecraft. The leak stops when the available tank propellant reaches zero, and the module logs a ``BSK_WARNING``
  the first time depletion reaches an empty tank.

The leak rate can also be supplied through the optional ``fuelLeakRateInMsg`` input message. If this message is
connected, the message ``massFlowRate`` value overrides the value configured with ``setFuelLeakRate()``.

.. code-block:: python

    fuelTankEffector.setNameOfMassState("fuelTankMass1")
    fuelTankEffector.setDcm_TB([[1.0, 0.0, 0.0],
                                [0.0, 1.0, 0.0],
                                [0.0, 0.0, 1.0]])
    fuelTankEffector.setR_TB_B([[0.0], [0.0], [0.1]])  # [m]
    fuelTankEffector.setUpdateOnly(True)
    fuelTankEffector.setFuelLeakRate(1.0e-5)  # [kg/s]

    fuelLeakRateMsgData = messaging.MassFlowRateMsgPayload()
    fuelLeakRateMsgData.massFlowRate = 2.0e-5  # [kg/s]
    fuelLeakRateMsg = messaging.MassFlowRateMsg().write(fuelLeakRateMsgData)
    fuelTankEffector.fuelLeakRateInMsg.subscribeTo(fuelLeakRateMsg)

A thruster effector can be attached to a tank effector to simulate fuel mass depletion by thruster operation.

.. code-block:: python

    fuelTankEffector.addThrusterSet(thrustersEffector)

For :ref:`thrusterStateEffector`, the analytical mean flow determines fuel
consumption over each spacecraft step. For :ref:`thrusterDynamicEffector`,
the tank evaluates flow at each stage using that stage's ramp factors
and total fuel mass, including slosh particles, for blowdown.

For both models the tank reports the instantaneous mass rate in
``fuelTankOutMsg.fuelMassDot``. When a nozzle first acquires
a matching external mount pose, the tank refreshes the rate without
changing the mass consumed over the preceding interval. Schedule the
tank after the pose publisher and thruster set for same-tick telemetry.
For a nozzle already firing at reset, supply its matching mount pose
before the first step advances time. The spacecraft accounts for
:ref:`flow from an offset tank <spacecraft-initial-mount-flow>`
when converting the initial center-of-mass velocity to the hub velocity.

When attaching fuel-slosh particles, add the tank to :ref:`spacecraft` before
the particles. During each integration stage, the tank reads the current
particle masses and allocates the total propellant outflow; the particles then
report their allocated component rates during the same mass-property assembly.

.. code-block:: python

    fuelTankEffector.pushFuelSloshParticle(sloshParticle)
    spacecraftObject.addStateEffector(fuelTankEffector)
    spacecraftObject.addStateEffector(sloshParticle)

Connection Lifetimes
~~~~~~~~~~~~~~~~~~~~

In Python, ``addThrusterSet()`` retains the supplied thruster effector, for both
dynamic and state effectors. ``pushFuelSloshParticle()`` retains the supplied
slosh particle. These objects can leave local scope without being destroyed
while the tank still uses them. The references are released when the tank is
destroyed; objects still referenced elsewhere remain usable. ``setTankModel()``
already shares ownership of its tank model.

These connections do not schedule or initialize effectors. Continue to attach
them to the spacecraft and simulation tasks as required, including the tank-first
registration order for slosh particles described above. Use the connection
methods rather than assigning the underlying pointer lists directly.

Passing ``None`` to either connection method raises ``BasiliskError``. A dynamic
thruster connection also requires ``setTankModel()`` first, because the connection
initializes the thruster's fuel mass from that model.

C++ connections remain borrowed: callers must keep connected effectors alive
while the tank uses them. Retaining a borrowed Python proxy does not extend the
lifetime of an object owned externally in C++.
