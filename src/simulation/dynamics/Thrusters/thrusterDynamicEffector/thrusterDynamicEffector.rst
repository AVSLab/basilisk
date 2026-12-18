
Executive Summary
-----------------

Thruster dynamics class used to provide thruster effects on body.  This class is used to hold and operate a set of thrusters that are located
on the spacecraft.  It contains all of the configuration data for the thruster
set, reads an array of on-time requests (double precision in seconds).  It is
intended to be attached to the dynamics plant in the system using the
DynEffector interface and as such, does not directly write the current force
or torque into the messaging system.  The nominal interface to dynamics are the
dynEffectorForce and dynEffectorTorque arrays that are provided by the DynEffector base class.
There is technically double inheritance here, but both the DynEffector and
SysModel classes are abstract base classes so there is no risk of diamond.

The module
:download:`PDF Description </../../src/simulation/dynamics/Thrusters/thrusterDynamicEffector/_Documentation/Basilisk-THRUSTERS20170712.pdf>`
contains further information on this module's function,
how to run it, as well as testing.

.. danger::

    This thruster module is not compatible with variable time step integrators.


Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg variable name is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.

.. bsk-module-io:: thrusterDynamicEffector
    :caption: Module I/O Messages

    input cmdsInMsg THRArrayOnTimeCmdMsgPayload
        (optional) input message with thruster commands. If not connected the thruster commands are set to zero.
    output thrusterOutMsgs THROutputMsgPayload
        output message vector for thruster data.

.. note::
  The dynamic behaviour of this module is governed by the variables inside :ref:`THRTimePair`, which determine the on and off-ramp characteristics. The default behaviour is to not have on and off-ramps active. The ``cutoffFrequency`` variable inside :ref:`THRSimConfig` has no impact on this module and is instead supposed to be used to determine the dynamic behaviour within :ref:`thrusterStateEffector`.


Initialization and Reset
------------------------

A linked ``cmdsInMsg`` supports at most `MAX_EFF_CNT
<https://github.com/AVSLab/basilisk/blob/develop/src/architecture/utilities/macroDefinitions.h>`__ thrusters.
Attachment to the hub or a parent state effector, ``Reset()``, and command reading validate this limit and raise ``BasiliskError`` before
accessing the fixed-size payload. Connecting an input after initialization is checked on the next command read.
Larger sets remain supported with the input unlinked; input reading supplies zero commands for all thrusters.

Both attachment paths size the command storage without clearing existing entries. ``Reset()`` repeats the count
check, zeros the command storage and total mass-flow output, and preserves the individual thrusters' operating
data. Direct calls to ``ConfigureThrustRequests()`` may supply partial ``NewThrustCmds`` vectors, but the vector
cannot exceed the thruster count. Schedule
the effector to read commands and publish thruster outputs.

Command Timing and Propellant Use
---------------------------------

The effector accepts the first eligible command and each later write.
It distinguishes writes one nanosecond apart and ignores repeated or
older timestamps, so a retained command cannot restart a burn.
The thruster task defers a future write until its timestamp arrives.
A command that is already due can remain queued while the spacecraft
catches up. For manual reads, pass the current time in nanoseconds to
``ReadInputs()`` to apply the same cutoff. Omitting the argument removes
only the upper time limit.

Run the publisher before the thruster task and stamp each request with
its write time. A request read at a spacecraft step boundary affects
the following interval. This holds in either task order. If a firing
ends at a step boundary, the final stage of that step includes the
firing and the next step starts in shutdown. For example, a 100 ms
request with no ramps delivers one full step of thrust when the
spacecraft period is 100 ms.

An unlinked input supplies zero on-time at the actuator tick. After a
disconnect or reset the input accepts a write at that tick and ignores
older messages. Observe each command before the spacecraft advances
past its write time.

At each integration stage, the tank uses the same ramp and blowdown
factors as the nozzle load. Sampling flow leaves the ramp clocks
unchanged. The effector finishes the ramp calculation at the accepted
endpoint even if the integrator evaluates forces only at the start.
Schedule the thruster set after the spacecraft for endpoint telemetry.
At a command boundary the nozzle and tank report the completed ramp
before the new command takes effect, even if the first matching mount
pose arrives at the same tick.

If thrust and specific impulse both decrease linearly to zero, their
ratio stays constant over the final ramp segment. When shutdown coincides
with the end of a step, the last integration stage uses the flow just
before shutdown for both tank depletion and the exhaust reaction. At the
accepted endpoint, thrust and reported flow are zero. For example, a
100 ms burn at full thrust followed by a 200 ms proportional shutdown
ramp consumes 300 ms of nominal flow.

Use a fixed step that resolves the ramps and command boundaries.
A pulse entirely between stage evaluations can be missed. For a
first-order response with arbitrary pulse timing, see the
:ref:`analytical averaging model <thrusterStateEffector>`.

Momentum Carried by the Exhaust
-------------------------------

Set ``updateOnly = False`` on a nozzle to include the additional force and
torque from :ref:`momentum carried by the exhaust <thrusterExpelledMomentum>`. These loads use the same
nominal mass flow calculation as tank depletion, including the ramp and
blowdown factors. Magnitude dispersion affects the applied thrust only.
The individual nozzle messages omit the additional loads.

External Mount Timing
---------------------

For a nozzle added with an external pose message, supply the inertial
position and velocity of the same mount reference point, together with its
attitude and angular rate. Stamp the message with the time of the pose.
Rotation about the mount origin moves the exit center only through the
local nozzle offset.

The spacecraft samples external poses when it accepts the parent state and
again before advancing from that state. A publisher can run before or
after the spacecraft. If it computes the mount pose from the spacecraft
output, run the spacecraft first so both poses describe the same epoch.
The matching relative geometry and motion apply over the following step.

Schedule the thruster set after both the spacecraft and the mount publisher
for same-tick telemetry. When the set publishes, it uses the latest matched
pose and the current ramp and blowdown factors to compute the nozzle force
and torque. This includes the first matching pose. Publishing leaves the
ramp clocks and the loads applied during the completed step unchanged.

Until the first matching pose, the external nozzle contributes no load or
propellant flow and its output remains unwritten. Its firing and ramp clocks
continue to advance. A late initial pose cannot recover missed impulse.
The first match refreshes instantaneous nozzle and tank flow without
changing the propellant already consumed. If the nozzle is firing at
reset, supply its pose with the reset timestamp before the first step
advances time. This lets the spacecraft account for
:ref:`flow from an offset tank <spacecraft-initial-mount-flow>`
when initializing the hub velocity. A command accepted by the thruster
before spacecraft reset contributes the same initial flow for a hub nozzle
and a nozzle on a fixed platform. Sampling this flow leaves the ramp clocks
unchanged.
Hub-mounted nozzles in the same set operate independently.

Resetting the spacecraft clears the previous external nozzle samples
while keeping existing subscribers connected. A subscriber reports
``isWritten() == False`` until the nozzle publishes again with a matching
mount pose.

Between matching samples the effector holds the last relative geometry.
A missing initial pose or a new pose with a mismatched timestamp at the
start of a step produces a warning. A successful match clears the warning
condition. Sample moving mounts at the spacecraft rate to resolve their
motion.

Attaching to a State Effector
-----------------------------
This effector supports the branching described in :ref:`bskPrinciples-11`, so its load can be
carried by an appendage instead of the hub. Attach it to the parent state effector rather than
to the spacecraft::

    stateEff.addDynamicEffector(thrusterSet, segment)

A thruster set built with :ref:`simIncludeThruster` is attached through the factory instead::

    thFactory.addToSpacecraftSubcomponent(thrModelTag, thrusterSet, stateEff, segment)

The thrusters then fire from the parent segment's frame, using its inertial attitude and position in
place of the hub's, so a gimbaled or deployed thruster follows its mount. The ``segment`` argument
is omitted for a parent with a single degree of freedom.

Both the parent and the child are still added to the task in the usual way, the same as when the
child is attached to the hub.
