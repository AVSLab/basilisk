Executive Summary
-----------------

This module maps a desired body-frame attitude control torque to thruster forces. It supports
on-pulsing for normally off thrusters and off-pulsing for normally firing thrusters. See the
:download:`PDF Description </../../src/fswAlgorithms/effectorInterfaces/thrForceMapping/_Documentation/Basilisk-ThrusterForces-20160627.pdf>`.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: thrForceMapping
    :caption: Module I/O Messages

    output thrForceCmdOutMsg THRArrayCmdForceMsgPayload
        thruster force output message
    input cmdTorqueInMsg CmdTorqueBodyMsgPayload
        commanded attitude control torque vector input message
    input thrConfigInMsg THRArrayConfigMsgPayload
        Thruster array configuration input message
    input vehConfigInMsg VehicleConfigMsgPayload
        spacecraft configuration input message

Module Assumptions and Limitations
----------------------------------
The variable ``controlAxes_B`` holds up to three orthonormal control axes :math:`\hat{\mathbf{c}}_j`, stored row by
row in body frame components as the matrix :math:`[C]`.  Unused rows are zero-padded.  ``Reset()`` normalizes each
axis, and logs a ``BSK_WARNING`` if any two axes are not orthogonal, as the math below then no longer holds.

Let :math:`{}^{\cal B}\mathbf{L}_{\mathrm{cmd}}` be the input torque request and
:math:`\mathbf{F}_{\mathrm{nom}}` the nominal thruster forces.  For on-pulsing (``thrForceSign = +1``),
:math:`\mathbf{F}_{\mathrm{nom}}` is zero and the commands :math:`\mathbf{F}` are nonnegative forces.
For off-pulsing (``thrForceSign = -1``), :math:`\mathbf{F}_{\mathrm{nom}} = \mathbf{F}_{\max}` and
:math:`\mathbf{F}` represents nonpositive changes from those nominal forces: a zero command leaves a
thruster fully on, while :math:`F_i = -F_{\max,i}` requests that it remain off for the control period.
The allocator subtracts the nominal thruster torque before projecting the request:

.. math::

    {}^{\cal B}\mathbf{L}_r = {}^{\cal B}\mathbf{L}_{\mathrm{cmd}} - [D]\mathbf{F}_{\mathrm{nom}}.

This adjusted target is reduced onto the control axes, written in body frame components, as

.. math::

    {}^{\cal B}\bar{\mathbf{L}}_r = [C]^T [C] \, {}^{\cal B}\mathbf{L}_r

The allocator attempts to find thruster forces :math:`\mathbf{F}` satisfying
:math:`[C][D]\mathbf{F} = [C]\,{}^{\cal B}\mathbf{L}_r`.

On-Pulsing
^^^^^^^^^^
Let :math:`[A]=[C][D]` contain the controlled rows and the columns for the thrusters used in
the current pass. If the signed minimum-norm solution :math:`\mathbf{F}_0` has a negative entry,
the module projects a uniform thrust offset onto the null space of :math:`[A]`.

.. math::

    \mathbf{z} = \mathbf{1} - [A]^+([A]\mathbf{1}), \qquad
    \alpha = \max_{i:\,F_{0,i}<0}\left(-\frac{F_{0,i}}{z_i}\right), \qquad
    \mathbf{F} = \mathbf{F}_0 + \alpha\mathbf{z}.

Because :math:`[A]\mathbf{z}=\mathbf{0}`, the shift preserves the controlled torque before saturation.
For a balanced set of thrusters, :math:`[A]\mathbf{1}=\mathbf{0}` and the shift simply subtracts the
minimum signed force. This module leaves net force and torque outside the controlled axes unconstrained.

Nearly dependent control rows can amplify roundoff. If needed, the module uses the existing
inverse to correct the signed thrusts and the projected direction once each. The correction adds
:math:`[A]^+` times the residual to the corresponding vector. The target is the controlled torque
for :math:`\mathbf{F}_0` and zero for :math:`\mathbf{z}`.

Every negative command needs a sufficiently positive :math:`z_i`. The module checks all final
signs and each controlled torque component. The tolerance accounts for roundoff when large
opposing torques nearly cancel. If the first pass fails these checks,
it logs ``BSK_WARNING`` and commands zero thrust. A different allocation may be feasible because
the algorithm tests only one null-space direction.

With ``use2ndLoop = 1``, the module repeats the solve on the thrusters with positive commands.
It recomputes the offset for that subset, which can be unbalanced even when the original set was
balanced. If the second pass cannot reproduce the controlled torque with nonnegative forces, the
module logs ``BSK_WARNING`` and keeps the first allocation.

The module also keeps the first allocation if it respects every thrust limit and the second
would exceed a limit. It compares each selected jet with its own limit before applying the
angle-based scaling policy. If both allocations exceed limits, that policy applies to the
second allocation.

Off-Pulsing
^^^^^^^^^^^
For off-pulsing, positive commands no larger than ``64 * DBL_EPSILON`` times the largest absolute
command are clamped to zero.  The original two-stage allocation is otherwise retained if every command
is nonpositive.  A larger positive command triggers a nonnegative least-squares fallback over all thrusters:

.. math::

    \min_{\mathbf{u}\geq 0}\left\|-[C][D]\mathbf{u}-[C]\,{}^{\cal B}\mathbf{L}_r\right\|_2^2,
    \qquad \mathbf{F}=-\mathbf{u}.

Among allocations with the best achievable controlled torque, a second step minimizes
:math:`\|\mathbf{u}\|_2`.  This gives a unique minimum-force solution, including for proportional thruster
columns, and avoids selecting a large weak-thruster command when smaller commands can produce the same torque.
The solver does not impose thrust-magnitude limits.  Both steps use deterministic active-set methods that
add and release thrusters and solve their subproblems using reorthogonalized QR.  The first step needs at
most three independent thruster columns; the second can distribute force over all thrusters.  A
row-space projection of the current feasible forces gives the second step's minimum-norm trial while
preserving its achieved torque.  This avoids cancellation that can cause cycling at zero-force boundaries.
One common map normalization preserves relative torque authority, and target normalization makes the numerical tests
relative to the problem scale.  Gradient comparisons use a tolerance to handle numerical ties.
The two steps share a limit of ``6 * MAX_EFF_CNT`` active-set steps
(216 with the current 36-thruster limit).  If they cannot converge within that budget or numerical rank
prevents further progress, it logs ``BSK_WARNING`` and retains its last nonpositive allocation.
All allocations then use the saturation policy below.  Existing singular-matrix handling in the two-stage
allocator is unchanged; an all-zero allocation does not trigger sign repair.

Saturation and Torque Angle Error
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
The magnitudes of the commanded force changes :math:`\mathbf{F}` can exceed the individual thruster limits
:math:`F_{\max,i}`.  The angle calculation uses the saturation-clipped commands
:math:`\mathbf{F}_{\mathrm{clip}}` and their torque contribution:

.. math::

    F_{\mathrm{clip},i} = \min\left(F_{\max,i}, \max\left(-F_{\max,i}, F_i\right)\right),
    \qquad {}^{\cal B}\boldsymbol{\tau} = [D]\mathbf{F}_{\mathrm{clip}}.

The corresponding ideal average net thruster torque is
:math:`{}^{\cal B}\boldsymbol{\tau}_{\mathrm{net}} = [D](\mathbf{F}_{\mathrm{nom}} + \mathbf{F}_{\mathrm{clip}})`.
In off-pulsing mode, :math:`\boldsymbol{\tau}` is the change from nominal torque, and differs from
:math:`\boldsymbol{\tau}_{\mathrm{net}}` when the nominal thrust produces a nonzero torque.

The output ``outTorqAngErr`` is the angle between this torque contribution and the reduced adjusted target
:math:`{}^{\cal B}\bar{\mathbf{L}}_r`, both in body frame components:

.. math::

    \theta = \arccos \left( \frac{\boldsymbol{\tau} \cdot \bar{\mathbf{L}}_r}{|\boldsymbol{\tau}| \, |\bar{\mathbf{L}}_r|} \right)

This angle is invariant under reordering the control axes or choosing another orthonormal basis
for the same controlled subspace.  Changing the controlled subspace can change the angle and force solution.

If this angle is larger than ``angErrThresh`` [rad] and any commanded force exceeds its limit,
all commanded forces are scaled by the same positive factor to satisfy every thruster limit.
The resulting torque contribution preserves the direction of the unscaled contribution :math:`[D]\mathbf{F}`.
It aligns with :math:`\bar{\mathbf{L}}_r` only if that unscaled torque was already aligned; residual torque
outside the controlled subspace is also scaled and can leave a nonzero angle error.
In off-pulsing mode, these direction statements concern the change from nominal torque; the net torque
also includes the unchanged nominal contribution :math:`[D]\mathbf{F}_{\max}`.
The module recomputes ``outTorqAngErr`` after scaling.  If the angle is at or below the threshold,
the output force commands can remain above their limits even though the angle calculation uses clipped forces.
The default value of ``angErrThresh`` is 0 rad.  Setting it to a value larger than :math:`\pi` rad disables scaling.

Thruster locations, force directions, and maximum thrust values are read from ``thrConfigInMsg`` during
``Reset()`` and remain cached until the next reset.  The spacecraft center of mass is read from
``vehConfigInMsg`` on every update, and the module recomputes the thruster moment arms using the current
``CoM_B``.  Center-of-mass changes therefore do not require a reset.
