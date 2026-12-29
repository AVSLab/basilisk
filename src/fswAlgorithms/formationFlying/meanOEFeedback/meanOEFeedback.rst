Summary
-------
``meanOEFeedback`` commands a force on a deputy spacecraft to maintain prescribed
differences between its mean orbital elements and those of a chief spacecraft.
The controller uses the Lyapunov feedback law in Chapter 14 of
`Analytical Mechanics of Space Systems <https://doi.org/10.2514/4.105210>`__.
It supports classical and equinoctial elements. See :ref:`scenarioFormationMeanOEFeedback`
for an example of both modes.

Message Connection Descriptions
-------------------------------
Supply both spacecraft states relative to the same central body in the same
inertial frame. The controller expresses the force command in that frame.

.. _ModuleIO_meanOEFeedback:

.. bsk-module-io:: meanOEFeedback
    :caption: Module I/O Messages

    input chiefTransInMsg NavTransMsgPayload
        Chief position in meters and velocity in meters per second
    input deputyTransInMsg NavTransMsgPayload
        Deputy position in meters and velocity in meters per second
    output forceOutMsg CmdForceInertialMsgPayload
        Inertial force on the deputy in newtons

Module Assumptions and Limitations
----------------------------------
- This module assumes that the target orbital element difference is constant during simulation.
- Both the chief and the deputy must be on elliptic orbits
  (:math:`a > 0`, :math:`0 \leq e < 1`), even when ``J2 = 0``.
  Setting ``J2 = 0`` skips the mean/osculating correction and uses two-body elements.
- For nonzero :math:`J_2`, the first-order mean/osculating conversion also
  requires small corrections and an inclination away from the critical
  values where :math:`1 - 5\cos^2 i = 0`.
- Use ``oeType = 1`` for circular or prograde equatorial orbits. The classical
  control matrix is singular at zero eccentricity or equatorial inclination.
  The equinoctial control matrix is singular at retrograde equatorial
  inclination, :math:`i = \pi`.
- Failed mean-element or equinoctial conversions raise a Basilisk error before
  a force message is written. For nonzero :math:`J_2`, the mean-element map rejects
  ``abs(1 - 5*cos(i)**2) <= sqrt(machine epsilon)`` as numerically singular.
  The prograde equinoctial map rejects ``cos(i/2) <= 8*machine epsilon``.
  Accepted states must still satisfy the small-perturbation assumption.

User Guide
----------
Set ``mu`` to the central body's gravitational parameter in :math:`\mathrm{m^3/s^2}`
and ``req`` to its equatorial radius in meters. Both must be positive.
Set ``J2`` to the body's finite, nonnegative, dimensionless second zonal
harmonic coefficient. The module converts each Cartesian state to osculating
elements and applies the first-order :math:`J_2` corrections from Brouwer's
theory to obtain mean elements.

Element order and units
~~~~~~~~~~~~~~~~~~~~~~~
The choice of ``oeType`` sets the order of the six entries in ``targetDiffOeMean``
and the rows and columns of ``K``.

- ``oeType = 0`` (default) uses the classical elements
  :math:`(a, e, i, \Omega, \omega, M)`, where :math:`M` is the mean anomaly.
- ``oeType = 1`` uses the equinoctial elements
  :math:`(a, P_1, P_2, Q_1, Q_2, \ell)`, where :math:`\ell` is the mean longitude.

The controller checks ``oeType`` at reset and at every update. Any other
value raises a Basilisk error before the controller writes a new force command.

With longitude of periapsis :math:`\varpi = \Omega + \omega` and true anomaly
:math:`f`, the equinoctial components and true longitude :math:`L` are

.. math::

    \begin{aligned}
    P_1 &= e\sin\varpi, & P_2 &= e\cos\varpi, \\
    Q_1 &= \tan(i/2)\sin\Omega, & Q_2 &= \tan(i/2)\cos\Omega, \\
    \ell &= \varpi + M, & L &= \varpi + f.
    \end{aligned}

Set ``targetDiffOeMean`` to the desired deputy minus chief differences.
The first entry is the desired fractional semimajor axis difference
:math:`(a_d-a_c)/a_c`, where :math:`d` denotes the deputy and :math:`c` the chief.
Supply angles in radians. All other entries are dimensionless.

Set ``K`` to a :math:`6 \times 6` feedback gain matrix, flattened in row-major
order into 36 entries. With angles in radians and the semimajor axis difference
normalized, the gain entries have units of :math:`\mathrm{N\,m/s}`.

Control law
-----------
The controller forms the measured differences in the same order and with
the same normalization as ``targetDiffOeMean``. It subtracts the target from
the measured differences and wraps each angular error to :math:`[-\pi,\pi]`.
The resulting error vector :math:`\Delta\mathbf{x}` determines the force
in the deputy's Hill frame :math:`H` through Eq. :eq:`eq:control_input`.

.. math::
    :label: eq:control_input

    \mathbf{F}_H = -B(\mathbf{x}_d)^{\mathsf{T}} K \Delta\mathbf{x}

The columns of the :math:`6 \times 3` matrix :math:`B` correspond to the
radial, transverse and orbit-normal directions. The controller evaluates
Gauss's planetary equations at the deputy's mean elements :math:`\mathbf{x}_d`
and divides the semimajor axis row by :math:`a_d`. It uses the deputy's
measured position and velocity to rotate :math:`\mathbf{F}_H` into the
inertial frame for ``forceOutMsg``. With ``J2 = 0``, each column of :math:`B`
gives the element sensitivities to a velocity change along that axis at
fixed position, with the first row normalized as above.

Radial response of mean longitude
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The equinoctial controller uses the current mean longitude :math:`\ell`.
`Naasz, Karlgaard and Hall (2002) <https://www.researchgate.net/publication/228703564_Application_of_several_control_techniques_for_the_ionospheric_observation_nanosatellite_formation>`__
use mean longitude at epoch :math:`\ell_0 = \ell - nt` in their control law,
where :math:`n` is mean motion and :math:`t` is time since epoch.
In the radial entry of Eqs. (62) and (69), the factor :math:`-pa/[h(a+b)]`
also multiplies :math:`2b/a`. For Basilisk's :math:`\ell`, the term
:math:`-2rb/(ah)` enters separately
(`issue #1772 <https://github.com/AVSLab/basilisk/issues/1772>`__).

Let :math:`\eta=\sqrt{1-e^2}`, :math:`b=a\eta`, :math:`p=a(1-e^2)`,
:math:`r=p/(1+e\cos f)` and :math:`h=\sqrt{\mu p}` for the deputy's orbit.
For :math:`e>0`, sum the radial coefficients of :math:`\Omega`,
:math:`\omega` and :math:`M` in the classical Gauss equations
(Eq. 14.213 of *Analytical Mechanics of Space Systems*). Using
:math:`(1-\eta)/e=e/(1+\eta)` and :math:`e\cos f=P_1\sin L+P_2\cos L` gives

.. math::

    \begin{aligned}
    B_{\ell,r}
        &= 0 - \frac{p\cos f}{he} + \frac{\eta(p\cos f-2re)}{he} \\
        &= -\frac{pa}{h(a+b)}(P_1\sin L+P_2\cos L) - \frac{2rb}{ah}.
    \end{aligned}

The final expression is regular at :math:`e=0`. On a circular orbit,
:math:`p=r=a=b` and the coefficient reduces to
:math:`B_{\ell,r}=-2a/h=-2\sqrt{a/\mu}`.
If only the mean longitude gain :math:`K_{\ell\ell}` (entry ``K[35]``
in the flattened array) is active, the radial force is
:math:`F_r=2K_{\ell\ell}\Delta\ell\sqrt{a/\mu}`. For a positive gain, a
deputy ahead of its target receives an outward radial force.
