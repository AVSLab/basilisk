Executive Summary
-----------------

The module evaluates a centered dipole at each spacecraft position and reports
the magnetic field in inertial coordinates. The
:download:`model description </../../src/simulation/environment/magneticFieldCenteredDipole/_Documentation/Basilisk-magFieldDipole-20190309.pdf>`
gives the field equations.

Planetary dipoles
-----------------

Use :ref:`simSetPlanetEnvironment` to set the magnetic reference radius
``planetRadius`` in meters and the degree-one Gauss coefficients in tesla.
For example, to configure the Uranus field, use

.. code-block:: python

    from Basilisk.simulation import magneticFieldCenteredDipole
    from Basilisk.utilities import simSetPlanetEnvironment

    field = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
    simSetPlanetEnvironment.centeredDipoleMagField(field, "uranus")

Each model uses the planet's default SPICE ``IAU_<PLANET>`` frame in
``pck00010.tpc``. A positive ``g10`` gives an outward radial field at the
positive Z pole. Keep the magnetic reference radius even if the gravity
model uses a different radius.

.. list-table:: Centered dipole parameters in the IAU frames (rounded for display)
   :header-rows: 1

   * - Planet
     - Source
     - Radius [km]
     - g10 [nT]
     - g11 [nT]
     - h11 [nT]
   * - Mercury
     - `MESSENGER <https://doi.org/10.1029/2012JE004159>`__
     - 2440
     - -190
     - 0
     - 0
   * - Earth
     - `IGRF-14, 2025.0 <https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt>`__
     - 6371.2
     - -29350
     - -1410.3
     - 4545.5
   * - Jupiter
     - `JRM33 <https://doi.org/10.1029/2021JE007055>`__
     - 71492
     - 410993.4
     - -71305.9
     - 20958.4
   * - Saturn
     - `Cassini 11 <https://doi.org/10.1126/science.aat5434>`__
     - 60268
     - 21140.2
     - 0
     - 0
   * - Uranus
     - `Q3 <https://doi.org/10.1029/JA092iA13p15329>`__
     - 25600
     - -11893
     - 3007.371
     - -19261.797
   * - Neptune
     - `O8 <https://doi.org/10.1029/91JA01165>`__
     - 24765
     - 9732
     - 5207.874
     - -9002.154

The helper rotates the Voyager coefficients using the
`PlanetMag frame definitions <https://github.com/coreyjcochrane/PlanetMag/blob/478bf41264d51943cc4287f0124ab2a83446546a/SPICE/custom_frames_v01.tf#L276-L316>`__.
The Uranus Longitude System (ULS) has its X axis at 225.3113 degrees east
in ``IAU_URANUS`` and its Z axis opposite the IAU Z axis. The Neptune
Longitude System (NLS) has its X axis at 12.0140 degrees east in
``IAU_NEPTUNE`` and shares the IAU Z axis.

Field equations
---------------

Let :math:`C_{PN}` be the ``J20002Pfix`` rotation from inertial axes
:math:`N` to planet-fixed axes :math:`P`. The spacecraft and planet
positions must use the same inertial origin, axes and epoch. The module
subtracts ``PositionVector`` from ``r_BN_N`` before applying the rotation.

.. math::

   \mathbf r_P = C_{PN}(\mathbf r_{B/N} - \mathbf r_{P/N}), \qquad
   r = \lVert\mathbf r_P\rVert, \qquad
   \hat{\mathbf r}_P = \mathbf r_P/r .

With magnetic reference radius :math:`R` and planet-fixed coefficients
:math:`\mathbf g_P = (g_{11}, h_{11}, g_{10})^T` in tesla, the field at
:math:`r > 0` and its inertial output are

.. math::

   \mathbf B_P = \left(\frac{R}{r}\right)^3
   \left[3\hat{\mathbf r}_P(\hat{\mathbf r}_P\cdot\mathbf g_P) - \mathbf g_P\right],
   \qquad \mathbf B_N = C_{PN}^{T}\mathbf B_P .

At fixed latitude and longitude, doubling the distance from the planet's
center reduces the field magnitude to one eighth of its original value.

Planet state and model limitations
----------------------------------

The dipole stays fixed in the planet frame. It omits secular variation,
offsets, higher spherical harmonics and external fields. Higher harmonics
can be important close to Uranus and Neptune.

For a rotating planet, connect ``planetPosInMsg`` to a planet state whose
``J20002Pfix`` maps inertial components into the same IAU frame. For a
different body-fixed frame, rotate the dipole vector into that frame before
assigning the coefficients. With no planet state message, the planet stays
at the inertial origin and the axes remain aligned with the inertial axes.

For planet-relative spacecraft positions, the planet message must have
zero position. For example, set ``spice.zeroBase = "earth"`` before
initialization for Earth-relative states. If spacecraft positions are
relative to the solar system barycenter, supply the planet position relative
to that same barycenter. Mixing origins can make a near-planet field appear
negligible. Connect every dipole modeling the same planet to the same
state, as shown in :ref:`scenarioMagneticFieldCenteredDipole`.

Message Connection Descriptions
-------------------------------
The module inherits these messages from :ref:`magneticFieldBase`. See the base class
for instructions on adding spacecraft and setting the state timing.

.. bsk-module-io:: magneticFieldCenteredDipole

    input scStateInMsgs SCStatesMsgPayload
        State of each spacecraft where the model evaluates the dipole field.
    output envOutMsgs MagneticFieldMsgPayload
        Magnetic field at each spacecraft, in the order the spacecraft were added.
    input planetPosInMsg SpicePlanetStateMsgPayload
        (Optional) Position and orientation of the planet.
    input epochInMsg EpochMsgPayload
        (Optional) UTC epoch read by the magnetic field base class.
