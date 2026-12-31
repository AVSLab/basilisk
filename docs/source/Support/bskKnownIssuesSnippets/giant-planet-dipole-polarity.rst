- In Basilisk 0.5.0 through 2.13.0, ``centeredDipoleMagField()`` reversed the
  magnetic polarity of Jupiter and Saturn. It also used the wrong polarity
  for Neptune and misaligned the dipoles of Uranus and Neptune in the default SPICE IAU frames
  (`issue #1791 <https://github.com/AVSLab/basilisk/issues/1791>`__).
  The helper now uses degree-one coefficients in each planet's IAU frame.
  On affected versions, set ``planetRadius``, ``g10``, ``g11`` and ``h11`` directly
  from the table in :ref:`magneticFieldCenteredDipole`, converting kilometers
  to meters and nanotesla to tesla. Remove manual corrections when upgrading.
- In Basilisk 0.5.0 through 2.13.0, the centered dipole technical memorandum
  omitted the factor :math:`R^3` from the potential and field equations for
  Gauss coefficients expressed in tesla. Use the corrected equations in
  :ref:`magneticFieldCenteredDipole`. The implementation already includes
  this factor.
- In Basilisk 0.5.0 through 2.13.0, the two-spacecraft centered dipole test
  could report success with empty recordings. From 0.7.2 through 2.13.0 it
  also supplied an upper reach in kilometers where the module expects meters.
  The revised test verifies that the module writes both initial messages,
  requires all samples from both spacecraft and checks each limit at the
  boundary and one meter to either side. These test errors did not affect
  the module's field calculation.
