- In Basilisk 0.5.0 through 2.13.0, ``centeredDipoleMagField()`` reversed the
  magnetic polarity of Jupiter and Saturn. It also used the wrong polarity
  for Neptune and misaligned the dipoles of Uranus and Neptune in the default SPICE IAU frames
  (`issue #1791 <https://github.com/AVSLab/basilisk/issues/1791>`__).
  The helper now uses degree-one coefficients in each planet's IAU frame.
  On affected versions, set ``planetRadius``, ``g10``, ``g11`` and ``h11`` directly
  from the table in :ref:`magneticFieldCenteredDipole`, converting kilometers
  to meters and nanotesla to tesla. Remove manual corrections when upgrading.
