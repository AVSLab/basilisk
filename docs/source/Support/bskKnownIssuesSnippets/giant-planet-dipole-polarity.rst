- In Basilisk 2.10.0 through 2.13.0, and possibly earlier, ``centeredDipoleMagField()`` in
  :ref:`simSetPlanetEnvironment` gave Jupiter and Saturn dipoles with Earth's
  polarity, so the magnetic field pointed in the opposite direction. For Neptune
  the polarity and the longitude convention were both wrong, which put the dipole
  axis about 92 degrees off. On affected versions, negate ``g10``, ``g11`` and
  ``h11`` for Jupiter and Saturn, and negate only ``g10`` and ``g11`` for Neptune.
