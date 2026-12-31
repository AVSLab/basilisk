- In Basilisk 0.1.4 through 2.13.0, :ref:`eclipse` checked only the nearest eligible body.
  A lunar orbiter could report full sunlight in Earth's shadow when both Earth and the Moon
  were configured (`issue #1795 <https://github.com/AVSLab/basilisk/issues/1795>`__).
  On affected versions, use one module per body and take the minimum for each spacecraft.

  The module could also miss partial eclipses near the horizon when the body's center was
  farther from the Sun than the spacecraft. It now checks all configured radii and uses
  the lowest illumination factor among bodies closer to the spacecraft than the Sun.
