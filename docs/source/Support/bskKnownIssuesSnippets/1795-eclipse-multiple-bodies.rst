- In Basilisk 0.1.4 through 2.13.0, :ref:`eclipse` checked only the nearest eligible body.
  A lunar orbiter could report full sunlight in Earth's shadow when both Earth and the Moon
  were configured (`issue #1795 <https://github.com/AVSLab/basilisk/issues/1795>`__).
  On affected versions, use one module per body and take the minimum for each spacecraft.

  The module could also miss partial eclipses near the horizon when the body's center was
  farther from the Sun than the spacecraft. It now checks all configured radii and uses
  the lowest illumination factor among bodies closer to the spacecraft than the Sun.

- In Basilisk 2.0.0 through 2.13.0, :ref:`eclipse` could use zero positions from unwritten
  Sun or spacecraft messages and report incorrect illumination. Versions 2.1.2 through 2.13.0
  could report an unwritten planet message as an unknown planet. Versions 2.2.0 through 2.13.0
  also accepted non-finite custom radii. The module now identifies unwritten inputs and rejects
  non-finite radii. Write every input message before the first update and set ``rEqCustom`` to a finite,
  positive radius in meters for a custom body.

- In Basilisk 2.0.7 through 2.13.0, every solar panel in :ref:`BSK_MultiSatDynamics`
  used the first spacecraft's eclipse factor. This could give incorrect power estimates
  when spacecraft entered or left shadow at different times. Each panel now uses its own
  spacecraft's factor. On affected versions, subscribe each panel's ``sunEclipseInMsg``
  to ``eclipseOutMsgs[self.spacecraftIndex]`` in ``SetSolarPanel()``.
