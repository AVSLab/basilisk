- In Basilisk 0.1.5 through 2.13.0, missing planet-center kernels could cause
  ``SPICE(SPKINSUFFDATA)``. The gravity factory now loads them on demand.
  Giant-planet GMs also included moons, which could double-count their mass.
  Use the planet-only defaults when modeling moons separately.
  See `issue #1793 <https://github.com/AVSLab/basilisk/issues/1793>`__ for details.
