- In Basilisk 2.12.2 and earlier affected releases, :ref:`NBodyGravity` could
  treat a linked but unwritten ephemeris as a source at the origin, reversing
  the force and changing the simulated trajectory (issue 1754). The module
  now raises ``BasiliskError`` before publishing forces or returning an
  acceleration from an unwritten input. On affected releases, write an initial
  sample to each selected input before the first gravity evaluation or direct
  query. Schedule the ephemeris publisher before the scene if it supplies the
  first sample. A linked ``stateInMsg`` takes precedence over the factory body's
  ``planetBodyInMsg``.

- In Basilisk 2.12.2 and earlier affected releases, calling
  ``NBodyGravity.computeAccelerationFromSource()`` without a gravity model
  could crash the simulation. An uninitialized, stale, or shared gravity
  model could also return an incorrect acceleration if its gravitational
  parameter differed from the body's. Both cases now raise ``BasiliskError``.
  Give each body its own gravity model. After configuring or changing a body,
  call ``body.initBody(gravity.moduleID)`` for a standalone source or
  ``gravity.Reset(currentSimNanos)`` for registered sources.

- In Basilisk 2.12.2 and earlier affected releases, a point mass with zero
  gravitational parameter could produce NaN acceleration and potential at
  its own position. In :ref:`NBodyGravity`, a disabled source coincident with
  the central body could therefore invalidate forces on distant targets.
  Omit the disabled source on affected releases. It now contributes zero
  acceleration and potential at every position.
