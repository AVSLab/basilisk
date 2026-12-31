- In Basilisk 2.2.1 through 2.13.0, :ref:`scenarioSatelliteConstellation`
  used ``F`` degrees between adjacent planes, giving 1 degree instead of
  15 degrees for the default Walker 24/3/1 constellation (issue #1794).
  The example now uses ``F * 360 / T`` degrees. On affected versions,
  replace ``F`` with ``F * PU`` in the assignment to ``oe.omega``.
