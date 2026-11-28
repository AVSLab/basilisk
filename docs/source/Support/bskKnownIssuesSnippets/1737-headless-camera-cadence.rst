- :ref:`vizInterface` can divide by zero when a registered camera has an unwritten
  configuration or a zero ``renderRate`` in ``noDisplay`` or ``liveStream`` mode
  (`#1737 <https://github.com/AVSLab/basilisk/issues/1737>`__). This affects tagged
  releases ``2.1.5`` through ``2.12.2`` and can terminate the simulation on
  platforms that trap integer division by zero. The cadence gates now require a
  positive interval before evaluating the remainder, preserving positive image
  cadences and the headless startup exchange.

  As a workaround in affected releases, write a positive ``renderRate`` for every
  registered camera before simulation initialization, including disabled cameras.
  Use ``isOn = 0`` to disable image requests while keeping the interval positive.
  Writing a configuration with a zero interval does not avoid the issue.

  After upgrading, zero cadence safely pauses image requests. Headless startup
  still requires Vizard and, with at least one registered camera, exchanges
  simulation data on the first eleven module updates after time zero. These are
  simulation-data exchanges, not camera image requests; see
  :ref:`vizardCameraCadence` for configuration and startup details.
