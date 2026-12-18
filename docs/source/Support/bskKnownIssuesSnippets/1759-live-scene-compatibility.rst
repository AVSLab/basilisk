- With Basilisk 2.12.2 and Vizard 2.4.0, reusing a live viewer after changing the
  number or order of spacecraft can silently display incorrect states or cause
  playback errors (#1759). Restart Vizard before switching scenes. Vizard 2.4.1
  rejects incompatible updates, and the updated :ref:`vizInterface` reports the
  reason for two-way connections. See :ref:`vizardLiveSceneCompatibility`.
