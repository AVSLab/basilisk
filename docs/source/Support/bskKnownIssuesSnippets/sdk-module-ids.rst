- In Basilisk 2.13.0, native extensions built with BSK-SDK could assign the same
  ``moduleID`` to different models. This could misidentify message writers and
  cause a Vizard reset to clear another writer's gateway message. Concurrent
  model construction could also produce duplicate IDs. Upgrade Basilisk and
  rebuild all native extensions and message wheels with the matching BSK-SDK
  to share the thread-safe allocator. See
  `BSK-SDK issue #37 <https://github.com/AVSLab/bsk_sdk/issues/37>`_.
