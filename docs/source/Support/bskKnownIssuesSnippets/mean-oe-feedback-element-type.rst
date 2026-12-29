- In Basilisk 1.7.2 through 2.13.0, an unsupported ``oeType`` in :ref:`meanOEFeedback`
  could produce an unpredictable force command from uninitialized data.
  Use ``oeType = 0`` for classical elements or ``oeType = 1`` for equinoctial
  elements. The controller now rejects other values at reset and at every
  update before writing a new force command.
