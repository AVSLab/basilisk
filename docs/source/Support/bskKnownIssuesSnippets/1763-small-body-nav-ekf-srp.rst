- In Basilisk 2.0.6 through 2.13.0, :ref:`smallBodyNavEKF` omitted the squared
  reference distance of 1 AU when computing solar radiation pressure (SRP).
  This made the predicted SRP acceleration about :math:`2.24 \times 10^{22}`
  times too small (issue #1763).

  The filter now applies the distance scaling internally. If you multiplied
  ``P_0`` or ``C_SRP`` by the square of 1 AU in meters to compensate, remove
  that factor when upgrading.
