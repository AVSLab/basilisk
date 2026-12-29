- In Basilisk 1.7.2 through 2.13.0, :ref:`meanOEFeedback` computed an incorrect
  radial force in equinoctial mode (``oeType = 1``, issue #1772). On circular
  orbits, the mean longitude term contributed only half the correct radial
  force. On eccentric orbits, the error varied with eccentricity and true anomaly.

  The controller now uses the correct derivative of mean longitude with
  respect to radial velocity. When upgrading, review any feedback gains
  adjusted to compensate for this error.
