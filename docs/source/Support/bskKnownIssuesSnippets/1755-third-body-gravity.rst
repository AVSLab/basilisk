- In releases 0.1.0 through v2.12.2, :ref:`gravityEffector` assumed that reversing
  the displacement from a perturbing body reverses its gravitational field
  (GitHub issue 1755). With a central body selected, this can introduce a
  spurious relative acceleration if the perturbing body has odd-degree
  spherical harmonics or an asymmetric polyhedral shape. The fix subtracts
  the perturbing body's field evaluated at the central body. On affected
  releases, use a point-mass model for the perturbing body if the required
  accuracy permits it.
