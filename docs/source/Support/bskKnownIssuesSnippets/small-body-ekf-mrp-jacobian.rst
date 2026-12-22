- In Basilisk 2.0.6 through 2.13.0, :ref:`smallBodyNavEKF` used an incorrect
  coefficient in the partial derivative of the small body's MRP rate with
  respect to its angular velocity (issue #1768). The error grew with the
  MRP norm and could distort the predicted attitude covariance and subsequent
  measurement updates. The filter now uses the same MRP kinematic matrix
  for state propagation and the angular velocity partial.
