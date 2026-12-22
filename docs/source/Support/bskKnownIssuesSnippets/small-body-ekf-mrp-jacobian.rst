- In Basilisk 2.12.2 and earlier, :ref:`smallBodyNavEKF` used a wrong coefficient in the partial derivative of the
  small body MRP rate with respect to its angular velocity. The predicted attitude covariance was wrong for nonzero
  attitudes, and the error grew with the MRP norm. The propagated state was not affected, but the measurement update
  uses the covariance and could be affected. The fix makes the dynamics matrix match the propagated kinematics. There is
  no workaround on affected releases other than applying the fix.
