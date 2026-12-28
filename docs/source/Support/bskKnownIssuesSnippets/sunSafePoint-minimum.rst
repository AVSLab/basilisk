- In Basilisk 0.1.0 through 2.13.0, :ref:`sunSafePoint <sunSafePoint>` skipped
  tracking when the Sun vector magnitude equaled a positive ``minUnitMag`` (issue #1773).
  The threshold is now inclusive. On affected versions, set
  ``minUnitMag`` slightly below the smallest magnitude you want to track.
- In Basilisk 0.2.2 through 2.13.0, :ref:`sunSafePoint <sunSafePoint>` could report
  zero attitude error when the commanded axis pointed directly away from the Sun
  and ``smallAngle`` was zero. The module now reports a 180-degree rotation
  about a perpendicular axis. On affected versions, set ``smallAngle`` to a
  small positive tolerance in radians.
