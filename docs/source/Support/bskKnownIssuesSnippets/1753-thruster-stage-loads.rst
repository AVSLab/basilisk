- With ``updateOnly = False``, :ref:`thrusterDynamicEffector` (0.1.1 through
  v2.12.2) and :ref:`thrusterStateEffector` (2.1.4 through v2.12.2) applied
  the wrong sign to the force and torque from expelled momentum. The torque
  also used the thrust direction in place of the nozzle position and could
  vary with the choice of body axes. The fix uses the nozzle exit position
  and circular disk moments with a positive outward flow convention.
  For external mounts, treating the whole lever arm as rotating with the
  nozzle could also produce spurious loads. The fix uses the mount origin's
  velocity and the arm from that origin to the exit. On affected releases,
  leave the nozzle and tank in update-only mode if neglecting these effects
  is acceptable.
