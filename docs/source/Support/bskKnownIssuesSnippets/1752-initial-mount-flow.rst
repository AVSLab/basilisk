- In v2.12.2, :ref:`thrusterStateEffector` could omit the initial flow of
  an already firing nozzle when the spacecraft converted center-of-mass
  velocity to hub velocity. With an offset tank, the reported center-of-mass
  velocity could then change without elapsed time. The fix includes initial
  flow even when an external mount first publishes its pose during reset
  (GitHub issue 1752). On affected releases, start with zero thrust factors
  and command the burn after initialization if the startup transient is acceptable.
