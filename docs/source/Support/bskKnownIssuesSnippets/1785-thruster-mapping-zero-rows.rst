- Through Basilisk 2.13.0, :ref:`forceTorqueThrForceMapping` applied the requested force
  and torque to the wrong axes (issue #1785) if no thruster could act along an axis other than the last
  force axis. For example, without thrusters along the first body axis, the requested
  force along the first axis was produced along the second one.
