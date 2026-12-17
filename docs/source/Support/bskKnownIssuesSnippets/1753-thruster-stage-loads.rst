- In releases 2.1.4 through v2.12.2, :ref:`thrusterStateEffector` held force
  and torque constant between spacecraft updates. This could suppress the
  first step's impulse during startup or overestimate it during shutdown.
  In v2.4.0 through v2.12.2, propellant flow also used a previous integration
  stage's thrust factor. Commands could affect the preceding interval if
  the thruster ran before the spacecraft, and a stage at a pulse boundary
  could extend the firing. The fix accounts for each observed command at its
  write time and uses the analytical average thrust factor for force, torque
  and flow over the spacecraft step (GitHub issue 1753). On affected releases, run the
  spacecraft before the thruster set, reduce the dynamics task period
  relative to the thruster time constant and check convergence of impulse
  and propellant use.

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

- In v2.12.2, :ref:`thrusterDynamicEffector` could use the preceding
  stage's thrust factor for tank depletion. A new command could also
  change the preceding interval, and a cutoff at a step boundary could
  contribute thrust to the next step. When thrust and specific impulse
  ramped down to zero together, roundoff could leave full flow at shutdown.
  The fix evaluates thrust and flow at the same stage, assigns step-aligned
  firings to the correct interval and clears flow when the ramp finishes
  (GitHub issue 1753). On affected releases, run the spacecraft
  before the thruster set, shorten the dynamics step and check impulse
  and fuel use against the commanded duration.

- In releases 2.1.5 through v2.12.2, :ref:`thrusterDynamicEffector` could
  apply an external nozzle's load at the hub before receiving its first
  mount pose. It could also combine parent and mount poses from different
  times, producing an incorrect moment arm. Nozzle telemetry could still
  report loads from the previous mount pose. The fix waits for a matching
  pair, samples both poses at spacecraft step boundaries and recomputes
  nozzle loads at publication (GitHub issue 1753). On affected releases,
  run the spacecraft, mount publisher and thruster set in that order at
  the same rate. Supply the initial pose before firing. For moving mounts,
  reconstruct instantaneous loads from the matched pose and thrust factor.

- In releases 2.1.4 through v2.12.2, :ref:`thrusterStateEffector` could undercount separate
  firings because the thrust factor remained slightly positive after
  shutdown. The C++ firing counter now uses the same idle threshold as
  the minimum on-time check (GitHub issue 1753). On affected releases,
  count starts from the command history and recorded thrust factors.
