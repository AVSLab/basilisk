- In Basilisk 2.12.2, :ref:`stepperMotor` and :ref:`thrusterStateEffector`
  could ignore distinct commands because floating-point timestamps lost
  nanosecond precision. :ref:`thrOnTimeToForce` could also miscalculate
  short pulses at large simulation times. The modules now compare integer
  write times and subtract integer update times before converting elapsed
  time to seconds (GitHub issue 1751). On affected releases, space commands
  and updates far enough apart to remain distinguishable in seconds.
- In Basilisk 2.12.2, :ref:`stepperMotor`, :ref:`thrusterDynamicEffector`,
  :ref:`thrusterStateEffector`, :ref:`thrOnTimeToForce` and
  :ref:`thrMomentumDumping` could act on future commands early. Scheduled
  updates now wait for the command write time (GitHub issue 1751). On
  affected releases, publish each command at its intended execution time.
- In Basilisk 2.12.2, :ref:`stepperMotor` could extrapolate past the target
  after a nonzero reset or a missed step boundary. The motor now measures
  elapsed time from the reset or step start and stops at the target
  (GitHub issue 1751). On affected releases, start at time zero and choose
  an update period that divides the step duration evenly.
- In Basilisk 2.12.2, a zero-step command could freeze :ref:`stepperMotor`
  mid-step with nonzero angular rate and disrupt the next move. The motor
  now finishes the active step and stops at its target (GitHub issue 1751).
  On affected releases, issue zero-step commands only between steps.
- In Basilisk 2.12.2, :ref:`smallBodyNavEKF` could apply a correction when
  early and late measurement timestamps canceled in their sum. Unwritten
  inputs could also corrupt the initial estimate. The filter now waits for
  the first write on all required inputs and checks each measurement epoch
  separately (GitHub issue 1751). On affected releases, initialize all inputs
  and schedule the three measurement producers together before the filter.
- In Basilisk 2.12.2, :ref:`smallBodyNavEKF` reused earlier state transitions
  and discarded predicted covariance when a correction was skipped. This
  could distort the uncertainty and the weight of subsequent measurements.
  The filter now retains each prediction and computes a new transition for
  each interval (GitHub issue 1751). Use the corrected filter for simulations
  with intermittent measurements.
- In Basilisk 2.12.2, calling :ref:`smallBodyNavEKF` twice at the same epoch
  could apply the same measurement correction twice. The filter now skips
  repeated calls after completing an update (GitHub issue 1751). On affected
  releases, schedule the filter only once per epoch.
- In Basilisk 2.12.2, a propagation interval greater than :math:`2^{53}`
  nanoseconds could cause :ref:`smallBodyNavEKF` to publish nonfinite
  estimates. The filter now rejects such intervals before propagation
  (GitHub issue 1751). On affected releases, use shorter updates from
  the start of the simulation.
- In Basilisk 2.12.2, future writes could affect :ref:`smallBodyNavEKF`
  predictions and navigation outputs. The filter now defers those writes
  and preserves the last usable inputs (GitHub issue 1751). It also copies
  asteroid position and velocity and spacecraft accumulated delta-v to
  the outputs correctly. On affected releases, publish inputs only when
  due and read these three quantities from the original input messages.
- In Basilisk 2.12.2, :ref:`camera`, :ref:`houghCircles`, :ref:`limbFinding`
  and :ref:`centerRadiusCNN` could process a future image early and publish
  a result with the current timestamp. They now defer future write and
  capture times (GitHub issue 1751). On affected releases, publish images
  at their capture time.
- In Basilisk 2.12.2, :ref:`pixelLineConverter`, :ref:`horizonOpNav` and
  :ref:`faultDetection` could publish a future measurement with the current
  write time, allowing downstream guidance to use it early. Each source
  now becomes eligible at its own write time (GitHub issue 1751). On
  affected releases, delay publication until the measurement is due.
- In Basilisk 2.12.2, :ref:`thrMomentumDumping` and the star tracker readers
  in :ref:`inertialUKF` could miss a first write at time zero after reset.
  They now track whether an input has been written separately from its time
  (GitHub issue 1751). On affected releases, publish the first new request or
  tracker sample at a positive simulation time. The filter also used to
  ignore an initial measurement with a zero payload time even if written
  later. It now accepts that measurement. On affected releases, provide
  a tracker measurement taken after time zero to initialize the filter.
- In Basilisk 2.12.2, :ref:`inertialUKF` could use a future star tracker
  sample early or discard it at reset. The filter now waits for both the
  write time and the measurement time (GitHub issue 1751). On affected
  releases, publish each sample when both times have arrived.
- In Basilisk 2.12.2, :ref:`inertialUKF` could fuse an older tracker sample
  at initialization or lose a short propagation interval when large
  timestamps rounded to the same value in seconds. The filter now compares
  and subtracts integer timestamps (GitHub issue 1751). On affected
  releases, use a simulation epoch near the start of the observation period.
- In Basilisk 2.12.2, directly invoking :ref:`inertialUKF` without a logger
  could crash when the tracker interval exceeded ``maxTimeJump``. The filter
  now checks for a logger before issuing that warning (GitHub issue 1751).
  On affected releases, supply a logger before calling the filter directly.
- In Basilisk 2.12.2, :ref:`thrMomentumDumping` could delay a dump by one
  control period after an initial update at time zero. The first update
  now starts the control clock at any epoch (GitHub issue 1751). On
  affected releases, allow an extra startup period before requesting a dump.
- In Basilisk 2.12.2, :ref:`thrusterDynamicEffector`, :ref:`thrOnTimeToForce`
  and :ref:`vizInterface` could ignore a first write at ``UINT64_MAX``
  nanoseconds. They now track the first read explicitly (GitHub issue 1751).
  On affected releases, avoid using that timestamp for the first write.
