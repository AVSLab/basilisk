- :ref:`opNavPoint` treated a retained ``valid=1`` message as a new image on
  every update, preventing timeout and reinterpreting its camera vector with
  the current attitude. The module now accepts each valid message write time
  once and reuses the saved inertial heading until it expires. A delayed
  first read could also start tracking an already expired image. Positive
  timeouts now apply from the write time even on the first read (GitHub
  issue 1751). On affected releases, schedule guidance to read each image
  before the timeout elapses.
