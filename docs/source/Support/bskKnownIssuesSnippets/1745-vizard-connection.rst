- In Basilisk 2.12.2, :ref:`vizInterface` could accept malformed DirectComm
  replies and publish invalid user input or image data. Reconnecting in
  ``noDisplay`` mode could also skip initial scene updates. On that release,
  verify the Vizard port and create a fresh interface for each session.
  The corrected module validates reply framing and user-input protobufs
  before publication and restarts scene initialization on ``Reset``.
- The Basilisk 2.12.2 Vizard settings guide incorrectly gives nanoseconds
  for the ``renderRate`` argument to ``vizSupport.createCameraConfigMsg``.
  Pass seconds to the helper, for example ``renderRate=10.0`` for ten seconds.
  The helper converts the interval to nanoseconds for the message payload.
