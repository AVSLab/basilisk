- In Basilisk 2.12.2, :ref:`vizInterface` could accept malformed DirectComm
  replies and publish invalid user input or image data. Reconnecting in
  ``noDisplay`` mode could also skip initial scene updates. On that release,
  verify the Vizard port and create a fresh interface for each session.
  The corrected module validates reply framing and user-input protobufs
  before publication and restarts scene initialization on ``Reset``.
