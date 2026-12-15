- In Basilisk 2.12.2 and earlier affected releases, :ref:`bskLogging` could
  truncate messages longer than 254 bytes. Cutting a UTF-8 character in a
  fatal error could raise ``UnicodeDecodeError`` in Python and hide the
  original ``BasiliskError``. Keep formatted messages within 254 bytes on
  affected releases. The logger now allocates space for the full message.
