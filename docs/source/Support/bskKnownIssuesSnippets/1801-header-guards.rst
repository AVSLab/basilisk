- In Basilisk releases through 2.13.0, duplicate or missing include guards could
  hide or redefine C and C++ types. The guards are now fixed. On affected releases,
  include each header once and keep conflicting headers in separate translation
  units. See `issue #1801 <https://github.com/AVSLab/basilisk/issues/1801>`__ for details.
