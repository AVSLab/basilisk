- In Basilisk 2.11.0 through 2.13.0, the I/O diagrams for ``forceAtSiteLTI``,
  ``orbitalElementControl`` and ``singleActuatorLTI`` used the Python color.
  These C++ classes share a SWIG interface, so their pages lack individual
  language badges. The corrected pages specify ``:module-type: C++`` in each
  ``bsk-module-io`` directive. The message tables are unchanged.
