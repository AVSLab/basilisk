- GitHub issue 1744: In tagged release 2.12.2 and earlier affected versions,
  :ref:`polyhedralGravityModel` did not validate facet vertex indices or edge
  storage capacity. An index outside the one-based vertex range could read
  outside the vertex table, and an open mesh could write beyond edge storage,
  potentially causing a crash or memory corruption. Initialization now rejects
  invalid indices and requires every edge to belong to exactly two distinct
  facets, returning an error before unsafe accesses. On affected versions,
  validate shape files before loading them: use one-based indices within the
  vertex table and a closed triangular surface with two facets per edge, or
  upgrade to a version containing this fix.
