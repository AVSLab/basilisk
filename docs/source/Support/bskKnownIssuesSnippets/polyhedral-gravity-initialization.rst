- In Basilisk 2.12.2 and earlier affected releases, evaluating a loaded
  :ref:`polyhedralGravityModel` before initialization could crash the simulation.
  Acceleration and potential evaluations now raise ``BasiliskError`` until
  initialization succeeds. On affected releases, call ``initializeParameters()``
  after loading or changing the mesh and check for success before evaluating
  the model. For a standalone factory body, call ``body.initBody(moduleID)``.
