- In Basilisk 2.11.0 through 2.13.0, calling ``GetMessageConnectionGraph(includeUnlinked=False)``
  after unsubscribing a recorded input could leave an edge pointing from a hidden port.
  The graph now lists the recorder input in ``unresolvedInputs`` and omits that edge.
  On affected versions, use ``includeUnlinked=True`` to keep the source port visible.
