- In Basilisk 2.0.0 through 2.13.0, an unlinked message recorder could stop
  the simulation on its first update (`issue #1784 <https://github.com/AVSLab/basilisk/issues/1784>`__).
  Unlinked recorders now skip samples and warn once per reset. On affected
  versions, use ``message.recorder()`` to create a recorder connected to its source.
