- On Windows, importing Basilisk 2.13.0 with Python 3.15's ``-X lazy_imports=all``
  option can raise an ``ImportError`` while resolving ``Basilisk.__path__``.
  The package now uses the path Python provides at startup. On 2.13.0, run
  Python with its default import settings to work around the error. See
  `BSK-SDK PR #40 <https://github.com/AVSLab/bsk_sdk/pull/40>`__.
