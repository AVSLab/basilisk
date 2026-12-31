- In Basilisk 2.12.0 through 2.13.0, the release guide omitted the step that
  generates dynamics-comparison figures. Following the guide in a fresh checkout
  could cause a strict HTML build to fail on missing images. The updated guide
  includes this step. For those releases, build with ``--mujoco True`` and run
  ``python examples/dynamicsComparison/runAllComparisons.py --documentation-figures``
  from the repository root before building the documentation.
