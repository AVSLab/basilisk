- In v2.12.0 through v2.12.2, the live OpNav test can stall if Vizard 2.4
  times out while other Python tests are running (GitHub issue 1759).
  From ``src``, run ``pytest -n auto --ignore=tests/test_bskTestOpNav.py``
  followed by ``pytest -n 0 tests/test_bskTestOpNav.py`` to reduce startup
  contention. The updated ``run_all_test.py`` isolates the live test and
  limits its pytest process to 300 seconds. The updated examples schedule
  :ref:`vizInterface` once, launch Vizard after initialization, and close
  their own viewer on success or failure. The module now bounds startup
  and headless exchanges even outside the test runner.

  In v2.12.2, a failed Vizard startup can overwrite an existing recording,
  and headless recordings can omit frame data. Use a new filename and
  record a separate offline run on that release. The corrected module
  waits for a successful first exchange and writes complete frames.
