- In v2.12.0 through v2.12.2, the live OpNav test can stall if Vizard 2.4
  times out while other Python tests are running (GitHub issue 1759).
  From ``src``, run ``pytest -n auto --ignore=tests/test_bskTestOpNav.py``
  followed by ``pytest -n 0 tests/test_bskTestOpNav.py`` to reduce startup
  contention. The updated ``run_all_test.py`` isolates the live test and
  limits its pytest process to 300 seconds. A viewer left open after a
  timeout may still require manual shutdown.
