.. _addSupportData:

Adding Support Data Files
=========================

This page explains how to correctly add new files to the ``supportData``
directory so they integrate with Basilisk's Pooch-based data management system
and are versioned on GitHub.

Basilisk **does not ship** supportData files inside the wheel.
Instead, all files are registered and fetched on demand.

When you add or update support data files, three major parts may need updating:

1. ``supportData/`` directory (the files themselves)
2. ``makeRegistry.py`` (to regenerate the MD5 registry)
3. ``dataFetcher.py`` (to map the file into enums/category paths)


----------------------------------------------------------------------
Folder Layout
----------------------------------------------------------------------

Files must live inside:

::

    basilisk/supportData/<CategoryName>/<file>

Where ``<CategoryName>`` must match one of the folder names listed in :ref:`supportDataList`.
If you add a new sub-category, **you must also add it to**
``dataFetcher.py`` (explained in Step 4).

----------------------------------------------------------------------
Step 1 — Add the File to supportData/
----------------------------------------------------------------------

Place your file under the appropriate category, e.g.:

::

    basilisk/supportData/AtmosphereData/NewMarsAtmosphere2025.csv

Make sure the file is not covered by any ignore patterns
(see ``makeRegistry.py``).

----------------------------------------------------------------------
Step 2 — Ensure makeRegistry.py will include the file
----------------------------------------------------------------------

The registry generator ignores certain patterns:

.. code-block:: python

    IGNORE_PATTERNS = (
        "__pycache__",
        ".pyc",
        "__init__.py",
        "*.bsp",
    )

If your file accidentally matches a pattern, remove or update the entry.

----------------------------------------------------------------------
Step 3 — Regenerate the registrySnippet.py file
----------------------------------------------------------------------

From the **project root**, run:

::

    python src/utilities/supportDataTools/makeRegistry.py > src/utilities/supportDataTools/registrySnippet.py

This writes a dictionary of:

- file to MD5 hash
- symbols used by Pooch to verify downloads

Commit the changed ``registrySnippet.py``.

----------------------------------------------------------------------
Step 4 — Update dataFetcher.py (Enums and Base Paths)
----------------------------------------------------------------------

In ``dataFetcher.py``, each category has:

1. An Enum listing files
2. A base path value
3. A mapping in ``CATEGORY_BASE_PATHS``

For example, adding ``NewMarsAtmosphere2025.csv`` requires:

1. Add to the correct Enum:

.. code-block:: python

    class AtmosphereData(Enum):
        NewMarsAtmosphere2025 = "NewMarsAtmosphere2025.csv"

2. Ensure the base path exists:

.. code-block:: python

    ATMOSPHERE_DATA_BASE_PATH = "supportData/AtmosphereData/"

3. Ensure the category name → base path map includes it:

.. code-block:: python

    CATEGORY_BASE_PATHS = {
        "AtmosphereData": ATMOSPHERE_DATA_BASE_PATH,
        ...
    }


----------------------------------------------------------------------
Configuring the Cache Directory
----------------------------------------------------------------------

By default, Pooch stores downloaded files in the OS-specific user cache
directory (e.g. ``~/.cache/bsk_support_data`` on Linux).  You can override
this by setting the ``BSK_SUPPORT_DATA_CACHE`` environment variable to any
writable path:

.. code-block:: bash

    export BSK_SUPPORT_DATA_CACHE=/path/to/my/cache

This is useful for:

- **CI pipelines** — point the cache at a workspace-relative directory that
  can be saved and restored between runs.
- **Shared installations** — redirect all users on a system to a common
  pre-populated cache directory.
- **Testing** — isolate the cache to a temporary directory.

When ``BSK_SUPPORT_DATA_CACHE`` is set, the ``LOCAL_SUPPORT`` shortcut
(files already present in a cloned repo's ``supportData/`` directory) still
takes priority. Both ``get_path()`` and ``bskLargeData`` check the local
``gm_de440.tpc`` and the five compact planet-center SPKs against their
registered SHA-256 digests. On a mismatch Basilisk warns and uses the
verified cache or downloads a fresh copy, leaving the local file untouched.
Pass a custom file path in ``spiceKernelFileNames`` to select it explicitly.

----------------------------------------------------------------------
External Data Sources
----------------------------------------------------------------------

Most external kernel files can change upstream and have no fixed hash.
The downloader registers them by URL.

.. code-block:: python

    EXTERNAL_KERNEL_URLS = {
        "supportData/EphemerisData/de442.bsp": "https://naif.jpl.nasa.gov/...",
        ...
    }

These entries automatically override registry hashes:

.. code-block:: python

    for key in EXTERNAL_KERNEL_URLS:
        REGISTRY[key] = None

An exception is ``gm_de440.tpc``. Its SHA-256 digest pins the version used
for the constants in ``astroConstants.h``. Mirror the unchanged file at
``backup/supportData/EphemerisData/gm_de440.tpc``.

For ``.bsp`` downloads, the downloader
checks the SPK signature and record size before Pooch caches the file.
An invalid response follows the same retry and backup path as a transfer
failure. These checks cannot identify a different valid SPK.

**Note:**
Even for external files, an entry **must still exist in ``dataFetcher.py``**
(Enums + category base path). This allows Pooch to download the file on demand
and return a local path via ``get_path()``.


.. _publishPlanetCenterKernels:

Generating planet-center kernels for the support-data server
-------------------------------------------------------------

The planet-center SPKs used by :ref:`simIncludeGravBody` are versioned
Basilisk products. The :ref:`generatePlanetCenterKernels` script copies the original NAIF polynomial
segments in order without resampling. Keeping only the planet relative to
its system barycenter avoids changing the Earth, Sun or system states in
other simulations sharing the SPICE kernel pool.

From the repository root, run the following commands in a Python environment
with Pooch and SpiceyPy. SpiceyPy is only needed to generate the files.

.. code-block:: bash

    python -m pip install pooch spiceypy
    python src/utilities/supportDataTools/generatePlanetCenterKernels.py

The first run retrieves about 603 MiB from the
`NAIF satellite archive <https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/satellites/>`__.
To use local originals without network access, pass ``--source-dir`` pointing
to the directory containing ``mar099s.bsp``, ``jup348.bsp``, ``sat480.bsp``,
``ura184_part-3.bsp`` and ``nep097.bsp``. Use ``--output-dir`` to change the
default output root, ``build/planet-center-kernels``.

The generator checks the original and generated SHA-256 digests, the
target IDs and the full coverage intervals. Upload the five verified files
from ``supportData/EphemerisData/`` under the output root to the same path
under ``https://hanspeterschaub.info/bskFiles/backup/``. The output root
also contains ``SHA256SUMS`` for independent verification. Publish the SPKs
before releasing code that requests them.

For new NAIF solutions, update ``planetCenterKernels.py`` with the source
filenames and verified input and output hashes. Keep earlier versions on
the server for existing installations. Update the coverage dates in
:ref:`planetCenterOrBarycenter` when changing solutions.
