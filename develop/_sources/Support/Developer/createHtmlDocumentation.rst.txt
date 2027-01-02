
.. _createHtmlDocumentation:

Creating the HTML Basilisk Documentation using Sphinx/Doxygen
=============================================================

Sphinx combines the guides, examples and API references into a local HTML site.
You can also browse the `stable documentation <https://avslab.github.io/basilisk/>`__
or the `development documentation <https://avslab.github.io/basilisk/develop/>`__.

.. image:: /_images/static/bskHTML.png
   :align: center

Tool Requirements
-----------------
Install Doxygen for C/C++ API documentation and Graphviz for the extension
architecture overview and the Graphviz example in :ref:`bskPrinciples-5a`.
The HTML ``bsk-module-io`` directive and the scenario message flow diagrams
use built-in SVG renderers. LaTeX and Texinfo builds use Graphviz for module diagrams.

On macOS, use `Homebrew <https://brew.sh>`__.

.. code-block:: bash

   brew install doxygen graphviz

On Ubuntu or Debian, install the command-line tools and Make.

.. code-block:: bash

   sudo apt install doxygen graphviz make

On Windows, install `Doxygen <https://www.doxygen.nl/download.html>`__ and
`Graphviz <https://graphviz.org/download/>`__ and add their executable
directories to ``PATH``. The repository includes a Windows build script.

In a conda environment, you can also install Graphviz from conda-forge.

.. code-block:: console

   conda install conda-forge::graphviz

Check that both tools are available in the terminal you will use for the build.

.. code-block:: console

   doxygen --version
   dot -V

Preparing a Basilisk Checkout
-----------------------------
Follow the platform setup for :ref:`installMacOS`, :ref:`installLinux` or
:ref:`installWindows` to install the development tools and activate a virtual
environment. Sphinx imports Basilisk, and the plot generation step runs tests
with the example dependencies. For a new checkout, run these commands from
the repository root.

.. code-block:: console

    python -m pip install -r requirements.txt -r requirements_dev.txt -r requirements_doc.txt
    python conanfile.py --opNav True --mujoco True
    python -m pip install --no-build-isolation -e ".[examples]"
    bskLargeData

MuJoCo is required for the dynamics-comparison figures. The documentation
CI build also enables optical navigation and adds ``--rustModules True`` for
the generated Rust APIs. See :ref:`configureBuild` for build options.

If you already have an editable build with the example dependencies and
support data, install the documentation packages with
``python -m pip install -r requirements_doc.txt``. Rebuild Basilisk if the
required features are missing. You only need to register the editable
installation once per virtual environment.

Making the HTML Documentation Folder
------------------------------------
Generate the plots from the repository root before the first full build and
whenever their inputs change. To match CI, set ``MPLBACKEND`` to ``Agg``
with ``export MPLBACKEND=Agg`` on macOS or Linux, or
``$env:MPLBACKEND = "Agg"`` in PowerShell.

.. code-block:: console

    cd src
    python -m pytest -n auto -m "not ciSkip" -rs --dist=loadscope
    cd ..
    python examples/dynamicsComparison/runAllComparisons.py --documentation-figures

The test selection excludes live Vizard and documentation integration tests.
The comparison runner uses the reduced CI settings and saves the figures
in ``docs/source/_images/Scenarios``. Running the tests alone leaves these
images missing on a fresh checkout.

Build the site from the ``docs`` directory on macOS or Linux.

.. code-block:: console

    cd docs
    make html

On Windows, use the batch file from PowerShell or Command Prompt.

.. code-block:: console

    cd docs
    .\make.bat html

Open ``docs/build/html/index.html`` in a browser. On macOS, ``make view``
opens this file from the ``docs`` directory.

An incremental HTML build refreshes the embedded message diagrams when the
Sphinx extension or the renderer's shared styles change. It also updates links
when module guides or payload definitions are added, moved or removed.
Each HTML output tracks its own links, even when ``make html``, ``make dirhtml``
and ``make text`` share the same Sphinx cache.
If the layout, port metadata or simulation changes, rerun the affected scenario
or tutorial tests first to regenerate the source SVGs. The HTML build does not
run simulations.

For a strict build that fails on warnings, run ``make html SPHINXOPTS="-W"``
or set the ``SPHINXOPTS`` environment variable to ``-W`` before running
``.\make.bat html`` on Windows.

Incremental Builds and Caching
------------------------------

After the first build, later ``make html`` invocations preserve generated API
source files whose contents have not changed. This allows Sphinx to reuse its
saved environment and rebuild only outdated pages. Removed or renamed modules
are still pruned from the generated documentation tree. Use ``make clean``
when a deliberately fresh build is required.

Doxygen XML is cached separately for each C/C++ module in the selected build
directory, beside the HTML output (by default, ``docs/build/doxygen-cache``).
A module is processed again only when its input
files, transitively included local files, Doxygen configuration, or Doxygen
version changes. Headers resolved from the including file's directory or the
Sphinx configuration directory (``docs/source``) are tracked transitively,
including additions and removals. Includes in inactive conditional branches
are also tracked conservatively, including headers when ``SEARCH_INCLUDES=NO``.
The updated XML is synchronized by content so API pages are not rebuilt when
Doxygen produces identical output.

``make html`` continues to use serial Sphinx processing by default. On macOS
and Linux, parallel Sphinx processing can be requested explicitly with
``make html SPHINXOPTS="-j 2"``. XML dependencies recorded by each worker are
merged so later header edits refresh every affected API page. Doxygen projects
are still generated sequentially. The first build after this dependency-tracking
fix rereads the Sphinx pages once to replace older saved environments; valid
Doxygen XML caches remain reusable.

Sphinx command-line overrides for ``breathe_doxygen_config_options`` and
``breathe_doxygen_aliases`` are applied before XML generation and cache lookup.
Configuration options retain their mapping insertion order: put ``@INCLUDE_PATH``
before ``@INCLUDE``, and place overrides before or after an included configuration
according to the intended precedence.
Doxygen runs from the Sphinx configuration directory (``docs/source``), so
relative paths in settings such as ``INCLUDE_PATH``, ``TAGFILES``, and
``INPUT_FILTER`` are resolved from that directory. The cache extension controls
``OUTPUT_DIRECTORY`` and ``XML_OUTPUT`` to keep generated XML in its staging
directory, regardless of overrides for these two settings.
Projects using computed include filenames or external dependency settings
(such as ``INCLUDE_PATH``, input filters, ``TAGFILES``, or bibliography inputs
in ``CITE_BIB_FILES``) are regenerated on each build because their dependencies
cannot be safely resolved by the local include scanner.
Configuration containing environment-variable references such
as ``$(VARIABLE)``, including references in aliases, also bypasses XML cache
reuse so Doxygen evaluates the current environment on every build. File-inclusion
documentation commands such as ``@include{doc}`` and ``@snippet``, whether present
in source text or alias definitions, also bypass reuse, even with
``ENABLE_PREPROCESSING=NO``. Detection is conservative, so literal examples of
these commands can also trigger regeneration. If publishing
updated XML is interrupted, the next build regenerates that project's cache,
even if the source changes have been reverted.

Testing the Documentation Tools
--------------------------------
From the repository root, run the module diagram tests to check SVG layout,
language labels, file integrity, incremental builds and message tables.

.. code-block:: console

    python -m pytest src/tests/test_bsk_module_io.py

The documentation CI job runs the following integration tests separately
from plot generation. These tests carry both the ``docsIntegration`` and
``ciSkip`` markers. The full suite requires Doxygen, Sphinx, Breathe and Graphviz.
It checks the Graphviz export from the downloaded Tutorial 5a script. The
regular test suite checks that the same script runs without Graphviz.
Parallel read tests require a POSIX system, and the alternate-build cleanup
test requires POSIX Make.

.. code-block:: bash

    python -m pytest -m docsIntegration -rs \
        src/tests/test_doxygen_cache.py \
        src/tests/test_documentation_search.py \
        src/tests/test_generated_documentation_sync.py \
        src/tests/test_bsk_module_io.py \
        src/tests/test_bskPrinciples.py \
        src/tests/test_module_catalog.py \
        src/tests/test_scenario_documentation_navigation.py \
        src/tests/test_documentation_snippets.py

To reject skipped tests as CI does, install ``pytest-error-for-skips`` and
add ``--error-for-skips`` to the command. The separate search ranking tests
require ``node`` on ``PATH``. CI uses Node.js 24. Run these tests from the
repository root with ``python -m pytest docs/tests/test_search_scorer.py``.

After building the HTML site, CI runs headless Chrome tests of message navigation,
highlighting, keyboard focus and printing in the :ref:`scenario_FeedbackRW` diagram.
They also check expansion and zoom on the :ref:`magneticFieldWMM` module I/O diagram.
To run them locally, use ``python -m pytest docs/tests/test_message_flow.py`` from
the repository root. The tests use a temporary profile and look for Chrome
or Chromium on ``PATH`` or in the standard Google Chrome application folder on
macOS. A missing browser or diagram page skips the affected tests locally and fails CI.

Optional Runtime Tables
-----------------------
The dynamics-engine comparison runtime tables are optional local benchmarks
and are not generated by ``make html``. To measure them with a clean,
MuJoCo-enabled Release build, run this command from ``docs``.

.. code-block:: console

    make comparison-runtime-tables

On Windows, run ``.\make.bat comparison-runtime-tables`` instead.
The command writes CSV tables under
``examples/dynamicsComparison/results``. Absolute times depend on the host and
should not be treated as documentation-build results.

Cleaning the Build
------------------
From ``docs``, run ``make clean`` on macOS or Linux, or ``.\make.bat clean``
on Windows. Both commands remove the generated HTML, Sphinx environment,
Doxygen XML cache, generated API source trees and ``breathe.data``.
They preserve the scenario figures in ``docs/source/_images/Scenarios``.

If you override ``BUILDDIR`` with the Makefile, use the same value when cleaning::

    make html BUILDDIR=build-preview
    make clean BUILDDIR=build-preview

The XML cache then lives in ``build-preview/doxygen-cache`` and is removed with
that build. Other build directories are left untouched.

Including Generated Rust Module APIs
------------------------------------

Rust module pages can include the C-compatible configuration interface
generated from their Rust source. After installing the :ref:`Rust toolchain <rustModules>`,
add ``--rustModules True`` to the Basilisk build command at the repository root.
The documentation CI configuration enables all three features.

.. code-block:: console

    python conanfile.py --opNav True --mujoco True --rustModules True

Sphinx looks for the generated headers in ``dist3/rust/include`` and sends
each available module header through the existing Doxygen/Breathe pipeline.

The generated API sections are omitted when a Rust module header is
unavailable, so Rust remains optional for normal documentation builds.

If Basilisk was built in a non-default directory, set
``BSK_RUST_HEADER_DIR`` to that build's ``rust/include`` directory before
running Sphinx.

Rendering a Single Documentation Page
-------------------------------------
On macOS or Linux, run ``make`` with the page path from the ``docs`` folder.
This command previews the current known-issues series.

.. code-block:: console

    make source/Support/bskKnownIssues/2.14.rst

On Windows, invoke Sphinx directly from ``docs``.

.. code-block:: console

    python -m sphinx -b html source build/html source/Support/bskKnownIssues/2.14.rst

This builds only the requested page in ``docs/build/html`` and skips module
source generation. Sphinx can warn about undefined labels because it does
not read the pages that define them. Leave ``-W`` off for single-page previews
and use a strict full-site build to check links and navigation.

Release-note and known-issue snippets are compiled automatically before Sphinx
reads pages, including in single-page mode and direct Sphinx invocations.
Full builds fail if a nonempty snippet collection has no active include;
single-page previews skip this check because the selected page may not include
either collection.
