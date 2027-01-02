.. toctree::
   :hidden:


.. _installMacOS:

Setup On macOS
==============

These instruction outline how to install Basilisk (BSK) on a clean version of macOS.
Basilisk supports standard CPython 3.9 to 3.15. Version 3.9 is deprecated and will be removed March 2027.

The following python package dependencies are automatically checked and installed in the steps below.

.. literalinclude:: ../../../requirements.txt
   :language: python

.. attention::
    If you are running a new Apple computer with the M-series ARM64 processor, be sure to download a
    version of Python that is compatible with M-series processor.  The
    `Python.org <https://python.org>`__ web site contains Universal binaries for Python 3.9 and
    onward.  Regarding the python packages via ``pip``, the required packages
    can all be installed readily in a native form using the standard installation instructions below.


Developer Software Tools
------------------------

In order to run Basilisk on macOS, the following software is necessary:

#. Get the `Apple Xcode
   Developer <https://itunes.apple.com/us/app/xcode/id497799835?mt=12>`__
   tool from the App Store

   -  After Xcode is installed, start up the program to let it finish installing development components
   -  Open a Terminal window to install the command line tools using::

        $ xcode-select --install

#. (Optional) Get the `SourceTree <http://sourcetreeapp.com>`__ or `GitKraken <https://www.gitkraken.com>`__
   application to be able to pull and manage a copy of Basilisk
#. (Optional) Get the `PyCharm <https://www.jetbrains.com/pycharm/>`__
   application to be able to edit python source files

#. (Optional, required to build docs locally) Install `Doxygen <https://www.doxygen.nl>`__ and
   `Graphviz <https://graphviz.org>`__ via Homebrew::

     $ brew install doxygen graphviz

   See :ref:`createHtmlDocumentation` for the build options and Python dependencies.

Optional Rust Toolchain
-----------------------

Native Rust module support is optional. Install the stable Rust toolchain with
the official `rustup installer <https://rust-lang.org/tools/install/>`__.
The minimum supported version is listed in :ref:`rustModules`.

.. code-block:: bash

    $ curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh

Follow the on-screen instructions, then open a new terminal so that the updated
``PATH`` is available. The installer provides the ``rustc`` compiler, the
Cargo build and dependency manager, and the ``rustup`` toolchain manager.
Verify the installation with:

.. code-block:: bash

    $ rustc --version
    $ cargo --version

Update an existing stable toolchain with ``rustup update stable``.

Install the matching LLVM tools component before building Rust modules:

.. code-block:: bash

    $ rustup component add llvm-tools-preview

Run this command from the Basilisk checkout with the same toolchain selection
used for the build. If selecting an exact version with ``RUSTUP_TOOLCHAIN`` or
``--toolchain``, install the component for that version as well.

Some Apple Silicon Rust toolchains, including 1.99.1, cannot load
``libLLVM.dylib`` when ``rust-objcopy`` is invoked directly during a Corrosion
build. Rust can report this as a debug-stripping warning while returning a
successful compiler exit status. The matching LLVM component supplies the
required library; an unrelated Homebrew LLVM installation is not a substitute.
See `Rust issue 163947 <https://github.com/rust-lang/rust/issues/163947>`__.

From a source checkout, verify the selected toolchain without installing
anything further:

.. code-block:: bash

    $ python3 .github/scripts/setup_macos_rust.py --check-only

Rust-enabled macOS CI and wheel jobs install the component and run this check
automatically. The check invokes ``rust-objcopy`` and the compiler directly,
builds and runs a tiny executable with debug stripping enabled, and rejects
stripping warnings even when the compiler exits successfully.

Install Python 3
----------------
To install Python 3 on macOS there are two common options:

#. (Preferred) Download the installer package from `python.org <https://python.org>`__.  This will configure your
   your macOS environment for Python 3 and can readily be upgraded by downloaded a newer installer package.
#. Install python 3 through the `HomeBrew <http://brew.sh>`__ package management system. The site has the
   command line to install homebrew from a terminal window using ``brew install python3``.

Using A Python Virtual Environment
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
.. attention:: We strongly recommend using a python virtual environment while installing basilisk or running basilisk modules.
    For more info, `read this <https://packaging.python.org/guides/installing-using-pip-and-virtual-environments/>`__.
    The virtual environment has the benefit that you won't have conflicts with other versions of Python or
    python packages that your computer has installed.  It lets you install packages specific to this environment
    and they won't interfere with other python projects you may have.
    However, you must turn this environment on and off each time you want to use it.

The following steps show how to create, active ad de-activate a virtual environment.  The remaining installation
steps work regardless if done within a virtual environment or not.

#. In a Terminal window change your current directory to be the Basilisk folder,
   then create a virtual environment using::

     $ python3 -m venv .venv

   This creates a hidden folder inside the Basilisk folder which will store all the python packages and
   environment information.

#. Activate virtual environment when needing configure, build or run Basilisk::

     $ source .venv/bin/activate

   The above step will add (.venv) before the prompt.

#. Deactivate the virtual environment to return to the normal operating system environment::

     (.venv) $ deactivate

Installing required python support packages
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
#. Basilisk uses ``conan`` for native package management. Install the Python runtime and build requirements before
   invoking the build script::

       (.venv) $ python3 -m pip install -r requirements.txt -r requirements_dev.txt

   The ``conan`` repositories information is automatically setup by ``conanfile.py``.

Build Project Process via Terminal
----------------------------------

When all the prerequisite installations are complete, the project can be built as follows.

#. The ``conanfile.py`` will setup, configure and run the Basilisk build.  For a basic installation,
   from the root Basilisk folder use::

        (.venv) $ python3 conanfile.py

   To include native Rust modules, use the Rust-enabled configuration instead::

        (.venv) $ python3 conanfile.py --rustModules True

   See :ref:`rustModules` for details about creating and testing Rust modules.

   For other configure and build options, see :ref:`configureBuild`. For a new command-line build, the script uses
   Ninja when it is available and otherwise uses Unix Makefiles. The selected build files are created in ``dist3``.

   .. Note:: If you wish to use the another version of python 3 configure the Python paths in :ref:`customPython`

   .. Warning:: If you get an error message in ``cmake`` saying it can’t find the compiler tools, open a Terminal window and type::

        $ xcode-select -p

      This should return::

        /Applications/Xcode.app/Contents/Developer

      If instead you get a different director such as ``/Library/Developer/CommandLineTools``, then correct this compiler directory path using::

        sudo xcode-select --reset

      Now clear the Cmake cache and try running the configure and build process again.

#. Register the completed ``dist3`` build as an editable Basilisk installation and install the optional example
   dependencies::

       (.venv) $ python3 -m pip install --no-build-isolation -e ".[examples]"

   Use ``-e .`` instead of ``-e ".[examples]"`` for an installation without the example-only dependencies. This
   command is required only once after creating the virtual environment. Do not repeat it after subsequent
   ``python3 conanfile.py``, clean, or incremental native builds.

#. To test your setup you can run one of the :ref:`examples`:

   -  For example, in the terminal window, make ``basilisk/examples/`` the
      current directory.
   -  Run one of the tutorial scenarios, such as::

       (.venv) $ python3 scenarioBasicOrbit.py


Building with IDE
-----------------
Conan file will build the project by default.  However, this can take longer to compile than building the
Basilisk project in Xcode directly.  Further, if you are developing for Basilisk you often just want to configure
the Basilisk Xcode project file and not build right away. To change the default behavior disable the automatic build
using:

#. Create a fresh Xcode project by setting the ``buildProject`` argument to ``False``::

    (.venv) $ python3 conanfile.py --clean --buildProject False

   The ``--clean`` option removes the existing ``dist3`` build before selecting Xcode. It is required when a prior
   command-line build used Ninja or Unix Makefiles because CMake cannot change the generator of an existing build
   directory.

#. Open the Xcode project file inside ``dist3``.  This is ``basilisk.xcodeproj`` on macOS.

   -  The source code should appear and be ready for use

      .. image:: /_images/static/256564102-xcode.png
         :align: center
         :scale: 40%
   -  Ensure that the target scheme is set to ``ALL_BUILD`` as shown in figure above
   -  Within Xcode now go under `Product/Build For/Profiling` to build for Release.

   .. warning::

      The default configuration is Release. In Xcode, build for profiling; otherwise, Xcode can select a configuration
      for which the Conan-installed libraries are unavailable.

FAQs
----

#. Q: Experiencing problems when trying to change the directory in which to clone the url

   -  A: clone it in the default directory, and copy it into the preferred one after it is done cloning.

#. Q : I updated my macOS system to the latest released, and I can no longer run CMake or build with Xcode.

   -  A: Do a clean build as described in :ref:`FAQ`.
