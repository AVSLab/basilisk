.. toctree::
   :hidden:


.. _installLinux:

Setup On Linux
==============

Software setup
--------------

In order to run Basilisk, the following software will be necessary. This document outline how to install this support software.

-  Standard `CPython <https://www.python.org/>`__ 3.9 to 3.15. Version 3.9 is deprecated and will be removed March 2027.
-  `GCC <https://gcc.gnu.org/>`__
-  (Optional) Get the `GitKraken <https://www.gitkraken.com>`__
   application to be able to pull and manage a copy of Basilisk
-  To build the documentation locally, install Doxygen and Graphviz and follow
   :ref:`createHtmlDocumentation` for the build options and Python dependencies.

The following python package dependencies are automatically checked and installed in the steps below.

.. literalinclude:: ../../../requirements.txt
   :language: python

.. caution::

    Building Basilisk on Linux using Intel processors is being regularly tested.
    With Basilisk version 2.1.5 we added
    experimental support for Linux on ARM processors.  However, this option is not currently
    tested on a regular manner.

Package Dependencies
--------------------

.. Note:: Depending on your system setup, administrative permissions (sudo or su) may be required to install these dependencies.


Debian/Ubuntu
^^^^^^^^^^^^^
Basilisk development mainly occurs in Debian-based systems. Other distributions of Linux will use other package management commands such as ``yum``, ``dnf``, of ``pgk``. Specific instructions for Red Hat / Fedora systems are given below.

#. On Debian-based systems, install the following developer packages and support libraries::

       # Update current software
       $ apt-get update

       # Get GIT for source code version control
       # apt-get install git

       # Helpful for Debian systems -  all packages need to compile such as gcc and g++ compilers and other utils.
       $ apt-get install build-essential

       # Install Python 3
       $ apt-get install python3

       # Package development process library to facilitate packaging Python packages
       $ apt-get install python3-setuptools

       # ensure that the python developer libraries are installed
       $ apt-get install python3-dev

       # Tkinter
       $ apt-get install python3-tk

       # if you want to build with opNav modules, install the following library
       $ apt-get install libgtk2.0

       # Python PIP
       $ apt-get install python3-pip

       #Check python version installed
       $ python3 --version

       #Python virtual environment with same version as Python. For example, python3.X-venv for python3.X.Y
       $apt-get install python3.x-venv

#. A C/C++ Compiler: This is included by default with most Linux systems (``gcc``), but is necessary to build Basilisk.

#. A Git compatible version control tool like `SourceTree <http://sourcetreeapp.com>`__ should be used to :ref:`pull/clone <pullCloneBSK>` the Basilisk repository.


Fedora
^^^^^^

#. On Fedora, install the following developer packages and support libraries::

    # Update current software
    $ dnf check-update
    $ dnf update

    # Get GIT for source code version control
    # dnf install git

    # All packages need to compile such as gcc and g++ compilers and other utils.
    $ sudo dnf install -y git curl @development-tools dkms perl wget
    $ sudo dnf install -y gcc make mysql-devel openssl-devel
    $ sudo dnf install -y zlib-devel bzip2-devel readline-devel \
      sqlite-devel llvm ncurses-devel ncurses-libs xz \
      tk-devel libffi-devel xz-devel python3-pyOpenSSL

    # Install Python 3.
    # On Fedora, you may have to install an older version since Basilisk maintainers test on Ubuntu and  Fedora adopts new versions earlier than Ubuntu.
    # Replace .xx below with the specific subversion.
    $ dnf install python3.xx

    # Package development process library to facilitate packaging Python packages
    $ dnf install python3-setuptools

    # ensure that the python developer libraries are installed
    $ dnf install python3.xx-devel

    # Tkinter
    $ dnf install python3.xx-tkinter

    # if you want to build with opNav modules, install the following library
    $ dnf install gtk2-devel

    # Python PIP
    $ dnf install python3-pip

    #Check python version installed
    $ python3.xx --version

#. A C/C++ Compiler: This is included by default with most Linux systems (``gcc``), but is necessary to build Basilisk.

#. A Git compatible version control tool like `SourceTree <http://sourcetreeapp.com>`__ should be used to :ref:`pull/clone <pullCloneBSK>` the Basilisk repository.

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

Python Environment
------------------

#. Using a Python Virtual Environment

   .. attention:: We strongly recommend using a python virtual environment while installing basilisk or running basilisk modules.
      For more info, `read this <https://packaging.python.org/guides/installing-using-pip-and-virtual-environments/>`__.
      The virtual environment has the benefit that you won't have conflicts with other versions of Python or
      python packages that your computer has installed.  It lets you install packages specific to this environment
      and they won't interfere with other python projects you may have.
      However, you must turn this environment on and off each time you want to use it.

   The following steps show how to create, active ad de-activate a virtual environment.  The remaining installation
   steps work regardless if done within a virtual environment or not.

   - In a Terminal window change your current directory to be the Basilisk folder,
     then create a virtual environment using::

        $ python3 -m venv .venv

     Or for a specific Python version::

         $ python3.xx -m venv .venv

     where .xx is the subversion (such as .12 in Python3.12).

     This creates a hidden folder inside the Basilisk folder which will store all the python packages and
     environment information.

   - Activate virtual environment when needing configure, build or run Basilisk::

        $ source .venv/bin/activate

     The above step will add (.venv) before the prompt.

   - Deactivate the virtual environment to return to the normal operating system environment::

        (.venv) $ deactivate

#. Install the Python runtime and build requirements::

       (.venv) $ python3 -m pip install -r requirements.txt -r requirements_dev.txt

   The ``conan`` repositories information is automatically setup by ``conanfile.py``.

#. Note, if are you not using a virtual environment and you choose to install python packages
   local in your user directory ``.local`` folder, be sure to add
   ``~/.local/bin`` to your ``PATH`` variable.


Build Process via Terminal
--------------------------

#. The ``conanfile.py`` will setup, configure and run the Basilisk build.  For a basic installation,
   from the root Basilisk folder use::

        (.venv) $ python3 conanfile.py

   To include native Rust modules, use the Rust-enabled configuration instead::

        (.venv) $ python3 conanfile.py --rustModules True

   See :ref:`rustModules` for details about creating and testing Rust modules.

   For other configure and build options, see :ref:`configureBuild`.

#. Register the completed ``dist3`` build as an editable Basilisk installation and install the optional example
   dependencies::

       (.venv) $ python3 -m pip install --no-build-isolation -e ".[examples]"

   Use ``-e .`` instead of ``-e ".[examples]"`` for an installation without the example-only dependencies. This
   command is required only once after creating the virtual environment. Do not repeat it after subsequent
   ``python3 conanfile.py``, clean, or incremental native builds.

#. To test your setup you can run one of the :ref:`examples`:

   -  For example, in the terminal window, switch ``/basilisk/examples/`` to the
      current directory.
   -  Run one of the example scripts, such as::

       (.venv) $ python3 scenarioBasicOrbit.py


Building the Project Separately
-------------------------------
If you are developing new modules you often just want to configure the Basilisk project file without compiling.

#. Run this command to only configure and not build the Basilisk project::

      python conanfile.py --buildProject False

   This will disable the build workflow so that you can build the project separately.

#. Build the configured project with CMake's generator-independent command. For example, to use five parallel
   jobs::

       (.venv) $ cmake --build dist3 --parallel 5

   This command works with either Ninja or Unix Makefiles.
