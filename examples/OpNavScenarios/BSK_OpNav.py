#
#  ISC License
#
#  Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#
r"""
Overview
--------

The goal of the OpNav Scenarios is to simulate Optical Navigation methods and performance in Basilisk.
All of the scenarios provided in ``basilisk/examples/OpNavScenarios`` put a spacecraft on orbit about Mars. By extracting
limbs are circles from the images, the spacecraft can point to the planet, and estimate it's position.

.. image:: /_images/static/OpNavScenario.png
   :align: center

This Basilisk Simulation, which inherits ``SimulationBaseClass``, provides the backbone for all the OpNav simulations
provided in ``basilisk/examples/OpNavScenarios``.
These simulations spawn the Basilisk :ref:`Vizard <Vizard>` visualization in order to provide images for processing.
These images are
handled by the vizInterface module found in ``src/simulation/vizInterface``. A figure illustrating the architecture
is found here:

.. image:: /_images/static/OpNavInterfaceOverview.png
   :scale: 50%
   :align: center

More details on the software interaction can be found in Chapter 2 of `Thibaud Teil's PhD thesis <http://hanspeterschaub.info/Papers/grads/ThibaudTeil.pdf>`_.
Sequentially, Basilisk modules then receive the images in order to process and navigate using them. This is illustrated
in more detail:

.. image:: /_images/static/OpNav_Details.png
   :scale: 50%
   :align: center


Running OpNav Simulations
-------------------------
.. important::
    Make sure Basilisk is built to include the OpNav modules by using ``--opNav True`` when running ``conanfile.py``.
    This is not turned on by default as it will install the large OpenCL library.

In order to call Vizard from python simulations, the path to the downloaded Vizard app must be properly set.
If needed, adjust the following line illustrated below to reflect the path to the Vizard binary::

    # TODO : Modify the path to the viz here
    appPath = '/Applications/Vizard.app/Contents/MacOS/Vizard' #If on Mac

The launcher reports an operating system error if the executable is missing.
Basilisk initializes the simulation before launching Vizard. The startup limit
covers the handshake and the first acknowledged scene. Subsequent headless
requests have individual time limits. See :ref:`vizInterface` for configuration.
Each scenario closes its connection and waits for its own viewer to exit,
including when the simulation raises an exception.

The scripts are tested if all modules are installed, but can be run at full length by calling::

    python3 scenario_OpNavAttOD.py

Recording and Live Preview
--------------------------
The nine OpNav scenarios render camera images without opening a window by
default. Set ``liveStream=True`` to open Vizard in DirectComm mode. The
``showPlots`` argument controls the Python plots separately.

Set ``saveFile=True`` to record the simulation in either mode. For example,
from the ``scenariosOpNav`` directory::

    import scenario_OpNavPoint

    duration = 10  # [min]
    scenario_OpNavPoint.run(False, duration, saveFile=True, liveStream=True)

The scenarios share ``modelsOpNav/_VizFiles/BSK_OpNavDynamics_UnityViz.bin``
under ``OpNavScenarios``. Each successful recording at this path replaces the
previous one. To choose a different destination, pass a path such as
``saveFile="orbit.bin"``. Omitting ``saveFile`` leaves recording off.
The recording uses the same start epoch as the SPICE simulation.


OpNav Dynamics, Flight Software, and Plotting
---------------------------------------------

The simulations use three other main python scripts.

:ref:`BSK_OpNavDynamics` is similar to the BSKSim versions seen previously. The main additions are
the instantiation of :ref:`vizInterface`, and the camera module.

:ref:`BSK_OpNavFsw` contains the FSW algorithms used in the scenarios. Examples are the Orbit Determination
filters, the pointing guidance module, the CNN module, and more. This file also contains the ``modeRequest``
definitions which enable all the tasks necessary to perform a specific action.

:ref:`OpNav_Plotting` contains the plotting routines. None of the files are saved, but are shown when
the scenario is run with python. Saving is left to the user's discretion.

"""


# Get current file path
import inspect
import os
import subprocess
import sys

# Import architectural modules
from Basilisk.utilities import SimulationBaseClass, macros

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))

# Import Dynamics and FSW models
sys.path.append(path + '/modelsOpNav')

# TODO : Modify the path to the viz here
appPath = '/Applications/Vizard.app/Contents/MacOS/Vizard' #If on Mac
# appPath = './../../Applications/Vizard.app' #If on Linux


class BSKSim(SimulationBaseClass.SimBaseClass):
    """
    BSK Simulation base class for opNav scenarios
    """
    def __init__(self, fswRate=0.1, dynRate=0.1, *, saveFile=None, liveStream=False):  # [s]
        self.dynRate = dynRate
        self.fswRate = fswRate
        # Create a sim module as an empty container
        SimulationBaseClass.SimBaseClass.__init__(self)
        self.SetProgressBar(True)

        self.vizPath = appPath
        self.vizSaveFile = saveFile
        self.vizMode = "-directComm" if liveStream else "-noDisplay"
        self._dynModels = None
        self._fswModels = None
        self._dynamicsSetupAttempted = False
        self._fswSetupAttempted = False
        self.DynamicsProcessName = None
        self.dynProc = None
        self.FSWProcessName = None
        self.fswProc = None

        self.dynamics_added = False
        self.fsw_added = False

    @property
    def DynModels(self):
        """Return the configured dynamics model.

        :raises RuntimeError: If a dynamics model has not been added.
        """
        if self._dynModels is None:
            raise RuntimeError("A dynamics model has not been added yet")
        return self._dynModels

    def get_DynModel(self):
        """Return the configured dynamics model.

        :raises RuntimeError: If a dynamics model has not been added.
        """
        return self.DynModels

    def set_DynModel(self, dynModel):
        """Construct and store the dynamics model.

        :param dynModel: Module containing the ``BSKDynamicModels`` class.
        :raises RuntimeError: If dynamics setup has already been attempted.
        """
        if self._dynamicsSetupAttempted:
            if self._dynModels is None:
                raise RuntimeError("A previous dynamics model setup attempt failed")
            raise RuntimeError("A dynamics model has already been added")
        self._dynamicsSetupAttempted = True
        self.DynamicsProcessName = 'DynamicsProcess'  # Create simulation process name
        self.dynProc = self.CreateNewProcess(self.DynamicsProcessName, 100)  # Create process
        dynModels = dynModel.BSKDynamicModels(self, self.dynRate)  # Create dynamics class
        self._dynModels = dynModels
        self.dynamics_added = True

    @property
    def FSWModels(self):
        """Return the configured flight software model.

        :raises RuntimeError: If a flight software model has not been added.
        """
        if self._fswModels is None:
            raise RuntimeError("A flight software model has not been added yet")
        return self._fswModels

    def get_FswModel(self):
        """Return the configured flight software model.

        :raises RuntimeError: If a flight software model has not been added.
        """
        return self.FSWModels

    def set_FswModel(self, fswModel):
        """Construct and store the flight software model.

        :param fswModel: Module containing the ``BSKFswModels`` class.
        :raises RuntimeError: If dynamics has not been added or FSW setup has already been attempted.
        """
        if self._fswSetupAttempted:
            if self._fswModels is None:
                raise RuntimeError("A previous flight software model setup attempt failed")
            raise RuntimeError("A flight software model has already been added")
        if self._dynModels is None:
            raise RuntimeError("A dynamics model must be added before the flight software model")
        self._fswSetupAttempted = True
        self.FSWProcessName = "FSWProcess"  # Create simulation process name
        self.fswProc = self.CreateNewProcess(self.FSWProcessName, 10)  # Create process
        fswModels = fswModel.BSKFswModels(self, self.fswRate)  # Create FSW class
        self._fswModels = fswModels
        self.fsw_added = True


class BSKScenario(object):
    def __init__(self, masterSim, showPlots):
        self.name = "scenario"
        self.masterSim = masterSim
        self.vizard = None

        self.showPlots = showPlots

    def configure_initial_conditions(self):
        """
            Developer must override this method in their BSK_Scenario derived subclass.
        """
        pass

    def log_outputs(self):
        """
            Developer must override this method in their BSK_Scenario derived subclass.
        """
        pass

    def pull_outputs(self):
        """
            Developer must override this method in their BSK_Scenario derived subclass.
        """
        pass

    def run_vizard(self, mode):
        """Launch the configured viewer and retain its process handle.

        :param mode: Vizard command-line mode.
        :raises OSError: If the operating system cannot start Vizard.
        """
        command = [self.masterSim.vizPath]
        if mode == "-noDisplay":
            command.append("-batchmode")
        command.extend(["--args", mode, "tcp://localhost:5556"])
        self.vizard = subprocess.Popen(command, stdout=subprocess.DEVNULL)

    def _check_vizard(self):
        status = self.vizard.poll()
        if status is not None:
            raise RuntimeError(f"Vizard exited unexpectedly with status {status}.")

    def _close_vizard(self):
        viewer, self.vizard = self.vizard, None
        try:
            self.masterSim.DynModels.vizInterface.closeConnection()
        finally:
            if viewer is not None:
                if viewer.poll() is None:
                    viewer.kill()
                viewer.wait(timeout=5)  # [s]

    def run_simulation(self, phases, mode=None):
        """Run the flight software phases in one Vizard session.

        :param phases: Pairs of flight software mode and absolute stop time [min].
        :param mode: Override the simulation's preview setting with ``-noDisplay`` or ``-directComm``.
        :return: Scenario figures when plotting is enabled, otherwise an empty dictionary.
        """
        sim = self.masterSim
        viz = sim.DynModels.vizInterface
        if mode is None:
            mode = sim.vizMode
        viz.noDisplay = mode == "-noDisplay"
        viz.liveStream = mode == "-directComm"
        viz.deferConnection = True
        try:
            # Finish initialization before the viewer starts its first-frame timer.
            sim.modeRequest = phases[0][0]
            sim.InitializeSimulation()
            self.run_vizard(mode)
            poll_ms = 100  # [ms] Poll the pending PING without resending it.
            while not viz.waitForConnection(poll_ms):
                self._check_vizard()
            self._check_vizard()

            for flight_mode, stop_minutes in phases:
                sim.modeRequest = flight_mode
                sim.ConfigureStopTime(macros.min2nano(stop_minutes))
                sim.ExecuteSimulation()
                self._check_vizard()
        except BaseException as error:
            # A dead viewer can explain a native timeout. Keep the original exception and traceback.
            if self.vizard is not None and self.vizard.poll() is not None:
                if hasattr(error, "add_note"):
                    error.add_note(f"Vizard exited with status {self.vizard.returncode}.")
            try:
                self._close_vizard()
            except Exception as cleanup_error:
                if hasattr(error, "add_note"):
                    error.add_note(f"Vizard cleanup failed: {cleanup_error}")
            raise
        return self.end_scenario()

    def end_scenario(self):
        """Close the session before plotting and return the requested figures."""
        self._close_vizard()
        return self.pull_outputs(self.showPlots) if self.showPlots else {}
