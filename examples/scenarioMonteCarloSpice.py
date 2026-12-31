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
This example queries SPICE from Python in each Monte Carlo worker. Run it from
the ``examples`` directory with ``python3 scenarioMonteCarloSpice.py``.

Each of the 12 runs prints Hubble's heliocentric position [km] and velocity
[km/s]. The simulation calls ``planetPositionVelocity()`` in the worker that
uses the result. The helper loads the kernels for that query and releases
them afterwards. The Python SPICE pool is separate from the simulation's
``SpiceInterface`` pool.

The Hubble SPK also contains older planetary data. Listing the standard
planetary ephemeris last gives it priority for the Earth and Sun states.
"""

import os
import shutil

import numpy as np

from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, planetStates
from Basilisk.utilities.MonteCarlo.Controller import Controller
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile
from Basilisk.utilities.supportDataTools.spiceKernels import DEFAULT_KERNELS


class MyController(Controller):
    """Leave SPICE initialization to each worker's simulation."""


class MySimulation(SimulationBaseClass.SimBaseClass):
    def __init__(self):
        SimulationBaseClass.SimBaseClass.__init__(self)
        # Create simulation variable names
        simTaskName = "simTask"
        simProcessName = "simProcess"

        self.dynProcess = self.CreateNewProcess(simProcessName)

        self.dynProcess.addTask(self.CreateNewTask(simTaskName, macros.sec2nano(10.0)))

        self.scObject = spacecraft.Spacecraft()
        self.AddModelToTask(simTaskName, self.scObject, 1)
        self.scObject.hub.r_CN_NInit = [7000000.0, 0.0, 0.0]  # m   - r_CN_N
        self.scObject.hub.v_CN_NInit = [0.0, 7500.0, 0.0]  # m/s - v_CN_N

        self.scSpiceName = "HUBBLE SPACE TELESCOPE"
        self.accessSpiceKernel()

    def accessSpiceKernel(self):
        """Print Hubble's J2000 state relative to the Sun."""
        position, velocity = planetStates.planetPositionVelocity(
            self.scSpiceName,
            "2012 APR 29 15:18:14.907 (UTC)",
            observer="Sun",
            spiceKernelFileNames=[DataFile.EphemerisData.hst_edited, *DEFAULT_KERNELS],
        )
        print(np.concatenate((position, velocity)) * 1e-3)  # [km, km/s]


def run():
    """
    This is the main function that is called in this script.  It illustrates possible ways
    to include the Python Spice library in a simulation that uses Monte Carlo runs.
    """

    # First, the `Controller` class is used in order to define the simulation
    monteCarlo = MyController()
    monteCarlo.setSimulationFunction(MySimulation)
    monteCarlo.setExecutionFunction(executeScenario)
    monteCarlo.setExecutionCount(12)
    monteCarlo.setShouldDisperseSeeds(True)
    monteCarlo.setThreadCount(6)
    monteCarlo.setVerbose(False)

    dirName = "montecarlo_test" + str(os.getpid())
    monteCarlo.setArchiveDir(dirName)

    failures = monteCarlo.executeSimulations()
    shutil.rmtree(dirName)
    if failures:
        raise RuntimeError(f"Monte Carlo runs failed for indices {failures}")


def executeScenario(sim):
    sim.ConfigureStopTime(macros.sec2nano(100.0))
    sim.InitializeSimulation()

    sim.ExecuteSimulation()


if __name__ == "__main__":
    run()
