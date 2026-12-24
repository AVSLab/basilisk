# Author:   João Vaz Carneiro
# Creation Date:  Jul. 29, 2021

import sys
from pathlib import Path

import pytest
from Basilisk.utilities import simHelpers

path = Path(__file__).resolve().parent
sys.path.append(str(path.parents[1] / "examples" / "MultiSatBskSim" / "scenariosMultiSat"))
import scenario_StationKeepingMultiSat


@pytest.mark.parametrize("numberSpacecraft, relativeNavigation", [(3, True), (3, False)])
@pytest.mark.scenarioTest
def test_scenarioStationKeepingMultiSat(show_plots, numberSpacecraft, relativeNavigation):
    """Run station keeping with either spacecraft 0 or the barycenter as chief."""
    figures = scenario_StationKeepingMultiSat.run(show_plots, numberSpacecraft, relativeNavigation)
    # Both cases use the same filenames. The documentation shows spacecraft 0 as chief.
    if not relativeNavigation:
        for name, figure in figures.items():
            simHelpers.saveScenarioFigure(name, figure, path)
