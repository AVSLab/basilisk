from unittest.mock import MagicMock, patch
import shutil

import matplotlib
import numpy as np
import pytest

matplotlib.use("Agg", force=True)

import matplotlib.pyplot as plt

from Basilisk import hasBuildFeature
from Basilisk.architecture import messaging
from Basilisk.moduleTemplates import cModuleTemplate, cppModuleTemplate
from Basilisk.simulation import simpleNav
from Basilisk.utilities import SimulationBaseClass, macros
from Basilisk.utilities import simHelpers


@pytest.mark.parametrize("stopTime1", [0.0, 8.0, 10.0, 12.0])
@pytest.mark.parametrize("stopTime2", [0.0, 8.0, 10.0, 12.0, 95.0, 100.0, 105.0])
@pytest.mark.parametrize("StopCondition", ["<=", ">="])
def test_ConfigureStopTime(stopTime1, stopTime2, StopCondition):
    sim_rate = 10.0

    # Skip nonsense tests
    if stopTime1 > stopTime2:
        return

    # Create a simulation
    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("TestProcess")
    simulationTimeStep = macros.sec2nano(sim_rate)
    dynProcess.addTask(scSim.CreateNewTask("TestTask", simulationTimeStep))
    scSim.InitializeSimulation()

    for stopTime in [stopTime1, stopTime2]:
        scSim.ConfigureStopTime(macros.sec2nano(stopTime), StopCondition)
        scSim.ExecuteSimulation()

        if StopCondition == "<=":
            assert scSim.TotalSim.CurrentNanos == macros.sec2nano(
                np.floor(stopTime / sim_rate) * sim_rate
            )
        elif StopCondition == ">=":
            assert scSim.TotalSim.CurrentNanos == macros.sec2nano(
                np.ceil(stopTime / sim_rate) * sim_rate
            )


def test_ProgressBarChunksLongRuns():
    """Check that enabled progress bars force periodic Python-side updates."""
    sim_rate = 10.0  # [s]
    stop_time = 100.0  # [s]

    class FakeProgressBar:
        def __init__(self, max_value, enable=False):
            self.max_value = max_value
            self.last_update = 0

        def update(self, update_value):
            self.last_update = min(update_value, self.max_value)

        def markComplete(self):
            self.last_update = self.max_value

        def close(self):
            pass

    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("TestProcess")
    simulationTimeStep = macros.sec2nano(sim_rate)
    dynProcess.addTask(scSim.CreateNewTask("TestTask", simulationTimeStep))
    scSim.InitializeSimulation()
    scSim.SetProgressBar(True)
    scSim.ConfigureStopTime(macros.sec2nano(stop_time))

    with patch(
        "Basilisk.utilities.SimulationBaseClass.SimulationProgressBar",
        FakeProgressBar,
    ):
        with patch.object(
            scSim.TotalSim,
            "StepUntilStop",
            wraps=scSim.TotalSim.StepUntilStop,
        ) as stepUntilStop:
            scSim.ExecuteSimulation()

    assert stepUntilStop.call_count > 1
    assert scSim.TotalSim.CurrentNanos == macros.sec2nano(stop_time)


def test_SetProgressBarConfig():
    """Check progress-bar configuration remains backward compatible."""
    update_interval = macros.sec2nano(2.0)  # [ns]
    scSim = SimulationBaseClass.SimBaseClass()

    scSim.SetProgressBar(True)
    assert scSim.showProgressBar is True
    assert scSim.progressBarTargetUpdates == 1000
    assert scSim.progressBarUpdateInterval is None

    scSim.SetProgressBar(False)
    assert scSim.showProgressBar is False

    scSim.SetProgressBar(True, targetUpdates=10)
    assert scSim.showProgressBar is True
    assert scSim.progressBarTargetUpdates == 10
    assert scSim.progressBarUpdateInterval is None

    scSim.SetProgressBar(True, updateInterval=update_interval)
    assert scSim.showProgressBar is True
    assert scSim.progressBarUpdateInterval == update_interval

    with pytest.raises(ValueError):
        scSim.SetProgressBar(True, targetUpdates=10, updateInterval=update_interval)
    with pytest.raises(ValueError):
        scSim.SetProgressBar(True, targetUpdates=0)
    with pytest.raises(ValueError):
        scSim.SetProgressBar(True, updateInterval=0)


@pytest.mark.parametrize(
    "creationTime,eventRate,expectedCallsExactRate,expectedCallsInexactRate",
    [
        (0.0, 10.0, 10, 10),
        (10.0, 10.0, 9, 9),
        (0.0, 40.0, 3, 3),
        (10.0, 40.0, 2, 3),
        (0.0, np.pi, 1, 10),
        (0.0, 5.0, 10, 10),
        (0.0, 7.5, 4, 10),
        (0.0, 12.5, 2, 5),
        (0.0, 15.0, 4, 5),
    ],
)
@pytest.mark.parametrize("exactRateMatch", [True, False])
def test_Events(
    creationTime,
    eventRate,
    expectedCallsExactRate,
    expectedCallsInexactRate,
    exactRateMatch,
):
    sim_rate = 10.0
    sim_duration = 100.0

    # Create a simulation
    scSim = SimulationBaseClass.SimBaseClass()
    dynProcess = scSim.CreateNewProcess("TestProcess")
    simulationTimeStep = macros.sec2nano(sim_rate)
    dynProcess.addTask(scSim.CreateNewTask("TestTask", simulationTimeStep))
    scSim.InitializeSimulation()

    conditionFunction = MagicMock(return_value=False)

    # Step to event creation time
    scSim.ConfigureStopTime(macros.sec2nano(creationTime))
    scSim.ExecuteSimulation()

    # Create event and step through the rest of the sim
    scSim.createNewEvent(
        "TestEvent",
        conditionFunction=conditionFunction,
        eventRate=macros.sec2nano(eventRate),
        eventActive=True,
        exactRateMatch=exactRateMatch,
    )
    scSim.ConfigureStopTime(macros.sec2nano(sim_duration))
    scSim.ExecuteSimulation()

    if exactRateMatch:
        assert conditionFunction.call_count == expectedCallsExactRate
    else:
        assert conditionFunction.call_count == expectedCallsInexactRate


def test_GetMessageConnectionGraph_with_extra_messages():
    """Check message graph extraction for module and stand-alone message links."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    cppModule = cppModuleTemplate.CppModuleTemplate()
    cppModule.ModelTag = "cppModule"

    extraMsg = messaging.CModuleTemplateMsg().write(
        messaging.CModuleTemplateMsgPayload()
    )
    cModule.dataInMsg.subscribeTo(extraMsg)
    cppModule.dataInMsg.subscribeTo(cModule.dataOutMsg)

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", cppModule)

    graph = scSim.GetMessageConnectionGraph(extraMessages={"extraMsg": extraMsg})
    edgePairs = {(edge["sourceName"], edge["targetOwner"]) for edge in graph["edges"]}
    targetNames = {edge["targetName"] for edge in graph["edges"]}
    moduleOutputs = {
        (output["moduleTag"], output["name"])
        for output in graph["outputs"]
        if output["ownerType"] == "module"
    }

    assert len(graph["modules"]) == 2
    assert ("extraMsg", "module:0") in edgePairs
    assert ("dataOutMsg", "module:1") in edgePairs
    assert ("cppModule", "dataOutMsg") in moduleOutputs
    assert targetNames == {"dataInMsg"}
    assert graph["unlinkedInputs"] == []
    assert graph["unresolvedInputs"] == []


@pytest.mark.skipif(not hasBuildFeature("vizInterface"), reason="Requires vizInterface")
def test_message_graph_finds_both_vizard_spacecraft():
    """Identify the source of each Vizard spacecraft state reader in its native vector."""
    from Basilisk.simulation import spacecraft
    from Basilisk.utilities import vizSupport

    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(1.0)))  # [ns]
    bodies = [spacecraft.Spacecraft(), spacecraft.Spacecraft()]
    for body, tag in zip(bodies, ("Servicer", "Target")):
        body.ModelTag = tag
        sim.AddModelToTask("task", body)
    viz = vizSupport.enableUnityVisualization(sim, "task", bodies)

    graph = sim.GetMessageConnectionGraph(includeUnlinked=False)
    tags = {module["id"]: module["tag"] for module in graph["modules"]}
    links = {(tags[edge["sourceOwner"]], edge["targetName"]) for edge in graph["edges"]
             if tags[edge["targetOwner"]] == viz.ModelTag and edge["sourceName"] == "scStateOutMsg"}
    assert links == {("Servicer", "scData[0].scStateInMsg"), ("Target", "scData[1].scStateInMsg")}


def test_ShowMessageConnectionFigure_returns_figure():
    """Check that the message graph figure can be generated headlessly."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    cppModule = cppModuleTemplate.CppModuleTemplate()
    cppModule.ModelTag = "cppModule"
    cppModule.dataInMsg.subscribeTo(cModule.dataOutMsg)

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", cppModule)

    fig = scSim.ShowMessageConnectionFigure(show_plots=False)

    assert len(fig.axes) == 1
    assert fig.number not in plt.get_fignums()
    plt.close(fig)


def test_GetMessageConnectionDot_contains_graphviz_edges():
    """Check that the message graph can be exported as Graphviz DOT text."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    cppModule = cppModuleTemplate.CppModuleTemplate()
    cppModule.ModelTag = "cppModule"

    extraMsg = messaging.CModuleTemplateMsg().write(
        messaging.CModuleTemplateMsgPayload()
    )
    cModule.dataInMsg.subscribeTo(extraMsg)
    cppModule.dataInMsg.subscribeTo(cModule.dataOutMsg)

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", cppModule)

    dotText = scSim.GetMessageConnectionDot(
        extraMessages={"extraMsg": extraMsg},
        includeUnlinked=False,
    )

    assert "digraph BSKMessageConnections" in dotText
    assert 'rankdir="TB"' in dotText
    assert "extraMsg" in dotText
    assert 'style="dashed"' in dotText
    assert 'style="solid"' in dotText

    horizontalDotText = scSim.GetMessageConnectionDot(
        extraMessages={"extraMsg": extraMsg},
        includeUnlinked=False,
        graphvizLayout="horizontal",
    )
    assert 'rankdir="LR"' in horizontalDotText


def test_ShowMessageConnectionFigure_graphviz_writes_file(tmp_path):
    """Check that the Graphviz renderer writes an output file."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    cppModule = cppModuleTemplate.CppModuleTemplate()
    cppModule.ModelTag = "cppModule"
    cppModule.dataInMsg.subscribeTo(cModule.dataOutMsg)

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", cppModule)

    graphvizIsAvailable = shutil.which("dot") is not None
    outputPath = tmp_path / (
        "messageConnections.svg" if graphvizIsAvailable else "messageConnections.dot"
    )
    renderedPath = scSim.ShowMessageConnectionFigure(
        renderer="graphviz",
        fileName=str(outputPath),
        graphvizFormat="svg" if graphvizIsAvailable else "dot",
        includeUnlinked=False,
    )

    assert renderedPath == str(outputPath)
    assert outputPath.exists()
    outputText = outputPath.read_text()
    if graphvizIsAvailable:
        assert outputText.lstrip().startswith("<?xml")
    else:
        assert "digraph BSKMessageConnections" in outputText


def test_saveScenarioGraphvizFigure_uses_documentation_image_path(tmp_path):
    """Check that Graphviz scenario figures are saved to the docs image path."""
    docsPath = tmp_path / "docs" / "source"
    docsPath.mkdir(parents=True)
    scenarioPath = tmp_path / "examples"
    scenarioPath.mkdir()
    expectedPath = docsPath / "_images" / "Scenarios" / "messageFlow.svg"
    scSim = MagicMock()
    scSim.ShowMessageConnectionFigure.return_value = str(expectedPath)

    with patch("Basilisk.utilities.simHelpers.shutil.which", return_value="dot"):
        renderedPath = simHelpers.saveScenarioGraphvizFigure(
            "messageFlow",
            scSim,
            str(scenarioPath),
            includeUnlinked=False,
        )

    assert renderedPath == str(expectedPath)
    assert expectedPath.parent.exists()
    scSim.ShowMessageConnectionFigure.assert_called_once_with(
        renderer="graphviz",
        fileName=str(expectedPath),
        show_plots=False,
        graphvizFormat="svg",
        includeUnlinked=False,
    )


def test_saveScenarioGraphvizFigure_returns_none_without_graphviz(tmp_path):
    """Check that optional Graphviz scenario figures do not require Graphviz."""
    docsPath = tmp_path / "docs" / "source"
    docsPath.mkdir(parents=True)
    scenarioPath = tmp_path / "examples"
    scenarioPath.mkdir()
    scSim = MagicMock()

    with patch("Basilisk.utilities.simHelpers.shutil.which", return_value=None):
        renderedPath = simHelpers.saveScenarioGraphvizFigure(
            "messageFlow",
            scSim,
            str(scenarioPath),
            includeUnlinked=False,
        )

    assert renderedPath is None
    scSim.ShowMessageConnectionFigure.assert_not_called()


def test_GetMessageConnectionGraph_with_recorder():
    """Check that recorder modules show their source message connection."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    dataRec = cModule.dataOutMsg.recorder()

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", dataRec)

    graph = scSim.GetMessageConnectionGraph(includeUnlinked=False)
    edgePairs = {(edge["sourceName"], edge["targetName"]) for edge in graph["edges"]}

    assert ("dataOutMsg", "recordedMsg") in edgePairs


def test_GetMessageConnectionGraph_with_recorder_before_sim_creation():
    """Check recorder source tracking before creating the simulation object."""
    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    dataRec = cModule.dataOutMsg.recorder()

    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", dataRec)

    graph = scSim.GetMessageConnectionGraph(includeUnlinked=False)
    edgePairs = {(edge["sourceName"], edge["targetName"]) for edge in graph["edges"]}

    assert ("dataOutMsg", "recordedMsg") in edgePairs


def test_GetMessageConnectionGraph_with_input_message_recorder():
    """Check that input message recorders show their recorded input."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    cppModule = cppModuleTemplate.CppModuleTemplate()
    cppModule.ModelTag = "cppModule"
    cppModule.dataInMsg.subscribeTo(cModule.dataOutMsg)
    dataRec = cppModule.dataInMsg.recorder()

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", cppModule)
    scSim.AddModelToTask("testTask", dataRec)

    graph = scSim.GetMessageConnectionGraph(includeUnlinked=False)
    edgePairs = {
        (edge["sourceName"], edge["sourceOwner"], edge["targetName"], edge["targetOwner"])
        for edge in graph["edges"]
    }

    assert ("dataInMsg", "module:1", "recordedMsg", "module:2") in edgePairs
    assert ("dataOutMsg", "module:0", "recordedMsg", "module:2") not in edgePairs


def test_GetMessageConnectionGraph_can_skip_recorders():
    """Check that recorder modules can be omitted from the message graph."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "cModule"
    dataRec = cModule.dataOutMsg.recorder()

    scSim.AddModelToTask("testTask", cModule)
    scSim.AddModelToTask("testTask", dataRec)

    graph = scSim.GetMessageConnectionGraph(
        includeUnlinked=False,
        includeRecorders=False,
    )
    moduleTags = {module["tag"] for module in graph["modules"]}
    edgePairs = {(edge["sourceName"], edge["targetName"]) for edge in graph["edges"]}

    assert moduleTags == {"cModule"}
    assert ("dataOutMsg", "recordedMsg") not in edgePairs


def test_GetMessageConnectionGraph_handles_duplicate_model_tags():
    """Check that duplicate model tags do not mix message endpoints."""
    scSim = SimulationBaseClass.SimBaseClass()
    testProcess = scSim.CreateNewProcess("testProcess")
    simulationTimeStep = macros.sec2nano(1.0)  # [ns]
    testProcess.addTask(scSim.CreateNewTask("testTask", simulationTimeStep))

    cModule = cModuleTemplate.cModuleTemplate()
    cModule.ModelTag = "duplicateTag"
    sNavObject = simpleNav.SimpleNav()
    sNavObject.ModelTag = "duplicateTag"

    scSim.AddModelToTask("testTask", cModule, 1)
    scSim.AddModelToTask("testTask", sNavObject, 2)

    graph = scSim.GetMessageConnectionGraph(includeUnlinked=False)

    assert graph["modules"][0]["tag"] == "duplicateTag"
    assert {output["name"] for output in graph["modules"][0]["outputs"]} == {
        "attOutMsg",
        "transOutMsg",
    }
    assert graph["modules"][1]["tag"] == "duplicateTag"
    assert {output["name"] for output in graph["modules"][1]["outputs"]} == {
        "dataOutMsg",
    }
