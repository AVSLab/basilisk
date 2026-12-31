# ISC License
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

"""Exercise the SVG renderer using live message subscriptions."""

from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

import pytest

from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import mrpFeedback, rwMotorTorque
from Basilisk.moduleTemplates import cModuleTemplate, cppModuleTemplate
from Basilisk.utilities import SimulationBaseClass, macros


def _simulation(*models):
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(0.5)))  # [ns]
    for model in models:
        sim.AddModelToTask("task", model)
    return sim


def _elements(root, name):
    return [node for node in root.iter() if name in node.get("class", "").split()]


@pytest.mark.parametrize("layout", ["auto", "horizontal", "vertical"])
def test_svg_file(tmp_path, layout, monkeypatch):
    """Draw the tutorial without Graphviz, preserving labels and opening only on request."""
    model = cppModuleTemplate.CppModuleTemplate()
    model.ModelTag = "A & B <test>"
    source = messaging.CModuleTemplateMsg().write(messaging.CModuleTemplateMsgPayload())
    model.dataInMsg.subscribeTo(source)
    sim = _simulation(model, model.dataOutMsg.recorder())
    monkeypatch.setenv("PATH", "")
    path = tmp_path / "space here" / "diagram"
    with patch("webbrowser.open") as viewer:
        result = sim.ShowMessageConnectionFigure(
            renderer="svg", fileName=path, svgLayout=layout, show_plots=True,
            extraMessages={"config & input": source},
        )
        viewer.assert_called_once_with(Path(result).as_uri())
    assert Path(result) == path.with_suffix(".svg")
    assert not path.with_suffix(".dot").exists()
    root = ET.parse(result).getroot()
    assert root.get("viewBox")
    assert len(_elements(root, "card")) == 3
    assert len(_elements(root, "wire")) >= 2
    assert len(_elements(root, "edge")) == 2
    assert len(_elements(root, "recorder")) == 1
    assert len(_elements(root, "external")) >= 1
    assert _elements(root, "name")[0].text == model.ModelTag
    card, = [node for node in _elements(root, "card") if node.get("data-module")]
    assert card.get("data-module") == "Basilisk.moduleTemplates.cppModuleTemplate"
    assert card.get("data-name") == model.ModelTag
    assert card.get("data-task") == "process  ›  task    0.5 s"
    assert len(_elements(card, "header")) == 1
    assert card.get("data-order") == "01"
    assert _elements(root, "m01") == [e for e in root.iter() if e.get("data-signal")]
    assert {p.get("data-direction") for p in _elements(card, "port")} == {"input", "output"}
    assert all(p.get("data-payload") == "CModuleTemplateMsgPayload" for p in _elements(card, "port"))
    assert "C++" in [node.text for node in _elements(root, "order")]
    assert "config & input" in list(root.itertext())
    assert not root.findall(".//{*}script")
    assert all(node.get("tabindex") == "0" for node in _elements(root, "port"))


def test_inherited_module_language(tmp_path):
    """Use the implementation inherited by each module and leave the base model unclassified."""
    class PythonModel(sysModel.SysModel):
        def UpdateState(self, CurrentSimNanos):
            pass

    class DerivedPython(PythonModel):
        pass

    class DerivedNative(cppModuleTemplate.CppModuleTemplate):
        pass

    class OverrideNative(DerivedNative):
        def UpdateState(self, CurrentSimNanos):
            pass

    class Empty(sysModel.SysModel):
        pass

    sim = _simulation(PythonModel(), DerivedPython(), DerivedNative(), OverrideNative(), Empty())
    models = sim.GetMessageConnectionGraph()["modules"]
    assert [model["moduleType"] for model in models] == ["Python", "Python", "C++", "Python", None]
    assert models[1]["inheritedFrom"] == {"className": "PythonModel", "modulePath": __name__}
    assert models[2]["className"] == "DerivedNative"
    assert models[2]["modulePath"] == __name__
    assert models[2]["inheritedFrom"] == {
        "className": "CppModuleTemplate", "modulePath": "Basilisk.moduleTemplates.cppModuleTemplate",
    }
    assert all("inheritedFrom" not in models[index] for index in (0, 3, 4))
    path = sim.ShowMessageConnectionFigure(renderer="svg", fileName=tmp_path / "languages")
    cards = _elements(ET.parse(path).getroot(), "card")
    assert [card.find(".//{*}path").get("class") for card in cards] == [
        "python", "python", "cpp", "python", "unknown",
    ]
    assert [item.text for item in _elements(cards[1], "order")] == ["02", "Python"]


def test_svg_xml_characters(tmp_path):
    """Keep valid Unicode and whitespace in labels and tooltips while replacing invalid XML."""
    model = cppModuleTemplate.CppModuleTemplate()
    model.ModelTag = "A\x0bB & <C>"
    source = messaging.CModuleTemplateMsg().write(messaging.CModuleTemplateMsgPayload())
    model.dataInMsg.subscribeTo(source)
    alias = "τ\t🚀\x00\ud800\ufffe\uffff"
    path = _simulation(model).ShowMessageConnectionFigure(
        renderer="svg", fileName=tmp_path / "unicode", extraMessages={alias: source},
    )
    root = ET.parse(path).getroot()
    assert _elements(root, "name")[0].text == "A\ufffdB & <C>"
    assert "τ\t🚀" + "\ufffd" * 4 in list(root.itertext())
    tooltip = _elements(root, "stand")[0].find("{*}title").text
    assert "A\ufffdB & <C>" in tooltip and "\n" in tooltip
    assert model.ModelTag == "A\x0bB & <C>"


def test_svg_return_and_fanout(tmp_path):
    """Keep identically tagged modules distinct and trace all consumers of a shared output."""
    first = cModuleTemplate.cModuleTemplate()
    second, third = [cppModuleTemplate.CppModuleTemplate() for _ in range(2)]
    for model in (first, second, third):
        model.ModelTag = "same"
    second.dataInMsg.subscribeTo(first.dataOutMsg)
    third.dataInMsg.subscribeTo(first.dataOutMsg)
    first.dataInMsg.subscribeTo(second.dataOutMsg)
    sim = _simulation(first, second, third)
    path = sim.ShowMessageConnectionFigure(renderer="svg", fileName=tmp_path / "loop.svg")
    root = ET.parse(path).getroot()
    assert len(_elements(root, "name")) == 3
    assert len(_elements(root, "c")) == 1
    assert len(_elements(root, "cpp")) == 2
    assert len(_elements(root, "edge")) == 3
    assert any("return" in node.get("class") for node in _elements(root, "arrow"))
    signals = [node.get("data-signal") for node in _elements(root, "edge")]
    assert sorted(signals.count(key) for key in set(signals)) == [1, 2]
    # The third card subscribes to the same output as the second, but has
    # neither the second card's input branch nor its return path.
    cards = _elements(root, "card")
    direct = _elements(root, "m03")
    assert len([node for node in direct if "edge" in node.get("class").split()]) == 1
    assert [node for node in direct if node.get("data-name")] == [
        cards[0].find("{*}g[@data-name='dataOutMsg']"),
        cards[2].find("{*}g[@data-name='dataInMsg']"),
    ]
    tooltip = cards[0].find("{*}g[@data-name='dataOutMsg']/{*}title").text
    assert tooltip.startswith("01 same · dataOutMsg")
    assert "→ 02 same.dataInMsg" in tooltip
    assert "→ 03 same.dataInMsg" in tooltip
    assert len({node.get("data-signal") for node in direct}) == 1
    assert len(_elements(root, direct[0].get("data-signal"))) == 5
    assert '[data-order="03"]>.header:hover) .m03' in root.find("{*}style").text


def test_gateway_author_status(tmp_path):
    """An author can feed a gateway without a directly visible subscriber."""
    controller = mrpFeedback.mrpFeedback()
    wheels = rwMotorTorque.rwMotorTorque()
    gateway = messaging.CmdTorqueBodyMsg_C()
    messaging.CmdTorqueBodyMsg_C_addAuthor(controller.cmdTorqueOutMsg, gateway)
    wheels.vehControlInMsg.subscribeTo(gateway)
    path = _simulation(controller, wheels).ShowMessageConnectionFigure(
        renderer="svg", fileName=tmp_path / "gateway", extraMessages={"gateway": gateway},
    )
    root = ET.parse(path).getroot()
    author = root.find(".//{*}g[@data-name='cmdTorqueOutMsg']")
    assert author.get("data-status") == "No direct subscriber shown"
    assert author.get("data-status") in author.find("{*}title").text
    reader = root.find(".//{*}g[@data-name='vehControlInMsg']")
    assert reader.get("data-signal") and reader.get("data-status") is None


def test_shared_publisher(tmp_path):
    """Trace every occurrence of one source, its alias, subscribers and input recorder."""
    source, first, second = [cppModuleTemplate.CppModuleTemplate() for _ in range(3)]
    first.dataInMsg.subscribeTo(source.dataOutMsg)
    second.dataInMsg.subscribeTo(source.dataOutMsg)
    sim = _simulation(first.dataInMsg.recorder(), source, first, second)
    process = sim.CreateNewProcess("otherProcess")
    process.addTask(sim.CreateNewTask("otherTask", macros.sec2nano(1.0)))  # [ns]
    sim.AddModelToTask("otherTask", source)
    path = sim.ShowMessageConnectionFigure(
        renderer="svg", fileName=tmp_path / "shared", svgRecorders="expanded",
        extraMessages={"alias": source.dataOutMsg}, includeUnlinked=False,
    )
    root = ET.parse(path).getroot()
    edges = _elements(root, "edge")
    ports = [p for p in _elements(root, "port") if p.get("tabindex") == "0"]
    assert len(edges) == 7  # Three sources per subscriber and one input recorder.
    assert len(ports) == 6
    assert len({node.get("data-signal") for node in edges + ports}) == 1


@pytest.mark.parametrize("mode", ["auto", "compact", "expanded"])
@pytest.mark.parametrize("show_unused", [True, False])
def test_recorded_input_after_unsubscribe(tmp_path, mode, show_unused):
    """Keep a recorder visible when its recorded input loses its subscription."""
    source, reader = [cppModuleTemplate.CppModuleTemplate() for _ in range(2)]
    reader.dataInMsg.subscribeTo(source.dataOutMsg)
    sim = _simulation(source, reader, reader.dataInMsg.recorder())
    reader.dataInMsg.unsubscribe()
    graph = sim.GetMessageConnectionGraph(includeUnlinked=show_unused)
    path = sim.ShowMessageConnectionFigure(
        renderer="svg", fileName=tmp_path / mode, svgRecorders=mode, includeUnlinked=show_unused,
    )
    root = ET.parse(path).getroot()
    if show_unused:
        assert len(graph["edges"]) == 1
        recorded_input = _elements(_elements(root, "card")[1], "port")[0]
        assert "unused" in recorded_input.get("class").split()
        assert recorded_input.get("data-status") == "Unlinked input"
        assert "Unlinked input" in recorded_input.find("{*}title").text
        if mode == "compact":
            assert _elements(recorded_input, "ring")
        else:
            assert len(_elements(root, "edge")) == 1
    else:
        assert not graph["edges"]
        assert [p["name"] for p in graph["unresolvedInputs"]] == ["recordedMsg"]
        assert len(_elements(root, "recorder")) == 1
        assert len(_elements(root, "missing")) == 1
        assert not _elements(root, "edge")


@pytest.mark.parametrize("mode", ["auto", "compact", "expanded"])
def test_svg_recorders(tmp_path, mode):
    """Record a reader and a publisher and check both the marks and the expanded paths."""
    first = cppModuleTemplate.CppModuleTemplate()
    second = cppModuleTemplate.CppModuleTemplate()
    second.dataInMsg.subscribeTo(first.dataOutMsg)
    sim = _simulation(first, second, first.dataOutMsg.recorder(), second.dataInMsg.recorder())
    path = sim.ShowMessageConnectionFigure(renderer="svg", fileName=tmp_path / mode, svgRecorders=mode)
    root = ET.parse(path).getroot()
    expanded = mode == "expanded"
    assert len(_elements(root, "edge")) == (3 if expanded else 1)
    assert len(_elements(root, "recorder")) == (2 if expanded else 0)
    if not expanded:
        marked = [node for node in _elements(root, "port") if _elements(node, "ring")]
        assert [port.find("{*}text").text for port in marked] == ["dataOutMsg", "dataInMsg"]
        assert all("Rec:" in port.find("{*}desc").get("data-name") for port in marked)
        assert all(port.get("data-status") is None for port in marked)
    path = sim.ShowMessageConnectionFigure(renderer="svg", fileName=tmp_path / mode, includeRecorders=False)
    assert not _elements(ET.parse(path).getroot(), "ring")


def test_svg_missing_sources(tmp_path):
    """Differentiate a missing message source from an unsubscribed input."""
    first = cppModuleTemplate.CppModuleTemplate()
    second = cppModuleTemplate.CppModuleTemplate()
    source = messaging.CModuleTemplateMsg().write(messaging.CModuleTemplateMsgPayload())
    first.dataInMsg.subscribeTo(source)
    sim = _simulation(first, second)
    for show_unused in (True, False):
        result = sim.ShowMessageConnectionFigure(
            renderer="svg", fileName=tmp_path / "missing", includeUnlinked=show_unused
        )
        root = ET.parse(result).getroot()
        assert len(_elements(root, "missing")) == 1
        assert len(_elements(root, "port")) == (4 if show_unused else 3)


def test_svg_options(tmp_path, monkeypatch):
    """Use a temporary path for an empty simulation and reject invalid SVG settings."""
    sim = _simulation()
    monkeypatch.setattr("tempfile.tempdir", str(tmp_path))
    result = sim.ShowMessageConnectionFigure(renderer="svg")
    assert Path(result).parent.parent == tmp_path
    assert "No modules or messages" in list(ET.parse(result).getroot().itertext())
    for opts in ({"svgLayout": "other"}, {"svgRecorders": "other"}, {"fileName": tmp_path / "file.pdf"}):
        with pytest.raises(ValueError):
            sim.ShowMessageConnectionFigure(renderer="svg", **opts)
