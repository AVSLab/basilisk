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

"""Exercise message connection graphs using live message subscriptions."""

import pytest

from Basilisk.architecture import messaging, sysModel
from Basilisk.moduleTemplates import cppModuleTemplate
from Basilisk.utilities import SimulationBaseClass, macros


def _simulation(*models):
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(0.5)))  # [ns]
    for model in models:
        sim.AddModelToTask("task", model)
    return sim


def test_inherited_module_language():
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


@pytest.mark.parametrize("show_unused", [True, False])
def test_recorded_input_after_unsubscribe(show_unused):
    """Keep a recorder visible when its recorded input loses its subscription."""
    source, reader = [cppModuleTemplate.CppModuleTemplate() for _ in range(2)]
    reader.dataInMsg.subscribeTo(source.dataOutMsg)
    sim = _simulation(source, reader, reader.dataInMsg.recorder())
    reader.dataInMsg.unsubscribe()
    graph = sim.GetMessageConnectionGraph(includeUnlinked=show_unused)
    if show_unused:
        assert len(graph["edges"]) == 1
    else:
        assert not graph["edges"]
        assert [p["name"] for p in graph["unresolvedInputs"]] == ["recordedMsg"]
