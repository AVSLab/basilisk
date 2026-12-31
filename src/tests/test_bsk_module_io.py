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

"""Check SVG layout and embedding in the Basilisk documentation."""

import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from xml.etree import ElementTree

import pytest


EXTENSIONS = Path(__file__).resolve().parents[2] / "docs/source/_ext"


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
@pytest.mark.parametrize("builder, page_name", [
    ("html", "examples/flow.html"),
    ("dirhtml", "examples/flow/index.html"),
])
def test_interactive_message_flow(tmp_path, builder, page_name):
    """Embed marked diagrams on nested pages while preserving captions and ordinary links."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    output = tmp_path / "output"
    (source / "examples").mkdir(parents=True)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\n"
        "extensions = ['bsk_message_flow']\n", encoding="utf8"
    )
    (source / "index.rst").write_text(
        "Home\n====\n\n.. toctree::\n\n   examples/flow\n", encoding="utf8"
    )
    (source / "examples/flow.rst").write_text(
        "Diagram\n=======\n\n"
        ".. figure:: /messages.svg\n   :class: bsk-message-flow\n   :align: center\n"
        "   :width: 100%\n   :alt: Navigation & control\n\n   Recorded outputs.\n\n"
        ".. image:: /static.svg\n   :width: 100%\n", encoding="utf8"
    )
    svg = ('<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="800" '
           'viewBox="0 0 1200 800"><g tabindex="0"/></svg>')
    for name in ("messages.svg", "static.svg"):
        (source / name).write_text(svg, encoding="utf8")
    subprocess.run([sys.executable, "-m", "sphinx", "-W", "-q", "-b", builder,
                    str(source), str(output)], check=True)

    page = output / page_name
    html = page.read_text(encoding="utf8")
    assert html.count('<object ') == 1
    embedded = ElementTree.fromstring(re.search(r"<object .*?</object>", html, re.S)[0])
    assert embedded.get("type") == "image/svg+xml"
    assert embedded.get("aria-label") == "Navigation & control"
    assert embedded.get("data-natural-width") == "1200"
    uri = embedded.get("data")
    assert (page.parent / uri).read_text(encoding="utf8") == svg
    assert embedded.find("img").get("src") == uri
    assert f'href="{uri}"' not in html
    assert "Recorded outputs." in html
    assert re.search(r'href="[^"]*static\.svg"', html)
    assert "bsk-flow-template" not in html


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_message_flow_guides(tmp_path):
    """Resolve aliases and inherited guides locally without linking a custom override to the base guide."""
    pytest.importorskip("sphinx")
    from Basilisk.moduleTemplates import cppModuleTemplate
    from Basilisk.utilities import SimulationBaseClass, macros

    source = tmp_path / "source"
    output = tmp_path / "output"
    source.mkdir()
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\n"
        "extensions = ['bsk_message_flow']\n", encoding="utf8"
    )
    (source / "index.rst").write_text(
        "Flow\n====\n\n.. image:: messages.svg\n   :class: bsk-message-flow\n\n"
        ".. image:: unsupported.svg\n   :class: bsk-message-flow\n", encoding="utf8"
    )
    for area, name in [("moduleTemplates", "cppModuleTemplate"),
                       ("architecture/msgPayloadDefC", "CModuleTemplateMsgPayload")]:
        folder = source / "Documentation" / area
        folder.mkdir(parents=True)
        (folder / f"{name}.rst").write_text(
            f":orphan:\n\n.. _{name}:\n\n{name}\n{'=' * len(name)}\n", encoding="utf8"
        )

    class DerivedNative(cppModuleTemplate.CppModuleTemplate):
        pass

    class OverrideNative(DerivedNative):
        def UpdateState(self, CurrentSimNanos):
            pass

    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    process.addTask(sim.CreateNewTask("task", macros.sec2nano(1)))  # [ns]
    models = [cppModuleTemplate.CppModuleTemplate(), DerivedNative(), OverrideNative()]
    for model, tag in zip(models, ["base", "custom & <alias>", "override"]):
        model.ModelTag = tag
        sim.AddModelToTask("task", model)
    sim.ShowMessageConnectionFigure(renderer="svg", fileName=source / "messages.svg")
    svg = (source / "messages.svg").read_text(encoding="utf8")
    (source / "unsupported.svg").write_text(svg.replace("</svg>", "<script/></svg>"), encoding="utf8")
    subprocess.run([sys.executable, "-m", "sphinx", "-W", "-q", "-b", "html",
                    str(source), str(output)], check=True)

    html = (output / "index.html").read_text(encoding="utf8")
    assert html.count("<object ") == 2
    inline, = re.findall(r'<template class="bsk-flow-template">(.*?)</template>', html, re.S)
    diagram = ElementTree.fromstring(inline)
    base, inherited, override = diagram.findall(".//g[@class='card']")
    for card, model in zip((base, inherited), models[:2]):
        header = card.find("a")
        assert header.find("text[@class='name']").text == model.ModelTag
        assert header.get("aria-label") == (
            f"{card.get('data-order')} {model.ModelTag}, Open cppModuleTemplate documentation in a new tab"
        )
        assert header.get("href") == "Documentation/moduleTemplates/cppModuleTemplate.html"
        assert header.get("target") == "_blank"
        assert "noopener" in header.get("rel").split()
    assert override.find("a") is None
    assert override.find(".//text[@class='name']").text == "override"
    ports = diagram.findall(".//g[@data-payload]")
    assert len(ports) == 6
    assert {port.get("data-guide") for port in ports} == {
        "Documentation/architecture/msgPayloadDefC/CModuleTemplateMsgPayload.html"
    }


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
@pytest.mark.parametrize("mixed_builds", [False, True])
def test_flow_guide_changes(tmp_path, mixed_builds):
    """Refresh links even if another builder reads a shared doctree first."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    build_dir = tmp_path / "build"
    output = build_dir / "html"
    source.mkdir()
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\nextensions = ['bsk_message_flow']\n",
        encoding="utf8",
    )
    for page, module in (("index", "Demo"), ("other", "Other")):
        (source / f"{page}.rst").write_text(
            f":orphan:\n\nFlow\n====\n\n.. image:: {page}.svg\n   :class: bsk-message-flow\n", encoding="utf8"
        )
        (source / f"{page}.svg").write_text(
            '<svg xmlns="http://www.w3.org/2000/svg" data-bsk-flow="1" width="200" height="80">'
            f'<g class="card" data-module="Basilisk.simulation.{module}"><g class="header"/>'
            f'<g data-payload="{module}MsgPayload"/></g></svg>', encoding="utf8"
        )

    def build(builder="html"):
        """Use Sphinx make mode so the builders share the same doctree cache."""
        command = [sys.executable, "-m", "sphinx", "-M", builder, str(source), str(build_dir), "-q", "-W"]
        if os.name == "posix":
            command.extend(["-j", "2"])
        subprocess.run(command, check=True)
        if builder != "html":
            return
        html = (output / "index.html").read_text(encoding="utf8")
        inline, = re.findall(r'<template class="bsk-flow-template">(.*?)</template>', html, re.S)
        diagram = ElementTree.fromstring(inline)
        header = diagram.find(".//a")
        return (header.get("href") if header is not None else None,
                diagram.find(".//g[@data-payload]").get("data-guide"))

    if mixed_builds:
        build("text")
    assert build() == (None, None)
    unchanged = (output / "other.html").stat().st_mtime_ns
    guide = source / "Documentation/simulation/demo.rst"
    payload = source / "Documentation/architecture/msgPayloadDefC/data.rst"
    for path, label in ((guide, "Demo"), (payload, "DemoMsgPayload")):
        path.parent.mkdir(parents=True)
        path.write_text(f":orphan:\n\n.. _{label}:\n\nGuide\n=====\n", encoding="utf8")
    if mixed_builds:
        build("dirhtml")
    assert build() == ("Documentation/simulation/demo.html", "Documentation/architecture/msgPayloadDefC/data.html")

    moved = guide.rename(guide.with_name("renamed.rst"))
    payload.unlink()
    if mixed_builds:
        build("text")
    assert build() == ("Documentation/simulation/renamed.html", None)
    moved.unlink()
    if mixed_builds:
        build("dirhtml")
    assert build() == (None, None)
    assert (output / "other.html").stat().st_mtime_ns == unchanged


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
@pytest.mark.parametrize("module, style", [
    ("bsk_message_flow.py", "_INTERACTIVE_STYLE"),
    ("Basilisk/utilities/messageConnectionSVG.py", "SVG_STYLE"),
])
def test_flow_style_dependencies(tmp_path, module, style):
    """Refresh just the pages with inline flows after an extension or renderer edit."""
    pytest.importorskip("sphinx")
    from Basilisk.utilities import messageConnectionSVG

    source = tmp_path / "source"
    output = tmp_path / "output"
    utilities = source / "Basilisk/utilities"
    utilities.mkdir(parents=True)
    (utilities.parent / "__init__.py").touch()
    (utilities / "__init__.py").touch()
    shutil.copy(messageConnectionSVG.__file__, utilities)
    shutil.copy(EXTENSIONS / "bsk_message_flow.py", source)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(source)!r})\nextensions = ['bsk_message_flow']\n",
        encoding="utf8",
    )
    (source / "index.rst").write_text(
        "Flow\n====\n\n.. image:: flow.svg\n   :class: bsk-message-flow\n", encoding="utf8"
    )
    (source / "other.rst").write_text(
        ":orphan:\n\nOther\n=====\n\n.. image:: flow.svg\n", encoding="utf8"
    )
    (source / "flow.svg").write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" data-bsk-flow="1" width="200" height="80">'
        '<style/></svg>', encoding="utf8"
    )
    command = [sys.executable, "-m", "sphinx", "-q", "-W", "-b", "html", str(source), str(output)]
    subprocess.run(command, check=True)
    unchanged = (output / "other.html").stat().st_mtime_ns
    dependency = source / module
    with dependency.open("a", encoding="utf8") as stream:
        stream.write(f'\n{style} += "/* updated flow style */"\n')
    timestamp = time.time() + 2  # [s]
    os.utime(dependency, (timestamp, timestamp))
    subprocess.run(command, check=True)
    assert "/* updated flow style */" in (output / "index.html").read_text(encoding="utf8")
    assert (output / "other.html").stat().st_mtime_ns == unchanged


@pytest.mark.parametrize("inputs, outputs", [(4, 1), (7, 10), (2, 0), (0, 3)])
def test_individual_ports(monkeypatch, inputs, outputs):
    """Keep each row and its port in order, within the diagram and on the correct side."""
    monkeypatch.syspath_prepend(str(EXTENSIONS))
    from bsk_module_io_svg import ModuleMessage, render_module_svg

    messages = [
        ModuleMessage(direction, f"{direction}{index}", "DataMsgPayload", "Read an optional field.")
        for direction, count in (("output", outputs), ("input", inputs))
        for index in range(count)
    ]
    svg = ElementTree.fromstring(render_module_svg("testModule", "Python", messages))
    module = svg.find(".//{*}rect[@class='module']")
    left, top = int(module.get("x")), int(module.get("y"))
    right, bottom = left + int(module.get("width")), top + int(module.get("height"))
    assert svg.find(".//{*}text[@class='optional']") is None
    for direction, count in (("input", inputs), ("output", outputs)):
        groups = svg.findall(f"{{*}}g[@class='{direction}']")
        assert len(groups) == count
        previous_port = top
        previous_bottom = 0
        for index, group in enumerate(groups):
            assert group.find("{*}text[@class='name']").text == f"{direction}{index}"
            box = group.find("{*}rect")
            row_left, row_top = int(box.get("x")), int(box.get("y"))
            row_right = row_left + int(box.get("width"))
            assert previous_bottom < row_top
            previous_bottom = row_top + int(box.get("height"))
            assert previous_bottom < int(svg.get("height"))
            # The horizontal end of the cubic curve shares the arrowhead's height.
            path = group.find("{*}path").get("d")
            start_x, start_y = map(int, re.search(r"M(\d+) (\d+)", path).groups())
            end_y, end_x = map(int, re.search(r"(\d+) H(\d+)", path).groups())
            if direction == "input":
                assert 0 < row_right < start_x < end_x < left
                row_y, port_y = start_y, end_y
            else:
                assert right < start_x < end_x < row_left < row_right < int(svg.get("width"))
                row_y, port_y = end_y, start_y
            assert row_top < row_y < previous_bottom
            assert previous_port < port_y < bottom
            previous_port = port_y


def test_svg_label_sizes_and_escaping(monkeypatch):
    """Keep wide labels intact and give every message on the same side equal space."""
    monkeypatch.syspath_prepend(str(EXTENSIONS))
    from bsk_module_io_svg import ModuleMessage, render_module_svg

    short = ModuleMessage("input", "dataInMsg", "DataMsgPayload", "")
    long = ModuleMessage("input", "target.massPropertiesInMsg", ":ref:`A & B <payload>`", "Optional data")
    name = "linearTranslationOneDOFStateEffector"
    original = ElementTree.fromstring(render_module_svg("demo", "C", [short]))
    expanded = ElementTree.fromstring(render_module_svg(name, "C", [short, long]))

    def widths(svg, kind):
        return {int(rect.get("width")) for rect in svg.findall(f".//{{*}}rect[@class='{kind}']")}

    for kind in ("module", "message"):
        sizes = widths(expanded, kind)
        assert len(sizes) == 1
        assert min(sizes) > max(widths(original, kind))
    assert expanded.find(".//{*}text[@class='module-name']").text == name
    assert expanded.findall(".//{*}text[@class='payload']")[-1].text == "A & B"


def test_inheritance_layout(monkeypatch):
    """Keep the original ports intact and place sibling bases at the same height."""
    monkeypatch.syspath_prepend(str(EXTENSIONS))
    from bsk_module_io_svg import BaseClass, ModuleMessage, render_module_svg

    messages = [ModuleMessage("output", "dataOutMsg", "DataMsgPayload", "")]
    root = BaseClass("SysModel", "../sys_model.html")
    parent = BaseClass("MagneticFieldBase", "../base.html", (root,))
    sibling = BaseClass("AnotherLongBaseName", "../other.html?a=1&b=2")
    original = ElementTree.fromstring(render_module_svg("demo", "C++", messages))
    svg = ElementTree.fromstring(render_module_svg("demo", "C++", messages, (parent, sibling)))
    for group in original.findall("{*}g"):
        match, = [item for item in svg.findall("{*}g") if item.attrib == group.attrib]
        assert ElementTree.tostring(match) == ElementTree.tostring(group)
    left, top, width, height = map(int, svg.get("viewBox").split())
    links = svg.findall("{*}a")
    assert [link.get("href") for link in links] == [root.href, parent.href, sibling.href]
    boxes = [link.find("{*}rect") for link in links]
    for box in boxes:
        assert left < int(box.get("x")) < left + width - int(box.get("width"))
        assert top < int(box.get("y")) < top + height - int(box.get("height"))
    assert int(boxes[0].get("y")) < int(boxes[1].get("y"))
    assert boxes[1].get("y") == boxes[2].get("y")
    assert int(boxes[1].get("x")) + int(boxes[1].get("width")) < int(boxes[2].get("x"))


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
@pytest.mark.parametrize("builder", ["html", "dirhtml", "singlehtml"])
def test_inheritance_links(tmp_path, builder):
    """Link each public ancestor from the SVG and refresh when only the base changes."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    output = tmp_path / "output"
    (source / "modules").mkdir(parents=True)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\n"
        "extensions = ['bsk_module_io']\n", encoding="utf8"
    )
    # Example Python classes can share a name with a C++ base, as in the
    # MuJoCo scenarios that define their own PIDController.
    (source / "index.rst").write_text(
        ".. _DataMsgPayload:\n\nDataMsgPayload\n==============\n\n"
        ".. py:class:: FieldBase\n\n"
        ".. toctree::\n\n   sys_model\n   base\n   modules/demo\n", encoding="utf8"
    )
    (source / "sys_model.rst").write_text(
        "System\n======\n\n.. cpp:class:: SysModel\n", encoding="utf8"
    )
    base = source / "base.rst"
    base.write_text("Base\n====\n\n.. cpp:class:: FieldBase : public SysModel\n", encoding="utf8")
    (source / "modules/demo.rst").write_text(
        "Demo\n====\n\n.. bsk-module-io:: demo\n   :module-type: C++\n\n"
        "   input dataInMsg DataMsgPayload\n       Data.\n\n"
        ".. cpp:class:: Demo : public FieldBase<SysModel>, private SysModel, public External\n",
        encoding="utf8"
    )

    def build():
        """Read the embedded SVG using the page's actual relative path."""
        subprocess.run([sys.executable, "-m", "sphinx", "-W", "-q", "-j", "2", "-b", builder,
                        str(source), str(output)], check=True)
        page = output / {"html": "modules/demo.html", "dirhtml": "modules/demo/index.html",
                         "singlehtml": "index.html"}[builder]
        html = page.read_text(encoding="utf8")
        uri, = re.findall(r'<object [^>]*data="([^"]*bsk-module-io-[^"]+\.svg)"', html)
        svg = ElementTree.parse(page.parent / uri)
        links = svg.findall("{*}a")
        for link in links:
            assert link.get("target") == "_blank" and "noopener" in link.get("rel")
            assert "new tab" in link.get("aria-label")
        return [(link.find("{*}text").text, link.get("href")) for link in links]

    def target(docname):
        """Return the documentation link relative to the image directory."""
        return {"html": f"../{docname}.html", "dirhtml": f"../{docname}/",
                "singlehtml": f"../index.html#document-{docname}"}[builder]

    direct = ("FieldBase", target("base"))
    assert build() == [("SysModel", target("sys_model")), direct]
    base.write_text("Base\n====\n\n.. cpp:class:: FieldBase\n", encoding="utf8")
    assert build() == [direct]


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_qualified_inheritance_in_single_page(tmp_path):
    """Resolve a scoped template and its parent, including the unanchored root page."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    output = tmp_path / "output"
    (source / "guide").mkdir(parents=True)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\n"
        "extensions = ['bsk_module_io']\nroot_doc = 'guide/home'\n", encoding="utf8"
    )
    (source / "guide/home.rst").write_text(
        ".. _DataMsgPayload:\n\nHome\n====\n\n.. cpp:class:: SysModel\n\n"
        ".. cpp:class:: FieldBase\n\n.. cpp:class:: other::FieldBase\n\n"
        ".. toctree::\n\n   base\n   module\n", encoding="utf8"
    )
    (source / "guide/base.rst").write_text(
        "Base\n====\n\n.. cpp:class:: field::Common : public ::SysModel\n\n"
        ".. cpp:class:: template<typename T> field::FieldBase : public Common\n", encoding="utf8"
    )
    (source / "guide/module.rst").write_text(
        "Model\n=====\n\n.. bsk-module-io:: demo\n   :module-type: C++\n\n"
        "   input dataInMsg DataMsgPayload\n       Data.\n\n"
        ".. cpp:class:: user::Demo : public field::FieldBase<SysModel>\n", encoding="utf8"
    )
    subprocess.run([sys.executable, "-m", "sphinx", "-W", "-q", "-b", "singlehtml",
                    str(source), str(output)], check=True)
    page = output / "guide/home.html"
    markup = page.read_text(encoding="utf8")
    uri, = re.findall(r'<object [^>]*data="([^"]+)"', markup)
    svg_path = page.parent / uri
    links = ElementTree.parse(svg_path).findall("{*}a")
    assert [link.find("{*}text").text for link in links] == ["SysModel", "field::Common", "field::FieldBase"]
    assert links[0].get("href") == "../guide/home.html"
    for link in links[1:]:
        destination, anchor = link.get("href").split("#")
        assert (svg_path.parent / destination).resolve() == page
        assert f'id="{anchor}"' in markup


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_module_io_build(tmp_path):
    """Render nested pages without Graphviz and retain linked tables after an incremental edit."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    output = tmp_path / "html"
    (source / "modules").mkdir(parents=True)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(EXTENSIONS)!r})\n"
        "extensions = ['bsk_module_io']\n", encoding="utf8"
    )
    (source / "index.rst").write_text(
        ".. _DataMsgPayload:\n\nDataMsgPayload\n==============\n\n"
        ".. toctree::\n\n   modules/demo\n", encoding="utf8"
    )
    module = source / "modules/demo.rst"
    module.write_text(
        "Demo\n====\n\n.. role:: badge\n   :class: module-type-cpp\n\n:badge:`C++`\n\n"
        ".. bsk-module-io:: A & B <demo>\n   :caption: Connections\n\n"
        "   output dataOutMsg DataMsgPayload\n       Full **output** description.\n"
        "   input dataInMsg DataMsgPayload\n       (Optional) Input with\n       another line.\n\n"
        ".. bsk-module-io:: A & B <demo>\n   :module-type: rs\n\n"
        "   input otherMsg :ref:`DataMsgPayload`\n       Optional source.\n", encoding="utf8"
    )

    def build():
        """Resolve the image URLs as a browser would from the nested HTML page."""
        subprocess.run([sys.executable, "-m", "sphinx", "-W", "-q", "-j", "2",
                        str(source), str(output)], check=True)
        page = output / "modules/demo.html"
        html = page.read_text(encoding="utf8")
        pictures = re.findall(r"<picture>.*?</picture>", html, re.S)
        assert len(pictures) == 2
        diagrams = []
        for markup in pictures:
            picture = ElementTree.fromstring(markup)
            dark_source = picture.find("source")
            path = picture.find("img").get("src")
            assert "prefers-color-scheme: dark" in dark_source.get("media")
            assert dark_source.get("srcset") == f"{path}#dark"
            assert f'href="{path}"' in html
            diagram = ElementTree.parse(page.parent / path)
            assert diagram.getroot().get("id") == "dark"
            stylesheet = diagram.find("{*}style").text
            assert "svg:target .message" in stylesheet
            assert "prefers-color-scheme: dark" in stylesheet
            diagrams.append(diagram)
        return html, diagrams

    html, (first, second) = build()
    assert first.find("{*}title").text == "A & B <demo> module input and output messages"
    assert first.find(".//{*}text[@class='language']").text == "C++ MODULE"
    assert second.find(".//{*}text[@class='language']").text == "RUST MODULE"
    assert second.find(".//{*}text[@class='payload']").text == "DataMsgPayload"
    assert len(first.findall(".//{*}text[@class='optional']")) == 1
    assert second.find(".//{*}text[@class='optional']") is not None
    assert "Connections" in html and "Module I/O Messages" in html
    assert html.index("dataOutMsg") < html.index("dataInMsg")
    assert html.count('href="../index.html#datamsgpayload"') == 3
    assert "Full <strong>output</strong> description." in html
    assert "(Optional) Input with another line." in html

    module.write_text(module.read_text(encoding="utf8").replace("(Optional) ", ""), encoding="utf8")
    html, (updated, _) = build()
    assert updated.find(".//{*}text[@class='optional']") is None
    assert "(Optional)" not in html


@pytest.fixture
def standalone_diagram(tmp_path):
    """Build an isolated page whose renderer can change independently of the RST."""
    pytest.importorskip("sphinx")
    source = tmp_path / "source"
    source.mkdir()
    output = tmp_path / "html"
    for name in ("bsk_module_io.py", "bsk_module_io_svg.py"):
        shutil.copyfile(EXTENSIONS / name, source / name)
    (source / "conf.py").write_text(
        f"import sys\nsys.path.insert(0, {str(source)!r})\n"
        "extensions = ['bsk_module_io']\n", encoding="utf8"
    )
    page = source / "index.rst"
    page.write_text(
        ".. _DataMsgPayload:\n\nDataMsgPayload\n==============\n\n"
        ".. bsk-module-io:: demo\n\n   input dataInMsg DataMsgPayload\n       Data.\n",
        encoding="utf8",
    )

    def build(*options):
        """Return the image referenced by the current HTML, ignoring stale files."""
        result = subprocess.run(
            [sys.executable, "-m", "sphinx", "-q", *options, str(source), str(output)],
            check=True, capture_output=True, text=True,
        )
        html = (output / "index.html").read_text(encoding="utf8")
        path, = re.findall(r'src="([^"]*bsk-module-io-[^"]+\.svg)"', html)
        return output / path, result.stderr

    return page, build


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_unknown_module_type(standalone_diagram):
    """Only an explicit unsupported type should warn when the language is unknown."""
    page, build = standalone_diagram
    neutral, _ = build("-W")
    svg = ElementTree.parse(neutral)
    assert svg.find(".//{*}text[@class='language']").text == "MODULE"

    text = page.read_text(encoding="utf8")
    page.write_text(text.replace(":: demo", ":: demo\n   :module-type: Fortran"), encoding="utf8")
    invalid, warnings = build("-E")
    assert "Unknown bsk-module-io module type 'Fortran'" in warnings
    assert invalid == neutral

    page.write_text(text.replace(":: demo", ":: demo\n   :module-type: py"), encoding="utf8")
    python_image, _ = build("-W", "-E")
    python_svg = ElementTree.parse(python_image)
    assert python_svg.find(".//{*}text[@class='language']").text == "PYTHON MODULE"
    assert python_svg.find("{*}style").text != svg.find("{*}style").text


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_svg_regeneration(standalone_diagram):
    """Repair damaged images, preserve valid files and track renderer-only edits."""
    page, build = standalone_diagram
    image, _ = build("-W")
    expected = image.read_bytes()
    image.write_bytes(expected[:4])
    build("-W", "-a")
    assert image.read_bytes() == expected

    os.utime(image, (1, 1))
    modified = image.stat().st_mtime_ns
    build("-W", "-a")
    assert image.stat().st_mtime_ns == modified

    renderer = page.parent / "bsk_module_io_svg.py"
    with renderer.open("a", encoding="utf8") as stream:
        stream.write('\n_STYLE += "/* renderer edit */"\n')
    # Make the edit visible even on filesystems with coarse timestamp resolution.
    timestamp = time.time() + 2  # [s]
    os.utime(renderer, (timestamp, timestamp))
    updated, _ = build("-W")
    assert updated != image
    assert b"/* renderer edit */" in updated.read_bytes()
    assert not image.exists()


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_svg_cleanup(standalone_diagram):
    """Keep shared diagrams until the last page changes and leave unrelated files alone."""
    page, build = standalone_diagram
    other = page.parent / "nested" / "other.rst"
    other.parent.mkdir()
    other.write_text(
        ":orphan:\n\nOther\n=====\n\n.. bsk-module-io:: demo\n\n"
        "   input dataInMsg DataMsgPayload\n       Data.\n", encoding="utf8",
    )
    shared, _ = build("-W", "-j", "2")
    other_html = shared.parent.parent / "nested/other.html"
    assert shared.name in other_html.read_text(encoding="utf8")
    previous_mtime = other_html.stat().st_mtime_ns
    unrelated = shared.parent / "bsk-module-io-custom.svg"
    unrelated.write_bytes(shared.read_bytes())
    edited = shared.parent / "bsk-module-io-0123456789abcdef0123.svg"
    edited.write_bytes(b"<svg/>")

    page.write_text(page.read_text(encoding="utf8").replace(":: demo", ":: changed"), encoding="utf8")
    current, _ = build("-W", "-j", "2")
    assert current != shared and current.exists()
    assert other_html.stat().st_mtime_ns == previous_mtime
    assert shared.exists()

    other.write_text(":orphan:\n\nOther\n=====\n", encoding="utf8")
    build("-W", "-j", "2")
    assert not shared.exists()
    assert current.exists() and unrelated.exists()
    assert edited.read_bytes() == b"<svg/>"


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_failed_build_retains_svg(standalone_diagram):
    """A strict build that reports a warning must not prune the previous diagram."""
    page, build = standalone_diagram
    previous, _ = build("-W")
    page.write_text(page.read_text(encoding="utf8").replace(":: demo", ":: changed")
                    + "\nSee :ref:`missing-target`.\n", encoding="utf8")
    with pytest.raises(subprocess.CalledProcessError) as failure:
        build("-E", "-W")
    assert "missing-target" in failure.value.stderr
    assert previous.exists()


@pytest.mark.ciSkip
@pytest.mark.docsIntegration
def test_interrupted_svg_write(tmp_path, monkeypatch):
    """A failed replacement must leave the previous image intact and discard staging files."""
    pytest.importorskip("sphinx")
    monkeypatch.syspath_prepend(str(EXTENSIONS))
    from bsk_module_io import _write_svg

    image = tmp_path / "demo.svg"
    image.write_bytes(b"previous")

    def interrupt_replace(staged, target):
        assert target == image
        assert staged.read_bytes() == b"replacement"
        raise OSError("interrupted")

    monkeypatch.setattr(Path, "replace", interrupt_replace)
    with pytest.raises(OSError, match="interrupted"):
        _write_svg(image, b"replacement")
    assert image.read_bytes() == b"previous"
    assert list(tmp_path.iterdir()) == [image]
