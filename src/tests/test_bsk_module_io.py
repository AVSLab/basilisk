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
