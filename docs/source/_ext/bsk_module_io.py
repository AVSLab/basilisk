#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

from hashlib import sha256
from html import escape
from json import dumps
import os
from pathlib import Path
import re
from tempfile import TemporaryDirectory
from typing import Optional

from docutils import nodes
from docutils.parsers.rst import Directive, directives
from docutils.statemachine import StringList
from sphinx.util import logging
from sphinx.util.osutil import relative_uri

import bsk_module_io_svg
from bsk_module_io_svg import MODULE_TYPE_STYLES, ModuleMessage, NEUTRAL_STYLE


_SVG_NAME = re.compile(rb"bsk-module-io-[0-9a-f]{20}\.svg")


def _svg_filename(svg: bytes) -> str:
    """Identify a generated diagram by its contents."""
    return f"bsk-module-io-{sha256(svg).hexdigest()[:20]}.svg"


def _prune_diagrams(app, exception):
    """Remove obsolete generated diagrams after all HTML writers have finished."""
    builder = app.builder
    # Sphinx can convert warnings to a failed status after this event.
    if exception is not None or app.statuscode or getattr(app, "_warncount", 0):
        return
    if builder.name not in ("html", "dirhtml", "singlehtml") or builder.out_suffix != ".html":
        return

    images = Path(builder.outdir) / builder.imagedir
    if images.is_symlink():
        return
    try:
        candidates = {}
        for path in images.glob("bsk-module-io-*.svg"):
            name = os.fsencode(path.name)
            if _SVG_NAME.fullmatch(name) and not path.is_symlink() and path.is_file():
                candidates[name] = path

        # Unchanged pages and pages outside a single-page preview can still
        # reference the same diagram. Check the output before deleting anything.
        errors = []
        for folder, _, names in os.walk(builder.outdir, onerror=errors.append):
            if not candidates:
                return
            for name in names:
                if name.endswith(".html"):
                    for reference in _SVG_NAME.findall((Path(folder) / name).read_bytes()):
                        candidates.pop(reference, None)
        if errors:
            raise errors[0]
        # A matching name alone is insufficient if someone edited the file.
        for path in candidates.values():
            if _svg_filename(path.read_bytes()) == path.name:
                path.unlink()
    except OSError as error:
        logging.getLogger(__name__).info("Skipping module diagram cleanup: %s", error)


class ModuleIODiagram(nodes.General, nodes.Element):
    """Hold message data until Sphinx knows the output format and page URI."""


class ModuleIOImage(nodes.image):
    """A single SVG whose dark palette can be selected by the HTML page."""


def visit_module_image(translator, node):
    """Let the page select the palette even when WebKit initially loads the SVG in light mode."""
    uri = escape(node["uri"])
    translator.body.append(
        f'<picture><source media="screen and (prefers-color-scheme: dark)" srcset="{uri}#dark" />'
    )
    translator.visit_image(node)


def depart_module_image(translator, node):
    """Close the picture while retaining Sphinx's normal image and link handling."""
    translator.depart_image(node)
    translator.body.append("</picture>")


def _print_diagram(diagram, docname):
    """Keep Graphviz's PDF and PNG output for builders that cannot embed SVG."""
    from sphinx.ext.graphviz import graphviz

    def label(text):
        return dumps(text, ensure_ascii=False)

    name = diagram["module_name"]
    color = MODULE_TYPE_STYLES.get(diagram["module_type"], NEUTRAL_STYLE)["light"]
    lines = [
        'digraph moduleIO {',
        'rankdir=LR; node [shape=box, style=rounded, fontname="Helvetica", fontsize=10];',
        f'module [label={label(name)}, style="rounded,filled", fillcolor="{color}", fontcolor=white];',
    ]
    for index, message in enumerate(diagram["messages"]):
        text = label(f"{message.name}\n{message.payload_label}")
        lines.append(f'msg{index} [label={text}];')
        lines.append(f'msg{index} -> module;' if message.direction == "input" else f'module -> msg{index};')
    lines.append("}")
    return graphviz(code="\n".join(lines), options={"docname": docname}, align="center")


def _write_svg(target: Path, svg: bytes) -> None:
    """Repair incomplete images without exposing partial writes to other workers."""
    if target.exists() and target.read_bytes() == svg:
        return

    target.parent.mkdir(parents=True, exist_ok=True)
    # Stage on the same filesystem so replacement is atomic, including on Windows.
    with TemporaryDirectory(dir=target.parent) as staging:
        temporary = Path(staging) / target.name
        temporary.write_bytes(svg)
        temporary.replace(target)


def render_diagrams(app, doctree, fromdocname):
    """Write self-contained SVGs beside other HTML images, including in parallel builds."""
    builder = app.builder
    for diagram in list(doctree.findall(ModuleIODiagram)):
        if builder.format in ("latex", "texinfo") and "sphinx.ext.graphviz" in app.extensions:
            diagram.replace_self(_print_diagram(diagram, fromdocname))
            continue
        if builder.format != "html":
            # The accompanying table contains all messages and their descriptions.
            diagram.replace_self([])
            continue

        name = diagram["module_name"]
        svg = bsk_module_io_svg.render_module_svg(name, diagram["module_type"], diagram["messages"])
        filename = _svg_filename(svg)
        target = Path(builder.outdir) / builder.imagedir / filename
        _write_svg(target, svg)

        uri = relative_uri(builder.get_target_uri(fromdocname), f"{builder.imagedir}/{filename}")
        image = ModuleIOImage(uri=uri, candidates={"?": uri}, classes=["bsk-module-io"],
                              alt=f"{name} module input and output messages")
        diagram.replace_self(nodes.reference("", "", image, internal=True, refuri=uri))


def _table_payload_ref(payload_type: str) -> str:
    if payload_type.startswith(":"):
        return payload_type
    return f":ref:`{payload_type}`"


def _canonical_module_type(module_type: str) -> Optional[str]:
    normalized_type = module_type.strip().lower()
    if normalized_type in ("c++", "cpp"):
        return "C++"
    if normalized_type == "c":
        return "C"
    if normalized_type in ("python", "py"):
        return "Python"
    if normalized_type in ("rust", "rs"):
        return "Rust"
    return None


class BskModuleIODirective(Directive):
    """
    Render a Basilisk module I/O diagram and standard message table.

    The directive body accepts entries of the form::

        input messageName PayloadType
           Message description.

        output messageName PayloadType
           Message description.
    """

    required_arguments = 1
    optional_arguments = 0
    final_argument_whitespace = True
    has_content = True
    option_spec = {
        "caption": directives.unchanged,
        "module-type": directives.unchanged,
    }

    def run(self):
        messages = self._parse_messages()
        if not messages:
            raise self.error("bsk-module-io requires at least one input or output entry.")

        env = self.state.document.settings.env
        env.note_dependency(__file__)
        env.note_dependency(bsk_module_io_svg.__file__)
        diagram = ModuleIODiagram(
            module_name=self.arguments[0], module_type=self._get_module_type(), messages=messages
        )
        lines = self._build_table(messages)
        container = nodes.container()
        self.state.nested_parse(StringList(lines), self.content_offset, container)
        return [diagram, *container.children]

    def _parse_messages(self):
        messages = []
        index = 0

        while index < len(self.content):
            raw_line = self.content[index]
            line = raw_line.strip()
            index += 1

            if not line:
                continue

            fields = line.split(None, 2)
            if len(fields) != 3 or fields[0] not in ("input", "output"):
                raise self.error(
                    "bsk-module-io entries must use: 'input <name> <payloadType>' "
                    "or 'output <name> <payloadType>'."
                )

            entry_indent = len(raw_line) - len(raw_line.lstrip())
            description_lines = []
            while index < len(self.content):
                next_line = self.content[index]
                next_stripped = next_line.strip()
                next_indent = len(next_line) - len(next_line.lstrip())
                next_fields = next_stripped.split(None, 2)
                if (
                    next_stripped
                    and next_indent <= entry_indent
                    and len(next_fields) == 3
                    and next_fields[0] in ("input", "output")
                ):
                    break
                description_lines.append(next_stripped)
                index += 1

            description = " ".join(part for part in description_lines if part)
            messages.append(ModuleMessage(fields[0], fields[1], fields[2], description))

        return messages

    def _build_table(self, messages):
        caption = self.options.get("caption", "Module I/O Messages")
        lines = [
            f".. list-table:: {caption}",
            "   :widths: 25 25 50",
            "   :header-rows: 1",
            "",
            "   * - Msg Variable Name",
            "     - Msg Type",
            "     - Description",
        ]

        for message in messages:
            lines.extend([
                f"   * - {message.name}",
                f"     - {_table_payload_ref(message.payload_type)}",
                f"     - {message.description}",
            ])

        return lines

    def _get_module_type(self):
        if "module-type" in self.options:
            value = self.options["module-type"]
            module_type = _canonical_module_type(value)
            if module_type is None:
                self.state_machine.reporter.warning(
                    f"Unknown bsk-module-io module type {value!r}. Expected C, C++, Python or Rust.",
                    line=self.lineno,
                )
            return module_type

        for node in self.state.document.findall(nodes.inline):
            node_classes = node.get("classes", [])
            for module_type, module_style in MODULE_TYPE_STYLES.items():
                if module_style["css_class"] in node_classes:
                    return module_type

        return None


def setup(app):
    app.add_node(ModuleIODiagram)
    app.add_node(ModuleIOImage, html=(visit_module_image, depart_module_image))
    app.add_directive("bsk-module-io", BskModuleIODirective)
    app.connect("doctree-resolved", render_diagrams)
    app.connect("build-finished", _prune_diagrams, priority=900)
    return {
        "version": "2.0",
        "env_version": 2,
        "parallel_read_safe": True,
        "parallel_write_safe": True,
    }
