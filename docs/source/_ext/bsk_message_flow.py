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

"""Keep message ports interactive in HTML while retaining Sphinx image handling."""

from pathlib import Path
import posixpath
from urllib.parse import quote
import xml.etree.ElementTree as ET

from docutils import nodes
from sphinx.util.images import get_image_size


_HTML_BUILDERS = ("html", "dirhtml", "singlehtml")


class MessageFlow(nodes.General, nodes.Element):
    """Wrap a local flow diagram with its original image as a fallback."""


def _guide_candidates(svg):
    """Yield each linkable element and its possible guides in preference order."""
    for card in svg.findall(".//g[@class='card']"):
        parts = card.get("data-module", "").split(".")
        if len(parts) != 3 or parts[0] != "Basilisk":
            continue
        _, area, module = parts
        if area in ("simulation", "fswAlgorithms", "moduleTemplates"):
            yield card, ((area, card.get("data-class", "")), (area, module))
    for port in svg.findall(".//g[@data-payload]"):
        payload = port.get("data-payload")
        yield port, (("architecture/msgPayloadDefC", payload), ("architecture/msgPayloadDefCpp", payload))


def _guide(env, candidates):
    """Resolve only labels belonging to the requested part of this documentation build."""
    labels = env.get_domain("std").labels
    for area, name in candidates:
        label = labels.get(name.lower())
        if label and label[0].startswith(f"Documentation/{area}/") and label[0] in env.found_docs:
            return label[0]
    return None


def _link_header(card, guide, uri):
    """Use the implementation's guide even when a scenario assigns a different model tag."""
    header = card.find("g")
    if header is None or "header" not in header.get("class", "").split():
        return
    label = f"Open {posixpath.basename(guide)} documentation in a new tab"
    instance = f"{card.get('data-order', '')} {card.get('data-name', '')}".strip()
    header.tag = "a"
    header.attrib.update(href=uri, target="_blank", rel="noopener noreferrer", tabindex="0")
    header.set("aria-label", f"{instance}, {label}" if instance else label)
    title = ET.Element("title")
    title.text = label
    header.insert(0, title)
    order = header.find("text[@class='order']")
    if order is not None and order.get("y"):
        icon = ET.SubElement(header, "text", {"class": "order open-guide", "x": "33", "y": order.get("y")})
        icon.text = "↗"


def _read_flow(source):
    """Accept only the SVG vocabulary produced by the message renderer."""
    try:
        svg = ET.parse(source).getroot()
    except (OSError, ET.ParseError):
        return None
    if svg.tag != "{http://www.w3.org/2000/svg}svg" or svg.get("data-bsk-flow") != "1":
        return None

    # Import only the renderer's drawing primitives. Never copy scripts, style
    # rules, event handlers or link destinations from an image into the page.
    allowed = {"class", "role", "width", "height", "viewBox", "x", "y", "d", "transform",
               "cx", "cy", "r", "rx", "text-anchor", "tabindex", "data-bsk-flow", "data-name",
               "data-task", "data-order", "data-module", "data-class", "data-payload",
               "data-direction", "data-signal", "data-status"}
    for element in svg.iter():
        tag = element.tag.removeprefix("{http://www.w3.org/2000/svg}")
        if tag not in ("svg", "g", "title", "desc", "style", "text", "rect", "path", "circle"):
            return None
        if not allowed.issuperset(element.attrib) or (tag == "style" and len(element)):
            return None
        element.tag = tag
    return svg


def _flow_template(builder, page, source):
    """Provide an isolated inline copy for local file browsers that cannot inspect an object."""
    svg = _read_flow(source)
    if svg is None:
        return ""

    from Basilisk.utilities.messageConnectionSVG import SVG_STYLE
    for style in svg.iter("style"):
        style.text = SVG_STYLE + _INTERACTIVE_STYLE
    for element, candidates in _guide_candidates(svg):
        guide = _guide(builder.env, candidates)
        if not guide:
            continue
        uri = builder.get_relative_uri(page, guide)
        if "data-payload" in element.attrib:
            element.set("data-guide", uri)
        else:
            _link_header(element, guide, uri)
    return '<template class="bsk-flow-template">' + ET.tostring(svg, encoding="unicode") + '</template>'


_INTERACTIVE_STYLE = """
svg{display:block;width:100%;height:auto}
a.header{cursor:pointer}
.open-guide{opacity:0}
.port{cursor:pointer}
@media screen{
 a.header:is(:hover,:focus-visible) .open-guide{opacity:1}
 a.header:is(:hover,:focus-visible) .name{text-decoration:underline}
 svg.tracing :is(.port,.edge):not(.active){opacity:.18}
 .edge.active :is(.wire,.arrow){stroke-width:2.6}
 .port.current .pin{stroke:#cf9a31;stroke-width:3}
 .port.current .label{font-weight:700}
 .port:focus-visible,.header:focus-visible{outline:2px solid #ce9c38;outline-offset:3px}
}
@media screen and (prefers-reduced-motion:no-preference){
 .arrived .pin{animation:locate .45s ease-out 2}
 @keyframes locate{from{stroke:#cf9a31;stroke-width:9}}
}
"""


def _flow_images(app, doctree):
    """Find local SVGs even when another builder reads the shared doctree first."""
    for image in doctree.findall(nodes.image):
        uri = image["uri"]
        if ("bsk-message-flow" in image["classes"] and uri.lower().endswith(".svg")
                and uri in app.env.images and not isinstance(image.parent, nodes.reference)):
            yield image


def note_flow_dependencies(app, doctree):
    """Track embedded styles and candidate links, including currently missing guides."""
    images = list(_flow_images(app, doctree))
    if not images:
        return
    from Basilisk.utilities import messageConnectionSVG
    env = app.env
    env.note_dependency(__file__)
    env.note_dependency(messageConnectionSVG.__file__)
    guides = set()
    for image in images:
        svg = _read_flow(Path(app.builder.srcdir) / image["uri"])
        if svg is not None:
            guides.update(candidates for _, candidates in _guide_candidates(svg))
    env.__dict__.setdefault("bsk_flow_guides", {})[env.docname] = guides


def purge_flow_guides(app, env, docname):
    """Forget links from removed or changed pages."""
    getattr(env, "bsk_flow_guides", {}).pop(docname, None)
    for targets in getattr(env, "bsk_flow_targets", {}).values():
        targets.pop(docname, None)


def merge_flow_guides(app, env, docnames, other):
    """Collect records from the pages read by this parallel worker."""
    guides = env.__dict__.setdefault("bsk_flow_guides", {})
    incoming = getattr(other, "bsk_flow_guides", {})
    for docname in docnames:
        if docname in incoming:
            guides[docname] = incoming[docname]


def refresh_flow_guides(app, env):
    """Compare resolved links with the last build of this HTML output."""
    builder = app.builder
    if builder.name not in _HTML_BUILDERS:
        return []
    # The make-mode builders share a Sphinx environment. A text or directory
    # build must never mark the regular HTML site's links as up to date.
    outputs = env.__dict__.setdefault("bsk_flow_targets", {})
    targets = outputs.setdefault((builder.name, str(builder.outdir)), {})
    changed = []
    for docname, guides in getattr(env, "bsk_flow_guides", {}).items():
        current = {candidates: _guide(env, candidates) for candidates in guides}
        if current != targets.get(docname):
            targets[docname] = current
            changed.append(docname)
    return changed


def embed_message_flows(app, doctree, fromdocname):
    """Wrap the figures at write time so cached doctrees retain the original images."""
    if app.builder.name not in _HTML_BUILDERS:
        return
    for image in list(_flow_images(app, doctree)):
        # Keep the image in the tree for asset copying, captions and static fallback.
        # Sphinx normally turns a resized image into a link to the original file.
        image["classes"].append("no-scaled-link")
        wrapper = MessageFlow(classes=["bsk-message-flow"])
        wrapper["page"] = fromdocname
        image.parent.replace(image, wrapper)
        wrapper += image


def visit_message_flow_html(translator, node):
    """Emit a template for the interactive viewer and an independent SVG fallback."""
    image = node[0]
    builder = translator.builder
    uri = posixpath.join(builder.imgpath, quote(builder.images[image["uri"]]))
    label = image.get("alt") or "Interactive simulation message connections"
    attributes = {"aria-label": label}
    # Local file viewers cannot read the size from the embedded document.
    source = Path(builder.srcdir) / image["uri"]
    size = get_image_size(source)
    if size and size[0] > 0:
        attributes["data-natural-width"] = str(size[0])
        translator.body.append(_flow_template(builder, node["page"], source))
    translator.body.append(translator.starttag(
        node, "object", "", data=uri, type="image/svg+xml", **attributes
    ))


def depart_message_flow_html(translator, node):
    """Close the object after Sphinx has rendered the fallback image."""
    translator.body.append("</object>\n")


def setup(app):
    """Register the HTML wrapper for simulation flow diagrams."""
    app.add_node(MessageFlow, html=(visit_message_flow_html, depart_message_flow_html))
    app.connect("doctree-read", note_flow_dependencies, priority=600)
    app.connect("env-purge-doc", purge_flow_guides)
    app.connect("env-merge-info", merge_flow_guides)
    app.connect("env-updated", refresh_flow_guides)
    app.connect("doctree-resolved", embed_message_flows)
    return {"version": "6", "env_version": 6, "parallel_read_safe": True, "parallel_write_safe": True}
