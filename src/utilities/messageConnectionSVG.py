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

"""Draw a simulation's message connections as a self-contained SVG."""

from collections import defaultdict
from dataclasses import dataclass, field
from itertools import groupby
from pathlib import Path
import re
import tempfile
import webbrowser
import xml.etree.ElementTree as ET


def _width(text, size=13):
    """Allow space for a proportional sans-serif font without a font dependency."""
    def advance(char):
        if char in "iltI.[]: /'":
            return 0.35
        if char in "MWmw@%" or ord(char) > 255:
            return 1.05
        return 0.75 if char.isupper() else 0.61

    return round(size * sum(map(advance, text)))


def _task(model):
    return model["processName"], model["taskName"], model["taskPeriod"]


def _task_label(task):
    process, name, period = task
    return f"{process}  ›  {name}    {period:g} s"


def _recorder(model):
    return (len(model["inputs"]) == 1 and "recordedMessage" in model["inputs"][0]
            and not model["outputs"])


def _prepare(graph, recorders):
    """Fold only recorders with an unambiguous source, keeping the original graph intact."""
    models = graph["modules"]
    edges = graph["edges"]
    recorded = defaultdict(list)
    if recorders == "expanded" or (recorders == "auto" and len(models) <= 3):
        return models, edges, recorded

    sources = defaultdict(list)
    publishers = {edge["source"] for edge in edges}
    for edge in edges:
        sources[edge["targetOwner"]].append(edge["source"])
    hidden = set()
    for model in models:
        incoming = sources[model["id"]]
        if _recorder(model) and len(incoming) == 1 and model["inputs"][0]["id"] not in publishers:
            recorded[incoming[0]].append(model)
            hidden.add(model["id"])
    return ([m for m in models if m["id"] not in hidden],
            [e for e in edges if e["targetOwner"] not in hidden], recorded)


def _signals(edges):
    """Group all ports carrying one message, including aliases and input recorders."""
    # A publisher scheduled in multiple tasks has one port per occurrence.
    # Walk through their shared subscribers in both directions, never across
    # unrelated ports on the same module.
    neighbors = defaultdict(list)
    for edge in edges:
        source, target = edge["source"], edge["target"]
        neighbors[source].append(target)
        neighbors[target].append(source)

    signals = {}
    for port in neighbors:
        if port in signals:
            continue
        signal = f"s{len(signals)}"
        signals[port] = signal
        pending = [port]
        while pending:
            for other in neighbors[pending.pop()]:
                if other not in signals:
                    signals[other] = signal
                    pending.append(other)
    return signals


_HEADER = 34
_GAP = 24
_BANDS = {"C": "c", "C++": "cpp", "Python": "python", "Rust": "rust"}


@dataclass
class _Card:
    """Card geometry in screen coordinates, including local port positions."""

    model: dict
    width: int = 0
    height: int = 0
    header: int = 0
    ports: dict = field(default_factory=dict)
    x: int = 0
    y: int = 0
    rank: int = 0

    def __post_init__(self):
        self.source = "name" in self.model
        self.inputs = self.model.get("inputs", [])
        self.outputs = self.model["outputs"]
        self.recorder = not self.source and _recorder(self.model)
        self.name = (self.model["name"] if self.source else
                     self.model["tag"] or self.model.get("className", "Module"))
        self.order = "" if self.source else f'{self.model["executionIndex"] + 1:02d}'
        self.label = f"{self.order} {self.name}" if self.order else self.name
        # Use the scheduled occurrence, since several cards can share a model tag.
        self.trace = "" if self.source or self.recorder else f"m{self.order}"
        self.language = self.model.get("moduleType") or ""

    def measure(self, horizontal, recorded):
        if self.source or self.recorder:
            port = (self.outputs if self.source else self.inputs)[0]
            self.subtitle = port["payloadType"] if self.source else self.name.removeprefix("Rec:")
            self.width = max(164, _width(port["name"], 15) + 50, _width(self.subtitle, 11) + 32)
            self.height = 70
            self.ports[port["id"]] = ((self.width if self.source else 0, 35) if horizontal
                                      else (self.width / 2, self.height if self.source else 0))
            return

        self.width = max(210, _width(self.name, 16) + _width(self.language) + 78)
        rows = (self.inputs, self.outputs)
        widths = {}
        heights = []
        for row in rows:
            heights.append(48 if any("." in p["name"] for p in row) else 34)
            for port in row:
                prefix, _, label = port["name"].rpartition(".")
                widths[port["id"]] = (max(_width(prefix, 11), _width(label)) + 36
                                      + (18 if port["id"] in recorded else 0))

        if horizontal:
            self.width = max(self.width, sum(max((widths[p["id"]] for p in row), default=0)
                                             for row in rows))
            self.height = _HEADER + max(map(len, rows)) * max(heights)
            for row, x in zip(rows, (0, self.width)):
                for i, port in enumerate(row):
                    self.ports[port["id"]] = (x, _HEADER + (i + 0.5) * max(heights))
        else:
            self.width = max(self.width, *(sum(widths[p["id"]] for p in row) for row in rows))
            self.header = heights[0] if self.inputs else 0
            self.height = self.header + _HEADER + (heights[1] if self.outputs else 0)
            for row, y in zip(rows, (0, self.height)):
                if not row:
                    continue
                extra = (self.width - sum(widths[p["id"]] for p in row)) / len(row)
                x = 0
                for port in row:
                    cell = widths[port["id"]] + extra
                    self.ports[port["id"]] = (x + cell / 2, y)
                    x += cell

    def breadth(self, horizontal):
        return self.height if horizontal else self.width

    def point(self, port_id, horizontal):
        """Return coordinates along and across the direction of message flow."""
        x, y = self.ports[port_id]
        point = self.x + x, self.y + y
        return point if horizontal else point[::-1]


def _layers(models, cards, edges, horizontal):
    """Follow task order, placing producers that have no upstream modules first."""
    dependencies = defaultdict(set)
    for edge in edges:
        dependencies[edge["targetOwner"]].add(edge["sourceOwner"])

    layers = []
    for task, group in groupby(models, _task):
        pending = {m["id"]: cards[m["id"]] for m in group}
        row = []
        used = 0
        for key in list(pending):
            if key not in pending:
                continue
            # Move source-only providers ahead of their first reader, even if
            # scheduled later. Other backward links use a return lane.
            providers = [k for k in pending if k in dependencies[key]
                         and all(cards[src].source for src in dependencies[k])]
            for current in providers + [key]:
                card = pending.pop(current)
                size = card.breadth(horizontal)
                if row and (used + size > (480 if horizontal else 980)
                            or any(c.model["id"] in dependencies[current] for c in row)):
                    layers.append((task, row))
                    row, used = [], 0
                row.append(card)
                used += size + _GAP
        if row:
            layers.append((task, row))

    # Insert supplied messages as close as possible to their first subscribers.
    for key, card in cards.items():
        if not card.source:
            continue
        first = next((i for i, (_, row) in enumerate(layers)
                      if any(key in dependencies[c.model["id"]] for c in row)), len(layers))
        task = layers[first][0] if first < len(layers) else None
        if first and layers[first - 1][0] == task:
            row = layers[first - 1][1]
            total = sum(c.breadth(horizontal) + _GAP for c in row)
            if total + card.breadth(horizontal) <= (480 if horizontal else 920):
                row.append(card)
                continue
        layers.insert(first, (task, [card]))
    return layers


def _place(layers, routes, horizontal):
    """Reserve gaps for outgoing and incoming turns, and margins for bypass lanes."""
    breadths = [sum(c.breadth(horizontal) for c in row) + _GAP * (len(row) - 1)
                for _, row in layers]
    span = max([0 if horizontal else 420] + breadths)
    if not horizontal:
        span = max([span] + [_width(_task_label(t), 14) for t, _ in layers if t])
    for i, (_, row) in enumerate(layers):
        cross = (span - breadths[i]) / 2
        for card in row:
            card.rank = i
            if horizontal:
                card.y = cross + (17 if card.source or card.recorder else 0)
            else:
                card.x = cross
            cross += card.breadth(horizontal) + _GAP

    # An input recorder leaves on the input side. A fan-out shares one outer lane.
    # Separate outgoing and incoming turns so task headings remain clear.
    gaps = [dict() for _ in range(2 * len(layers))]
    lanes = [{}, {}]
    for route in routes:
        edge, start, end = route[:3]
        output = edge["source"] in {p["id"] for p in start.outputs}
        same_task = layers[start.rank][0] == layers[end.rank][0]
        if output and end.rank == start.rank + 1 and (horizontal or same_task):
            continue
        a = 2 * start.rank + int(output)
        b = 2 * end.rank
        source = edge["source"]
        side = int(start.point(source, horizontal)[1] + end.point(edge["target"], horizontal)[1] >= span)
        if end.rank <= start.rank:
            side = 1
        lane = lanes[side].setdefault(source, len(lanes[side]))
        cross = span + 20 + 10 * lane if side else -20 - 10 * lane
        for gap in (gaps[a], gaps[b]):
            gap.setdefault((source, side), len(gap))
        route.extend((a, b, (source, side), cross))

    headings = []
    depth = 0
    previous = None
    offsets = []
    for i, (task, row) in enumerate(layers):
        depth += 10 if not i else 0
        if task and task != previous:
            label = _task_label(task)
            if horizontal:
                depth = max(depth, headings[-1][0] + _width(headings[-1][2], 14) + 24
                            if headings else 0)
                headings.append((depth, -14 - 10 * len(lanes[0]), label))
            else:
                headings.append((0, depth + 13, label))
                depth += 36
        previous = task
        offsets.append(depth)
        depth += (31 if i or gaps[2*i] else 0) + 9 * len(gaps[2*i])
        extent = max(card.width if horizontal else card.height for card in row)
        for card in row:
            if horizontal:
                card.x = depth + (extent - card.width) / 2
            else:
                card.y = depth + extent - card.height
        depth += extent
        offsets.append(depth + 19)
        depth += 19 + 9 * len(gaps[2*i + 1])

    for route in routes:
        if len(route) > 3:
            a, b, key, cross = route[3:]
            route[3:] = [(offsets[i] + 9 * gaps[i][key], cross) for i in (a, b)]

    depth += 6
    if horizontal and headings:
        depth = max(depth, headings[-1][0] + _width(headings[-1][2], 14))
    low = 14 + (10 + 10 * len(lanes[0]) if lanes[0] else 0)
    high = 14 + (10 + 10 * len(lanes[1]) if lanes[1] else 0)
    if horizontal:
        return depth + 12, span + low + high + 46, 4, low + 28, headings
    return span + low + high, depth, low, 0, headings


def _path(route, horizontal):
    """Build the wire in flow coordinates, transposing for vertical diagrams."""
    edge, start, end = route[:3]
    x, y = start.point(edge["source"], horizontal)
    u, v = end.point(edge["target"], horizontal)
    u -= 8  # Leave the input port visible beyond the arrowhead.

    def point(a, b):
        return f"{a:g},{b:g}" if horizontal else f"{b:g},{a:g}"

    path = f"M{point(x, y)}"
    if len(route) == 3:
        mid = (x + u) / 2
        path += f"C{point(mid, y)} {point(mid, v)} {point(u, v)}"
    else:
        (a, lane), (b, _) = route[3:]
        corners = [(x, y), (a, y), (a, lane), (b, lane), (b, v), (u, v)]
        for prev, corner, after in zip(corners, corners[1:], corners[2:]):
            def turn(neighbor):
                return point(*(c + max(-5, min(5, n - c)) for c, n in zip(corner, neighbor)))
            path += f"L{turn(prev)}Q{point(*corner)} {turn(after)}"
        path += f"L{point(u, v)}"
    return path


def _element(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k.rstrip("_").replace("_", "-"): _xml_text(str(v))
                                       for k, v in attrs.items()})


def _xml_text(value):
    """Replace characters forbidden in XML 1.0, leaving markup escaping to ElementTree."""
    return re.sub(r"[\x00-\x08\x0b\x0c\x0e-\x1f\ud800-\udfff\ufffe\uffff]", "\ufffd", value)


def _text(parent, x, y, text, style="label", anchor="middle"):
    _element(parent, "text", x=x, y=y, class_=style, text_anchor=anchor).text = _xml_text(text)


def _ring(parent, x, y):
    _element(parent, "circle", class_="ring", cx=x, cy=y, r=5)
    _element(parent, "circle", class_="red", cx=x, cy=y, r=2.5)


def _draw_card(parent, card, horizontal, signals, direct, recorded, input_status, descriptions):
    # Keep the model identity separate from its user-defined simulation label.
    metadata = {"data_name": card.name}
    if not card.source:
        metadata.update(data_task=_task_label(_task(card.model)), data_order=card.order)
    if not card.source and not card.recorder:
        implementation = card.model.get("inheritedFrom", card.model)
        metadata.update(data_module=implementation.get("modulePath", ""),
                        data_class=implementation.get("className", ""))
    group = _element(parent, "g", class_="card", transform=f"translate({card.x:g} {card.y:g})", **metadata)
    w, h = card.width, card.height
    special = card.source or card.recorder
    style = "source" if card.source else "recorder" if card.recorder else "body"
    _element(group, "rect", width=w, height=h, rx=8, class_=style)
    if not special:
        top, bottom = card.header, card.header + _HEADER
        band = _BANDS.get(card.language, "unknown")
        # Square internal corners and round only the exposed edges.
        d = f"M0 {top + 8}Q0 {top} 8 {top}H{w-8}Q{w} {top} {w} {top+8}"
        d += f"V{bottom-8}Q{w} {bottom} {w-8} {bottom}H8Q0 {bottom} 0 {bottom-8}Z"
        if top:
            d += f"M0 {top}h{w}v10H0Z"
        if bottom < h:
            d += f"M0 {bottom-10}h{w}v10H0Z"
        header = _element(group, "g", class_="header")
        _element(header, "path", d=d, class_=band)
        _text(header, 12, top + 22, card.order, "order", "start")
        _text(header, (w - _width(card.language) + 14) / 2, top + 22, card.name, "name")
        _text(header, w - 12, top + 22, card.language, "order", "end")

    for port in card.inputs + card.outputs:
        key = port["id"]
        signal = signals.get(key, "")
        x, y = card.ports[key]
        marks = recorded.get(key, [])
        kind = "stand" if card.source else "linked" if signal or marks else "unused"
        # An input can have a recorder even when it has no subscription.
        kind = input_status.get(key, kind)
        attrs = {"tabindex": "0", "data_signal": signal} if signal else {}
        if marks and card.trace:
            direct[key].add(card.trace)
        classes = " ".join(["port", kind, *sorted(direct[key]), signal]).rstrip()
        item = _element(group, "g", class_=classes, data_name=port["name"],
                        data_payload=port["payloadType"], data_direction=port["direction"], **attrs)
        notes = [f'{card.label} · {port["name"]} · {port["payloadType"]}']
        notes.extend(descriptions[key])
        if kind == "missing":
            item.set("data-status", "Linked input with unknown source")
        elif kind == "unused" and port["direction"] == "input":
            item.set("data-status", "Unlinked input")
        elif not signal and not marks and port["direction"] == "output":
            # Gateway authors and omitted recorders can still use this output.
            item.set("data-status", "No direct subscriber shown")
        if item.get("data-status"):
            notes.append(item.get("data-status"))
        title = _element(item, "title")
        for model in marks:
            task = _task_label(_task(model))
            order = f'{model["executionIndex"] + 1:02d}'
            notes.append(f'Recorded by {order} {model["tag"]} ({task})')
            recorder = _element(item, "desc", data_order=order, data_name=model["tag"], data_task=task)
            recorder.text = _xml_text(notes[-1])
        title.text = _xml_text("\n".join(notes))
        if special:
            if card.source:
                _text(item, w / 2, 18, "STAND-ALONE", "kicker amber")
            else:
                _ring(item, w / 2 - 33, 14)
                _text(item, w / 2 - 45, 18, card.order, "kicker", "end")
                _text(item, w / 2 - 22, 18, "RECORDER", "kicker", "start")
            _text(item, w / 2, 39, port["name"], "label large")
            _text(item, w / 2, 56, card.subtitle, "minor")
            if marks:
                _ring(item, w - 13, 34)
        else:
            prefix, _, label = port["name"].rpartition(".")
            if horizontal:
                anchor = "start" if x == 0 else "end"
                tx = 15 if x == 0 else w - 15
                ty = y + 4
                if marks:
                    _ring(item, tx, ty - 4)
                    tx += 12 if x == 0 else -12
            else:
                anchor = "middle"
                tx = x + (8 if marks else 0)
                ty = card.header / 2 + 4 if y == 0 else (card.header + _HEADER + h) / 2 + 4
                if marks:
                    _ring(item, tx - _width(label) / 2 - 8, ty - 4)
            if prefix:
                _text(item, tx, ty - 8, prefix + ".", "minor", anchor)
                ty += 7
            _text(item, tx, ty, label, "label", anchor)
        _element(item, "circle", class_="pin", cx=x, cy=y, r=5)
        if kind == "missing":
            _text(item, x, y + 3.5, "?", "question")


SVG_STYLE = """
text{font-family:-apple-system,BlinkMacSystemFont,'Helvetica Neue',Arial,sans-serif;
 font-size:13px;font-weight:500;fill:#202f3a}
.name,.large{font-size:15px;font-weight:600}
.name{fill:white}
.order,.kicker{font-size:11px;font-weight:700;letter-spacing:.6px}
.order{fill:#f6dfa3}
.minor,.kicker,.task,.legend{fill:#506272}
.task{font-size:14px;font-weight:600}
.minor,.legend{font-size:11px;font-weight:400}
.cpp{fill:#325e80}.c{fill:#61574e}.python{fill:#36644c}.rust{fill:#963c2b}.unknown{fill:#4b5965}
.body,.paper,.unused .pin{fill:white}
.body,.recorder{stroke:#c5cfd6}
.source{fill:#fdf7ea;stroke:#c19b5d}.recorder{fill:#f2f6f9}
.pin{fill:#49657b;stroke:white;stroke-width:1.5}
.unused .pin{stroke:#8796a0}.missing .pin,.stand .pin,.amber{fill:#8c631e}
.question{font-size:10px;font-weight:700;fill:white}
.red{fill:#ad4e43}.ring{fill:none;stroke:#ad4e43;stroke-width:1.3}
.wire,.halo,.arrow{fill:none;stroke-width:1.85;stroke-linecap:round;stroke-linejoin:round}
.halo{stroke:white;stroke-width:5}
.normal{stroke:#49657b}.return{stroke:#147769}.external{stroke:#8c631e}
.wire.external{stroke-dasharray:4 4}
.port[tabindex]{cursor:pointer}
@media screen{
 .header:hover path,.header:focus-visible path{filter:brightness(1.13)}
}
@media print{
 .port:focus,.header:focus{outline:none}
}
@media screen and (prefers-color-scheme:dark){
 text{fill:#f6f6f5}.minor,.task,.kicker,.legend{fill:#c4d2db}
 .body,.paper,.unused .pin{fill:#1b1d20}.body,.recorder{stroke:#56616b}
 .recorder{fill:#283038}.source{fill:#332b1d;stroke:#c19b5d}
 .cpp{fill:#bcdcf4}.c{fill:#e4dace}.python{fill:#b4e6c9}.rust{fill:#fac7bb}.unknown{fill:#d5dde3}
 .name,.order,.question{fill:#28231f}.red{fill:#ff9e99}.ring{stroke:#ff9e99}
 .pin{fill:#b6cddd;stroke:#1b1d20}.unused .pin{stroke:#8796a0}
 .halo{stroke:#1b1d20}.normal{stroke:#b6cddd}.return{stroke:#69d5c1}.external{stroke:#f6cf80}
 .missing .pin,.stand .pin,.amber{fill:#f6cf80}
}
"""


def _styles(signals, cards):
    """Use progressive CSS so embedded images and static viewers need no scripting."""
    rules = [SVG_STYLE, "@media screen{",
             "svg:has(.port[tabindex]:focus,.header:hover) :is(.port,.edge){opacity:.18}"]
    for signal in sorted(set(signals.values())):
        rules.append(f"svg:has(.port.{signal}:focus):not(:has(.header:hover)) .{signal}{{opacity:1}}")
    for card in cards:
        if card.trace:
            rules.append(f'svg:has(.card[data-order="{card.order}"]>.header:hover) .{card.trace}{{opacity:1}}')
    rules.append("}")
    return "\n".join(rules)


def _legend(root, width, y, kinds, recorded, unresolved):
    items = []
    for kind, label in (("normal", "Module link"), ("external", "Stand-alone"),
                        ("return", "Return path"), ("ring", "Recorded"), ("missing", "Unknown source")):
        if kind in kinds or (kind == "ring" and recorded) or (kind == "missing" and unresolved):
            items.append((kind, label))
    x = 16
    for kind, label in items:
        length = _width(label, 11) + 48
        if x + length > width:
            x = 16
            y += 22
        if kind == "ring":
            _ring(root, x + 10, y)
        elif kind == "missing":
            _text(root, x + 10, y + 4, "?", "amber")
        else:
            _element(root, "path", class_=f"wire {kind}", d=f"M{x} {y}h20")
        _text(root, x + 27, y + 4, label, "legend", "start")
        x += length
    return y + 18 if items else y


def _render(graph, layout, recorders):
    models, edges, recorded = _prepare(graph, recorders)
    cards = {m["id"]: _Card(m) for m in models + graph["standaloneMessages"]}
    horizontal = layout == "horizontal" or (
        layout == "auto" and len(cards) <= 4 and len({_task(m) for m in models}) <= 1
        and all(len(c.inputs) + len(c.outputs) <= 4 for c in cards.values())
    )
    for card in cards.values():
        card.measure(horizontal, recorded)
    layers = _layers(models, cards, edges, horizontal)
    routes = [[e, cards[e["sourceOwner"]], cards[e["targetOwner"]]] for e in edges]
    width, height, dx, dy, headings = _place(layers, routes, horizontal)
    width = max(300, width)
    root = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", role="group", **{"data-bsk-flow": "1"})
    _element(root, "title").text = "Basilisk message connections"
    _element(root, "desc").text = ("Numbers show execution order. Focus a connected port "
                                   "to trace its message. Hover for payload and connection details.")
    styles = _element(root, "style")
    background = _element(root, "rect", class_="paper", width=width)
    canvas = _element(root, "g", transform=f"translate({dx:g} {dy:g})")
    for x, y, label in headings:
        _text(canvas, x, y, label, "task", "start")
    if not cards:
        _text(canvas, 14, 18, "No modules or messages", "task", "start")

    signals = _signals(edges)
    direct = defaultdict(set)
    descriptions = defaultdict(list)
    kinds = set()
    for route in routes:
        edge, start, end = route[:3]
        source, target = edge["source"], edge["target"]
        signal = signals[source]
        descriptions[source].append(f'→ {end.label}.{edge["targetName"]}')
        descriptions[target].append(f'← {start.label}.{edge["sourceName"]}')
        kind = "external" if start.source else "return" if end.rank <= start.rank else "normal"
        kinds.add(kind)
        # Port selection follows a whole signal. Module hover follows just the
        # edges incident on that card, even when several readers share a source.
        traces = {start.trace, end.trace} - {""}
        direct[source].update(traces)
        direct[target].update(traces)
        classes = " ".join(["edge", *sorted(traces), signal])
        group = _element(canvas, "g", class_=classes, data_signal=signal)
        path = _path(route, horizontal)
        _element(group, "path", class_="halo", d=path)
        _element(group, "path", class_=f"wire {kind}", d=path)
        x, y = end.point(target, True)
        arrow = f"M{x-14:g} {y-4:g}l6 4-6 4" if horizontal else f"M{x-4:g} {y-14:g}l4 6 4-6"
        _element(group, "path", class_=f"arrow {kind}", d=arrow)

    input_status = {p["id"]: "unused" for p in graph["unlinkedInputs"]}
    input_status.update({p["id"]: "missing" for p in graph["unresolvedInputs"]})
    for card in cards.values():
        _draw_card(canvas, card, horizontal, signals, direct, recorded, input_status, descriptions)
    styles.text = _styles(signals, cards.values())
    height = _legend(root, width, height + 8, kinds, recorded, graph["unresolvedInputs"])
    background.set("height", str(height))
    root.attrib.update(width=str(width), height=str(height), viewBox=f"0 0 {width} {height}")
    return ET.ElementTree(root)


def write_svg(graph, file_name=None, *, layout="auto", recorders="auto", show=False):
    """Write a graph from ``GetMessageConnectionGraph`` and return its SVG file path.

    Args:
        graph (dict): Message connection graph with modules in execution order.
        file_name (str or Path, optional): Destination. Defaults to a temporary file.
        layout (str): Use ``"auto"``, ``"vertical"``, or ``"horizontal"``.
        recorders (str): Use ``"auto"``, ``"compact"``, or ``"expanded"``.
        show (bool): Open the saved file in a browser.
    """
    if layout not in ("auto", "vertical", "horizontal"):
        raise ValueError("svgLayout must be 'auto', 'vertical' or 'horizontal'.")
    if recorders not in ("auto", "compact", "expanded"):
        raise ValueError("svgRecorders must be 'auto', 'compact' or 'expanded'.")
    if file_name is None:
        path = Path(tempfile.mkdtemp(prefix="bskMessageConnections_")) / "messageConnections.svg"
    else:
        path = Path(file_name)
        if not path.suffix:
            path = path.with_suffix(".svg")
        if path.suffix.lower() != ".svg":
            raise ValueError("The SVG renderer requires an .svg file name.")
    drawing = _render(graph, layout, recorders)
    path.parent.mkdir(parents=True, exist_ok=True)
    drawing.write(path, encoding="utf-8", xml_declaration=True)
    if show:
        webbrowser.open(path.resolve().as_uri())
    return str(path)
