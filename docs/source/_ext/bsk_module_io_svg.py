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

"""Draw Basilisk module message connections as self-contained SVG images."""

from dataclasses import dataclass
from html import escape
from math import ceil
import re
from typing import Optional


@dataclass
class ModuleMessage:
    """One entry shared by the diagram and the message table."""

    direction: str
    name: str
    payload_type: str
    description: str

    @property
    def optional(self):
        """Recognize leading optional labels without interpreting the rest of the prose."""
        return re.match(r"\(?optional\b", self.description, re.IGNORECASE) is not None

    @property
    def payload_label(self):
        """Display the label of an explicit Sphinx reference without its markup."""
        reference = re.fullmatch(r":ref:`(.+?)\s*(?:<[^>]+>)?`", self.payload_type)
        return reference.group(1) if reference else self.payload_type


@dataclass(frozen=True)
class BaseClass:
    """A documented base class with its link and its own direct bases."""

    name: str
    href: str
    parents: tuple["BaseClass", ...] = ()

    @property
    def width(self):
        """Size the box to its name while keeping short names easy to select."""
        return max(96, _text_width(self.name, 13) + 24)

    @property
    def span(self):
        """Reserve a separate column for each branch of multiple inheritance."""
        return max(self.width, _parent_span(self.parents))

    @property
    def depth(self):
        """Count the levels up to the most distant ancestor."""
        return 1 + max((parent.depth for parent in self.parents), default=0)


# Match the module badges by hue, with higher contrast for the module name.
MODULE_TYPE_STYLES = {
    "C++": {"css_class": "module-type-cpp", "light": "#325e80", "dark": "#bcdcf4"},
    "C": {"css_class": "module-type-c", "light": "#61574e", "dark": "#e4dace"},
    "Python": {"css_class": "module-type-python", "light": "#36644c", "dark": "#b9e0c7"},
    "Rust": {"css_class": "module-type-rust", "light": "#963c2b", "dark": "#ffcbbd"},
}
NEUTRAL_STYLE = {"light": "#4b5965", "dark": "#cdd6de"}

MESSAGE_HEIGHT = 58
ROW_PITCH = MESSAGE_HEIGHT + 10
PORT_PITCH = 22
PADDING = 12
BASE_HEIGHT = 28
BASE_PITCH = BASE_HEIGHT + 22

_STYLE = """
text { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Helvetica Neue", Arial, "Liberation Sans", sans-serif; }
.module { fill: %(light)s; }
.message { fill: #fff; stroke: #c5ced5; }
.name { fill: #1e252b; font-size: 15px; font-weight: 600; }
.payload { fill: #525f69; font-size: 13px; }
.optional { fill: #775a21; font-size: 11px; font-weight: 500; text-anchor: end; }
.language { fill: #f2db9d; font-size: 11px; font-weight: 600; letter-spacing: 1.2px; }
.module-name { fill: #fff; font-size: 17px; font-weight: 600; letter-spacing: -0.3px; }
path { fill: none; stroke: #556675; stroke-width: 1.6; stroke-linejoin: round; stroke-linecap: round; }
"""

_DARK_STYLE = """
    %(root)s .module { stroke: %(dark)s; stroke-opacity: 0.55; }
    %(root)s .message { fill: #20262c; stroke: #52616d; }
    %(root)s .name { fill: #e3e9ee; }
    %(root)s .payload { fill: #b2c1cd; }
    %(root)s .optional { fill: #e8c685; }
    %(root)s path { stroke: #9aafbf; }
"""


_BASE_STYLE = """
.base rect { fill: #f1f5f8; stroke: #acbdca; }
.base text { fill: #355772; font-size: 13px; font-weight: 600; text-anchor: middle; }
.base:is(:hover, :focus) rect { stroke: #246b9d; stroke-width: 2; }
.base:is(:hover, :focus) text { text-decoration: underline; }
.inheritance { stroke-width: 1.3; }
"""

_DARK_BASE_STYLE = """
    %(root)s .base rect { fill: #253340; stroke: #697f91; }
    %(root)s .base text { fill: #c4def2; }
    %(root)s .base:is(:hover, :focus) rect { stroke: #91cdfb; }
"""


def _stylesheet(style, has_bases):
    """Share the dark palette between standalone SVGs and the page's ``#dark`` fragment."""
    dark = _DARK_STYLE + (_DARK_BASE_STYLE if has_bases else "")
    return (
        _STYLE % style
        + (_BASE_STYLE if has_bases else "")
        + "@media screen and (prefers-color-scheme: dark) {"
        + dark % dict(style, root="svg")
        + "}\n@media screen {"
        + dark % dict(style, root="svg:target")
        + "}\n"
    )


def _text_width(label, size):
    """Reserve space for proportional fonts without depending on build-host fonts."""
    def em_width(char):
        if char in "ilIjtfr.[] ":
            return 0.4
        if char in "MWmw" or not char.isascii():
            return 1
        if char.isupper():
            return 0.8
        return 0.63

    return ceil(size * sum(em_width(char) for char in label))


def _column_width(messages):
    """Align all messages on one side, allowing room for any optional labels."""
    if not messages:
        return 0
    width = 162
    for message in messages:
        # Allow extra width for semibold names when the system font falls back to bold.
        name_width = ceil(1.1 * _text_width(message.name, 15))
        if message.optional:
            name_width += 60
        width = max(width, name_width, _text_width(message.payload_label, 13))
    return width + 2 * PADDING


def _connector(start_x, start_y, end_x, end_y):
    """Draw a horizontal tangent at each end and an open arrowhead on the right."""
    start_x += 5
    end_x -= 6
    middle = (start_x + end_x) // 2
    return (
        f'<path d="M{start_x} {start_y} C{middle + 5} {start_y} '
        f'{middle - 6} {end_y} {end_x - 8} {end_y} H{end_x} m-6 -4 l6 4 -6 4"/>'
    )


def _column(messages, left, width, module_edge, center_y):
    """Connect rows in source order to evenly spaced ports on the facing edge."""
    for index, message in enumerate(messages):
        offset = 2 * index - len(messages) + 1
        row_y = center_y + offset * ROW_PITCH // 2
        port_y = center_y + offset * PORT_PITCH // 2
        yield f'<g class="{message.direction}">'
        yield (f'<rect class="message" x="{left}" y="{row_y - MESSAGE_HEIGHT // 2}" '
               f'width="{width}" height="{MESSAGE_HEIGHT}" rx="7"/>')
        yield f'<text class="name" x="{left + PADDING}" y="{row_y - 3}">{escape(message.name)}</text>'
        if message.optional:
            yield f'<text class="optional" x="{left + width - PADDING}" y="{row_y - 3}">Optional</text>'
        yield (f'<text class="payload" x="{left + PADDING}" y="{row_y + 16}">'
               f'{escape(message.payload_label)}</text>')
        if message.direction == "input":
            yield _connector(left + width, row_y, module_edge, port_y)
        else:
            yield _connector(module_edge, port_y, left, row_y)
        yield '</g>'


def _parent_span(parents):
    """Measure sibling boxes and their intervening gaps."""
    return sum(parent.span for parent in parents) + max(0, len(parents) - 1) * PADDING


def _inheritance(parents, center_x, top, child):
    """Draw ancestors above their children with hollow arrows pointing to the bases."""
    left = center_x - _parent_span(parents) // 2
    for parent in parents:
        middle = left + parent.span // 2
        left += parent.span + PADDING
        parent_top = top - BASE_PITCH
        yield from _inheritance(parent.parents, middle, parent_top, parent.name)
        label = escape(f"{child} inherits from {parent.name}. Open {parent.name} documentation in a new tab")
        yield (f'<a class="base" href="{escape(parent.href)}" target="_blank" rel="noopener noreferrer" '
               f'aria-label="{label}"><title>{label}</title>')
        yield (f'<rect x="{middle - parent.width // 2}" y="{parent_top}" '
               f'width="{parent.width}" height="{BASE_HEIGHT}" rx="5"/>')
        yield f'<text x="{middle}" y="{parent_top + 19}">{escape(parent.name)}</text></a>'
        yield (f'<path class="inheritance" d="M{center_x} {top} V{top - 7} H{middle} '
               f'V{top - 12} m-5 0 l5 -8 5 8 Z"/>')


def render_module_svg(module_name: str, module_type: Optional[str], messages: list[ModuleMessage],
                      parents: tuple[BaseClass, ...] = ()) -> bytes:
    """Return UTF-8 SVG bytes for a module, its message ports and any documented bases."""
    inputs = [message for message in messages if message.direction == "input"]
    outputs = [message for message in messages if message.direction == "output"]
    rows = max(len(inputs), len(outputs))
    input_width = _column_width(inputs)
    output_width = _column_width(outputs)
    module_width = max(168, _text_width(module_name, 17) + 32)
    module_height = max(80, (rows - 1) * PORT_PITCH + 34)

    # Leave more routing space for the outermost curves on busy sides.
    module_left = PADDING + (input_width + 50 + 6 * len(inputs) if inputs else 0)
    module_right = module_left + module_width
    output_left = module_right + (50 + 6 * len(outputs) if outputs else 0)
    width = output_left + output_width + PADDING
    height = max(module_height, (rows - 1) * ROW_PITCH + MESSAGE_HEIGHT) + 2 * PADDING
    center_x = module_left + module_width // 2
    center_y = height // 2
    # Use the space between the columns first. Extend the canvas only above
    # the existing diagram, leaving every message and its port in place.
    module_top = center_y - module_height // 2
    span = _parent_span(parents)
    stack_bottom = module_top if span <= module_width + 48 else PADDING
    stack_height = BASE_PITCH * max((parent.depth for parent in parents), default=0)
    extra = max(0, stack_height + PADDING - stack_bottom)
    left = min(0, center_x - span // 2 - PADDING)
    width = max(width, center_x + (span + 1) // 2 + PADDING) - left
    height += extra

    style = MODULE_TYPE_STYLES.get(module_type, NEUTRAL_STYLE)
    label = f"{module_type.upper()} MODULE" if module_type in MODULE_TYPE_STYLES else "MODULE"
    name = escape(module_name)
    role = "group" if parents else "img"
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="{left} {-extra} {width} {height}" role="{role}" id="dark">',
        f'<title>{name} module input and output messages</title>',
        f'<style>{_stylesheet(style, bool(parents))}</style>',
        *_inheritance(parents, center_x, stack_bottom, module_name),
        *_column(inputs, PADDING, input_width, module_left, center_y),
        '<g text-anchor="middle">',
        f'<rect class="module" x="{module_left}" y="{center_y - module_height // 2}" '
        f'width="{module_width}" height="{module_height}" rx="9"/>',
        f'<text class="language" x="{center_x}" y="{center_y - 10}">{label}</text>',
        f'<text class="module-name" x="{center_x}" y="{center_y + 15}">{name}</text>',
        '</g>',
        *_column(outputs, output_left, output_width, module_right, center_y),
        '</svg>',
    ]
    if stack_bottom < module_top:
        elements.insert(-1, f'<path class="inheritance" d="M{center_x} {module_top} V{stack_bottom}"/>')
    return "\n".join(elements).encode("utf-8")
