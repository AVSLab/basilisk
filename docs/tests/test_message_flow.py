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

"""Exercise the generated simulation and module diagrams in an isolated, headless browser."""

from pathlib import Path
import re
import shutil
import subprocess

import pytest


HTML = Path(__file__).resolve().parents[1] / "build/html"


def _check_diagram(tmp_path, checks, setup="", *, module=False):
    """Run browser assertions on the built diagram with an optional setup script."""
    if module:
        page = HTML / "Documentation/simulation/environment/magneticFieldWMM/magneticFieldWMM.html"
    else:
        page = HTML / "examples/BskSim/scenarios/scenario_FeedbackRW.html"
    if not page.exists():
        pytest.skip("Build the HTML documentation before running the browser test.")
    browsers = ("google-chrome", "chromium", "chromium-browser", "chrome",
                "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")
    chrome = next(filter(None, map(shutil.which, browsers)), None)
    if not chrome:
        pytest.skip("Install Chrome or Chromium to run the browser test.")

    # Load only the built figure and its local assets, so the test needs no web
    # server, external content or access to the user's browser profile.
    html = page.read_text(encoding="utf8")
    assert html.index("js/message-flow.js") < html.index("js/image-viewer.js")
    if module:
        diagram, = re.findall(r'<object [^>]*class="bsk-module-io".*?</object>', html, re.S)
        figure = diagram + f'<section style="width:1000px">{diagram}</section>'
    else:
        figure, = re.findall(r'<template class="bsk-flow-template">.*?</object>', html, re.S)
    test = tmp_path / "flow.html"
    test.write_text(f"""<!doctype html>
<meta charset="utf-8">
<base href="{page.as_uri()}">
<link rel="stylesheet" href="{(HTML / '_static/css/theme.css').as_uri()}">
<link rel="stylesheet" href="{(HTML / '_static/css/custom.css').as_uri()}">
<script>{setup}</script>
<script src="{(HTML / '_static/js/message-flow.js').as_uri()}"></script>
<script src="{(HTML / '_static/js/image-viewer.js').as_uri()}"></script>
<main class="rst-content" style="width:700px">{figure}</main>
""" + """
<script>
document.addEventListener("DOMContentLoaded", () => {
    function check(condition, message) {
        if (!condition) throw new Error(message);
    }
    try {
        const stage = document.querySelector(".bsk-flow-stage");
        const expand = document.querySelector(".bsk-expand-flow");
        const skip = document.querySelector(".bsk-skip-flow");
""" + checks + """
        document.body.textContent = "Passed";
    } catch (error) {
        document.body.textContent = error.message;
    }
});
</script>
""", encoding="utf8")
    # Reduced motion makes jumps synchronous so we can check the destination immediately.
    result = subprocess.run(
        [chrome, "--headless", "--force-prefers-reduced-motion", "--disable-background-networking", "--no-first-run",
         f"--user-data-dir={tmp_path / 'profile'}", "--window-size=1200,750", "--dump-dom", test.as_uri()],
        capture_output=True, check=True, text=True, timeout=30,  # [s]
    )
    assert "<body>Passed</body>" in result.stdout, result.stdout[-500:]


def test_expand_module_diagram(tmp_path):
    """Make a scaled diagram readable and retain native class links at every zoom."""
    _check_diagram(tmp_path, """
        const original = document.querySelector("main > object.bsk-module-io");
        const width = Number(original.dataset.naturalWidth);
        check(width > original.clientWidth && !expand.hidden, "Offer expansion in the narrower column");
        check(document.querySelector("section .bsk-expand-flow").hidden, "Keep full-size diagrams uncluttered");
        check(!skip, "Only simulation diagrams need a port skip control");
        expand.click();
        const dialog = document.querySelector("dialog[open]");
        const copy = dialog.querySelector("object.bsk-module-io");
        check(copy.data === original.data && copy.clientWidth === width, "Open the same linked SVG at full size");
        dialog.querySelector('button[aria-label="Zoom in"]').click();
        check(copy.clientWidth === Math.round(width * 1.25), "Zoom the linked diagram");
        dialog.querySelector('button[aria-label="Close enlarged image"]').click();
        check(!dialog.open && original.clientWidth < width, "Preserve the original inline diagram");
    """, module=True)


def test_module_without_dialog(tmp_path):
    """Provide a full-size link when native dialogs are unavailable."""
    _check_diagram(tmp_path, """
        const original = document.querySelector("main > object.bsk-module-io");
        const link = document.querySelector(".bsk-flow-controls a");
        check(!expand && !link.hidden && link.href === original.data, "Offer the full-size SVG");
        check(link.target === "_blank" && link.relList.contains("noopener"), "Open safely in a new tab");
        check(document.querySelector("section .bsk-flow-controls a").hidden, "Hide unneeded links");
    """, setup="HTMLDialogElement.prototype.showModal = undefined;", module=True)


def test_skip_without_dialog(tmp_path):
    """Keep the keyboard shortcut when the browser only supports the inline view."""
    _check_diagram(tmp_path, """
        check(!expand, "Do not offer a dialog when showModal is unavailable");
        skip.focus();
        skip.click();
        check(document.activeElement === stage.nextElementSibling, "Skip must work without a dialog");
    """, setup="HTMLDialogElement.prototype.showModal = undefined;")


def test_message_flow_interactions(tmp_path):
    """Follow a shared signal in both directions and keep the selected port in view."""
    _check_diagram(tmp_path, """
        const root = stage.querySelector(".bsk-message-flow").shadowRoot;
        const panel = document.querySelector(".bsk-flow-panel");
        const card = name => root.querySelector('.card[data-name="' + name + '"]');
        const port = (name, field) => card(name).querySelector('.port[data-name="' + field + '"]');
        const key = (node, key) => node.dispatchEvent(new KeyboardEvent("keydown", {key, bubbles: true}));
        check(!expand.hidden && expand.getBoundingClientRect().bottom <= stage.getBoundingClientRect().top,
              "Expansion must be offered above a scaled diagram");
        check(expand.compareDocumentPosition(stage) & Node.DOCUMENT_POSITION_FOLLOWING,
              "Keyboard users must reach Expand before the ports");
        const expandLeft = expand.getBoundingClientRect().left;
        skip.focus();
        check(expand.getBoundingClientRect().left === expandLeft, "Skip must not move the expansion control");
        skip.click();
        check(document.activeElement === stage.nextElementSibling, "Skip must move focus past the diagram");
        expand.focus();
        expand.click();
        const view = document.querySelector(".bsk-flow-scroll");
        function visible(port) {
            const bounds = port.getBoundingClientRect();
            const viewport = view.getBoundingClientRect();
            return bounds.left >= viewport.left && bounds.right <= viewport.left + view.clientWidth
                && bounds.top >= viewport.top && bounds.bottom <= viewport.top + view.clientHeight;
        }
        function jumpTo(name, target) {
            check(!visible(target), "Expected an off-screen destination for " + name);
            const jump = Array.from(panel.querySelectorAll(".bsk-flow-jump")).find(
                button => button.textContent.includes(name));
            check(jump, "Missing route to " + name);
            jump.click();
            check(root.activeElement === target && target.matches(".current"), "Failed to select " + name);
            check(visible(target), "Jump left " + name + " outside the viewport");
        }
        const speed = port("RWA", "rwSpeedOutMsg");
        const reader = port("mrpFeedbackRWs", "rwSpeedsInMsg");
        const other = port("rate_servo", "rwSpeedsInMsg");
        const header = card("mrpFeedbackRWs").querySelector(".header");
        const repeated = root.querySelectorAll('.card[data-name="trackingError"]');
        check(repeated.length > 1, "Expected multiple trackingError instances");
        for (const instance of repeated) {
            const name = instance.dataset.order + " trackingError";
            const input = instance.querySelector('.port[data-name="attNavInMsg"]');
            check(instance.querySelector("a.header").getAttribute("aria-label").startsWith(name + ", "),
                  "Missing instance in the guide link for " + name);
            check(input.getAttribute("aria-label") === name + ".attNavInMsg, NavAttMsgPayload",
                  "Missing instance or payload in the port label for " + name);
        }
        speed.focus();
        header.dispatchEvent(new MouseEvent("mouseenter"));
        check(speed.matches(".active") && reader.matches(".active") && !other.matches(".active"),
              "Module hover must exclude other readers");
        check(Number(getComputedStyle(other).opacity) < 1, "Dim unrelated ports on screen");
        header.dispatchEvent(new MouseEvent("mouseleave"));
        check(other.matches(".active") && getComputedStyle(other).opacity === "1",
              "Restore the full signal after hover");
        jumpTo("mrpFeedbackRWs.rwSpeedsInMsg", reader);
        const zoomIn = document.querySelector('button[aria-label="Zoom in"]');
        zoomIn.click();
        const width = root.host.clientWidth;
        const position = [view.scrollLeft, view.scrollTop];
        window.dispatchEvent(new Event("beforeprint"));
        const placeholder = document.querySelector("main .bsk-flow-placeholder");
        const copy = placeholder.querySelector(".bsk-message-flow");
        check(copy.shadowRoot.querySelectorAll(".port").length === root.querySelectorAll(".port").length
              && copy.style.width === root.host.dataset.naturalWidth + "px", "Print the whole diagram at page width");
        window.dispatchEvent(new Event("afterprint"));
        check(!placeholder.childElementCount && stage.closest("dialog[open]") && reader.matches(".current")
              && root.activeElement === reader && root.host.clientWidth === width
              && view.scrollLeft === position[0] && view.scrollTop === position[1],
              "Printing must preserve selection, focus, zoom and scroll position");
        document.querySelector('button[aria-label="Zoom out"]').click();
        jumpTo("RWA.rwSpeedOutMsg", speed);
        key(speed, "Enter");
        check(panel.contains(document.activeElement), "Enter must focus the panel");
        key(document.activeElement, "Escape");
        check(panel.hidden && root.activeElement === speed && !root.querySelector(".current"),
              "Escape must restore focus without reopening the panel");

        const planet = port("SpiceInterfaceData", "planetStateOutMsgs[2]");
        view.scrollTop += planet.getBoundingClientRect().bottom - view.getBoundingClientRect().bottom + 8;
        planet.focus({preventScroll: true});
        const bounds = planet.getBoundingClientRect();
        check(!panel.hidden && bounds.top >= view.getBoundingClientRect().top
              && bounds.bottom <= view.getBoundingClientRect().bottom + 1,
              "Opening the panel hid the selected port");
        const close = panel.querySelector(".bsk-clear-flow");
        close.focus();
        close.click();
        check(panel.hidden && root.activeElement === planet, "Close must return focus to the port");
        port("mrpFeedbackRWs", "cmdTorqueOutMsg").focus();
        check(panel.textContent.includes("No direct subscriber shown"), "Check gateway author status");
    """)
