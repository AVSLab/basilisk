/*
 * ISC License
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/* Enhance opt-in figures and scaled message diagrams. Without native dialogs
 * the original image links and inline interactive diagrams remain usable.
 */
(() => {
    "use strict";

    function button(text, label, action) {
        const control = document.createElement("button");
        control.type = "button";
        control.textContent = text;
        control.setAttribute("aria-label", label);
        control.addEventListener("click", action);
        return control;
    }

    function addDiagramControls(diagram) {
        // Keep a way past the ports even when expansion is unavailable.
        const container = diagram.closest(".bsk-flow-stage") || diagram;
        const controls = document.createElement("div");
        controls.className = "bsk-flow-controls";
        container.before(controls);
        if (diagram.matches(".bsk-module-io")) return controls;

        const end = document.createElement("span");
        end.className = "bsk-flow-end";
        end.tabIndex = -1;
        end.textContent = "End of diagram";
        const skip = button("Skip diagram", "Skip diagram: " + diagram.getAttribute("aria-label"), () => end.focus());
        skip.className = "bsk-skip-flow";
        controls.append(skip);
        container.after(end);
        return controls;
    }

    function offerExpansion(diagram, control) {
        const controls = addDiagramControls(diagram);
        controls.prepend(control);
        function update() {
            if (diagram.closest("dialog")) return;
            control.hidden = diagram.clientWidth >= Number(diagram.dataset.naturalWidth);
        }
        update();
        if (typeof ResizeObserver !== "undefined") {
            new ResizeObserver(update).observe(diagram);
        }
    }

    function showDiagram(viewer, toolbar, closeButton, diagram) {
        const scroll = document.createElement("div");
        scroll.className = "bsk-flow-scroll";
        scroll.tabIndex = 0;
        const stage = diagram.closest(".bsk-flow-stage");
        const expanded = stage ? diagram : diagram.cloneNode(true);
        viewer.classList.add("bsk-flow-viewer");
        const center = () => {
            const target = expanded.shadowRoot?.querySelector(".current");
            if (target) {
                const rect = target.getBoundingClientRect();
                const view = scroll.getBoundingClientRect();
                scroll.scrollLeft += rect.left - view.left + (rect.width - view.width) / 2;
                scroll.scrollTop += rect.top - view.top + (rect.height - view.height) / 2;
            } else {
                scroll.scrollLeft = (scroll.scrollWidth - scroll.clientWidth) / 2;
            }
        };
        if (stage) {
            // Move the live diagram and its panel together to retain the current
            // selection and avoid loading a second copy of a large SVG.
            const placeholder = stage.cloneNode(false);
            placeholder.classList.add("bsk-flow-placeholder");
            placeholder.style.setProperty("--flow-height", stage.offsetHeight + "px");
            stage.replaceWith(placeholder);
            stage.prepend(scroll);
            scroll.append(expanded);
            viewer.replaceChildren(toolbar, stage);

            // Print at the original position without disturbing focus, zoom or selection.
            function beforePrint() {
                const copy = diagram.cloneNode(false);
                copy.style.width = diagram.dataset.naturalWidth + "px";
                copy.attachShadow({mode: "open"}).append(diagram.shadowRoot.querySelector("svg").cloneNode(true));
                placeholder.replaceChildren(copy);
            }
            const afterPrint = () => placeholder.replaceChildren();
            window.addEventListener("beforeprint", beforePrint);
            window.addEventListener("afterprint", afterPrint);
            viewer.addEventListener("close", () => {
                window.removeEventListener("beforeprint", beforePrint);
                window.removeEventListener("afterprint", afterPrint);
                expanded.style.width = diagram.dataset.naturalWidth + "px";
                scroll.replaceWith(expanded);
                placeholder.replaceWith(stage);
            }, {once: true});
        } else {
            expanded.addEventListener("load", center, {once: true});
            scroll.append(expanded);
            viewer.replaceChildren(toolbar, scroll);
        }

        const width = Number(diagram.dataset.naturalWidth);
        let zoom = 1;
        const smaller = button("−", "Zoom out", () => resize(zoom - 0.25));
        const reset = button("100%", "100% zoom, reset to 100%", () => resize(1));
        reset.title = "Reset zoom";
        const larger = button("+", "Zoom in", () => resize(zoom + 0.25));
        toolbar.replaceChildren(smaller, reset, larger, closeButton);
        expanded.style.width = width + "px";
        return center;

        function resize(scale) {
            // Keep the same point in view when zooming into a long diagram.
            const x = scroll.clientWidth / 2;
            const y = scroll.clientHeight / 2;
            const left = (scroll.scrollLeft + Math.min(x, width * zoom / 2)) / zoom;
            const top = (scroll.scrollTop + y) / zoom;
            zoom = scale;
            expanded.style.width = width * zoom + "px";
            scroll.scrollLeft = left * zoom - x;
            scroll.scrollTop = top * zoom - y;
            smaller.disabled = zoom <= 0.25;
            larger.disabled = zoom >= 3;
            reset.textContent = Math.round(zoom * 100) + "%";
            reset.setAttribute("aria-label", reset.textContent + " zoom, reset to 100%");
        }
    }

    function initialize() {
        const links = document.querySelectorAll(".bsk-enlarge a.image-reference");
        const diagrams = document.querySelectorAll(
            ".bsk-message-flow[data-natural-width], object.bsk-module-io[data-natural-width]"
        );
        if (!links.length && !diagrams.length) return;
        if (typeof HTMLDialogElement === "undefined" || typeof HTMLDialogElement.prototype.showModal !== "function") {
            diagrams.forEach((diagram) => {
                if (!diagram.matches(".bsk-module-io")) {
                    addDiagramControls(diagram);
                    return;
                }
                const link = document.createElement("a");
                link.href = diagram.data;
                link.target = "_blank";
                link.rel = "noopener noreferrer";
                link.textContent = "Open full-size diagram ↗";
                offerExpansion(diagram, link);
            });
            return;
        }

        // Native modal dialogs provide Escape handling and keep focus inside.
        const viewer = document.createElement("dialog");
        viewer.className = "bsk-image-viewer";
        const toolbar = document.createElement("div");
        toolbar.className = "bsk-image-viewer-toolbar";
        const closeButton = button("Close \u00d7", "Close enlarged image", () => viewer.close());
        closeButton.autofocus = true;
        document.body.append(viewer);
        let opener;

        function open(control, label) {
            opener = control;
            viewer.setAttribute("aria-label", label);
            viewer.showModal();
            document.documentElement.classList.add("bsk-image-viewer-open");
        }

        viewer.addEventListener("click", (event) => {
            const bounds = viewer.getBoundingClientRect();
            if (event.target === viewer && (event.clientX < bounds.left
                    || event.clientX > bounds.right || event.clientY < bounds.top
                    || event.clientY > bounds.bottom)) {
                viewer.close();
            }
        });
        viewer.addEventListener("close", () => {
            document.documentElement.classList.remove("bsk-image-viewer-open");
            viewer.classList.remove("bsk-flow-viewer");
            toolbar.replaceChildren();
            viewer.replaceChildren();
            opener.focus({preventScroll: true});
        });

        links.forEach((link) => {
            const image = link.querySelector("img");
            if (!image) {
                return;
            }
            link.setAttribute("aria-haspopup", "dialog");
            link.setAttribute("aria-label", `Enlarge image: ${image.alt}`);
            link.addEventListener("click", (event) => {
                // Preserve standard modified-click/open-in-new-tab behavior.
                if (event.button !== 0 || event.ctrlKey || event.metaKey
                        || event.shiftKey || event.altKey) {
                    return;
                }
                event.preventDefault();
                const enlargedImage = document.createElement("img");
                enlargedImage.src = link.href;
                enlargedImage.alt = image.alt;
                toolbar.replaceChildren(closeButton);
                viewer.replaceChildren(toolbar, enlargedImage);
                open(link, image.alt || "Enlarged image");
            });
        });

        diagrams.forEach((diagram) => {
            const label = diagram.getAttribute("aria-label");
            const expand = button("⤢  Expand diagram", "Expand diagram: " + label, () => {
                const center = showDiagram(viewer, toolbar, closeButton, diagram);
                open(expand, label);
                center();
            });
            expand.className = "bsk-expand-flow";
            expand.setAttribute("aria-haspopup", "dialog");
            offerExpansion(diagram, expand);
        });
    }

    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", initialize, {once: true});
    } else {
        initialize();
    }
})();
