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

/* Enhance only the local diagrams prepared by the Sphinx extension. */
(() => {
    "use strict";

    function element(tag, className, text) {
        const node = document.createElement(tag);
        node.className = className;
        if (text) node.textContent = text;
        return node;
    }

    function endpoint(port) {
        const card = port.closest(".card").dataset;
        return card.order ? card.order + " " + card.name + "." + port.dataset.name : card.name;
    }

    function locate(port) {
        port.focus({preventScroll: true});
        const behavior = matchMedia("(prefers-reduced-motion: reduce)").matches ? "instant" : "smooth";
        const scroller = port.getRootNode().host.closest(".bsk-flow-scroll");
        if (scroller) {
            const rect = port.getBoundingClientRect();
            const view = scroller.getBoundingClientRect();
            scroller.scrollTo({
                left: scroller.scrollLeft + rect.left - view.left + (rect.width - view.width) / 2,
                top: scroller.scrollTop + rect.top - view.top + (rect.height - view.height) / 2,
                behavior
            });
        } else {
            port.scrollIntoView({block: "center", inline: "nearest", behavior});
        }
        port.classList.add("arrived");
    }

    function details(panel, port, connected, dismiss, navigate) {
        const heading = element("div", "bsk-flow-heading");
        const data = port.dataset;
        const payload = element(data.guide ? "a" : "span", "bsk-payload", data.payload);
        if (data.guide) {
            payload.href = data.guide;
            payload.target = "_blank";
            payload.rel = "noopener noreferrer";
            payload.title = "Open payload definition in a new tab";
            payload.append(" ↗");
        }
        const close = element("button", "bsk-clear-flow", "×");
        close.type = "button";
        close.setAttribute("aria-label", "Clear message selection");
        close.addEventListener("click", dismiss);
        heading.append(element("strong", "", data.name), payload, close);

        const routes = element("div", "bsk-flow-routes");
        const groups = new Map();
        function add(role, target, card = target.closest(".card").dataset) {
            if (!groups.has(role)) {
                const group = element("div", "bsk-flow-group");
                group.append(element("span", "bsk-flow-role", role));
                groups.set(role, group);
            }
            const jump = element("button", "bsk-flow-jump");
            jump.type = "button";
            jump.title = "Go to " + endpoint(target);
            if (card.order) jump.append(element("span", "bsk-flow-number", card.order));
            const name = element("span", "bsk-flow-name", card.name);
            if (role === "Recorder") name.textContent = card.name.replace(/^Rec:/, "");
            else if (card.order) name.append(".", document.createElement("wbr"), target.dataset.name);
            const timing = card.task ? card.task.replace("    ", " · ") : "Stand-alone message";
            jump.append(name, element("span", "bsk-flow-timing", timing));
            jump.addEventListener("click", () => navigate(target));
            groups.get(role).append(jump);
        }

        for (const target of connected) {
            const info = target.dataset;
            const recorder = target.closest(".card").querySelector(".recorder");
            add(recorder ? "Recorder" : info.direction === "input" ? "Subscriber" : "Publisher", target);
            for (const mark of target.querySelectorAll("desc[data-order]")) {
                add("Recorder", target, mark.dataset);
            }
        }
        for (const role of ["Publisher", "Subscriber", "Recorder"]) {
            if (groups.has(role)) routes.append(groups.get(role));
        }
        panel.replaceChildren(heading, routes);
        if (data.status) {
            panel.append(element("span", "bsk-flow-status", data.status));
        }
        panel.hidden = false;
    }

    function enhance(template) {
        const fallback = template.nextElementSibling;
        const svg = template.content.querySelector("svg");
        if (!svg || !fallback?.matches("object.bsk-message-flow")) return;

        // Isolate SVG styles from the theme. No access to a child document is
        // required, even when a browser treats local files as separate origins.
        const stage = element("div", "bsk-flow-stage");
        const diagram = element("div", "bsk-message-flow");
        diagram.dataset.naturalWidth = fallback.dataset.naturalWidth;
        diagram.setAttribute("aria-label", fallback.getAttribute("aria-label"));
        diagram.setAttribute("role", "group");
        diagram.style.width = diagram.dataset.naturalWidth + "px";
        diagram.attachShadow({mode: "open"}).append(svg);
        svg.setAttribute("aria-label", fallback.getAttribute("aria-label"));
        const panel = element("section", "bsk-flow-panel");
        panel.setAttribute("aria-label", "Message details");
        panel.setAttribute("aria-live", "polite");
        panel.hidden = true;
        stage.append(diagram, panel);
        fallback.replaceWith(stage);
        template.remove();

        const ports = Array.from(svg.querySelectorAll(".port"));
        const paths = svg.querySelectorAll(".port, .edge");
        let selected = null;

        function highlight(header) {
            svg.classList.toggle("tracing", Boolean(header || selected));
            const direct = header && "m" + header.parentNode.dataset.order;
            for (const path of paths) {
                const signal = path.dataset.signal;
                const active = header ? path.classList.contains(direct)
                    : path === selected || (signal && signal === selected?.dataset.signal);
                path.classList.toggle("active", Boolean(active));
                path.classList.toggle("current", !header && path === selected);
            }
        }

        function clear(restoreFocus = false) {
            // Focus while this is still the selected port so the focus handler
            // cannot immediately reopen the panel being dismissed.
            if (restoreFocus) selected?.focus({preventScroll: true});
            selected?.setAttribute("aria-pressed", "false");
            selected = null;
            highlight();
            panel.hidden = true;
            panel.replaceChildren();
        }

        function select(port, jump = false) {
            if (port !== selected) {
                selected?.setAttribute("aria-pressed", "false");
                selected = port;
                port.setAttribute("aria-pressed", "true");
                highlight();
                const signal = port.dataset.signal;
                const connected = signal ? ports.filter(p => p.dataset.signal === signal) : [port];
                details(panel, port, connected, () => clear(true), target => select(target, true));
            } else if (!jump) {
                return;
            }
            if (jump) {
                locate(port);
                return;
            }

            // Measure after the panel has taken its share of the dialog height.
            // Only move the diagram if the selected row is no longer visible.
            const scroller = diagram.closest(".bsk-flow-scroll");
            const rect = port.getBoundingClientRect();
            if (scroller) {
                const view = scroller.getBoundingClientRect();
                if (rect.bottom > view.bottom || rect.top < view.top) {
                    port.scrollIntoView({block: "nearest", inline: "nearest"});
                }
            } else if (rect.bottom > panel.getBoundingClientRect().top) {
                port.scrollIntoView({block: "center", inline: "nearest"});
            }
        }

        for (const port of ports) {
            port.setAttribute("tabindex", "0");
            port.setAttribute("role", "button");
            port.setAttribute("aria-pressed", "false");
            port.setAttribute("aria-label", endpoint(port) + ", " + port.dataset.payload);
            port.addEventListener("focus", () => select(port));
            port.addEventListener("click", () => select(port));
            port.addEventListener("keydown", event => {
                if (event.key === "Enter" || event.key === " ") {
                    event.preventDefault();
                    select(port);
                    panel.querySelector("a, .bsk-flow-jump")?.focus();
                }
            });
            port.addEventListener("animationend", () => port.classList.remove("arrived"));
        }
        for (const header of svg.querySelectorAll(".header")) {
            header.addEventListener("mouseenter", () => highlight(header));
            header.addEventListener("mouseleave", () => highlight());
            header.addEventListener("focus", () => highlight(header));
            header.addEventListener("blur", () => highlight());
        }
        svg.addEventListener("click", event => {
            if (!event.target.closest(".port, .header")) clear();
        });
        stage.addEventListener("keydown", event => {
            if (event.key === "Escape" && selected) {
                event.preventDefault();
                clear(true);
            }
        });
    }

    function initialize() {
        if (Element.prototype.attachShadow) {
            document.querySelectorAll("template.bsk-flow-template").forEach(enhance);
        }
    }
    if (document.readyState === "loading") {
        document.addEventListener("DOMContentLoaded", initialize, {once: true});
    } else {
        initialize();
    }
})();
