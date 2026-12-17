// Small enhancements only. The page reads fine without JavaScript.
(function () {
  "use strict";
  var root = document.documentElement;

  // Theme toggle. The initial theme is set by the inline script in <head>.
  var toggle = document.querySelector(".theme-toggle");
  if (toggle) {
    var label = toggle.querySelector(".theme-toggle__label");
    var sync = function () {
      var dark = root.getAttribute("data-theme") === "dark";
      toggle.setAttribute("aria-pressed", dark ? "true" : "false");
      if (label) label.textContent = dark ? "Light" : "Dark";
      var meta = document.querySelector('meta[name="theme-color"]');
      if (meta) meta.setAttribute("content", dark ? "#17191D" : "#FCFBF8");
    };
    sync();
    toggle.addEventListener("click", function () {
      var next = root.getAttribute("data-theme") === "dark" ? "light" : "dark";
      root.setAttribute("data-theme", next);
      try { localStorage.setItem("theme", next); } catch (e) {}
      sync();
    });
  }

  // Highlight the current section in the table of contents.
  var links = Array.prototype.slice.call(document.querySelectorAll(".toc a[href^='#']"));
  var byId = {};
  links.forEach(function (a) { byId[a.getAttribute("href").slice(1)] = a; });
  var sections = Object.keys(byId).map(function (id) { return document.getElementById(id); }).filter(Boolean);
  if ("IntersectionObserver" in window && sections.length) {
    var current = null;
    var io = new IntersectionObserver(function (entries) {
      entries.forEach(function (e) {
        if (e.isIntersecting) {
          if (current) current.removeAttribute("aria-current");
          current = byId[e.target.id];
          if (current) current.setAttribute("aria-current", "true");
        }
      });
    }, { rootMargin: "-15% 0px -75% 0px" });
    sections.forEach(function (s) { io.observe(s); });
  }

  // On small screens the contents list is a <details>; close it after a jump.
  var toc = document.querySelector("details.toc");
  if (toc) {
    toc.addEventListener("click", function (e) {
      if (e.target.closest("a") && window.matchMedia("(max-width: 1000px)").matches) toc.open = false;
    });
    var wide = window.matchMedia("(min-width: 1001px)");
    var setOpen = function () { toc.open = wide.matches; };
    setOpen();
    if (wide.addEventListener) wide.addEventListener("change", setOpen);
  }

  // YouTube: load the player only when asked (no third-party requests before that).
  document.querySelectorAll(".embed[data-youtube]").forEach(function (box) {
    var btn = box.querySelector("button");
    if (!btn) return;
    btn.addEventListener("click", function () {
      var f = document.createElement("iframe");
      f.src = "https://www.youtube-nocookie.com/embed/" + box.getAttribute("data-youtube") + "?autoplay=1&rel=0";
      f.title = btn.getAttribute("aria-label") || "YouTube video";
      f.allow = "accelerometer; autoplay; encrypted-media; picture-in-picture; fullscreen";
      f.allowFullscreen = true;
      box.innerHTML = "";
      box.appendChild(f);
    });
  });
})();

// Called by the KaTeX auto-render script once it has loaded.
function renderMath() {
  if (typeof renderMathInElement !== "function") return;
  renderMathInElement(document.querySelector("main"), {
    delimiters: [
      { left: "\\[", right: "\\]", display: true },
      { left: "\\(", right: "\\)", display: false }
    ],
    throwOnError: false
  });
}

// Deferred scripts run in order, so KaTeX and auto-render are ready by now (if the CDN answered).
renderMath();
