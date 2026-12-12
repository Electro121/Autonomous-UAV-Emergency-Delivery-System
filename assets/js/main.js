/* Autonomous Emergency Supply Delivery UAV: site behaviour.
   Vanilla JS, no dependencies. */
(function () {
  "use strict";
  document.documentElement.classList.add("js");

  /* ---------- GitHub repository link ----------
     On GitHub Pages (https://<user>.github.io/<repo>/) the link to the source
     repository is worked out automatically. Anywhere else, edit REPO_URL. */
  var REPO_URL = "https://github.com/YOUR-USERNAME/YOUR-REPO";
  (function setRepoLinks() {
    var host = location.hostname;
    var url = REPO_URL;
    if (/\.github\.io$/i.test(host)) {
      var user = host.split(".")[0];
      var seg = location.pathname.split("/").filter(Boolean)[0];
      url = "https://github.com/" + user + "/" + (seg && !/\.html?$/.test(seg) ? seg : host);
    }
    document.querySelectorAll("[data-repo]").forEach(function (a) { a.href = url; });
  })();

  var y = document.getElementById("year");
  if (y) y.textContent = new Date().getFullYear();

  /* ---------- Nav ---------- */
  var nav = document.querySelector(".nav");
  var toggle = document.querySelector(".nav__toggle");
  var links = document.getElementById("nav-links");
  function onScroll() { nav.classList.toggle("is-scrolled", window.scrollY > 10); }
  window.addEventListener("scroll", onScroll, { passive: true }); onScroll();
  toggle.addEventListener("click", function () {
    var open = toggle.getAttribute("aria-expanded") === "true";
    toggle.setAttribute("aria-expanded", String(!open));
    toggle.setAttribute("aria-label", open ? "Open menu" : "Close menu");
    links.classList.toggle("is-open", !open);
  });
  links.addEventListener("click", function (e) {
    if (e.target.tagName === "A") { links.classList.remove("is-open"); toggle.setAttribute("aria-expanded", "false"); }
  });

  /* Active section highlight */
  if ("IntersectionObserver" in window) {
    var map = {};
    links.querySelectorAll("a").forEach(function (a) { map[a.getAttribute("href").slice(1)] = a; });
    var spy = new IntersectionObserver(function (entries) {
      entries.forEach(function (en) {
        if (en.isIntersecting && map[en.target.id]) {
          Object.keys(map).forEach(function (k) { map[k].classList.remove("is-active"); });
          map[en.target.id].classList.add("is-active");
        }
      });
    }, { rootMargin: "-45% 0px -50% 0px" });
    Object.keys(map).forEach(function (id) { var s = document.getElementById(id); if (s) spy.observe(s); });

    var rev = new IntersectionObserver(function (entries) {
      entries.forEach(function (en) { if (en.isIntersecting) { en.target.classList.add("is-in"); rev.unobserve(en.target); } });
    }, { rootMargin: "0px 0px -8% 0px" });
    document.querySelectorAll(".reveal").forEach(function (el) { rev.observe(el); });
  } else {
    document.querySelectorAll(".reveal").forEach(function (el) { el.classList.add("is-in"); });
  }

  /* ---------- Lightweight YouTube embeds ----------
     Only a thumbnail loads at first; the player loads when clicked. */
  document.querySelectorAll(".yt").forEach(function (btn) {
    btn.addEventListener("click", function () {
      var f = document.createElement("iframe");
      f.src = "https://www.youtube-nocookie.com/embed/" + btn.dataset.id + "?autoplay=1&rel=0&modestbranding=1";
      f.title = btn.dataset.title || "YouTube video";
      f.allow = "accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share";
      f.allowFullscreen = true;
      f.referrerPolicy = "strict-origin-when-cross-origin";
      btn.replaceWith(f);
      f.focus();
    });
  });

  /* ---------- Precision-landing stepper ---------- */
  var lander = document.querySelector(".lander");
  if (lander) {
    var tabs = lander.querySelectorAll("[data-go]");
    var panels = lander.querySelectorAll("[data-panel]");
    var playBtn = lander.querySelector(".lander__play");
    var timer = null;
    function go(n) {
      lander.dataset.step = n;
      tabs.forEach(function (t) { t.setAttribute("aria-selected", String(t.dataset.go == n)); });
      panels.forEach(function (p) { p.hidden = p.dataset.panel != n; });
    }
    function stop() { clearInterval(timer); timer = null; playBtn.textContent = "▶ Play all steps"; }
    tabs.forEach(function (t) { t.addEventListener("click", function () { stop(); go(t.dataset.go); }); });
    playBtn.addEventListener("click", function () {
      if (timer) { stop(); return; }
      var n = 1; go(n); playBtn.textContent = "❚❚ Pause";
      timer = setInterval(function () { n = n % 4 + 1; go(n); if (n === 4) stop(); }, 2600);
    });
  }

  /* ---------- Simulation chart (report Table 4.1, RMS degrees) ---------- */
  var DATA = [
    { label: "Landing, clean camera", roll: [0.99, 3.79], pitch: [1.15, 1.37] },
    { label: "Landing, noisy camera", roll: [0.84, null], pitch: [1.08, null] },
    { label: "Hover, still air", roll: [0.135, 0.98], pitch: [0.51, 0.29] },
    { label: "Wind, 15 m/s", roll: [1.99, 3.59], pitch: [8.15, 3.15] }
  ];
  var body = document.getElementById("chart-body");
  var chart = document.querySelector(".chart");
  function bar(cls, v, max) {
    if (v === null) return '<div class="bar ' + cls + ' bar--fail"><i style="width:0"></i>failed to land</div>';
    return '<div class="bar ' + cls + '"><i style="width:' + (v / max * 82).toFixed(1) + '%"></i>' + v + '°</div>';
  }
  function draw(metric) {
    var max = Math.max.apply(null, DATA.map(function (d) { return Math.max(d[metric][0] || 0, d[metric][1] || 0); }));
    body.innerHTML = DATA.map(function (d) {
      return '<div class="row"><div class="row__label">' + d.label + '</div><div class="bars">' +
        bar("bar--m", d[metric][0], max) + bar("bar--v", d[metric][1], max) + "</div></div>";
    }).join("");
  }
  if (body && chart) {
    draw("roll");
    chart.querySelectorAll(".chart__toggle button").forEach(function (b) {
      b.addEventListener("click", function () {
        chart.querySelectorAll(".chart__toggle button").forEach(function (x) { x.setAttribute("aria-pressed", String(x === b)); });
        draw(b.dataset.metric);
      });
    });
  }

  /* ---------- Gallery lightbox ---------- */
  var items = Array.prototype.slice.call(document.querySelectorAll(".gallery .g"));
  var lb = document.querySelector(".lightbox");
  if (items.length && lb) {
    var img = lb.querySelector("img"), cap = lb.querySelector("figcaption"), idx = 0, lastFocus = null;
    function show(i) {
      idx = (i + items.length) % items.length;
      var a = items[idx];
      img.src = a.getAttribute("href");
      img.alt = a.querySelector("img").alt;
      cap.textContent = a.dataset.caption || "";
    }
    function open(i) { lastFocus = document.activeElement; show(i); lb.hidden = false; document.body.style.overflow = "hidden"; lb.querySelector(".lightbox__close").focus(); }
    function close() { lb.hidden = true; document.body.style.overflow = ""; if (lastFocus) lastFocus.focus(); }
    items.forEach(function (a, i) { a.addEventListener("click", function (e) { e.preventDefault(); open(i); }); });
    lb.querySelector(".lightbox__close").addEventListener("click", close);
    lb.querySelector(".lightbox__prev").addEventListener("click", function () { show(idx - 1); });
    lb.querySelector(".lightbox__next").addEventListener("click", function () { show(idx + 1); });
    lb.addEventListener("click", function (e) { if (e.target === lb) close(); });
    document.addEventListener("keydown", function (e) {
      if (lb.hidden) return;
      if (e.key === "Escape") close();
      if (e.key === "ArrowLeft") show(idx - 1);
      if (e.key === "ArrowRight") show(idx + 1);
    });
  }
})();
