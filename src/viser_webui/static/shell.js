"use strict";
// viser_webui shell: the 3D view's source, the splitter, the tabs, and window.vw for your panel.js:
//   await vw.api("/api/path")             GET  -> JSON (throws Error(message) on an error reply)
//   await vw.api("/api/path", {...})      POST -> JSON (the session token is added)
//   vw.on("event", (data) => ...)         server-sent events (ui.publish(event, data) in Python)
//   vw.tab("name")                        show a tab (.vw-tabs [data-tab=name] / .vw-pane#tab-name); vw.onTab(fn)
//   vw.plot(canvas, series, opts)         a line plot: series [{name, color, xs, ys, dash?, width?}],
//                                         opts {xlabel, ylabel, ymin, ymax, ylog, hline: [{y, color, label}]}
//   vw.seg(el, value?)                    a .vw-seg's value (the data-v of its .on button), or set it
//   vw.viser                              the 3D view's iframe element
// Widgets for the Python components (viser_webui.components):
//   vw.views(el)                          camera presets as segmented buttons (Views: top, front, side, iso, extras)
//   vw.perfBadge(el)                      a compact pill: cycle time / budget, coloured, details on hover (PerfMonitor)
//   vw.perfPanel(el)                      cards: now (pills) and plots of cycle time vs budget, speed, latency, frames used
(function () {
  const token = document.querySelector('meta[name="vw-token"]').content;
  const frame = document.getElementById("vw-viser");
  const src = frame.dataset.viser;  // "/viser/" (proxied) or ":PORT" (viser on its own port)
  frame.src = src.startsWith(":") ? `${location.protocol}//${location.hostname}${src}/` : src;

  const handlers = {};
  let es = null;
  function attach(ev) {
    es.addEventListener(ev, (m) => { let d; try { d = JSON.parse(m.data); } catch { return; } for (const f of handlers[ev]) f(d); });
  }
  const tabFns = [];
  window.vw = {
    viser: frame,
    async api(path, body) {
      const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json", "X-Webui-Token": token },
                                              body: JSON.stringify(body) };
      const r = await fetch(path, opt);
      const j = await r.json().catch(() => ({}));
      if (!r.ok) throw new Error(j.error || r.statusText);
      return j;
    },
    on(ev, fn) {
      if (!handlers[ev]) { handlers[ev] = []; if (es) attach(ev); }
      handlers[ev].push(fn);
    },
    tab(name) {
      for (const b of document.querySelectorAll(".vw-tabs [data-tab]")) b.classList.toggle("on", b.dataset.tab === name);
      for (const p of document.querySelectorAll(".vw-pane")) p.classList.toggle("on", p.id === "tab-" + name);
      localStorage.setItem("vw-tab:" + document.title, name);
      for (const f of tabFns) f(name);
    },
    onTab(fn) { tabFns.push(fn); },
    seg(el, value) {
      if (value !== undefined) for (const b of el.querySelectorAll("button")) b.classList.toggle("on", b.dataset.v === String(value));
      const on = el.querySelector("button.on");
      return on ? on.dataset.v : null;
    },
    plot, views, perfBadge, perfPanel,
  };
  es = new EventSource("/api/events");

  // tabs: wired from the markup, the last one shown remembered
  const tabs = [...document.querySelectorAll(".vw-tabs [data-tab]")];
  for (const b of tabs) b.addEventListener("click", () => vw.tab(b.dataset.tab));
  if (tabs.length) {
    const last = localStorage.getItem("vw-tab:" + document.title);
    vw.tab(tabs.some((b) => b.dataset.tab === last) ? last : tabs[0].dataset.tab);
  }
  // segmented buttons: one on at a time (a "change" event on the .vw-seg)
  for (const s of document.querySelectorAll(".vw-seg")) s.addEventListener("click", (e) => {
    const b = e.target.closest("button"); if (!b || !s.contains(b)) return;
    vw.seg(s, b.dataset.v); s.dispatchEvent(new Event("change"));
  });
  // the top bar's height: the tabs stick below it
  const bar = document.querySelector(".vw-topbar");
  if (bar) new ResizeObserver(() => document.body.style.setProperty("--vw-topbar-h", bar.offsetHeight + "px")).observe(bar);

  // the splitter: drag to resize the panel (remembered)
  const sp = document.getElementById("vw-splitter"), body = document.body;
  const saved = Number(localStorage.getItem("vw-panel-width"));
  if (saved > 150) body.style.setProperty("--vw-panel", saved + "px");
  sp.addEventListener("pointerdown", (e) => {
    sp.setPointerCapture(e.pointerId); sp.classList.add("drag"); body.classList.add("vw-dragging");
    const move = (m) => body.style.setProperty("--vw-panel", Math.max(240, Math.min(window.innerWidth - 220, window.innerWidth - m.clientX)) + "px");
    const up = () => {
      sp.removeEventListener("pointermove", move); sp.removeEventListener("pointerup", up);
      sp.classList.remove("drag"); body.classList.remove("vw-dragging");
      localStorage.setItem("vw-panel-width", parseInt(getComputedStyle(body).getPropertyValue("--vw-panel")));
    };
    sp.addEventListener("pointermove", move); sp.addEventListener("pointerup", up);
  });

  // ---- widgets for viser_webui.components ---------------------------------------------------------------------------
  async function views(el) {
    let names = ["top", "front", "side", "iso"];
    try { names = await vw.api("/api/vw/views"); } catch { /* the defaults */ }
    el.classList.add("vw-seg");
    el.innerHTML = names.map((n) => `<button data-v="${n}" title="camera: ${n}">${n[0].toUpperCase() + n.slice(1)}</button>`).join("");
    el.addEventListener("click", async (e) => {
      const b = e.target.closest("button"); if (!b) return;
      try { await vw.api("/api/vw/view", { view: b.dataset.v }); vw.seg(el, b.dataset.v); }
      catch (x) { el.title = x.message; }
    });
  }
  const fm = (v, k = 0) => (v === null || v === undefined ? "–" : Number(v).toFixed(k));
  const level = (s) => {  // ok: every frame within budget; warn: some frames over; bad: the mean over budget
    if (!s || !s.budget_ms) return "";
    return s.cycle_ms > s.budget_ms ? "bad" : s.cycle_max_ms > s.budget_ms ? "warn" : "ok";
  };
  function perfBadge(el) {
    el.classList.add("vw-pill");
    el.textContent = "cycle –";
    vw.on("vw-perf", (p) => {
      const s = p.summary; if (!s) return;
      el.className = "vw-pill " + level(s);
      el.textContent = `${fm(s.cycle_ms, 1)} / ${fm(s.cycle_max_ms)} ms` + (s.budget_ms ? ` · budget ${fm(s.budget_ms)} ms` : "");
      el.title = `cycle time per frame: mean ${fm(s.cycle_ms, 1)} ms, worst ${fm(s.cycle_max_ms)} ms (last seconds)\n` +
        (s.budget_ms ? `budget ${fm(s.budget_ms, 1)} ms: the sensor's frame period / speed\n` : "") +
        `speed ${fm(s.speed, 2)}×` + (s.target ? ` of ${s.target}×` : " (free running)") +
        (s.used_pct !== null ? `\nframes used ${fm(s.used_pct)} %` : "") + (s.latency_s !== null ? `\nlatency ${fm(s.latency_s * 1e3)} ms (worst ${fm(s.latency_max_s * 1e3)})` : "");
    });
  }
  function perfPanel(el) {
    el.innerHTML = `<div class="vw-card"><h3>Now <span class="vw-right vw-hint">last seconds</span></h3><div class="vw-row" data-now>
        <span class="vw-hint">no timing yet</span></div></div>
      <div class="vw-card"><h3>Cycle time per frame <span class="vw-right vw-hint">ms</span></h3><canvas class="vw-plot" data-p="cyc"></canvas>
        <label class="vw-switch"><input type="checkbox" data-log checked> log scale</label></div>
      <div class="vw-card"><h3>Speed <span class="vw-right vw-hint">data s per wall s</span></h3><canvas class="vw-plot" data-p="speed"></canvas></div>
      <div class="vw-card"><h3>Latency <span class="vw-right vw-hint">arrival to result, ms</span></h3><canvas class="vw-plot" data-p="lat"></canvas></div>
      <div class="vw-card"><h3>Frames used <span class="vw-right vw-hint">%</span></h3><canvas class="vw-plot" data-p="used"></canvas></div>`;
    let last = null;
    const q = (s) => el.querySelector(s);
    const draw = () => {
      if (!last || !el.offsetParent) return;
      const S = last.series, t = S.t, s = last.summary, pill = (cls, txt, tip) => `<span class="vw-pill ${cls}" title="${tip}">${txt}</span>`;
      if (s) q("[data-now]").innerHTML =
        pill(level(s), `cycle ${fm(s.cycle_ms, 1)} / ${fm(s.cycle_max_ms)} ms`, "mean / worst cycle time per frame") +
        (s.budget_ms ? pill("", `budget ${fm(s.budget_ms)} ms`, "the sensor's frame period / speed") : "") +
        pill(s.target ? (s.speed < 0.8 * s.target ? "bad" : s.speed < 0.97 * s.target ? "warn" : "ok") : "info",
             `speed ${fm(s.speed, 1)}×` + (s.target ? ` of ${s.target}×` : " free"), "data seconds per wall second") +
        (s.used_pct !== null ? pill(s.used_pct < 50 ? "warn" : "", `frames ${fm(s.used_pct)} %`, "frames used of those arrived") : "") +
        (s.latency_s !== null ? pill(s.latency_max_s > 1 ? "warn" : "", `latency ${fm(s.latency_s * 1e3)} ms`, "arrival to result") : "") +
        (s.over_budget_pct !== null ? pill("", `over budget ${fm(s.over_budget_pct)} %`, "windows whose worst frame exceeded the budget") : "");
      plot(q('[data-p="cyc"]'), [{ name: "mean", color: "#257de0", xs: t, ys: S.cycle }, { name: "worst", color: "#dc2626", xs: t, ys: S.cycle_max, width: 1 },
        { name: "budget", color: "#16a34a", xs: t, ys: S.budget, dash: [4, 3] }], { ylog: q("[data-log]").checked, xlabel: "data s" });
      plot(q('[data-p="speed"]'), [{ name: "achieved", color: "#257de0", xs: t, ys: S.speed }],
        { ymin: 0, hline: S.target ? [{ y: S.target, color: "#16a34a", label: `target ${S.target}×` }] : [], xlabel: "data s" });
      plot(q('[data-p="lat"]'), [{ name: "latency", color: "#d97706", xs: t, ys: S.latency.map((v) => (v === null ? null : v * 1e3)) }], { ymin: 0, xlabel: "data s" });
      plot(q('[data-p="used"]'), [{ name: "used", color: "#7c3aed", xs: t, ys: S.used_pct }], { ymin: 0, ymax: 100, xlabel: "data s" });
    };
    vw.on("vw-perf", (p) => { last = p; draw(); });
    vw.onTab(() => requestAnimationFrame(draw));
    q("[data-log]").onchange = draw;
    addEventListener("resize", draw);
    vw.api("/api/vw/perf").then((p) => { last = p; draw(); }).catch(() => {});
  }

  // ---- a small line plot on a canvas (no library) -----------------------------------------------------------------
  function plot(cv, series, o = {}) {
    const d = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
    if (!W || !H) return;
    if (cv.width !== W * d || cv.height !== H * d) { cv.width = W * d; cv.height = H * d; }
    const g = cv.getContext("2d"); g.setTransform(d, 0, 0, d, 0, 0); g.clearRect(0, 0, W, H);
    const L = 42, R = 8, T = 16, B = 22;
    const tr = (v) => (o.ylog ? Math.log10(Math.max(v, 1e-9)) : v);
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const s of series) for (let i = 0; i < s.xs.length; i++) {
      const y = s.ys[i]; if (y === null || !isFinite(y)) continue;
      x0 = Math.min(x0, s.xs[i]); x1 = Math.max(x1, s.xs[i]); y0 = Math.min(y0, tr(y)); y1 = Math.max(y1, tr(y));
    }
    for (const h of o.hline || []) { y0 = Math.min(y0, tr(h.y)); y1 = Math.max(y1, tr(h.y)); }
    if (o.ymin !== undefined) y0 = tr(o.ymin);
    if (o.ymax !== undefined) y1 = tr(o.ymax);
    g.font = "11px system-ui, sans-serif"; g.fillStyle = "#666";
    if (!isFinite(x0)) { g.fillText("no data yet", L, T + 20); return; }
    if (x1 <= x0) x1 = x0 + 1;
    if (y1 <= y0) y1 = y0 + 1;
    const X = (x) => L + (x - x0) / (x1 - x0) * (W - L - R), Y = (y) => H - B - (tr(y) - y0) / (y1 - y0) * (H - T - B);
    g.strokeStyle = "#ececec"; g.lineWidth = 1;  // grid and y labels
    for (let k = 0; k <= 4; k++) {
      const v = y0 + (y1 - y0) * k / 4, py = H - B - (H - T - B) * k / 4;
      g.beginPath(); g.moveTo(L, py); g.lineTo(W - R, py); g.stroke();
      const lab = o.ylog ? 10 ** v : v;
      g.fillText(Math.abs(lab) >= 100 ? lab.toFixed(0) : Math.abs(lab) >= 10 ? lab.toFixed(1) : lab.toPrecision(2), 2, py + 4);
    }
    g.fillText(x0.toFixed(0), L, H - 6); g.fillText(x1.toFixed(0), W - R - 30, H - 6);
    if (o.xlabel) g.fillText(o.xlabel, (W - L) / 2 + L - 20, H - 6);
    if (o.ylabel) g.fillText(o.ylabel, L, 11);
    for (const h of o.hline || []) {
      g.strokeStyle = h.color || "#999"; g.setLineDash([4, 3]); g.beginPath(); g.moveTo(L, Y(h.y)); g.lineTo(W - R, Y(h.y)); g.stroke();
      g.setLineDash([]); if (h.label) { g.fillStyle = h.color || "#999"; g.fillText(h.label, W - R - g.measureText(h.label).width, Y(h.y) - 3); }
    }
    let lx = L + 70;  // series and their legend
    for (const s of series) {
      g.strokeStyle = s.color; g.lineWidth = s.width || 1.5; g.setLineDash(s.dash || []); g.beginPath();
      let pen = false;
      for (let i = 0; i < s.xs.length; i++) {
        const y = s.ys[i]; if (y === null || !isFinite(y)) { pen = false; continue; }
        const px = X(s.xs[i]), py = Y(y); if (pen) g.lineTo(px, py); else { g.moveTo(px, py); pen = true; }
      }
      g.stroke(); g.setLineDash([]);
      g.fillStyle = s.color; g.fillRect(lx, 5, 10, 3); g.fillStyle = "#444"; g.fillText(s.name, lx + 13, 11); lx += g.measureText(s.name).width + 26;
    }
  }
})();
