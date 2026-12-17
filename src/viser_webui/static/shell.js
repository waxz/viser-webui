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
    plot,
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
