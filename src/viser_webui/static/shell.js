"use strict";
// viser_webui shell: the splitter, and window.vw for your panel.js:
//   await vw.api("/api/path")             GET  -> JSON (throws Error(message) on an error reply)
//   await vw.api("/api/path", {...})      POST -> JSON (the session token is added)
//   vw.on("event", (data) => ...)         server-sent events (ui.publish(event, data) in Python)
//   vw.viser                              the 3D view's iframe element
(function () {
  const token = document.querySelector('meta[name="vw-token"]').content;
  const handlers = {};
  let es = null;
  function connect() {
    es = new EventSource("/api/events");
    for (const ev of Object.keys(handlers)) attach(ev);
    es.onerror = () => { /* EventSource reconnects by itself */ };
  }
  function attach(ev) {
    es.addEventListener(ev, (m) => { let d; try { d = JSON.parse(m.data); } catch { return; } for (const f of handlers[ev]) f(d); });
  }
  window.vw = {
    viser: document.getElementById("vw-viser"),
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
  };
  connect();

  // the splitter: drag to resize the panel (remembered)
  const sp = document.getElementById("vw-splitter"), body = document.body;
  const saved = Number(localStorage.getItem("vw-panel-width"));
  if (saved > 150) body.style.setProperty("--vw-panel", saved + "px");
  sp.addEventListener("pointerdown", (e) => {
    sp.setPointerCapture(e.pointerId); sp.classList.add("drag"); body.classList.add("vw-dragging");
    const move = (m) => {
      const w = Math.max(200, Math.min(window.innerWidth - 220, window.innerWidth - m.clientX));
      body.style.setProperty("--vw-panel", w + "px");
    };
    const up = () => {
      sp.removeEventListener("pointermove", move); sp.removeEventListener("pointerup", up);
      sp.classList.remove("drag"); body.classList.remove("vw-dragging");
      localStorage.setItem("vw-panel-width", parseInt(getComputedStyle(body).getPropertyValue("--vw-panel")));
    };
    sp.addEventListener("pointermove", move); sp.addEventListener("pointerup", up);
  });
})();
