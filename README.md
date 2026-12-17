# viser-webui

A [viser](https://viser.studio) 3D view with **your own HTML side panel**, served on one port.

viser draws the scene; your panel is plain HTML, CSS and JavaScript (no build step). Python talks to the panel through
a small JSON API and server-sent events, and drives the scene with viser's normal API. viser's own control panel is
minimised, so the controls live in your panel.

```
┌──────────────────────────────┬─┬────────────────┐
│                              │ │  your panel     │
│   viser 3D view (iframe,     │s│  (panel.html,   │
│   proxied under /viser/)     │p│   panel.js,     │
│                              │l│   panel.css)    │
│                              │i│                 │
└──────────────────────────────┴─┴────────────────┘
```

## Use

```python
from viser_webui import WebUI, ApiError

ui = WebUI(title="My app", panel="web/panel.html", static="web/", port=8096)
ui.scene.add_frame("/robot")                      # viser's scene API

@ui.get("/api/state")
def state(query):                                 # query: dict of the URL's parameters
    return {"t": 1.0}

@ui.post("/api/go")
def go(body):                                     # body: the JSON object the page sent
    if "speed" not in body:
        raise ApiError("need a speed")            # the page gets {"error": ...}, HTTP 400
    return {}

ui.publish("progress", {"i": 3})                  # a server-sent event to every open page
ui.run()                                          # http://127.0.0.1:8096
```

In `panel.js` (loaded after the shell's `window.vw`):

```js
const s = await vw.api("/api/state");             // GET
await vw.api("/api/go", { speed: 2 });            // POST (the session token is added for you)
vw.on("progress", (d) => console.log(d.i));       // server-sent events
```

`panel.html` is inserted into the page's side panel; `panel.css` and `panel.js` (and any other file in `static`) are
served under `/static/`. `ui.set_camera(position, look_at, up)` moves every open page's camera.

### Panel components

Plain HTML with the shell's classes (shell.css); shell.js wires the interactive ones:

```html
<div class="vw-topbar">                      <!-- sticky tool bar -->
  <div class="vw-brand"><span class="vw-logo">◆</span> My app</div>
  <button class="vw-btn primary">▶ Start</button> <button class="vw-btn danger">■ Stop</button>
  <span class="vw-pill ok">live</span>
</div>
<nav class="vw-tabs"><button data-tab="run">Run</button><button data-tab="perf">Performance</button></nav>
<section class="vw-pane" id="tab-run">        <!-- shown with its tab; the last tab is remembered -->
  <div class="vw-card"><h3>Settings</h3>
    <span class="vw-seg" id="mode"><button data-v="a" class="on">A</button><button data-v="b">B</button></span>
    <label class="vw-switch"><input type="checkbox"> real time</label>
    <table class="vw-kv">...</table>
  </div>
</section>
<section class="vw-pane" id="tab-perf"><canvas class="vw-plot" id="plot"></canvas></section>
```

```js
vw.seg(document.getElementById("mode"));          // "a"; a .vw-seg fires "change"
vw.tab("perf"); vw.onTab((name) => ...);
vw.plot(canvas, [{ name: "cycle", color: "#257de0", xs, ys }], { ylog: true, hline: [{ y: 30, label: "budget" }] });
```

Also `.vw-pill` (`.ok .warn .bad .info`), `.vw-table` (sticky header, `tr.sel`), `.vw-bar` (progress), `.vw-grid2`,
`.vw-scroll`, `.vw-hint`, `.vw-dot`.

### One port or two

`WebUI(viser_mode="proxy")` (the default) serves viser under `/viser/` on the page's own port. `viser_mode="direct"`
loads viser from its own port instead (two ports, no proxy): the panel is ordinary HTML in both cases, never part of
viser.

## How it works

- **One port.** viser runs on an internal port (127.0.0.1) and is reached through this server under `/viser/`: plain
  requests are forwarded, and the websocket upgrade is piped byte for byte. viser's client connects its websocket to
  its own page URL, so no change to viser is needed.
- **viser's port is not a way around the checks below.** The proxy marks the websocket with a secret of this run, and
  viser closes any websocket without the mark before sending anything.
- **Local only.** Bound to 127.0.0.1 by default. The server must be named by an IP address or `localhost` (this blocks
  DNS rebinding), page requests must come from this server's own origin, and every POST must carry the session token
  the page gets in a `<meta>` tag. A page on another site therefore cannot call your API.
- Standard library only, besides viser. The design follows the web panel of robot_studio.

## Example: a live SLAM viewer

`examples/slam_viewer/` is a full application. Python reads a SLAM run's event stream and draws it in viser: each
submap's point cloud under a frame of its own (an optimisation only moves frames), the trajectory, the loop closures
with markers at both ends, the live scan and the robot. The panel can:

- start, replay (paced, 5–1000×) and stop runs;
- show progress, counters, map size (width × height, smallest rectangle, explored area) and the loop events (a click
  focuses the camera and highlights the matched submap);
- set the display (colouring by submap or height, point size, which loop outcomes to show) and the views
  (top/front/side/iso/robot);
- run SLAM in **real time**: scans are released at their log time (× a speed), as a live sensor would deliver them,
  and the Performance tab plots the cycle time per scan against its budget (the time to the next scan), the speed
  achieved against the target, and the lag behind the sensor (producer: `ct_frontend --realtime S`, "perf" events).

The panel has a top bar (the run shown, its status, start / replay / stop) and tabs: Run, Performance, Loops, Map.

```
python examples/slam_viewer/app.py --port 8097 --slam-viewer <folder with the run manager's server.py>
```

## Install and test

```
uv venv && uv pip install -e ".[dev]"
.venv/bin/python -m pytest tests
```
