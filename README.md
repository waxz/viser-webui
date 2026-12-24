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

### Components (Python + widget)

```python
from viser_webui import Views, PerfMonitor
views = Views(ui, bounds=lambda: (lo_xyz, hi_xyz))       # camera presets top / front / side / iso
views.add("robot", lambda: (eye_xyz, target_xyz))        # plus your own
perf = PerfMonitor(ui)                                    # a loop's timing against a real-time budget
perf.add(t=data_time, cycle_ms=20, cycle_max_ms=80, budget_ms=33.3, n=6, target=1.0, arrived=8, used=6, latency_s=0.04)
```

```js
vw.views(document.getElementById("views"));      // segmented camera buttons (e.g. in the top bar)
vw.perfBadge(document.getElementById("badge"));  // "17.6 / 280 ms · budget 32 ms", coloured ok / warn / bad
vw.perfPanel(document.getElementById("perf"));   // now + plots: cycle time vs budget, speed vs target, latency, frames used
```

The budget is the sensor's frame period divided by the speed (a 30 Hz sensor gives 33 ms), whether or not the loop
uses every frame; frames arrived and used show how many it skips.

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
- **Custom domains.** `WebUI(allowed_hosts=[...])` (the example: `--allowed-hosts`) adds names the server may be
  reached by, for a reverse proxy or tunnel: `viewer.example.com` exactly, `.example.com` or `*.example.com` for it and
  its subdomains, `*` for any name (turns DNS-rebinding protection off; a page's origin must still match the name it was loaded by, `Host` or `X-Forwarded-Host`). A page served under an allowed name is
  accepted as its own origin even when the proxy rewrites `Host`. Anyone who can open the page through that name can
  use the API (the token is in the page): put authentication in the proxy.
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
- run SLAM in **real time**: scans are released at their log time (× a speed), as a live sensor would deliver them
  (`ct_frontend --realtime S --realtime-mode M`, "perf" events). When SLAM is slower than the sensor: `step` (every
  frame, frame by frame: the clock waits for SLAM, nothing is missed, the speed falls short), `latest` (a live system:
  the newest frame, older ones dropped) or `queue` (every frame, the lag grows).
- **replay** a run or an exported **record** (Replay tab): the recorded events, paced (1–1000×, changeable while it
  plays), paused, stopped; no SLAM runs. A record is one gzip file (meta, events, pose graph), exported from a finished
  run and downloadable.
  The Performance tab (the library's PerfMonitor) plots the cycle time per scan against the budget (the sensor's
  frame period / speed), the speed achieved against the target, the latency and the share of scans used.

- correct the loop closure by hand (the final fallback, after interactive_slam): the **Loop closure** tab loads a
  finished run's pose graph (`ct_frontend --dump-graph`), lists every loop event with whether it is in the graph, and
  edits it: pick events or submaps in the 3D view (or the list) into slots A and B; accept an event, reject one, or
  pair two (both in, a manual confirmation); or align two submaps by hand (nudge B, point-to-line ICP, preview) and add
  that loop. Every edit re-optimises the 2-D pose graph (`graph_edit.py`: sparse Gauss-Newton, Cauchy on untrusted
  loops), can be undone, and can be scored and exported (edited.tum). A corridor match drops its along-axis part.

- run **visual SLAM** live (Visual tab): a stereo camera recording through slam-dev's stereo odometry or ORB-SLAM3
  ([orbslam3-dev](https://github.com/waxz/orbslam3-dev)): the image with its tracked points, the map, the path coloured by its error, live and corrected scores,
  finished runs image by image. Any program that writes slam-dev's `vslam/README.md` stream can be added (`--cam-data`, `--orbslam3`, `--vslam-python`);
- run **3-D lidar-inertial SLAM** live (LIO tab): a recording or a bag is replayed over fastmq into slam-dev's `slam3d`, FAST-LIO2 or
  GLIM; the map, the trajectory, per-scan diagnostics and the error against a ground truth are shown, and every run is recorded.

- show each submap's **clear area** (`ct_frontend --free-space`: laser beams clear ghost points, locally in each
  submap and globally across overlapping submaps at the current poses).

The panel has a top bar (the run shown, its status, the viewpoints, the cycle time / budget badge) and tabs: Run (start
and stop SLAM: speed, frame policy, options), Replay (runs and records), Performance, Loop closure, Map.

Handlers can return `viser_webui.File(path)` to send a download instead of JSON.

```
python examples/slam_viewer/app.py --port 8097 --slam-viewer <slam-dev>/slam_viewer
```

The SLAM code (the C++ SLAM, the run manager, the evaluation) is [slam-dev](https://github.com/waxz/slam-dev).

## Install and test

```
uv venv && uv pip install -e ".[dev]"
.venv/bin/python -m pytest tests
```
