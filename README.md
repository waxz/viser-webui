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
  (top/front/side/iso/robot).

```
python examples/slam_viewer/app.py --port 8097 --slam-viewer <folder with the run manager's server.py>
```

## Install and test

```
uv venv && uv pip install -e ".[dev]"
.venv/bin/python -m pytest tests
```
