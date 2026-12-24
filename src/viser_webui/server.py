"""A web UI around a viser 3D view: your own HTML side panel next to viser's canvas, on one port.

    ui = WebUI(title="My app", panel="panel.html", static="web/")
    ui.scene.add_frame("/robot")             # viser's scene API, as usual

    @ui.get("/api/state")
    def state(query): return {"t": 1.0}

    @ui.post("/api/go")
    def go(body): ...; return {}

    ui.publish("progress", {"i": 3})          # server-sent event to every open page
    ui.run()                                  # http://127.0.0.1:8096

Layout. The page is a shell: viser's client in an iframe on the left, a splitter, and your panel (the HTML file, put
into the shell's <aside>) on the right. viser's own control panel is minimised: the controls live in your panel, which
is ordinary HTML, CSS and JavaScript (served from `static` under /static/), talking to Python through a JSON API and
server-sent events (window.vw.api / window.vw.on, see static/shell.js).

Two ways to reach viser (viser_mode). "proxy" (the default), one port: viser runs on an internal port (127.0.0.1) and is reached under /viser/: plain requests are forwarded with
"Connection: close", the websocket upgrade is piped byte for byte, and viser's client connects its websocket to its
own page URL, so /viser/ works without changes to viser. The proxy marks the websocket with a secret of this run, and
viser closes any websocket without it, so its internal port is no way around the checks below. "direct", two ports:
the page loads viser from its own port (viser_port, bound like this server), with no proxy and no websocket check
(for setups that serve viser themselves, or where the proxy is in the way). The panel is ordinary HTML either way,
not part of viser. (The design follows robot_studio's studio/web.py.)

Local only. Bound to 127.0.0.1 by default. Every request must name the server by an IP address or "localhost" (a
DNS-rebinding page names it by its own domain); a request from a page must come from this server's own origin; a POST
must carry the session token the page gets in a <meta> tag. A page on another site therefore cannot call the API.
allowed_hosts adds domain names the server may be reached by (a reverse proxy or tunnel on a custom domain):
"viewer.example.com" exactly, ".example.com" or "*.example.com" for it and its subdomains, "*" for any name (no
DNS-rebinding protection; a page's origin must still be the name it was loaded by). Whoever can open the page through such a name can use the API: put authentication in the
proxy in front.
Standard library only (besides viser).
"""

from __future__ import annotations

import hmac
import html
import ipaddress
import json
import queue
import secrets
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse

import viser

HERE = Path(__file__).resolve().parent
MAX_BODY = 8 << 20
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".json": "application/json", ".svg": "image/svg+xml", ".png": "image/png", ".ico": "image/x-icon",
         ".woff2": "font/woff2"}


class ApiError(Exception):
    """Raise from a handler: the page gets {"error": message} with this HTTP status (default 400)."""

    def __init__(self, message: str, status: int = 400):
        super().__init__(message)
        self.status = status


class File:
    """Return from a handler to send a file (a download) instead of JSON."""

    def __init__(self, path: str | Path, filename: str | None = None, ctype: str = "application/octet-stream"):
        self.path, self.filename, self.ctype = Path(path), filename or Path(path).name, ctype


class Data:
    """Return from a handler to send bytes shown in the page (an image) instead of JSON."""

    def __init__(self, data: bytes, ctype: str):
        self.data, self.ctype = data, ctype


class WebUI:
    """viser plus your side panel, on one port. See the module docstring."""

    def __init__(self, title: str = "viser web UI", panel: str | Path | None = None, static: str | Path | None = None,
                 host: str = "127.0.0.1", port: int = 8096, viser_port: int = 0, panel_width: int = 380,
                 brand_color: tuple[int, int, int] = (37, 125, 224), up: str = "+z", verbose: bool = False,
                 viser_mode: str = "proxy", allowed_hosts: list[str] | tuple[str, ...] | str | None = None):
        if viser_mode not in ("proxy", "direct"):
            raise ValueError('viser_mode: "proxy" (one port) or "direct" (viser on its own port)')
        self.title, self.host, self.port, self.panel_width, self.viser_mode = title, host, port, panel_width, viser_mode
        if isinstance(allowed_hosts, str):
            allowed_hosts = [h for h in allowed_hosts.split(",")]
        self.allowed_hosts = tuple(h.strip().lower().rstrip(".") for h in (allowed_hosts or ()) if h.strip())
        self.panel = Path(panel) if panel else None
        self.static = Path(static) if static else (self.panel.parent if self.panel else None)
        vhost = "127.0.0.1" if viser_mode == "proxy" else host
        self.viser = viser.ViserServer(host=vhost, port=viser_port or _free_port(), label=title, verbose=verbose)
        self.viser.scene.set_up_direction(up)
        self.viser.gui.configure_theme(show_share_button=False, brand_color=brand_color, show_logo=False)
        self.viser.gui.main_panel.minimize()  # the controls live in the side panel
        self.scene = self.viser.scene
        self.token = secrets.token_urlsafe(24)  # the page's: every POST carries it
        self.secret = secrets.token_urlsafe(24)  # the proxy's mark on viser's websocket
        self.guarded = _guard_viser(self.viser, self.secret) if viser_mode == "proxy" else False
        self._routes: dict[tuple[str, str], Callable] = {}
        self._subs: list[queue.Queue] = []
        self._subs_lock = threading.Lock()
        self._httpd: ThreadingHTTPServer | None = None

    # ---- the API -------------------------------------------------------------------------------------------------
    def get(self, path: str):
        """Register a GET handler: fn(query: dict[str, str]) -> JSON-able."""
        return self._route("GET", path)

    def post(self, path: str):
        """Register a POST handler: fn(body: dict) -> JSON-able."""
        return self._route("POST", path)

    def _route(self, method: str, path: str):
        if not path.startswith("/api/") or path == "/api/events":
            raise ValueError("handlers live under /api/ (and /api/events is the event stream)")

        def deco(fn):
            self._routes[(method, path)] = fn
            return fn

        return deco

    # ---- server-sent events --------------------------------------------------------------------------------------
    def publish(self, event: str, data: Any) -> None:
        """Send an event to every open page (vw.on(event, fn) there). A slow page drops old events, never blocks."""
        msg = f"event: {event}\ndata: {json.dumps(data, separators=(',', ':'))}\n\n".encode()
        with self._subs_lock:
            for q in self._subs:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    pass

    @property
    def clients(self) -> int:
        with self._subs_lock:
            return len(self._subs)

    # ---- running -------------------------------------------------------------------------------------------------
    @property
    def url(self) -> str:
        return f"http://{self.host if self.host not in ('0.0.0.0', '') else '127.0.0.1'}:{self.port}"

    def start(self) -> "WebUI":
        """Serve in a background thread (returns at once)."""
        handler = type("Handler", (_Handler,), {"ui": self})
        self._httpd = ThreadingHTTPServer((self.host, self.port), handler)
        self._httpd.daemon_threads = True
        self.port = self._httpd.server_address[1]
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        return self

    def run(self) -> None:
        """Serve until Ctrl-C."""
        if self._httpd is None:
            self.start()
        print(f"{self.title}: {self.url}", flush=True)
        try:
            threading.Event().wait()
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def stop(self) -> None:
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        self.viser.stop()

    # ---- cameras -------------------------------------------------------------------------------------------------
    def set_camera(self, position, look_at, up=(0.0, 0.0, 1.0)) -> None:
        """Every open page's camera."""
        for c in self.viser.get_clients().values():
            with c.atomic():
                c.camera.up_direction = tuple(up)
                c.camera.position = tuple(position)
                c.camera.look_at = tuple(look_at)

    def page(self) -> bytes:
        panel = self.panel.read_text() if self.panel else "<p>no panel</p>"
        shell = (HERE / "static" / "shell.html").read_text()
        return (shell.replace("{{TITLE}}", html.escape(self.title)).replace("{{TOKEN}}", self.token)
                .replace("{{PANEL_WIDTH}}", str(int(self.panel_width)))
                .replace("{{VISER}}", "/viser/" if self.viser_mode == "proxy" else f":{self.viser.get_port()}")
                .replace("{{PANEL}}", panel)).encode()


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _guard_viser(server: viser.ViserServer, secret: str) -> bool:
    """Only the proxy (which adds X-Viser-Webui-Proxy) may open viser's websocket: its internal port has no sign-in, and
    another account on this machine could connect to it. A websocket without the header is closed before it gets
    anything. False: this viser has no such hook (then the internal port is open to this machine)."""
    infra = getattr(server, "_websock_server", None)
    conns, cbs = getattr(infra, "_live_connections", None), getattr(infra, "_client_connect_cb", None)
    if not isinstance(conns, dict) or not isinstance(cbs, list):
        print("[viser_webui] this viser cannot check who opens the 3D view: its internal port is open to this machine",
              flush=True)
        return False

    async def check(client) -> None:
        c = conns.get(getattr(client, "client_id", None))
        if c is None:
            return
        got = (c.request.headers.get("X-Viser-Webui-Proxy") if getattr(c, "request", None) is not None else None) or ""
        if not hmac.compare_digest(got.encode(), secret.encode()):
            await c.close(1008, "the 3D view opens through its web UI's page")

    cbs.insert(0, check)  # before viser's own: nothing is sent to it
    return True


def _host_name(host: str) -> str:
    """The name part of a Host header or URL netloc: no port, no brackets, lower case."""
    name = host[1:host.find("]")] if host.startswith("[") else host.rsplit(":", 1)[0]
    return name.lower().rstrip(".")


def _name_allowed(name: str, allowed: tuple[str, ...]) -> bool:
    """name matches an allowed_hosts entry: exact, ".example.com" / "*.example.com" (it and its subdomains), "*"."""
    for a in allowed:
        if a == "*" or a == name:
            return True
        suffix = a[1:] if a.startswith("*.") else a if a.startswith(".") else None
        if suffix and (name == suffix[1:] or name.endswith(suffix)):
            return True
    return False


def _host_ok(host: str | None, allowed: tuple[str, ...] = ()) -> bool:
    """The Host header names this machine by an address, as localhost, or by a name in allowed_hosts."""
    if not host:
        return False
    name = _host_name(host)
    if name == "localhost" or _name_allowed(name, allowed):
        return True
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        return False


class _Handler(BaseHTTPRequestHandler):
    ui: WebUI
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):  # quiet
        pass

    # ---- checks --------------------------------------------------------------------------------------------------
    def _origin_ok(self) -> bool:
        origin = self.headers.get("Origin")
        if origin is None:
            return True  # not from a page's script (a navigation, curl)
        u = urlparse(origin)
        if u.netloc and u.netloc in (self.headers.get("Host"), self.headers.get("X-Forwarded-Host")):
            return True  # the page's own origin (X-Forwarded-Host: a proxy that rewrites Host; a page cannot set it)
        # a proxy that rewrites Host and does not forward it: an origin named explicitly in allowed_hosts ("*" is not
        # a licence for every site's pages: it only lets the server be reached by any name)
        explicit = tuple(h for h in self.ui.allowed_hosts if h != "*")
        return bool(u.hostname) and _name_allowed(u.hostname.lower().rstrip("."), explicit)

    def _guard(self, post: bool = False) -> bool:
        if not _host_ok(self.headers.get("Host"), self.ui.allowed_hosts) or not self._origin_ok():
            self._send(403, b"forbidden", "text/plain")
            return False
        if post and not hmac.compare_digest((self.headers.get("X-Webui-Token") or "").encode(), self.ui.token.encode()):
            self._send(403, b'{"error": "no session token"}', "application/json")
            return False
        return True

    # ---- replies -------------------------------------------------------------------------------------------------
    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _length(self) -> int:
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_BODY:
            raise ValueError(f"request too large ({n} bytes)")
        return n

    # ---- GET / POST ----------------------------------------------------------------------------------------------
    def do_GET(self):
        if not self._guard():
            return
        u = urlparse(self.path)
        path = u.path
        if path == "/viser" and self.headers.get("Upgrade", "").lower() == "websocket":
            return self._proxy()  # viser's client opens its websocket at its page URL without the slash
        if path == "/viser":
            return self._send(301, b"", "text/plain", {"Location": "/viser/"})
        if path.startswith("/viser/"):
            return self._proxy() if self.ui.viser_mode == "proxy" else self._json({"error": "viser is on its own port"}, 404)
        if path in ("/", "/index.html"):
            return self._send(200, self.ui.page(), TYPES[".html"])
        if path == "/vw/plotly.min.js":  # the plotly package's bundle (the performance plots), when installed
            return self._plotly()
        if path.startswith("/vw/"):
            return self._file(HERE / "static", path[4:])
        if path.startswith("/static/") and self.ui.static:
            return self._file(self.ui.static, path[8:])
        if path == "/api/events":
            return self._events()
        fn = self.ui._routes.get(("GET", path))
        if fn is None:
            return self._json({"error": "not found"}, 404)
        self._call(fn, {k: v[0] for k, v in parse_qs(u.query).items()})

    def do_POST(self):
        path = urlparse(self.path).path
        if path.startswith("/viser/"):
            return self._proxy() if self._guard() else None
        if not self._guard(post=True):
            return
        fn = self.ui._routes.get(("POST", path))
        if fn is None:
            return self._json({"error": "not found"}, 404)
        try:
            body = json.loads(self.rfile.read(self._length()) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("the body must be a JSON object")
        except ValueError as e:
            return self._json({"error": f"bad request: {e}"}, 400)
        self._call(fn, body)

    def _call(self, fn, arg) -> None:
        try:
            out = fn(arg)
        except ApiError as e:
            return self._json({"error": str(e)}, e.status)
        except (ValueError, KeyError, TypeError, OSError, RuntimeError) as e:
            return self._json({"error": f"{type(e).__name__}: {e}"}, 400)
        except Exception as e:  # noqa: BLE001  a bug in a handler: an error reply, not a dropped connection
            import traceback

            traceback.print_exc()
            return self._json({"error": f"internal error: {type(e).__name__}: {e}"}, 500)
        if isinstance(out, Data):
            return self._send(200, out.data, out.ctype)
        if isinstance(out, File):
            name = "".join(ch for ch in out.filename if ch.isalnum() or ch in "._-") or "download"
            return self._send(200, out.path.read_bytes(), out.ctype, {"Content-Disposition": f'attachment; filename="{name}"'})
        self._json({} if out is None else out)

    def _plotly(self) -> None:
        try:
            import plotly
        except ImportError:
            return self._json({"error": "plotly is not installed"}, 404)
        p = Path(plotly.__file__).parent / "package_data" / "plotly.min.js"
        if not p.is_file():
            return self._json({"error": "no plotly.min.js in the plotly package"}, 404)
        self._send(200, p.read_bytes(), TYPES[".js"], {"Cache-Control": "max-age=86400"})

    def _file(self, root: Path, rel: str) -> None:
        p = (root / rel).resolve()
        if root.resolve() not in p.parents or not p.is_file():
            return self._json({"error": "not found"}, 404)
        self._send(200, p.read_bytes(), TYPES.get(p.suffix, "application/octet-stream"))

    def _events(self) -> None:
        q: queue.Queue = queue.Queue(maxsize=2000)
        with self.ui._subs_lock:
            self.ui._subs.append(q)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.close_connection = True
        try:
            self.wfile.write(b": hello\n\n")
            self.wfile.flush()
            while True:
                try:
                    msg = q.get(timeout=10)
                except queue.Empty:
                    msg = b": beat\n\n"
                self.wfile.write(msg)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with self.ui._subs_lock:
                if q in self.ui._subs:
                    self.ui._subs.remove(q)

    # ---- the 3D view: viser behind /viser/ -----------------------------------------------------------------------
    def _proxy(self) -> None:
        """Forward this request to viser; a websocket upgrade stays open and is piped both ways."""
        rest = self.path[len("/viser"):] or "/"
        if not rest.startswith("/"):
            rest = "/" + rest
        upgrade = self.headers.get("Upgrade", "").lower() == "websocket"
        vport = self.ui.viser.get_port()
        try:
            upstream = socket.create_connection(("127.0.0.1", vport), timeout=10)
        except OSError as e:
            return self._send(502, f"3D view unavailable: {e}".encode(), "text/plain")
        upstream.settimeout(None)
        lines = [f"{self.command} {rest} {self.request_version}"]
        for k, v in self.headers.items():
            if k.lower() == "x-viser-webui-proxy":
                continue  # only ours
            if k.lower() == "host":
                v = f"127.0.0.1:{vport}"
            if k.lower() == "connection" and not upgrade:
                continue
            lines.append(f"{k}: {v}")
        lines.append(f"X-Viser-Webui-Proxy: {self.ui.secret}")
        if not upgrade:
            lines.append("Connection: close")
        upstream.sendall(("\r\n".join(lines) + "\r\n\r\n").encode("latin-1"))
        try:
            n = self._length()
        except ValueError as e:
            upstream.close()
            return self._send(413, str(e).encode(), "text/plain")
        if n:
            upstream.sendall(self.rfile.read(n))
        client = self.connection
        if upgrade:
            client.settimeout(None)  # the 3D view's websocket: open as long as the page is

        def pipe(src, dst):
            try:
                while True:
                    data = src.recv(65536)
                    if not data:
                        break
                    dst.sendall(data)
            except OSError:
                pass
            finally:
                for sock in (src, dst):
                    try:
                        sock.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass

        if upgrade:
            threading.Thread(target=pipe, args=(client, upstream), daemon=True).start()
        pipe(upstream, client)
        upstream.close()
        self.close_connection = True
