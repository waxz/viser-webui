"""The shell page, the API router and its token, the Host check, the viser proxy, the event stream."""
import http.client
import json
import re
import threading
import time

import pytest

from viser_webui import ApiError, WebUI


@pytest.fixture(scope="module")
def ui(tmp_path_factory):
    d = tmp_path_factory.mktemp("panel")
    (d / "panel.html").write_text('<div id="hello">hello panel</div>')
    ui = WebUI(title="test", panel=d / "panel.html", port=0)

    @ui.get("/api/echo")
    def echo(q):
        return {"q": q}

    @ui.post("/api/add")
    def add(b):
        if "a" not in b:
            raise ApiError("need a")
        return {"sum": b["a"] + b.get("b", 0)}

    ui.start()
    yield ui
    ui.stop()


def req(ui, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", ui.port, timeout=10)
    h = {"Host": f"127.0.0.1:{ui.port}", **(headers or {})}
    c.request(method, path, body=json.dumps(body) if body is not None else None, headers=h)
    r = c.getresponse()
    return r.status, r.read()


def test_page_has_panel_and_token(ui):
    s, b = req(ui, "GET", "/")
    assert s == 200 and b"hello panel" in b and b'data-viser="/viser/"' in b
    assert re.search(rb'name="vw-token" content="([^"]+)"', b).group(1).decode() == ui.token


def test_api_get_and_post(ui):
    s, b = req(ui, "GET", "/api/echo?x=1")
    assert s == 200 and json.loads(b) == {"q": {"x": "1"}}
    s, b = req(ui, "POST", "/api/add", {"a": 2, "b": 3}, {"X-Webui-Token": ui.token, "Content-Type": "application/json"})
    assert s == 200 and json.loads(b) == {"sum": 5}
    s, b = req(ui, "POST", "/api/add", {}, {"X-Webui-Token": ui.token})
    assert s == 400 and json.loads(b)["error"] == "need a"


def test_post_needs_token_and_own_origin(ui):
    assert req(ui, "POST", "/api/add", {"a": 1})[0] == 403
    assert req(ui, "POST", "/api/add", {"a": 1}, {"X-Webui-Token": "wrong"})[0] == 403
    assert req(ui, "GET", "/api/echo", headers={"Origin": "http://evil.example"})[0] == 403


def test_host_must_be_an_address(ui):
    assert req(ui, "GET", "/", headers={"Host": "evil.example"})[0] == 403


def test_viser_proxied(ui):
    s, b = req(ui, "GET", "/viser/")
    assert s == 200 and b"<html" in b.lower()


def test_events(ui):
    got = []

    def listen():
        c = http.client.HTTPConnection("127.0.0.1", ui.port, timeout=10)
        c.request("GET", "/api/events", headers={"Host": f"127.0.0.1:{ui.port}"})
        r = c.getresponse()
        while len(got) < 1:
            line = r.fp.readline().decode()
            if line.startswith("data:"):
                got.append(json.loads(line[5:]))

    t = threading.Thread(target=listen, daemon=True)
    t.start()
    for _ in range(50):
        if ui.clients:
            break
        time.sleep(0.05)
    ui.publish("tick", {"n": 1})
    t.join(5)
    assert got == [{"n": 1}]


def test_direct_mode_two_ports(tmp_path):
    (tmp_path / "panel.html").write_text("<p>p</p>")
    ui = WebUI(title="direct", panel=tmp_path / "panel.html", port=0, viser_mode="direct").start()
    try:
        s, b = req(ui, "GET", "/")
        assert f'data-viser=":{ui.viser.get_port()}"'.encode() in b
        assert req(ui, "GET", "/viser/")[0] == 404  # no proxy: viser is on its own port
        c = http.client.HTTPConnection("127.0.0.1", ui.viser.get_port(), timeout=10)
        c.request("GET", "/")
        assert c.getresponse().status == 200
    finally:
        ui.stop()


def test_components(tmp_path):
    from viser_webui import PerfMonitor, Views

    (tmp_path / "panel.html").write_text("<p>p</p>")
    ui = WebUI(title="components", panel=tmp_path / "panel.html", port=0)
    views = Views(ui, bounds=lambda: ((0, 0, 0), (10, 20, 2)))
    views.add("robot", lambda: ((1, 1, 1), (0, 0, 0)))
    perf = PerfMonitor(ui)
    ui.start()
    try:
        s, b = req(ui, "GET", "/api/vw/views")
        assert json.loads(b) == ["top", "front", "side", "iso", "robot"]
        tok = {"X-Webui-Token": ui.token}
        assert req(ui, "POST", "/api/vw/view", {"view": "top"}, tok)[0] == 200
        assert req(ui, "POST", "/api/vw/view", {"view": "nope"}, tok)[0] == 400
        for k in range(10):  # 30 Hz sensor at 1x: 33 ms budget; 8 of 10 frames used
            perf.add(t=k * 0.25, cycle_ms=20, cycle_max_ms=40, budget_ms=33.3, n=8, target=1.0, arrived=10, used=8,
                     latency_s=0.03, wall=100 + k * 0.25)
        sm = perf.summary()
        assert abs(sm["speed"] - 1.0) < 1e-9 and sm["used_pct"] == 80.0 and sm["over_budget_pct"] == 100.0
        s, b = req(ui, "GET", "/api/vw/perf")
        assert s == 200 and len(json.loads(b)["series"]["t"]) == 10
    finally:
        ui.stop()


def test_allowed_hosts(tmp_path):
    from viser_webui.server import _host_ok, _name_allowed
    allowed = ("viewer.example.com", ".lab.example.org")
    assert _host_ok("viewer.example.com", allowed) and _host_ok("VIEWER.example.com:443", allowed)
    assert _host_ok("lab.example.org", allowed) and _host_ok("a.b.lab.example.org", allowed)
    assert not _host_ok("evil.example", allowed) and not _host_ok("xlab.example.org", allowed)
    assert not _host_ok("viewer.example.com.evil.example", allowed)
    assert _name_allowed("anything", ("*",)) and _name_allowed("x.example.com", ("*.example.com",))
    (tmp_path / "panel.html").write_text("<div>p</div>")
    ui = WebUI(title="t", panel=tmp_path / "panel.html", port=0, allowed_hosts="viewer.example.com, .lab.example.org")

    @ui.get("/api/echo")
    def echo(q):
        return {"q": q}

    ui.start()
    try:
        assert req(ui, "GET", "/", headers={"Host": "viewer.example.com"})[0] == 200
        assert req(ui, "GET", "/", headers={"Host": "evil.example"})[0] == 403
        # a proxy that rewrites Host: the page's origin is the public name
        assert req(ui, "GET", "/api/echo", headers={"Origin": "https://viewer.example.com"})[0] == 200
        assert req(ui, "GET", "/api/echo", headers={"Origin": "https://evil.example"})[0] == 403
    finally:
        ui.stop()


def test_allowed_hosts_star(tmp_path):
    (tmp_path / "panel.html").write_text("<div>p</div>")
    ui = WebUI(title="t", panel=tmp_path / "panel.html", port=0, allowed_hosts="*")

    @ui.get("/api/echo")
    def echo(q):
        return {"q": q}

    ui.start()
    try:
        assert req(ui, "GET", "/", headers={"Host": "any.domain.example"})[0] == 200          # any name
        assert req(ui, "GET", "/api/echo", headers={"Host": "my.site", "Origin": "https://my.site"})[0] == 200
        assert req(ui, "GET", "/api/echo", headers={"Host": "my.site", "Origin": "https://evil.example"})[0] == 403
        # a proxy rewriting Host but forwarding the public name
        assert req(ui, "GET", "/api/echo", headers={"X-Forwarded-Host": "my.site", "Origin": "https://my.site"})[0] == 200
    finally:
        ui.stop()
