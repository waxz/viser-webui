"""Ready-made panel components: Python side (state, API routes, events) of the JS widgets in static/shell.js.

    views = Views(ui, bounds=lambda: (lo_xyz, hi_xyz))          # -> vw.views(el) in the page
    views.add("robot", lambda: (eye_xyz, target_xyz))           # an extra, app-specific view

    perf = PerfMonitor(ui)                                       # -> vw.perfBadge(el), vw.perfPanel(el)
    perf.add(t=12.3, cycle_ms=20, cycle_max_ms=80, budget_ms=33, n=6, speed=1.0, target=1.0, latency_s=0.04,
             arrived=8, used=6)
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable

from .server import ApiError, WebUI

Vec3 = tuple[float, float, float]


class Views:
    """Camera presets for every open page: top, front, side, iso (framing bounds()) and any you add.

    bounds: () -> (lo, hi) of what to frame (3-tuples, world frame), or None while there is nothing yet.
    Registers POST /api/vw/view {view}; GET /api/vw/views lists the names."""

    BUILTIN = ("top", "front", "side", "iso")

    def __init__(self, ui: WebUI, bounds: Callable[[], tuple[Vec3, Vec3] | None], margin: float = 1.1):
        self.ui, self.bounds, self.margin = ui, bounds, margin
        self.extra: dict[str, Callable[[], tuple[Vec3, Vec3] | None]] = {}
        ui.post("/api/vw/view")(lambda b: self.show(str(b.get("view", ""))))
        ui.get("/api/vw/views")(lambda _q: list(self.BUILTIN) + list(self.extra))

    def add(self, name: str, eye_target: Callable[[], tuple[Vec3, Vec3] | None]) -> None:
        """An extra view: eye_target() -> (camera position, look-at point), or None (not available now)."""
        self.extra[name] = eye_target

    def show(self, name: str) -> dict:
        if name in self.extra:
            et = self.extra[name]()
            if et is None:
                raise ApiError(f"view {name}: not available now")
            self.ui.set_camera(et[0], et[1])
            return {}
        if name not in self.BUILTIN:
            raise ApiError("view: " + ", ".join(list(self.BUILTIN) + list(self.extra)))
        b = self.bounds()
        if b is None:
            raise ApiError("nothing to frame yet")
        lo, hi = b
        c = tuple((a + z) / 2 for a, z in zip(lo, hi))
        d = self.margin * max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], 1.0)
        if name == "top":
            self.ui.set_camera((c[0], c[1] - 1e-3 * d, c[2] + d), c, up=(0, 1, 0))
        elif name == "front":
            self.ui.set_camera((c[0], c[1] - d, c[2] + 0.05 * d), c)
        elif name == "side":
            self.ui.set_camera((c[0] + d, c[1], c[2] + 0.05 * d), c)
        else:
            self.ui.set_camera((c[0] - 0.55 * d, c[1] - 0.55 * d, c[2] + 0.55 * d), c)
        return {}


class PerfMonitor:
    """Timing of a processing loop against a real-time budget: cycle time per frame (mean and worst of each window),
    the budget (the sensor's frame period / speed: a 30 Hz sensor gives 33 ms whether or not every frame is used),
    frames arrived / used, latency (arrival to result), and the speed achieved (data seconds per wall second) against
    its target. Feed it windows (add) or single cycles (cycle); it keeps the last `keep` windows.

    Optional per window: ``parts``, a breakdown of the mean cycle time (ms) by stage (e.g. front end, back end), drawn
    with the cycle time; ``stats``, further series named "group: label [unit]" (e.g. "back end: step, mean [ms]"),
    drawn one plot per group and unit, titled by the group.

    Registers GET /api/vw/perf (the series) and publishes "vw-perf" (summary and series) once a second while pages
    are open; the JS widgets vw.perfBadge / vw.perfPanel draw it."""

    def __init__(self, ui: WebUI, keep: int = 900, every: float = 1.0, recent: float = 3.0):
        self.ui, self.recent = ui, recent
        self.w: deque[dict] = deque(maxlen=keep)
        self.lock = threading.Lock()
        self.t0 = 0.0
        self.version = 0  # bumped by add / reset: the pump publishes when it changed
        ui.get("/api/vw/perf")(lambda _q: self.payload())
        threading.Thread(target=self._pump, args=(every,), daemon=True).start()

    def reset(self, t0: float = 0.0) -> None:
        """A new run: t0 is subtracted from the times (seconds of data)."""
        with self.lock:
            self.w.clear()
            self.t0 = t0
            self.version += 1

    def add(self, t: float, cycle_ms: float, cycle_max_ms: float | None = None, budget_ms: float | None = None,
            n: int = 1, speed: float | None = None, target: float = 0.0, latency_s: float | None = None,
            latency_max_s: float | None = None, arrived: int | None = None, used: int | None = None,
            wall: float | None = None, parts: dict[str, float] | None = None,
            stats: dict[str, float | None] | None = None) -> None:
        """One window: t (data time at its end), the mean cycle time of its n frames and the worst, the budget, the
        speed achieved and its target (0: free running), latency (mean, worst), frames arrived and used."""
        with self.lock:
            self.w.append({"t": t, "wall": time.time() if wall is None else wall, "n": n, "cyc": cycle_ms,
                           "cmax": cycle_ms if cycle_max_ms is None else cycle_max_ms, "budget": budget_ms, "speed": speed,
                           "target": target, "lat": latency_s, "lmax": latency_max_s,
                           "arrived": n if arrived is None else arrived, "used": n if used is None else used,
                           "parts": dict(parts or {}), "stats": dict(stats or {})})
            self.version += 1

    def summary(self) -> dict | None:
        with self.lock:
            W = list(self.w)
        if not W:
            return None
        cut = W[-1]["wall"] - self.recent
        R = [w for w in W if w["wall"] >= cut] or W[-1:]
        n = sum(w["n"] for w in R) or 1
        bud = [w["budget"] for w in R if w["budget"]]
        if len(R) > 1 and R[-1]["wall"] > R[0]["wall"]:
            speed = (R[-1]["t"] - R[0]["t"]) / (R[-1]["wall"] - R[0]["wall"])
        else:
            speed = R[-1]["speed"]
        arrived, used = sum(w["arrived"] for w in R), sum(w["used"] for w in R)
        lat = [w["lat"] for w in R if w["lat"] is not None]
        budget = sum(bud) / len(bud) if bud else None
        return {"cycle_ms": sum(w["cyc"] * w["n"] for w in R) / n, "cycle_max_ms": max(w["cmax"] for w in R),
                "budget_ms": budget, "speed": speed, "target": R[-1]["target"], "arrived": arrived, "used": used,
                "used_pct": 100.0 * used / arrived if arrived else None,
                "latency_s": sum(lat) / len(lat) if lat else None,
                "latency_max_s": max((w["lmax"] for w in R if w["lmax"] is not None), default=None),
                "over_budget_pct": (100.0 * sum(1 for w in W if budget and w["cmax"] > w["budget"]) / len(W)) if budget else None,
                "parts": self._mean_of(R, "parts", n), "stats": self._mean_of(R, "stats", None)}

    @staticmethod
    def _mean_of(R: list[dict], key: str, n: int | None) -> dict:
        """Per name, the mean over the windows R (weighted by their frames when n is given), skipping missing values."""
        out = {}
        for name in dict.fromkeys(k for w in R for k in w[key]):
            vals = [(w[key][name], w["n"]) for w in R if w[key].get(name) is not None]
            if vals:
                wsum = sum(c for _, c in vals) if n else len(vals)
                out[name] = sum(v * (c if n else 1) for v, c in vals) / (wsum or 1)
        return out

    def series(self) -> dict:
        with self.lock:
            W = list(self.w)
        k = 8  # the speed over ~8 windows: single windows jump with uneven data spacing
        speed = []
        for j, w in enumerate(W):
            a = W[max(0, j - k)]
            speed.append((w["t"] - a["t"]) / (w["wall"] - a["wall"]) if j and w["wall"] > a["wall"] else w["speed"])
        return {"t": [w["t"] - self.t0 for w in W], "cycle": [w["cyc"] for w in W], "cycle_max": [w["cmax"] for w in W],
                "budget": [w["budget"] for w in W], "speed": speed, "target": W[-1]["target"] if W else 0,
                "latency": [w["lat"] for w in W], "used_pct": [100.0 * w["used"] / w["arrived"] if w["arrived"] else None for w in W],
                "parts": {k: [w["parts"].get(k) for w in W] for k in dict.fromkeys(k for w in W for k in w["parts"])},
                "stats": {k: [w["stats"].get(k) for w in W] for k in dict.fromkeys(k for w in W for k in w["stats"])}}

    def payload(self) -> dict:
        return {"summary": self.summary(), "series": self.series()}

    def _pump(self, every: float) -> None:
        sent = -1
        while True:
            time.sleep(every)
            if self.ui.clients and self.version != sent:
                sent = self.version
                self.ui.publish("vw-perf", self.payload())
