"""Example: a live SLAM viewer on viser_webui.

    python examples/slam_viewer/app.py [--port 8097] [--slam-viewer DIR] [--runs DIR]

The 3D view is viser: each submap's point cloud under a frame of its own (an optimisation only moves frames), the
trajectory, the loop closures (line from where the keyframe was to where the match put it, markers at both ends), the
live scan and the robot. The side panel (panel.html / panel.js) runs, replays and stops SLAM runs, shows progress,
counters, map size and the loop events, and sets the display; Python drives the scene.

Runs come from a SLAM producer that writes an event stream (events.jsonl: start, prog, sm, poses, loop, stats, end;
the format of slam-dev's slam_viewer (github.com/waxz/slam-dev)). Starting, stopping and scoring runs reuse that
viewer's run manager (--slam-viewer: the folder with its server.py).
"""

from __future__ import annotations

import argparse
import subprocess
import importlib.util
import json
import math
import threading
import time
from pathlib import Path

import numpy as np

import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cad_map import LABELS as CAD_LABELS, CadMap  # noqa: E402
from lio_view import LioView  # noqa: E402
from vslam_view import VslamView  # noqa: E402
from localizer import Localizer  # noqa: E402
from map_exporter import MapExporter, OriginEditor  # noqa: E402
from gpu_jobs import GpuJobs  # noqa: E402
from loop_editor import Editor  # noqa: E402
from viser_webui import ApiError, Data, File, PerfMonitor, Views, WebUI  # noqa: E402

HERE = Path(__file__).resolve().parent
HELD_TIMEOUT_SCANS = 400  # a held (big) loop candidate not confirmed within this many scans is drawn as expired
# a GPU job's comparison layers: name -> (array in the job's .npz, colour, kind, height, shown by default)
GPU_LAYERS_DEFAULT = {
    "map_in": ("map_in", (59, 130, 246), "cloud", 0.0, False),     # the run's own map (its trajectory)
    "map_out": ("map_out", (234, 88, 12), "cloud", 0.02, True),    # the map at the refined trajectory
    "traj_in": ("traj_in", (37, 99, 235), "path", 0.06, True),
    "traj_out": ("traj_out", (234, 88, 12), "path", 0.08, True),
    "gt": ("gt", (134, 239, 172), "band", 0.04, True),             # under the others, wider: both stay visible
    "loops": ("loops_out", (147, 51, 234), "links", 0.09, False),
}
GPU_LAYERS = {k: v[:4] for k, v in GPU_LAYERS_DEFAULT.items()}
# the CAD map's layers: name -> (colour, kind, height); shown by default
CAD_LAYERS = {
    "walls": ((124, 58, 237), "segs", 0.10), "arcs": ((22, 163, 74), "segs", 0.10),
    "doors": ((22, 163, 74), "segs", 0.11), "openings": ((134, 239, 172), "segs", 0.11),
    "occludeds": ((156, 163, 175), "segs", 0.11), "blockeds": ((245, 158, 11), "segs", 0.11),
    "pts_structure": ((156, 163, 175), "pts", 0.0), "pts_clutter": ((245, 158, 11), "pts", 0.01),
    "pts_transient": ((239, 68, 68), "pts", 0.02), "pts_other": ((147, 197, 253), "pts", 0.0),
}
CAD_DEFAULT_ON = {"walls": True, "arcs": True, "doors": True, "openings": True, "occludeds": False, "blockeds": False,
                  "pts_structure": False, "pts_clutter": True, "pts_transient": True, "pts_other": False}
KINDS = {"ok": ((22, 163, 74), "accepted"), "degen": ((8, 145, 178), "corridor match"), "held": ((217, 119, 6), "held (big)"),
         "big": ((220, 38, 38), "confirmed big"), "nb": ((156, 163, 175), "rejected: neighbourhood"),
         "degen_big": ((147, 51, 234), "corridor: too big"),
         "expired": ((209, 213, 219), "held, not confirmed")}  # a held candidate later rejected or timed out: never applied


def load_run_manager(folder: Path):
    spec = importlib.util.spec_from_file_location("slam_viewer_server", folder / "server.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def golden(i: int) -> tuple[int, int, int]:
    h = (i * 137.508) % 360 / 60
    c, m = 0.62, 0.18
    x = c * (1 - abs(h % 2 - 1))
    r, g, b = [(c, x, 0), (x, c, 0), (0, c, x), (0, x, c), (x, 0, c), (c, 0, x)][int(h) % 6]
    return int(255 * (r + m)), int(255 * (g + m)), int(255 * (b + m))


def quat_z(th: float) -> tuple[float, float, float, float]:
    return (math.cos(th / 2), 0.0, 0.0, math.sin(th / 2))


def _perf_parts(e: dict) -> dict | None:
    """The cycle split (ct_frontend's perf event): by phase on the tracking thread (registration, map update, the back
    end's step or wait, the viewer output, the rest); older events: the front end and the back end on the tracker."""
    if "ph_reg_ms" in e:  # by phase on the tracking thread (ms per frame)
        return {"registration": e["ph_reg_ms"], "map update": e["ph_map_ms"], "back end": e["ph_back_ms"],
                "viewer output": e["ph_view_ms"], "other": e["ph_other_ms"]}
    if "fe_ms" not in e:
        return None
    return {"front end": e["fe_ms"], "back end on tracker": e["bw_ms"]}


def _perf_stats(e: dict) -> dict | None:
    """Further series: the back-end steps' compute time and the worst wait; the odometry stream's time offset, heading
    sigma and share of extrapolated sweeps."""
    if "fe_ms" not in e:
        return None
    st = {"back end: tracker wait, worst [ms]": e["bw_max_ms"]}
    if e.get("bs_n"):
        st.update({"back end: step, mean [ms]": e["bs_ms"], "back end: step, worst [ms]": e["bs_max_ms"]})
    if "odom_tau_ms" in e:
        st.update({"odometry time offset: tau [s]": e["odom_tau_ms"] / 1e3,
                   "odometry heading sigma: per sweep [deg]": e["odom_sig_deg"],
                   "odometry extrapolated: sweeps [%]": e["odom_extrap_pct"]})
    return st


class Feed:
    """One run's events -> the viser scene and the panel's state. Replays (paced) or follows a live run."""

    def __init__(self, ui: WebUI, runs, perf: PerfMonitor):
        self.ui, self.runs, self.perfmon = ui, runs, perf
        self.lock = threading.RLock()
        self.display = {"point_size": 0.06, "colour": "uniform", "map_rgb": (60, 60, 60), "traj_width": 3.0,
                        "show": {k: k not in ("ok", "degen", "expired") for k in KINDS}, "scan": True, "free": True,
                        "walls": True, "true_walls": True, "gt": True}
        self.gt_lookup = None  # run id -> the ground-truth file of its dataset, or None (set by main)
        self.thread: threading.Thread | None = None
        self.stop_flag = threading.Event()
        self.reset(None, 0)

    # ---- state ---------------------------------------------------------------------------------------------------
    def reset(self, run, speed):
        self.run, self.speed = run, speed
        self.n, self.t0, self.t1, self.framework = 1, 0.0, 1.0, "ours"
        self.last, self.stats, self.ended = None, {}, False
        self.sm: dict[int, np.ndarray] = {}
        self.sm_origin: dict[int, int] = {}  # submap -> its origin keyframe (the pose graph's node)
        self.sm_op: dict[int, tuple] = {}  # submap -> its origin pose when it was sent (until a pose list has it)
        self.overlay: dict = {"walls": None, "true_walls": None, "metrics": None,  # extracted walls (map frame)
                              "gpu": None, "gpu_job": None,  # a GPU job's comparison (the run's frame)
                              "cad": None}  # the run's CAD map (cad_cv): walls, gaps, labelled points
        self.previewing = False  # a simulator environment shown alone (the run's map hidden)
        self.gpu_hide_run = False  # a GPU job's comparison shown alone (the run's own map and trajectory hidden)
        self.cad_hide_run = False  # the CAD map shown alone
        self.sm_free: dict[int, np.ndarray] = {}  # submap -> its clear area (--free-space: cells seen through, 20 cm)
        self.start_params: dict = {}
        self.poses: list[tuple[float, float, float]] = []
        self.traj: list[tuple[float, float]] = []
        self.loops: list[dict] = []
        self.sel = -1
        self.dirty_sm: set[int] = set()
        self.dirty_poses = self.dirty_traj = self.dirty_loops = True
        self.scan = None
        self.handles: dict[str, object] = {}
        self.frames: dict[int, object] = {}
        self.size = None
        self.size_at = 0.0
        self.record, self.paused, self.anchor, self.replay_t = None, False, None, None
        self.framed = False  # a newly shown run is framed once its trajectory appears
        # the dataset's ground truth (simulations, OpenLORIS, Stata): its poses (t, x, y, th), drawn in the run's frame
        # once the run's first stamp is known (SLAM starts at the zero pose: the ground truth relative to its pose then)
        self.gt_raw: np.ndarray | None = None
        self.gt: np.ndarray | None = None
        self.dirty_gt = False

    def _load_gt(self, run: str | None) -> np.ndarray | None:
        """The ground truth of the run's dataset (a TUM file: t x y z qx qy qz qw) as (t, x, y, yaw), or None."""
        path = self.gt_lookup(run) if (run and self.gt_lookup) else None
        if not path or not Path(path).exists():
            return None
        try:
            a = np.loadtxt(path, ndmin=2)
        except Exception:
            return None
        if a.shape[1] < 8 or len(a) < 2:
            return None
        a = a[np.argsort(a[:, 0])]
        yaw = np.arctan2(2 * (a[:, 7] * a[:, 6] + a[:, 4] * a[:, 5]), 1 - 2 * (a[:, 5] ** 2 + a[:, 6] ** 2))
        return np.c_[a[:, 0], a[:, 1], a[:, 2], yaw]

    def _gt_in_run_frame(self, t0: float) -> np.ndarray | None:
        """The ground truth relative to its pose at the run's first stamp (where SLAM's zero pose is), as (x, y)."""
        g = self.gt_raw
        if g is None:
            return None
        j = int(np.clip(np.searchsorted(g[:, 0], t0), 0, len(g) - 1))
        x0, y0, th0 = g[j, 1], g[j, 2], g[j, 3]
        c, s = np.cos(-th0), np.sin(-th0)
        dx, dy = g[:, 1] - x0, g[:, 2] - y0
        keep = g[:, 0] >= t0 - 1e-6
        return np.c_[c * dx - s * dy, s * dx + c * dy][keep]

    def open(self, run: str, speed: float = 0.0, record: Path | None = None):
        """Show a run (live: follows it while it runs) or replay it (speed > 0: paced by the log's time); or replay a
        record file (an exported run). A replay reads the recorded events: no SLAM runs."""
        self.close()
        with self.lock:
            self._clear_scene()
            self.reset(run if record is None else f"record:{record.name}", speed)
            self.record = record
            self.gt_raw = self._load_gt(run) if record is None else None
            self.perfmon.reset()
            self.paused = False
            self.anchor = None  # replay clock: (wall time, log time) it runs from
            self.replay_t = None
        self.stop_flag = threading.Event()
        self.thread = threading.Thread(target=self._read, args=(run, record, self.stop_flag), daemon=True)
        self.thread.start()

    def close(self):
        self.stop_flag.set()
        if self.thread:
            self.thread.join(2)
        self.thread = None

    def set_speed(self, speed: float):
        with self.lock:
            if self.replay_t is not None:
                self.anchor = (time.time(), self.replay_t)  # keep the position, change the pace
            self.speed = speed

    def pause(self, on: bool):
        with self.lock:
            self.paused = on
            if not on and self.replay_t is not None:
                self.anchor = (time.time(), self.replay_t)

    # ---- reading the events --------------------------------------------------------------------------------------
    def _lines(self, run, record, stop):
        """The event lines: a record file (gzip), or a run's events.jsonl, followed while the run runs."""
        if record is not None:
            import gzip

            with gzip.open(record, "rb") as fh:
                for ln in fh:
                    if stop.is_set():
                        return
                    yield ln
            return
        f = self.runs.runs_dir / run / "events.jsonl"
        for _ in range(100):
            if f.exists() or stop.is_set():
                break
            time.sleep(0.1)
        pos, buf = 0, b""
        while not stop.is_set():
            chunk = b""
            if f.exists():
                with open(f, "rb") as fh:
                    fh.seek(pos)
                    chunk = fh.read(1 << 20)
                pos += len(chunk)
            if chunk:
                buf += chunk
                lines = buf.split(b"\n")
                buf = lines[-1]
                yield from lines[:-1]
                continue
            if self.speed > 0 or self.ended or self.runs.status(run) != "running":
                return
            yield None  # nothing new: a moment to draw
            stop.wait(0.2)

    def _read(self, run, record, stop):
        last_draw = 0.0
        for ln in self._lines(run, record, stop):
            if stop.is_set():
                return
            if ln is None:
                self._draw()
                continue
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if self.speed > 0 and e.get("e") == "prog":  # a replay: paced by the log's time
                while not stop.is_set():
                    with self.lock:
                        if self.paused:
                            wait = 0.1
                        else:
                            if self.anchor is None:
                                self.anchor = (time.time(), e["t"])
                            w0, ta = self.anchor
                            wait = w0 + (e["t"] - ta) / self.speed - time.time()
                            if wait > 2.0:  # a long pause in the log (the robot stopped): do not wait it out
                                self.anchor = (w0 - (wait - 2.0), ta)
                                wait = 2.0
                    if wait <= 0:
                        break
                    self._draw()
                    stop.wait(min(wait, 0.2))
                self.replay_t = e["t"]
            with self.lock:
                self._event(e)
            if time.time() - last_draw > 0.2:
                self._draw()
                last_draw = time.time()
        with self.lock:
            self.ended = True
        self._draw()

    def _event(self, e):
        k = e.get("e")
        if k == "start":
            self.n, self.t0, self.t1 = e.get("n", 1), e.get("t0", 0.0), e.get("t1", 1.0)
            self.gt, self.dirty_gt = self._gt_in_run_frame(self.t0), True
            self.perfmon.reset(self.t0)
            self.framework = e.get("framework", "ours")
            self.start_params = e.get("params") or {}
            if self.framework == "cartographer":
                self.display["show"]["ok"] = True
        elif k == "prog":
            self.last = e
            i_now = int(e.get("i", 0))
            for h in self.loops:
                if h.get("k") == "held" and not h.get("confirmed") and i_now - int(h.get("i", i_now)) > HELD_TIMEOUT_SCANS:
                    h["k"] = "expired"
                    self.dirty_loops = True
            if e.get("scan"):
                p = np.asarray(e["scan"], np.float32).reshape(-1, 2) / 100.0
                self.scan = np.c_[p, np.zeros(len(p), np.float32)]
        elif k == "stats":
            self.stats = e
        elif k == "sm":
            p = np.asarray(e["pts"], np.float32).reshape(-1, e.get("dim", 2)) / 100.0
            if p.shape[1] == 2:
                p = np.c_[p, np.zeros(len(p), np.float32)]
            self.sm[e["id"]] = p
            if "o" in e:
                self.sm_origin[e["id"]] = int(e["o"])
            if "op" in e:
                self.sm_op[e["id"]] = tuple(e["op"])
                if e["id"] >= len(self.poses):
                    self.dirty_poses = True  # its frame placed at that pose now, not at the origin
            if e.get("free"):
                f = np.asarray(e["free"], np.float32).reshape(-1, 2) / 100.0
                self.sm_free[e["id"]] = np.c_[f, np.full(len(f), -0.02, np.float32)]
            self.dirty_sm.add(e["id"])
        elif k == "poses":
            pd, td = e.get("pd", 3), e.get("td", 2)
            s = e["sm"]
            self.poses = [tuple(s[i:i + 3]) for i in range(0, len(s), pd)]
            k0 = e.get("from", 0) // 4
            del self.traj[k0:]
            t = e["traj"]
            self.traj += [(t[i], t[i + 1]) for i in range(0, len(t), td)]
            self.dirty_poses = self.dirty_traj = True
        elif k == "loop":
            e["n"] = len(self.loops)
            e["src"] = e.get("src", "fixed")
            if e.get("k") in ("nb", "big", "degen_big"):  # the same candidate resolved (same submap, target within 2 m)
                for h in self.loops:
                    if (h.get("k") == "held" and not h.get("confirmed") and h.get("sm") == e.get("sm")
                            and math.hypot(h["q"][0] - e["q"][0], h["q"][1] - e["q"][1]) < 2.0):
                        if e.get("k") == "big":
                            h["confirmed"] = True  # the back end confirmed it (the big event is the applied loop)
                        else:
                            h["k"] = "expired"
            self.loops.append(e)
            self.dirty_loops = True
        elif k == "perf":  # the producer's timing windows -> the library's monitor
            self.perfmon.add(t=e["t"], cycle_ms=e["cyc_ms"], cycle_max_ms=e["cyc_max_ms"], budget_ms=e.get("budget_ms"),
                             n=e.get("n", 1), speed=e.get("speed"), target=e.get("target", 0.0),
                             latency_s=e.get("lat_s") if e.get("target") else None,
                             latency_max_s=e.get("lat_max_s") if e.get("target") else None,
                             arrived=e.get("arrived"), used=e.get("used"), wall=e.get("el"),
                             parts=_perf_parts(e), stats=_perf_stats(e))
        elif k == "end":
            self.ended = True

    # ---- the scene -----------------------------------------------------------------------------------------------
    def _clear_scene(self):
        for name in ("/map", "/traj", "/gt", "/loops", "/scan", "/robot", "/sel", "/overlay", "/env"):
            try:
                self.ui.scene.add_frame(name, show_axes=False).remove()
            except Exception:  # noqa: BLE001
                pass
        for h in list(getattr(self, "handles", {}).values()) + list(getattr(self, "frames", {}).values()):
            try:
                h.remove()
            except Exception:  # noqa: BLE001
                pass

    def _colour(self, i: int, p: np.ndarray):
        mode = self.display["colour"]
        if mode == "submap":
            return golden(i)
        if mode == "height" and len(p):
            z = p[:, 2]
            t = (z - z.min()) / max(float(z.max() - z.min()), 1e-3)
            return (np.c_[np.clip(1.5 - np.abs(4 * t - 3), 0, 1), np.clip(1.5 - np.abs(4 * t - 2), 0, 1),
                          np.clip(1.5 - np.abs(4 * t - 1), 0, 1)] * 255).astype(np.uint8)
        return tuple(self.display["map_rgb"])

    def _cloud(self, i: int):
        p = self.sm[i]
        if i not in self.frames:
            P = self.poses[i] if i < len(self.poses) else self.sm_op.get(i, (0.0, 0.0, 0.0))
            self.frames[i] = self.ui.scene.add_frame(f"/map/sm{i}", wxyz=quat_z(P[2]), position=(P[0], P[1], 0.0),
                                                     show_axes=False)
        sel = self.loops[self.sel] if 0 <= self.sel < len(self.loops) else None
        col = (192, 38, 211) if sel and sel.get("sm") == i else self._colour(i, p)
        self.handles[f"sm{i}"] = self.ui.scene.add_point_cloud(f"/map/sm{i}/pts", points=p, colors=col,
                                                               point_size=self.display["point_size"], point_shape="circle")
        fr = self.sm_free.get(i)
        if fr is not None and len(fr) and self.display.get("free", True):  # the clear area: a pale floor under the walls
            self.handles[f"free{i}"] = self.ui.scene.add_point_cloud(f"/map/sm{i}/free", points=fr, colors=(205, 228, 250),
                                                                     point_size=0.21, point_shape="square")
        elif f"free{i}" in self.handles:
            self.handles.pop(f"free{i}").remove()

    def _draw(self):
        with self.lock:
            sc = self.ui.scene
            for i in sorted(self.dirty_sm):
                self._cloud(i)
            self.dirty_sm.clear()
            if self.dirty_poses:
                for i, f in self.frames.items():
                    P = self.poses[i] if i < len(self.poses) else self.sm_op.get(i)
                    if P is not None:
                        f.position, f.wxyz = (P[0], P[1], 0.0), quat_z(P[2])
                self.dirty_poses = False
            if not self.framed and len(self.traj) > 5 and getattr(self, "on_first_map", None):
                self.framed = True
                threading.Thread(target=self.on_first_map, daemon=True).start()
            if self.dirty_gt or self.dirty_traj:
                if self.gt is not None and len(self.gt) > 1 and self.display.get("gt", True):
                    g = self.gt[:: max(1, len(self.gt) // 20000)].astype(np.float32)
                    # on top of the trajectory and thinner: where they agree (accurate runs) both stay visible
                    seg = np.stack([np.c_[g[:-1], np.full(len(g) - 1, 0.03)], np.c_[g[1:], np.full(len(g) - 1, 0.03)]], 1)
                    self.handles["gt"] = sc.add_line_segments("/gt", points=seg, colors=(21, 128, 61),
                                                              thickness=max(1.0, 0.4 * self.display["traj_width"]), thickness_units="screen")
                elif "gt" in self.handles:
                    self.handles.pop("gt").remove()
                self.dirty_gt = False
            if self.dirty_traj and len(self.traj) > 1:
                t = np.asarray(self.traj, np.float32)
                seg = np.stack([np.c_[t[:-1], np.zeros(len(t) - 1)], np.c_[t[1:], np.zeros(len(t) - 1)]], 1)
                self.handles["traj"] = sc.add_line_segments("/traj", points=seg, colors=(244, 114, 48),
                                                            thickness=self.display["traj_width"], thickness_units="screen")
                self.dirty_traj = False
            if self.dirty_loops:
                self._draw_loops()
                self.dirty_loops = False
            live = not self.ended and self.scan is not None and self.display["scan"]
            if live:
                self.handles["scan"] = sc.add_point_cloud("/scan", points=self.scan, colors=(220, 38, 38), point_size=0.08,
                                                          point_shape="circle")
            elif "scan" in self.handles:
                self.handles.pop("scan").remove()
            if self.last and not self.ended:
                e = self.last
                self.handles["robot"] = sc.add_frame("/robot", wxyz=quat_z(e["th"]), position=(e["x"], e["y"], 0.0),
                                                     axes_length=1.2, axes_radius=0.06)
            elif "robot" in self.handles:
                self.handles.pop("robot").remove()
            if (self.previewing or getattr(self, "gpu_hide_run", False) or getattr(self, "cad_hide_run", False)
                    or getattr(self, "loc_hide_run", False)):
                self._set_run_visible(False)

    def _draw_loops(self):
        sc = self.ui.scene
        for k, (rgb, _) in KINDS.items():
            L = [e for e in self.loops if e["k"] == k]
            name = f"loops_{k}"
            for suffix in ("", "_p", "_q"):
                if name + suffix in self.handles:
                    self.handles.pop(name + suffix).remove()
            if not L or not self.display["show"].get(k, True):
                continue
            p = np.array([[e["p"][0], e["p"][1], 0.05] for e in L], np.float32)
            q = np.array([[e["q"][0], e["q"][1], 0.05] for e in L], np.float32)
            self.handles[name] = sc.add_line_segments(f"/loops/{k}", points=np.stack([p, q], 1), colors=rgb, thickness=2.0, thickness_units="screen")
            self.handles[name + "_p"] = sc.add_point_cloud(f"/loops/{k}_p", points=p, colors=rgb, point_size=0.35,
                                                           point_shape="sparkle")
            self.handles[name + "_q"] = sc.add_point_cloud(f"/loops/{k}_q", points=q, colors=rgb, point_size=0.25,
                                                           point_shape="circle")
        for s in ("sel", "sel_p", "sel_q"):
            if s in self.handles:
                self.handles.pop(s).remove()
        if 0 <= self.sel < len(self.loops):
            e = self.loops[self.sel]
            rgb = KINDS.get(e["k"], ((0, 0, 0), ""))[0]
            p = np.array([[e["p"][0], e["p"][1], 0.1]], np.float32)
            q = np.array([[e["q"][0], e["q"][1], 0.1]], np.float32)
            self.handles["sel"] = sc.add_line_segments("/sel/line", points=np.stack([p, q], 1), colors=rgb, thickness=6.0, thickness_units="screen")
            self.handles["sel_p"] = sc.add_point_cloud("/sel/p", points=p, colors=rgb, point_size=1.0, point_shape="sparkle")
            self.handles["sel_q"] = sc.add_point_cloud("/sel/q", points=q, colors=rgb, point_size=0.7, point_shape="circle")

    # ---- overlays: extracted walls, the true floor plan, a simulator environment preview -------------------------
    def set_walls(self, w: dict):
        """walls.json of the shown run: segments in the world frame (a simulation) with world_from_map, drawn in the
        map frame over the SLAM map; the true walls with them"""
        tx, ty, th = w.get("world_from_map", [0, 0, 0])
        c, s = math.cos(th), math.sin(th)

        def to_map(x, y):  # the inverse of world_from_map
            dx, dy = x - tx, y - ty
            return c * dx + s * dy, -s * dx + c * dy

        def segs(L):
            out = []
            for a in L:
                x0, y0 = to_map(a[0], a[1])
                x1, y1 = to_map(a[2], a[3])
                out.append([[x0, y0, 0.03], [x1, y1, 0.03]])
            return np.asarray(out, np.float32) if out else None

        def arc_lines(cx, cy, r, a0, a1, n=48):  # an arc as a polyline
            t = np.radians(np.linspace(a0, a1, n))
            x, y = cx + r * np.cos(t), cy + r * np.sin(t)
            return [[x[i], y[i], x[i + 1], y[i + 1]] for i in range(n - 1)]

        S = [[*q["p0"], *q["p1"]] for q in w.get("segments", [])]
        T = [q["thickness"] > 0.08 for q in w.get("segments", [])]
        for a in w.get("arcs", []):
            L = arc_lines(*a["c"], a["r"], a["a0"], a["a1"])
            S += L
            T += [a["thickness"] > 0.08] * len(L)
        G = list(w.get("true_walls", []))
        for a in w.get("true_arcs", []):
            G += arc_lines(*a)
        with self.lock:
            self.overlay = {"walls": segs(S), "thick": np.array(T, bool), "true_walls": segs(G), "metrics": w.get("metrics")}
        self.draw_overlay()

    def draw_overlay(self):
        sc = self.ui.scene
        with self.lock:
            for k in ("walls", "walls_thick", "true_walls") + tuple(f"gpu_{k}" for k in GPU_LAYERS) + tuple(f"cad_{k}" for k in CAD_LAYERS):
                if k in self.handles:
                    self.handles.pop(k).remove()
            o = self.overlay
            cad = o.get("cad")
            if cad:
                on, ps = cad["layers"], self.display.get("point_size", 0.06)
                for k, (col, kind, z) in CAD_LAYERS.items():
                    if not on.get(k):
                        continue
                    a = cad["geom"].get(k)
                    if a is None or len(a) == 0:
                        continue
                    if kind == "segs":
                        P = np.concatenate([a, np.full(a.shape[:2] + (1,), z)], -1).astype(np.float32)
                        self.handles[f"cad_{k}"] = sc.add_line_segments(f"/overlay/cad/{k}", points=P, colors=col,
                                                                        thickness=4.0 if k in ("walls", "doors") else 2.0,
                                                                        thickness_units="screen")
                    else:
                        P = np.c_[a, np.full(len(a), z)].astype(np.float32)
                        self.handles[f"cad_{k}"] = sc.add_point_cloud(f"/overlay/cad/{k}", points=P, colors=col, point_size=ps)
            g = o.get("gpu")
            if g:
                D, on, ps = g["data"], g["layers"], self.display.get("point_size", 0.06)
                tw = self.display.get("traj_width", 3.0)
                for k, (src, col, kind, z) in GPU_LAYERS.items():
                    a = D.get(src)
                    if not on.get(k) or a is None or len(a) == 0:
                        continue
                    if kind == "cloud":
                        P = np.c_[a, np.full(len(a), z)].astype(np.float32)
                        self.handles[f"gpu_{k}"] = sc.add_point_cloud(f"/overlay/gpu/{k}", points=P, colors=col, point_size=ps)
                    elif kind in ("path", "band") and len(a) > 1:
                        P = np.c_[a, np.full(len(a), z)].astype(np.float32)
                        self.handles[f"gpu_{k}"] = sc.add_line_segments(f"/overlay/gpu/{k}", points=np.stack([P[:-1], P[1:]], 1),
                                                                        colors=col, thickness=(tw + 6.0) if kind == "band" else tw,
                                                                        thickness_units="screen")
                    elif kind == "links":
                        A = np.c_[a[:, :2], np.full(len(a), z)]; B = np.c_[a[:, 2:4], np.full(len(a), z)]
                        self.handles[f"gpu_{k}"] = sc.add_line_segments(f"/overlay/gpu/{k}", points=np.stack([A, B], 1).astype(np.float32),
                                                                        colors=col, thickness=1.0, thickness_units="screen")
            if o.get("true_walls") is not None and self.display.get("true_walls", True):
                self.handles["true_walls"] = sc.add_line_segments("/overlay/true", points=o["true_walls"], colors=(22, 163, 74),
                                                                  thickness=7.0, thickness_units="screen")
            if o.get("walls") is not None and self.display.get("walls", True):
                W, T = o["walls"], o["thick"]
                if (~T).any():
                    self.handles["walls"] = sc.add_line_segments("/overlay/walls", points=W[~T], colors=(124, 58, 237),
                                                                 thickness=4.0, thickness_units="screen")  # violet: not the map's grey
                if T.any():  # thicker than 8 cm: a doubled wall
                    self.handles["walls_thick"] = sc.add_line_segments("/overlay/walls_thick", points=W[T], colors=(220, 38, 38),
                                                                       thickness=4.0, thickness_units="screen")

    def set_gpu(self, data: dict | None, job: str | None = None, layers: dict | None = None, hide_run: bool | None = None):
        """A GPU job's comparison over the run: maps and trajectories before (blue) and after (orange), the ground truth
        aligned to the result (green), the accepted loops; data None removes it. layers: {name: on}; hide_run: the
        run's own map and trajectory hidden, so the two maps can be compared alone."""
        with self.lock:
            if data is None:
                self.overlay["gpu"], self.overlay["gpu_job"] = None, None
                hide_run = False
            else:
                old = self.overlay.get("gpu")
                on = dict(old["layers"]) if old and old.get("job") == job else {k: v[4] for k, v in GPU_LAYERS_DEFAULT.items()}
                on.update({k: bool(v) for k, v in (layers or {}).items() if k in GPU_LAYERS})
                self.overlay["gpu"] = {"data": data, "layers": on, "job": job}
                self.overlay["gpu_job"] = job
            if hide_run is not None:
                self.gpu_hide_run = bool(hide_run)
                self._set_run_visible(not self.gpu_hide_run and not self.previewing)
        self.draw_overlay()

    def gpu_state(self):
        g = self.overlay.get("gpu")
        if not g:
            return None
        D = g["data"]
        return {"job": g["job"], "layers": g["layers"], "hide_run": getattr(self, "gpu_hide_run", False),
                "have": {k: bool(D.get(v[0]) is not None and len(D.get(v[0])) > 0) for k, v in GPU_LAYERS.items()},
                "points": {k: int(len(D[v[0]])) for k, v in GPU_LAYERS.items() if v[2] == "cloud" and D.get(v[0]) is not None}}

    def set_cad(self, res: dict | None, layers: dict | None = None, hide_run: bool | None = None):
        """The run's CAD map over the run: walls, the virtual lines' gaps by type, the points by label."""
        with self.lock:
            if res is not None:
                J, P, L = res["json"], res["pts"], res["labels"]
                g = {"walls": np.array([[w["p0"], w["p1"]] for w in J["walls"]], float).reshape(-1, 2, 2)}
                for typ in ("door", "opening", "occluded", "blocked"):
                    segs = []
                    for v in J.get("virtual_lines", []):
                        t = np.radians(v["theta_deg"]); dk = np.array([np.cos(t), np.sin(t)]); nk = np.array([np.sin(t), -np.cos(t)])
                        for gp in v["gaps"]:
                            if gp["type"] == typ:
                                segs.append([nk * v["rho"] + dk * gp["u0"], nk * v["rho"] + dk * gp["u1"]])
                    g[typ + "s"] = np.array(segs, float).reshape(-1, 2, 2)
                arcs = []
                for a in J.get("arcs", []):
                    t = np.radians(np.linspace(a["a0"], a["a1"], 24)); xy = np.c_[a["c"][0] + a["r"] * np.cos(t), a["c"][1] + a["r"] * np.sin(t)]
                    arcs += [[xy[i], xy[i + 1]] for i in range(len(xy) - 1)]
                g["arcs"] = np.array(arcs, float).reshape(-1, 2, 2)
                step = max(1, len(P) // 300000)
                for k, lab in enumerate(CAD_LABELS):
                    g["pts_" + lab] = P[::step][L[::step] == k]
                old = self.overlay.get("cad")
                on = dict(old["layers"]) if old else {k: v for k, v in CAD_DEFAULT_ON.items()}
                self.overlay["cad"] = {"geom": g, "layers": on, "json": J,
                                       "counts": {lab: int((L == k).sum()) for k, lab in enumerate(CAD_LABELS)}}
            cad = self.overlay.get("cad")
            if cad and layers:
                cad["layers"].update({k: bool(v) for k, v in layers.items() if k in CAD_LAYERS})
            if hide_run is not None:
                self.cad_hide_run = bool(hide_run)
                self._set_run_visible(not self.cad_hide_run and not self.previewing)
        self.draw_overlay()

    def cad_state(self):
        cad = self.overlay.get("cad")
        if not cad:
            return None
        J = cad["json"]
        n = max(1, sum(cad["counts"].values()))
        return {"layers": cad["layers"], "hide_run": self.cad_hide_run,
                "stats": {"walls": len(J["walls"]), "length_m": J.get("length_m"), "arcs": len(J.get("arcs", [])),
                          "directions": len(J.get("directions_deg", [])), "perpendicular_pairs": J.get("perpendicular_pairs"),
                          "virtual_lines": len(J.get("virtual_lines", [])), "gaps": J.get("gaps"),
                          "snapped_ends": J.get("snapped_ends"), "chunks": J.get("chunks"),
                          "labels_pct": {k: round(100 * v / n, 1) for k, v in cad["counts"].items()},
                          "points": n, "points_MB": round(n * 8 / 1e6, 2), "cad_kB": round(len(J["walls"]) * 16 / 1e3, 2),
                          "elapsed_s": round(J.get("_elapsed_s", 0), 2), "options": J.get("_options")}}

    def _set_run_visible(self, v: bool):
        for k, h in list(self.handles.items()) + [(f"sm{i}", f) for i, f in self.frames.items()]:
            if not k.startswith(("env_", "gpu_", "cad_", "walls", "true_walls")):
                try:
                    h.visible = v
                except Exception:  # noqa: BLE001  a removed handle
                    pass

    def preview_env(self, env: dict | None):
        """A simulator environment in the world frame, shown alone: walls, obstacles, the route (None: back to the
        run's map)"""
        sc = self.ui.scene
        with self.lock:
            for k in ("env_walls", "env_obst", "env_route", "env_start"):
                if k in self.handles:
                    self.handles.pop(k).remove()
            self.previewing = bool(env)
            self._set_run_visible(not self.previewing)
            if not env:
                return

            def segs(L, z):
                return np.asarray([[[a[0], a[1], z], [a[2], a[3], z]] for a in L], np.float32)

            if env.get("walls"):
                self.handles["env_walls"] = sc.add_line_segments("/env/walls", points=segs(env["walls"], 0.02), colors=(37, 99, 235),
                                                                 thickness=4.0, thickness_units="screen")
            if env.get("obstacles"):
                self.handles["env_obst"] = sc.add_line_segments("/env/obst", points=segs(env["obstacles"], 0.02),
                                                                colors=(147, 51, 234), thickness=3.0, thickness_units="screen")
            r = env.get("route") or []
            if len(r) > 1:
                rs = [[*r[i], *r[i + 1]] for i in range(len(r) - 1)]
                self.handles["env_route"] = sc.add_line_segments("/env/route", points=segs(rs, 0.04), colors=(22, 163, 74),
                                                                 thickness=2.0, thickness_units="screen")
                self.handles["env_start"] = sc.add_point_cloud("/env/start", points=np.array([[r[0][0], r[0][1], 0.05]], np.float32),
                                                               colors=(22, 163, 74), point_size=0.6, point_shape="sparkle")

    # ---- for the panel -------------------------------------------------------------------------------------------
    def world_points(self, stride=7) -> np.ndarray:
        out = []
        for i, p in self.sm.items():
            if i >= len(self.poses):
                continue
            x, y, th = self.poses[i]
            c, s = math.cos(th), math.sin(th)
            q = p[::stride, :2]
            out.append(np.c_[x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1]])
        return np.vstack(out) if out else np.zeros((0, 2))

    def map_size(self):
        if time.time() - self.size_at < 2.0:
            return self.size
        self.size_at = time.time()
        P = self.world_points()
        if len(P) < 20:
            return None
        lo, hi = np.percentile(P, 0.1, 0), np.percentile(P, 99.9, 0)
        best = None
        for a in range(90):
            c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
            U, V = P[:, 0] * c + P[:, 1] * s, -P[:, 0] * s + P[:, 1] * c
            w = np.percentile(U, 99.9) - np.percentile(U, 0.1)
            h = np.percentile(V, 99.9) - np.percentile(V, 0.1)
            if best is None or w * h < best[0] * best[1]:
                best = (w, h, a)
        cells = {(math.floor(x) + dx, math.floor(y) + dy) for x, y in self.traj for dx in range(-2, 3) for dy in range(-2, 3)
                 if dx * dx + dy * dy <= 4}
        path = float(np.sum(np.hypot(*np.diff(np.asarray(self.traj), axis=0).T))) if len(self.traj) > 1 else 0.0
        self.size = {"w": float(hi[0] - lo[0]), "h": float(hi[1] - lo[1]), "ow": float(best[0]), "oh": float(best[1]),
                     "oa": best[2], "explored": len(cells), "path": path}
        return self.size

    def state(self):
        with self.lock:
            e = self.last
            return {"run": self.run, "framework": self.framework, "replay": self.speed, "ended": self.ended,
                    "paused": self.paused, "replay_t": (self.replay_t - self.t0) if self.replay_t else None,
                    "n": self.n, "t0": self.t0, "t1": self.t1, "has_gt": self.gt is not None,
                    "prog": {k: e[k] for k in ("i", "t", "el", "x", "y", "th")} if e else None,
                    "stats": {k: v for k, v in self.stats.items() if k != "e"}, "submaps": len(self.sm),
                    "loops": len(self.loops), "sel": self.sel, "size": self.map_size(), "display": self.display,
                    "gpu_job": self.overlay.get("gpu_job"), "gpu": self.gpu_state(), "cad": self.cad_state()}


    def params(self):
        return self.start_params

    def loop_rows(self, limit=300):
        with self.lock:
            rows = []
            for e in self.loops[-limit:][::-1]:
                d = math.hypot(e["q"][0] - e["p"][0], e["q"][1] - e["p"][1])
                dth = (math.degrees(e["q"][2] - e["p"][2]) + 180) % 360 - 180 if len(e["p"]) == 3 else None
                rows.append({"n": e["n"], "k": e["k"], "src": e["src"], "i": e.get("i"),
                             "t": (e["t"] - self.t0) if "t" in e else None, "cm": d * 100, "dth": dth, "sm": e.get("sm")})
            return rows

    def bounds(self):
        with self.lock:
            pts = [p for p in self.traj] + [(P[0], P[1]) for P in self.poses]
        if len(pts) < 2:
            return None
        a = np.asarray(pts)
        lo, hi = a.min(0) - 8, a.max(0) + 8
        return (float(lo[0]), float(lo[1]), 0.0), (float(hi[0]), float(hi[1]), 2.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8097)
    ap.add_argument("--host", default="127.0.0.1", help="address to bind (0.0.0.0: every interface)")
    ap.add_argument("--allowed-hosts", default="",
                    help="comma-separated domain names the viewer may be reached by (reverse proxy / tunnel): "
                         "viewer.example.com, .example.com (and subdomains), * (any; no DNS-rebinding protection)")
    ap.add_argument("--slam-viewer", default="/mnt/disk-1/dev/slam-dev/slam_viewer",
                    help="the folder with the run manager (server.py)")
    ap.add_argument("--runs", default="/mnt/disk-1/datasets/slam_runs")
    ap.add_argument("--records", default="/mnt/disk-1/datasets/slam_records", help="exported runs, for replay")
    ap.add_argument("--bin", default="cpp_frontend/build/ct_frontend")
    ap.add_argument("--input", action="append", default=[])
    ap.add_argument("--max-runs", type=int, default=2)
    ap.add_argument("--mem", default="8G")
    ap.add_argument("--gpu-python", default=str(Path.home() / ".venv-robot/bin/python"),
                    help="a Python with PyTorch (CUDA) for the offline GPU jobs")
    ap.add_argument("--cad-cv", default=None, help="slam-dev's cad_cv (default: <slam-viewer>/../cpp_frontend/build/cad_cv)")
    ap.add_argument("--gpu-script", default=None,
                    help="the GPU loop search (default: <slam-viewer>/../scripts/bench/gpu_loop_search.py)")
    ap.add_argument("--maps", default="/mnt/disk-1/datasets/slam_maps",
                    help="the map library: Export map (Map tab) writes here, the Loc tab loads from here")
    ap.add_argument("--lio-data", default="/mnt/disk-1/datasets/lio",
                    help="the LIO tab's recordings (*.lid) and bags (ROS 1 / ROS 2, .mcap)")
    ap.add_argument("--lio-ref", default=str(Path.home() / "dev/lio_ref"),
                    help="lio_ref (FAST-LIO2 on fastmq): its build/bin/fast_lio_fastmq and config/*.yaml, a LIO tab front end")
    ap.add_argument("--glim-ref", default=str(Path.home() / "dev/glim_ref"),
                    help="glim_ref (GLIM on fastmq): its build/bin/glim_fastmq and config/<dir>/, the LIO tab's GLIM front ends")
    ap.add_argument("--cam-data", default=str(Path.home() / "datasets/newer_college_cam"),
                    help="the Visual tab's recordings (NAME.cam with NAME.json: slam-dev vslam/README.md); its runs go to runs/ there")
    ap.add_argument("--orbslam3", default=str(Path.home() / "dev/orbslam3_ref"),
                    help="orbslam3-dev: its build/run_cam and config/, a Visual tab front end")
    ap.add_argument("--vslam-python", default=str(Path.home() / ".venv-vslam/bin/python"),
                    help="a Python with OpenCV, scipy and pyyaml (the Visual tab's stereo odometry)")
    ap.add_argument("--lio-python", default=str(Path.home() / ".venv-slam/bin/python"),
                    help="a Python with rosbags and fastmq (the LIO tab's bag conversion and live bag player)")
    ap.add_argument("--loc-python", default=str(Path.home() / ".venv-slam/bin/python"),
                    help="a Python with numpy, scipy and small_gicp for the localization runs (Loc tab)")
    a = ap.parse_args()
    mod = load_run_manager(Path(a.slam_viewer))
    runs = mod.Viewer(a)

    ui = WebUI(title="SLAM viewer (viser)", panel=HERE / "panel.html", static=HERE, host=a.host, port=a.port,
               allowed_hosts=a.allowed_hosts)
    perf = PerfMonitor(ui)
    feed = Feed(ui, runs, perf)

    def gt_of_run(rid: str) -> str | None:  # the run's dataset (its meta.json) -> that dataset's ground truth, if any
        try:
            name = json.loads((runs.runs_dir / rid / "meta.json").read_text()).get("dataset")
        except Exception:
            return None
        return next((d.get("gt") for d in mod.datasets(runs.extra) if d.get("name") == name), None)
    feed.gt_lookup = gt_of_run
    loc = None  # the Loc tab's localizer (below): its map frames the view while a localization run is shown
    lio = vslam = None  # the LIO and Visual tabs (below): what they show frames the view in their modes
    views = Views(ui, bounds=lambda: (lio.bounds() if lio and loc and loc.view == "lio" else None)
                  or (vslam.bounds() if vslam and loc and loc.view == "vslam" else None)
                  or (loc.bounds() if loc else None) or feed.bounds())

    def robot_view():
        e = feed.last
        if not e:
            return None
        return ((e["x"] - 8 * math.cos(e["th"]), e["y"] - 8 * math.sin(e["th"]), 6.0), (e["x"], e["y"], 0.0))

    views.add("robot", robot_view)

    def frame_new():  # a newly shown run or record: top view on it
        try:
            views.show("top")
        except ApiError:
            pass

    feed.on_first_map = frame_new
    editor = Editor(ui, feed, runs, mod)
    cadm = CadMap(runs, mod, Path(a.cad_cv) if a.cad_cv else Path(a.slam_viewer).resolve().parent / "cpp_frontend/build/cad_cv")
    mexp = MapExporter(runs, mod, Path(a.slam_viewer).resolve().parent / "scripts/map_export.py", Path(a.maps))
    morigin = OriginEditor(ui)
    locpose = OriginEditor(ui, path="/loc_init_pose", topic="loc-pose")
    loc = Localizer(ui, feed, runs, mod, a.loc_python, Path(a.slam_viewer).resolve().parent / "scripts/localize.py", locpose,
                    Path(a.maps))
    lio = LioView(ui, loc, Path(a.slam_viewer).resolve().parent, a.lio_python, Path(a.lio_data), Path(a.lio_ref),
                  Path(a.glim_ref))
    vslam = VslamView(ui, loc, Path(a.slam_viewer).resolve().parent, Path(a.cam_data), Path(a.orbslam3), a.vslam_python)
    loc.view_hooks = [lambda mode: lio.draw(), lambda mode: vslam.draw()]
    gpu = GpuJobs(runs, mod, a.gpu_python,
                  Path(a.gpu_script) if a.gpu_script else Path(a.slam_viewer).resolve().parent / "scripts/bench/gpu_loop_search.py")

    # ---- the loop editor -------------------------------------------------------------------------------------
    def edit(fn):
        def run(b):
            with editor.lock:
                out = fn(b)
            ui.publish("editor", editor.status())
            return out
        return run

    ui.post("/api/edit/load")(edit(lambda b: editor.load()))
    ui.get("/api/edit/status")(lambda q: editor.status())
    ui.get("/api/edit/events")(lambda q: editor.event_rows())
    ui.post("/api/edit/mode")(edit(lambda b: (setattr(editor, "mode", b.get("mode", "off")
                                                      if b.get("mode") in ("off", "event", "submap") else "off"), editor.status())[1]))
    ui.post("/api/edit/pick")(edit(lambda b: (editor.put({"kind": "event", "n": int(b["n"]), **{k: feed.loops[int(b["n"])].get(k) for k in ("k", "i", "sm")},
                                                          "x": feed.loops[int(b["n"])]["p"][0], "y": feed.loops[int(b["n"])]["p"][1]},
                                                         b.get("slot")), editor.status())[1]))
    ui.post("/api/edit/clear")(edit(lambda b: (editor.slots.update(A=None, B=None), editor._mark(), editor._clear_preview(),
                                               setattr(editor, "icp", None), editor.status())[-1]))
    ui.post("/api/edit/accept")(edit(lambda b: editor.accept(b.get("slot", "A"))))
    ui.post("/api/edit/reject")(edit(lambda b: editor.reject(b.get("slot", "A"))))
    ui.post("/api/edit/pair")(edit(lambda b: editor.pair()))

    def nudge(b):
        d = np.array([float(b.get("dx", 0)), float(b.get("dy", 0)), math.radians(float(b.get("dth_deg", 0)))])
        editor.nudge = d if b.get("set") else editor.nudge + d
        return editor.align(refine=bool(b.get("refine", False)))

    ui.post("/api/edit/nudge")(edit(nudge))
    ui.post("/api/edit/align")(edit(lambda b: editor.align(refine=True)))
    ui.post("/api/edit/add")(edit(lambda b: editor.add_manual()))
    ui.post("/api/edit/undo")(edit(lambda b: editor.undo()))
    ui.post("/api/edit/redo")(edit(lambda b: editor.redo()))
    ui.post("/api/edit/auto")(edit(lambda b: (setattr(editor, "auto", bool(b.get("on", True))), editor.status())[1]))
    ui.post("/api/edit/optimise")(edit(lambda b: editor.after(optimise=True)))
    ui.post("/api/edit/export")(edit(lambda b: editor.export()))

    @ui.get("/api/datasets")
    def datasets(_q):
        return [{k: d.get(k) for k in ("name", "kind", "relations", "gt", "meta")} for d in mod.datasets(runs.extra)]

    @ui.get("/api/runs")
    def list_runs(_q):
        return runs.runs()

    @ui.get("/api/matchers")
    def matchers(_q):
        return runs.matchers()

    @ui.get("/api/backends")
    def backends(_q):
        return runs.backends()

    # ---- sources: logs and simulations (SLAM runs on them), records (replayed) ----------------------------------
    @ui.get("/api/sources")
    def sources(_q):
        ds = mod.datasets(runs.extra)
        return {"logs": [{"name": d["name"], "relations": bool(d.get("relations")), "gt": bool(d.get("gt"))} for d in ds if d.get("kind") == "log"],
                "sims": [{"name": d["name"], "meta": d.get("meta") or {}, "gt": bool(d.get("gt"))} for d in ds if d.get("kind") == "sim"],
                "records": list_records(None)}

    # ---- the simulator --------------------------------------------------------------------------------------------
    def public(d):  # without the command builders of the front ends
        return {**d, "front_ends": {k: {q: v for q, v in f.items() if q != "cmd"} for k, f in d["front_ends"].items()}}

    def wrap(fn):
        def f(arg):
            try:
                return fn(arg)
            except (ValueError, RuntimeError) as e:
                raise ApiError(str(e)) from None
        return f

    ui.get("/api/sim/envs")(wrap(lambda q: runs.sim_envs()))
    ui.get("/api/sim/env")(wrap(lambda q: runs.sim_env(str(q.get("name", "")))))
    ui.post("/api/sim/env")(wrap(lambda b: runs.save_env(b)))
    ui.get("/api/sim/defaults")(wrap(lambda q: runs.sim_defaults()))
    ui.post("/api/sim/generate")(wrap(lambda b: runs.sim_generate(b)))
    ui.get("/api/sim/jobs")(wrap(lambda q: runs.sim_jobs()))

    @ui.post("/api/sim/preview")
    def sim_preview(b):
        try:
            env = runs.sim_env(str(b.get("name", ""))) if b.get("name") else (b.get("env") or None)
        except ValueError as e:
            raise ApiError(str(e)) from None
        feed.preview_env(env)
        if env and env.get("walls"):
            W = np.asarray(env["walls"], float).reshape(-1, 4)
            x0, x1 = min(W[:, 0].min(), W[:, 2].min()), max(W[:, 0].max(), W[:, 2].max())
            y0, y1 = min(W[:, 1].min(), W[:, 3].min()), max(W[:, 1].max(), W[:, 3].max())
            cx, cy, span = (x0 + x1) / 2, (y0 + y1) / 2, max(x1 - x0, y1 - y0) * 1.3
            ui.set_camera((cx, cy - 0.01, span), (cx, cy, 0.0), up=(0, 1, 0))
        return {}

    # ---- walls (stage B) of the shown run -------------------------------------------------------------------------
    @ui.post("/api/walls")
    def walls(b):
        if not feed.run or feed.run.startswith("record:"):
            raise ApiError("show a run first (walls are extracted from a run's trajectory)")
        try:
            w = runs.walls(feed.run, bool(b.get("snap")), str(b.get("mode") or "field"))
        except (ValueError, RuntimeError) as e:
            raise ApiError(str(e)) from None
        feed.set_walls(w)
        return {"metrics": w.get("metrics"), "directions_deg": w.get("directions_deg"), "segments": len(w.get("segments", [])),
                "arcs": [{k: a[k] for k in ("c", "r", "a0", "a1", "thickness")} for a in w.get("arcs", [])],
                "frame": w.get("frame")}

    @ui.get("/api/walls/download")
    def walls_download(q):
        kind = str(q.get("kind", "dxf"))
        if kind not in ("dxf", "svg", "json") or not feed.run or feed.run.startswith("record:"):
            raise ApiError("kind: dxf, svg or json, of the shown run")
        p = runs.runs_dir / feed.run / "walls" / f"walls.{kind}"
        if not p.exists():
            raise ApiError("extract the walls first")
        return File(p, f"{feed.run}-walls.{kind}", {"dxf": "application/dxf", "svg": "image/svg+xml", "json": "application/json"}[kind])

    # ---- map export for localisation (point cloud / occupancy grid) of the shown run -----------------------------------
    ui.get("/api/mapexport/info")(wrap(lambda q: mexp.info()))
    ui.get("/api/mapexport/last")(wrap(lambda q: {"result": mexp.latest(feed.run or ""), "origin": morigin.state()}))

    @ui.post("/api/mapexport/origin")
    def mapexport_origin(b):  # the origin from the panel's fields, and the 3D gizmo on / off
        if "edit" in b:
            morigin.show(bool(b["edit"]))
        if all(k in b for k in ("x", "y", "yaw_deg")):
            morigin.set(float(b["x"]), float(b["y"]), float(b["yaw_deg"]))
        return {"origin": morigin.state()}

    @ui.get("/api/mapexport/preview")
    def mapexport_preview(q):  # the shown run's wall points for the live preview (cached per run)
        try:
            return mexp.preview(feed.run or "")
        except ValueError as e:
            raise ApiError(str(e)) from None

    @ui.post("/api/mapexport/focus")
    def mapexport_focus(b):  # the camera straight above the origin, the exported frame's x to the right, y up
        o = morigin.state()
        span = max(5.0, min(500.0, float(b.get("span", 25.0))))
        yaw = math.radians(o["yaw_deg"])
        ux, uy = -math.sin(yaw), math.cos(yaw)  # the exported +y, up on the screen (as the Top view, the eye a hair behind it)
        ui.set_camera((o["x"] - 1e-3 * span * ux, o["y"] - 1e-3 * span * uy, span), (o["x"], o["y"], 0.0), up=(ux, uy, 0.0))
        return {"origin": o}

    @ui.post("/api/mapexport/suggest")
    def mapexport_suggest(b):  # "align": the yaw onto the walls; "corner": the position at the lower-left corner
        try:
            o = mexp.suggest(feed.run or "", str(b.get("what", "")), b.get("origin") or [0, 0, 0])
        except ValueError as e:
            raise ApiError(str(e)) from None
        return {"origin": morigin.set(o["x"], o["y"], o["yaw_deg"])}

    @ui.post("/api/mapexport/run")
    def mapexport_run(b):
        try:
            return {"result": mexp.export(feed.run or "", b)}
        except (ValueError, RuntimeError, subprocess.TimeoutExpired) as e:
            raise ApiError(str(e)) from None

    @ui.get("/api/mapexport/download")
    def mapexport_download(q):
        name = str(q.get("name", "map_export.zip"))
        try:
            p, ctype = mexp.file(feed.run or "", str(q.get("id", "")), name)
        except ValueError as e:
            raise ApiError(str(e)) from None
        return File(p, f"{feed.run}-{q.get('id', '')}-{name}", ctype)

    # ---- offline GPU jobs on finished runs ---------------------------------------------------------------------------
    # ---- the CAD map of the shown run --------------------------------------------------------------------------------
    # ---- the Loc tab: a log localized against an exported map ----------------------------------------------------
    ui.get("/api/loc/info")(wrap(lambda q: loc.info()))
    ui.get("/api/loc/jobs")(wrap(lambda q: loc.list()))
    ui.post("/api/loc/start")(wrap(lambda b: loc.start(b)))
    ui.post("/api/loc/stop")(wrap(lambda b: loc.stop(str(b.get("job", "")))))
    ui.post("/api/loc/delete")(wrap(lambda b: loc.delete(str(b.get("job", "")))))
    ui.post("/api/loc/show")(wrap(lambda b: loc.show(str(b.get("job", "")), bool(b.get("on", True)))))
    ui.post("/api/loc/layers")(wrap(lambda b: loc.set_layers(b)))
    ui.post("/api/loc/preview")(wrap(lambda b: loc.preview(b)))
    ui.post("/api/loc/view")(wrap(lambda b: loc.set_view(str(b.get("view", "slam")))))
    ui.get("/api/loc/view")(wrap(lambda q: {"view": loc.view}))
    # ---- the LIO tab: a lidar-inertial recording replayed over fastmq and shown live ------------------------------
    ui.get("/api/lio/sources")(wrap(lambda q: lio.sources()))
    ui.post("/api/lio/convert")(wrap(lambda b: lio.convert(str(b.get("bag", "")))))
    ui.post("/api/lio/play")(wrap(lambda b: lio.play(str(b.get("source", "")), float(b.get("speed", 1.0)),
                                                     str(b.get("front", "none")), str(b.get("config", "")),
                                                     str(b.get("gt", "auto")), float(b.get("start", 0.0)))))
    ui.post("/api/lio/events")(wrap(lambda b: lio.events(str(b.get("source", "")), str(b.get("run", "") or ""),
                                                         str(b.get("gt", "auto")), bool(b.get("geometry", True)))))
    ui.post("/api/lio/cursor_at")(wrap(lambda b: lio.cursor_at(float(b.get("t", 0.0)))))
    ui.post("/api/lio/gt")(wrap(lambda b: lio.set_gt(str(b.get("gt", "auto")))))
    ui.get("/api/lio/runs")(wrap(lambda q: lio.runs()))
    ui.post("/api/lio/run")(wrap(lambda b: lio.load_run(str(b.get("id", "")))))
    ui.post("/api/lio/cursor")(wrap(lambda b: lio.set_cursor(b.get("i"))))
    ui.post("/api/lio/ctl")(wrap(lambda b: lio.control(str(b.get("cmd", "")), float(b.get("value", 0.0)))))
    ui.get("/api/lio/state")(wrap(lambda q: lio.state()))
    ui.post("/api/lio/display")(wrap(lambda b: lio.set_display(b)))
    # ---- the Visual tab: a stereo camera recording through a visual SLAM ----------------------------------------------
    ui.get("/api/vslam/sources")(wrap(lambda q: public(vslam.sources())))
    ui.post("/api/vslam/play")(wrap(lambda b: vslam.play(str(b.get("source", "")), float(b.get("speed", 1.0)), str(b.get("front", "")))))
    ui.get("/api/vslam/runs")(wrap(lambda q: vslam.runs()))
    ui.post("/api/vslam/run")(wrap(lambda b: vslam.load_run(str(b.get("id", "")))))
    ui.post("/api/vslam/cursor")(wrap(lambda b: vslam.set_cursor(b.get("i"))))
    ui.post("/api/vslam/ctl")(wrap(lambda b: vslam.control(str(b.get("cmd", "")), float(b.get("value", 0.0)))))
    ui.get("/api/vslam/state")(wrap(lambda q: vslam.state()))
    ui.post("/api/vslam/display")(wrap(lambda b: vslam.set_display(b)))
    ui.get("/api/vslam/image")(wrap(lambda q: Data(vslam.image(float(q.get("t", 0)), int(q.get("cam", 0))), "image/jpeg")))
    ui.get("/api/loc/analysis")(wrap(lambda q: loc.analysis_public(str(q.get("job", "")))))
    ui.get("/api/loc/compare")(wrap(lambda q: loc.compare_table(str(q.get("job", "")))))
    ui.post("/api/loc/compare")(wrap(lambda b: loc.set_compare(list(b.get("jobs") or []))))
    ui.post("/api/loc/focus")(wrap(lambda b: loc.focus(float(b["x"]), float(b["y"]), float(b.get("span", 15.0)))))

    @ui.post("/api/loc/pose")
    def loc_pose(b):  # the start pose from the panel's fields; the 3D handle on / off
        if "edit" in b:
            locpose.show(bool(b["edit"]))
        if "x" in b:
            locpose.set(float(b["x"]), float(b["y"]), float(b.get("yaw_deg", 0.0)))
        return locpose.state()

    @ui.post("/api/loc/frame")
    def loc_frame(_b):  # the 3D view from above, framing the shown localization's map
        return views.show("top")

    ui.get("/api/cad/info")(wrap(lambda q: cadm.info()))

    @ui.post("/api/cad/build")
    def cad_build(b):
        try:
            res = cadm.build(feed.run or "", b)
        except (ValueError, RuntimeError, subprocess.TimeoutExpired) as e:
            raise ApiError(str(e)) from None
        feed.set_cad(res, hide_run=bool(b.get("hide_run", False)))
        return {"cad": feed.cad_state()}

    @ui.post("/api/cad/show")
    def cad_show(b):
        if not b.get("on", True):
            feed.set_cad(None, hide_run=False)
            with feed.lock:
                feed.overlay["cad"] = None
            feed.draw_overlay()
            return {"cad": None}
        feed.set_cad(None, b.get("layers"), b.get("hide_run"))
        return {"cad": feed.cad_state()}


    @ui.get("/api/cad/download")
    def cad_download(q):
        try:
            p = cadm.file(feed.run or "", str(q.get("kind", "dxf")))
        except ValueError as e:
            raise ApiError(str(e)) from None
        kind = p.suffix[1:]
        return File(p, f"{feed.run}-cad.{kind}", {"dxf": "application/dxf", "svg": "image/svg+xml", "json": "application/json"}[kind])

    ui.get("/api/gpu/info")(wrap(lambda q: gpu.info()))
    ui.get("/api/gpu/jobs")(wrap(lambda q: gpu.list(str(q.get("run", "")) or None)))
    ui.post("/api/gpu/start")(wrap(lambda b: gpu.start(b)))
    ui.get("/api/gpu/report")(wrap(lambda q: gpu.report(str(q.get("run", "")), str(q.get("job", "")))))

    @ui.post("/api/gpu/show")
    def gpu_show(b):
        """Show a job's comparison (maps, trajectories, ground truth, loops) over its run; on: false removes it;
        layers: {name: on} and hide_run change what is shown."""
        run, job = str(b.get("run", "")), str(b.get("job", ""))
        if not b.get("on", True):
            feed.set_gpu(None)
            return {"shown": None}
        g = feed.overlay.get("gpu")
        if g and g.get("job") == job and feed.run == run:  # only the layers / the run's visibility change
            feed.set_gpu(g["data"], job, b.get("layers"), b.get("hide_run"))
            return {"shown": job, "gpu": feed.gpu_state()}
        try:
            data = gpu.compare(run, job)
        except ValueError:
            try:  # an older job: its trajectory only
                a = np.loadtxt(gpu.trajectory(run, job), ndmin=2)
                data = {"traj_out": a[:: max(1, len(a) // 20000), 1:3].astype(np.float32)}
            except ValueError as e:
                raise ApiError(str(e)) from None
        if feed.run != run:
            feed.open(run, 0.0)  # the job's run, so the comparison is drawn over its own map
            time.sleep(0.3)
        feed.set_gpu(data, job, b.get("layers"), b.get("hide_run"))
        D = data
        if D.get("map_out") is not None and len(D["map_out"]):
            lo, hi = D["map_out"].min(0), D["map_out"].max(0)
            cx, cy, span = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, max(hi[0] - lo[0], hi[1] - lo[1]) * 1.2
            ui.set_camera((cx, cy - 0.01, span), (cx, cy, 0.0), up=(0, 1, 0))
        return {"shown": job, "gpu": feed.gpu_state()}

    @ui.get("/api/gpu/download")
    def gpu_download(q):
        try:
            p = gpu.trajectory(str(q.get("run", "")), str(q.get("job", "")))
        except ValueError as e:
            raise ApiError(str(e)) from None
        return File(p, f"{q.get('run')}-{p.name}", "text/plain")

    @ui.get("/api/state")
    def state(_q):
        return feed.state()


    @ui.get("/api/loops")
    def loops(_q):
        return feed.loop_rows()

    @ui.post("/api/open")
    def open_run(b):
        rid = str(b.get("run", ""))
        if not mod.NAME_RE.match(rid) or not (runs.runs_dir / rid / "meta.json").exists():
            raise ApiError("no such run")
        feed.open(rid, 0.0)
        if loc.view != "slam":
            loc.set_view("slam")  # a SLAM run was asked for: show it
        return {}

    @ui.post("/api/start")
    def start(b):
        r = runs.start(b)
        feed.open(r["id"])
        if loc.view != "slam":
            loc.set_view("slam")
        return r

    @ui.post("/api/stop")
    def stop(_b):
        """Stop the shown SLAM run (a run started here)."""
        if feed.run and not feed.run.startswith("record:") and runs.status(feed.run) == "running":
            runs.stop(feed.run)
            return {"stopped": "run"}
        raise ApiError("no SLAM run going")

    # ---- replay: a run's or a record's events, paced; no SLAM runs -------------------------------------------------
    records = Path(a.records)
    records.mkdir(parents=True, exist_ok=True)

    def record_path(name):
        if not mod.NAME_RE.match(name.replace(".rec.jsonl.gz", "")) or not name.endswith(".rec.jsonl.gz"):
            raise ApiError("no such record")
        p = records / name
        if not p.exists():
            raise ApiError("no such record")
        return p

    @ui.post("/api/replay")
    def replay(b):
        if loc.view != "slam":
            loc.set_view("slam")
        speed = float(b.get("speed") or 20)
        if not 0 < speed <= 1000:
            raise ApiError("speed: above 0, at most 1000")
        if b.get("record"):
            feed.open(None, speed, record=record_path(str(b["record"])))
        else:
            rid = str(b.get("run", ""))
            if not mod.NAME_RE.match(rid) or not (runs.runs_dir / rid / "events.jsonl").exists():
                raise ApiError("no such run")
            feed.open(rid, speed)
        return {}

    @ui.post("/api/replay/pause")
    def replay_pause(b):
        feed.pause(bool(b.get("on", True)))
        return {}

    @ui.post("/api/replay/speed")
    def replay_speed(b):
        sp = float(b.get("speed") or 0)
        if not 0 < sp <= 1000:
            raise ApiError("speed: above 0, at most 1000")
        feed.set_speed(sp)
        return {}

    @ui.post("/api/replay/stop")
    def replay_stop(_b):
        if not (feed.speed > 0 and not feed.ended):
            raise ApiError("no replay going")
        feed.close()
        with feed.lock:
            feed.ended = True
        feed._draw()
        return {}

    @ui.get("/api/records")
    def list_records(_q):
        out = []
        for p in sorted(records.glob("*.rec.jsonl.gz"), key=lambda x: x.stat().st_mtime, reverse=True):
            out.append({"name": p.name, "bytes": p.stat().st_size, "created": time.strftime("%Y-%m-%d %H:%M", time.localtime(p.stat().st_mtime))})
        return out

    @ui.post("/api/record/export")
    def export_record(b):
        """A run as one file for replay: its meta, its events, its pose graph (gzip, JSON lines)."""
        import gzip

        rid = str(b.get("run") or feed.run or "")
        if not mod.NAME_RE.match(rid) or not (runs.runs_dir / rid / "events.jsonl").exists():
            raise ApiError("no such run (a record is exported from a run)")
        if runs.status(rid) == "running":
            raise ApiError("the run is still going: export it when it has ended")
        run = runs.runs_dir / rid
        out = records / f"{rid}.rec.jsonl.gz"
        meta = json.loads((run / "meta.json").read_text())
        with gzip.open(out, "wb", compresslevel=6) as g:
            g.write(json.dumps({"e": "record", "run": rid, "meta": meta, "exported": time.strftime("%Y-%m-%d %H:%M:%S")}).encode() + b"\n")
            with open(run / "events.jsonl", "rb") as fh:
                for ln in fh:
                    g.write(ln)
            if (run / "graph.txt").exists():
                g.write(json.dumps({"e": "graph", "text": (run / "graph.txt").read_text()}).encode() + b"\n")
        return {"name": out.name, "bytes": out.stat().st_size}

    @ui.get("/api/record/download")
    def download_record(q):
        p = record_path(str(q.get("name", "")))
        return File(p, p.name, "application/gzip")

    @ui.get("/api/score")
    def score(_q):
        if not feed.run:
            raise ApiError("no run")
        return runs.score(feed.run)

    @ui.post("/api/select")
    def select(b):
        n = int(b.get("n", -1))
        with feed.lock:
            old = feed.loops[feed.sel] if 0 <= feed.sel < len(feed.loops) else None
            feed.sel = n if 0 <= n < len(feed.loops) else -1
            new = feed.loops[feed.sel] if feed.sel >= 0 else None
            for e in (old, new):
                if e and e.get("sm") in feed.sm:
                    feed.dirty_sm.add(e["sm"])
            feed.dirty_loops = True
        feed._draw()
        if new and b.get("focus", True):
            span = max(30.0, 5 * math.hypot(new["q"][0] - new["p"][0], new["q"][1] - new["p"][1]))
            cx, cy = (new["p"][0] + new["q"][0]) / 2, (new["p"][1] + new["q"][1]) / 2
            ui.set_camera((cx, cy - 0.01, span), (cx, cy, 0.0), up=(0, 1, 0))
        return {}


    @ui.post("/api/display")
    def display(b):
        with feed.lock:
            d = feed.display
            if "point_size" in b:
                d["point_size"] = max(0.005, min(1.0, float(b["point_size"])))
            if b.get("colour") in ("uniform", "submap", "height"):
                d["colour"] = b["colour"]
            if "traj_width" in b:
                d["traj_width"] = max(0.5, min(12.0, float(b["traj_width"])))
                feed.dirty_traj = True
            if "show" in b and isinstance(b["show"], dict):
                d["show"].update({k: bool(v) for k, v in b["show"].items() if k in KINDS})
                feed.dirty_loops = True
            if "scan" in b:
                d["scan"] = bool(b["scan"])
            if "free" in b:
                d["free"] = bool(b["free"])
            for k in ("walls", "true_walls"):
                if k in b:
                    d[k] = bool(b[k])
            if "gt" in b:
                d["gt"] = bool(b["gt"])
                feed.dirty_gt = True
            feed.dirty_sm.update(feed.sm.keys())
        feed._draw()
        feed.draw_overlay()
        return {}

    def pump():  # the panel's state, twice a second; the loop list when it changes
        n_sent = -1
        while True:
            time.sleep(0.5)
            if not ui.clients:
                continue
            ui.publish("state", feed.state())
            if len(feed.loops) != n_sent or feed.sel != getattr(pump, "sel", None):
                n_sent, pump.sel = len(feed.loops), feed.sel
                ui.publish("loops", feed.loop_rows())

    threading.Thread(target=pump, daemon=True).start()
    rs = runs.runs()
    if rs:
        feed.open(rs[0]["id"])
    ui.run()


if __name__ == "__main__":
    main()
