"""Localization against a stored map (the viewer's "Loc" tab): slam-dev's scripts/localize.py runs a log against a
map from the map library (--maps: <maps>/<name>/, written by the Map tab's Export map, or any folder there with a
map.pcd and / or map.yaml; older exports in <run>/map_export/<id>/ too), with one of four localizers: ours
(ct_frontend --loc-map), GICP and point-to-plane ICP (small_gicp) on the point map, AMCL (nav2's algorithm, no ROS) on
the grid.

A job lives with its map, <map>/localize/<job>/ (jobs made before the library: <run>/localize/<job>/): job.json (what was asked), out.tum (the localized laser poses, map frame),
out.tum.json (timing and, with a ground truth, the error), progress.jsonl (live: poses, the scan, AMCL's particles;
for ours ct_frontend's event stream), log.txt, and gt.tum / ref.tum when there is something to compare with:
  gt.tum   the log's ground truth in the map frame: g_map = O^-1 (G0^-1 g), O = the export's origin in the SLAM frame,
           G0 = the map's dataset ground truth at the map run's first scan (where SLAM starts at the zero pose;
           both from the map's map.json, so the run itself is not needed).
           Valid when the log and the map's dataset share one world frame (the same log, or simulated recordings of
           the same world)
  ref.tum  the map's own SLAM trajectory (export trajectory.tum), when the log is the one the map was built from: a
           consistency check for logs without a ground truth

The 3D layer (under /loc) is drawn here: the map the job used (points, or the grid's occupied and free cells), the
trajectory (blue), the ground truth (green), the current scan (red), the robot, AMCL's particles (orange).
"""
from __future__ import annotations

import json
import math
import os
import re
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

METHODS = {"ours": "points", "gicp": "points", "icp": "points", "amcl": "grid"}
AMCL_PRESETS = {
    "nav2": {},
    "tuned": {"max_beams": 180, "sigma_hit": 0.05, "z_hit": 0.95, "z_rand": 0.05, "alpha": [0.05, 0.05, 0.05, 0.05],
              "update_min_d": 0.1, "update_min_a": 0.1},
}
LAYERS = {"map": True, "traj": True, "slam": True, "gt": True, "scan": True, "parts": True, "robot": True,
          "links": False, "flags": True}
COLOUR_MODES = ("plain", "error")  # the localized trajectory: one colour, or by its error against the reference
CMP_COLOURS = [(147, 51, 234), (8, 145, 178), (219, 39, 119), (101, 163, 13), (202, 138, 4), (79, 70, 229)]
ERR_GOOD, ERR_BAD = 0.05, 0.30  # m: green at or below, red at or above (the error colouring and the "off" segments)


def err_colours(e):
    """Per value: green (<= ERR_GOOD) through yellow to red (>= ERR_BAD); uint8 (n, 3)."""
    a = np.clip((np.asarray(e) - ERR_GOOD) / (ERR_BAD - ERR_GOOD), 0, 1)
    r = np.where(a < 0.5, 2 * a, 1.0)
    g = np.where(a < 0.5, 1.0, 2 * (1 - a))
    return (np.c_[r * 220 + 22 * (1 - r), g * 170 + 20, np.full(len(a), 40)]).astype(np.uint8)


def pose_errors(tq, Q, tr, R):
    """Q (at stamps tq) against R (at tr, interpolated): mask of tq inside R's span, position error (m), heading
    error (rad), and R at tq."""
    m = (tq >= tr[0]) & (tq <= tr[-1])
    Ri = np.c_[np.interp(tq, tr, R[:, 0]), np.interp(tq, tr, R[:, 1]), np.interp(tq, tr, R[:, 2])]
    e = np.hypot(Q[:, 0] - Ri[:, 0], Q[:, 1] - Ri[:, 1])
    ey = np.abs(np.angle(np.exp(1j * (Q[:, 2] - Ri[:, 2]))))
    return m, e, ey, Ri


def rel_error(t, Q, R, dt=1.0):
    """Relative error over dt: the relative motion of Q between t and t + dt against R's (both at the same stamps);
    position error (m) per pair."""
    j = np.searchsorted(t, t + dt)
    ok = j < len(t)
    i, j = np.flatnonzero(ok), j[ok]
    if len(i) < 10:
        return None
    def rel(P):
        c, s_ = np.cos(P[i, 2]), np.sin(P[i, 2])
        dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
        return np.c_[c * dx + s_ * dy, -s_ * dx + c * dy]
    return np.hypot(*(rel(Q) - rel(R)).T)


def metrics(e, ey=None, rel=None):
    e = np.asarray(e)
    if not len(e):
        return None
    out = {"n": int(len(e)), "p50_cm": float(np.percentile(e, 50) * 100), "p95_cm": float(np.percentile(e, 95) * 100),
           "max_cm": float(e.max() * 100), "rmse_cm": float(np.sqrt(np.mean(e ** 2)) * 100),
           "over10_pct": float(np.mean(e > 0.10) * 100), "over30_pct": float(np.mean(e > 0.30) * 100)}
    if ey is not None and len(ey):
        out["yaw_p50_deg"] = float(np.degrees(np.percentile(ey, 50)))
        out["yaw_p95_deg"] = float(np.degrees(np.percentile(ey, 95)))
    if rel is not None and len(rel):
        out["rel1s_p50_cm"] = float(np.percentile(rel, 50) * 100)
        out["rel1s_p95_cm"] = float(np.percentile(rel, 95) * 100)
    return out
EID_RE = re.compile(r"^[0-9-]{6,40}$")
MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")
JID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")
MAX_RUNNING = 2


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    if a.size == 0:
        return np.zeros(0), np.zeros((0, 3))
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def write_tum(p, t, P):
    with open(p, "w") as f:
        f.writelines(f"{ti:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.12f} {math.cos(th / 2):.12f}\n"
                     for ti, (x, y, th) in zip(t, P, strict=True))


def between(a, B):
    """a^-1 B for one pose a and poses B (n, 3)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = B[:, 0] - a[0], B[:, 1] - a[1]
    return np.c_[c * dx + s * dy, -s * dx + c * dy, np.angle(np.exp(1j * (B[:, 2] - a[2])))]


def interp_pose(t, T, P):
    k = int(np.clip(np.searchsorted(T, t), 1, len(T) - 1))
    a = (t - T[k - 1]) / max(T[k] - T[k - 1], 1e-9)
    a = min(1.0, max(0.0, a))
    return np.array([P[k - 1, 0] + a * (P[k, 0] - P[k - 1, 0]), P[k - 1, 1] + a * (P[k, 1] - P[k - 1, 1]),
                     P[k - 1, 2] + a * (P[k, 2] - P[k - 1, 2])])


def read_pgm(path):
    """A binary PGM (P5): width, height, the image (row 0 = top); '#' comments in the header allowed."""
    raw = Path(path).read_bytes()
    tok, pos = [], 0
    while len(tok) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b"#":
            pos = raw.index(b"\n", pos) + 1
            continue
        end = pos
        while not raw[end:end + 1].isspace():
            end += 1
        tok.append(raw[pos:end].decode())
        pos = end
    w, h = int(tok[1]), int(tok[2])
    return w, h, np.frombuffer(raw, np.uint8, w * h, pos + 1).reshape(h, w)


def quat_z(th):
    return (math.cos(th / 2), 0.0, 0.0, math.sin(th / 2))


class Localizer:
    def __init__(self, ui, feed, runs, mod, python: str, script: Path, pose_editor, maps_dir: Path):
        self.ui, self.feed, self.runs, self.mod = ui, feed, runs, mod
        self.maps_dir = Path(maps_dir)
        self.python, self.script, self.pose = python, Path(script), pose_editor
        self.jobs: list[dict] = []
        self.procs: dict[str, subprocess.Popen] = {}
        self.live: dict[str, dict] = {}  # job -> poses (x, y), scan, particles, k, n
        self.lock = threading.RLock()
        self.shown: str | None = None
        self.layers = dict(LAYERS)
        self.h: dict = {}  # scene handles
        self._last_draw = 0.0
        # the start-pose preview (no run shown): the chosen map, the log's first scan at the start pose
        self.pv: dict | None = None
        self.pv_scan = None
        self.pv_pose = (0.0, 0.0, 0.0)
        pose_editor.on_change = self._pose_moved
        self.view = "slam"  # the 3D view: "slam" (the SLAM run) or "loc" (this layer; the SLAM run hidden)
        self.colour = "error"  # the localized trajectory's colouring (COLOUR_MODES)
        self.compare: list[str] = []  # other runs drawn with the shown one
        self._ana: dict[str, dict] = {}  # job -> its analysis (finished runs)
        self._handle_on = False
        self._load()

    # ---- what can run ------------------------------------------------------------------------------------------------
    def info(self) -> dict:
        ok = Path(self.python).exists() and self.script.exists()
        why = None if ok else (f"no interpreter {self.python}" if not Path(self.python).exists() else f"no script {self.script}")
        return {"available": ok, "why": why, "python": self.python, "methods": list(METHODS), "presets": AMCL_PRESETS,
                "maps": self.maps(), "logs": self.logs(), "maps_dir": str(self.maps_dir)}

    def _datasets(self):
        return {d["name"]: d for d in self.mod.datasets(self.runs.extra)}

    def logs(self) -> list[dict]:
        out = []
        for d in self._datasets().values():
            gt = self._gt_of(d)
            out.append({"name": d["name"], "kind": d.get("kind"), "gt": bool(gt)})
        return out

    @staticmethod
    def _gt_of(d):
        """A log's ground truth: gt.tum next to its scans first (simulated recordings), else the dataset's."""
        p = Path(d["bin"]).parent / "gt.tum"
        return str(p) if p.exists() else d.get("gt")

    def maps(self) -> list[dict]:
        """The map library (<maps>/<name>/: Map tab exports, or any folder with map.pcd and / or map.yaml), newest
        first; then exports kept in run folders (made before the library)."""
        out = []
        lib = sorted((d for d in self.maps_dir.iterdir() if d.is_dir()), key=lambda d: d.stat().st_mtime, reverse=True) \
            if self.maps_dir.exists() else []
        for d in lib:
            if MAP_NAME_RE.match(d.name) and ((d / "map.pcd").exists() or (d / "map.yaml").exists()):
                try:
                    out.append(self._public_map(self._map(f"lib/{d.name}")))
                except (ValueError, KeyError):
                    continue
        rd = self.runs.runs_dir
        for ej in sorted(rd.glob("*/map_export/*/export.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            try:
                out.append(self._public_map(self._map(f"{ej.parent.parent.parent.name}/{ej.parent.name}")))
            except (ValueError, KeyError):
                continue
        return out

    def _map(self, mid: str) -> dict:
        """A map by id: "lib/<name>" (the library) or "<run>/<export time>" (an older export in a run folder). The
        record: its folder, where it came from (run, dataset, the dataset's ground truth, the SLAM frame's start time)
        and its frame (the export's origin in the SLAM frame; zero for a map that did not come from an export)."""
        kind, _, name = str(mid).partition("/")
        if kind == "lib":
            if not MAP_NAME_RE.match(name):
                raise ValueError("choose a map")
            d = self.maps_dir / name
            meta = json.loads((d / "map.json").read_text()) if (d / "map.json").exists() else {}
        else:
            if not self.mod.NAME_RE.match(kind) or not EID_RE.match(name):
                raise ValueError("choose a map")
            d = self.runs.runs_dir / kind / "map_export" / name
            meta = {"run": kind}
            run = self.runs.runs_dir / kind
            if (run / "meta.json").exists():
                rm = json.loads((run / "meta.json").read_text())
                meta.update(dataset=rm.get("dataset"), label=rm.get("label"))
            if (run / "out.tum").exists():
                with open(run / "out.tum") as f:
                    meta["slam_t0"] = float(f.readline().split()[0])
            meta["dataset_gt"] = (self._datasets().get(meta.get("dataset") or "") or {}).get("gt")
        if not ((d / "map.pcd").exists() or (d / "map.yaml").exists()):
            raise ValueError("no such map")
        J = json.loads((d / "export.json").read_text()) if (d / "export.json").exists() else {}
        return {"id": mid, "dir": d, "library": kind == "lib", "name": name, "meta": meta, "export": J,
                "origin": (J.get("frame") or {}).get("origin_in_slam") or {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}}

    @staticmethod
    def _public_map(m: dict) -> dict:
        J, d, meta = m["export"], m["dir"], m["meta"]
        return {"id": m["id"], "name": m["name"], "library": m["library"], "dir": str(d), "run": meta.get("run"),
                "dataset": meta.get("dataset"), "label": meta.get("label") or "", "type": J.get("type"),
                "created": meta.get("created"),
                "points": (J.get("points") or {}).get("points"), "voxel": (J.get("points") or {}).get("voxel_m"),
                "grid": [(J.get("grid") or {}).get("width"), (J.get("grid") or {}).get("height")],
                "grid_res": (J.get("grid") or {}).get("resolution_m"), "origin": m["origin"],
                "has_points": (d / "map.pcd").exists(), "has_grid": (d / "map.yaml").exists(),
                "has_start": (d / "trajectory.tum").exists()}

    # ---- jobs --------------------------------------------------------------------------------------------------------
    def start(self, b: dict) -> dict:
        if not self.info()["available"]:
            raise ValueError(self.info()["why"])
        method = str(b.get("method", "ours"))
        if method not in METHODS:
            raise ValueError(f"method: one of {', '.join(METHODS)}")
        M = self._map(b.get("map", ""))
        mdir, meta = M["dir"], M["meta"]
        need = "map.yaml" if METHODS[method] == "grid" else "map.pcd"
        if not (mdir / need).exists():
            raise ValueError(f"{method} needs a {'grid' if need == 'map.yaml' else 'point cloud'} in the export "
                             "(export with type both)")
        ds = self._datasets()
        log = ds.get(str(b.get("log", "")))
        if not log or not Path(log["bin"]).exists():
            raise ValueError("choose a log")
        every = 1 if method == "ours" else max(1, min(50, int(b.get("every", 1))))  # ours: every scan (its own deskew)
        preset = str(b.get("preset", "nav2"))
        if preset not in AMCL_PRESETS:
            raise ValueError("AMCL preset: nav2 or tuned")
        with self.lock:
            if sum(j["status"] == "running" for j in self.jobs) >= MAX_RUNNING:
                raise ValueError(f"{MAX_RUNNING} localization runs are running: wait or stop one")
        same_log = bool(meta.get("dataset")) and meta.get("dataset") == log["name"]
        jid = time.strftime("%Y%m%d-%H%M%S") + f"-{method}"
        jdir = mdir / "localize" / jid  # kept with the map
        jdir.mkdir(parents=True, exist_ok=True)
        # the comparison trajectories in the map frame
        gt_note = self._write_gt(jdir, log, M)
        if same_log and (mdir / "trajectory.tum").exists():
            (jdir / "ref.tum").write_bytes((mdir / "trajectory.tum").read_bytes())
        # the start pose
        mode = str(b.get("init_mode", "start"))
        if mode == "start":
            if not (mdir / "trajectory.tum").exists():
                raise ValueError("the export has no trajectory.tum")
            _, P = load_tum(mdir / "trajectory.tum")
            init = P[0]
        elif mode == "gt":
            if not (jdir / "gt.tum").exists():
                raise ValueError(f"no ground truth in the map frame: {gt_note}")
            _, P = load_tum(jdir / "gt.tum")
            init = P[0]
        elif mode == "manual":
            x, y, yd = (float(v) for v in (b.get("init") or [0, 0, 0])[:3])
            init = np.array([x, y, math.radians(yd)])
        else:
            raise ValueError("start pose: start, gt or manual")
        cmd = ["nice", "-n", "5", self.python, "-I", str(self.script), log["bin"], str(mdir), str(jdir / "out.tum"),
               "--method", method, "--init", f"{init[0]:.6f}", f"{init[1]:.6f}", f"{math.degrees(init[2]):.6f}",
               "--every", str(every), "--progress", str(jdir / "progress.jsonl"), "--threads", "2"]
        if method == "amcl":
            cmd += ["--amcl", json.dumps(AMCL_PRESETS[preset])]
        if (jdir / "gt.tum").exists():
            cmd += ["--gt", str(jdir / "gt.tum")]
        with open(log["bin"], "rb") as f:
            n = int(np.fromfile(f, "<i4", 1)[0])
        job = {"id": jid, "run": meta.get("run"), "map": M["id"], "map_name": M["name"], "map_dir": str(mdir),
               "dir": str(jdir), "map_type": METHODS[method], "log": log["name"],
               "method": method, "preset": preset if method == "amcl" else None, "every": every, "init_mode": mode,
               "init": [float(init[0]), float(init[1]), math.degrees(float(init[2]))], "same_log": same_log,
               "gt": (jdir / "gt.tum").exists(), "gt_note": gt_note, "ref": (jdir / "ref.tum").exists(),
               "status": "running", "started": time.time(), "elapsed": 0.0, "k": 0, "n": (n + every - 1) // every,
               "result": None, "error": None, "cmd": cmd}
        (jdir / "job.json").write_text(json.dumps(job, indent=1))
        logf = open(jdir / "log.txt", "w")  # noqa: SIM115  closed by the watcher
        p = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, text=True, cwd=str(jdir),
                             env={**os.environ, "PYTHONUNBUFFERED": "1"})
        with self.lock:
            self.jobs.insert(0, job)
            self.procs[jid] = p
            self.live[jid] = {"xy": [], "scan": None, "parts": None, "pose": None}
        threading.Thread(target=self._watch, args=(job, p, logf, jdir), daemon=True).start()
        try:
            self.show(jid, True)
        except Exception as e:  # noqa: BLE001  the job runs; only its display failed
            job["error"] = f"display: {e}"
        return self._public(job)

    def _write_gt(self, jdir: Path, log: dict, M: dict) -> str:
        """gt.tum in the map frame (see the module's docstring); returns why not, or ''."""
        t, P, why = self._gt_in_map(log, M)
        if P is not None:
            write_tum(jdir / "gt.tum", t, P)
        return why

    def _gt_in_map(self, log: dict, M: dict):
        """The log's ground truth in the map frame: (stamps, poses, '') or (None, None, why not)."""
        lg = self._gt_of(log)
        meta = M["meta"]
        mds = self._datasets().get(meta.get("dataset") or "")
        mg = self._gt_of(mds) if mds else meta.get("dataset_gt")
        if not lg:
            return None, None, "the log has no ground truth"
        if not mg or not Path(mg).exists():
            return None, None, "the map's dataset has no ground truth (its frame to the world is unknown)"
        t0 = meta.get("slam_t0")
        if t0 is None:
            return None, None, "the map does not record where its SLAM frame starts (map.json: slam_t0)"
        tm, Gm = load_tum(mg)
        tl, Gl = load_tum(lg)
        if not len(tm) or not len(tl):
            return None, None, "empty ground truth"
        G0 = interp_pose(t0, tm, Gm)
        o = M["origin"]
        O = np.array([o["x"], o["y"], math.radians(o["yaw_deg"])])
        return tl, between(O, between(G0, Gl)), ""

    # ---- the start pose: the map and the log's first scan before a run ------------------------------------------------
    def preview(self, b: dict) -> dict:
        """Show the chosen map (the method's kind: points or grid) and the log's first scan at the start pose; the start
        pose of the chosen mode (map's start, ground truth; 'manual' keeps the given one) goes to the 3D handle. An
        empty map clears the preview."""
        if not b.get("map"):
            self.pv, self.pv_scan = None, None
            self.draw(full=True)
            return {"pose": None}
        M = self._map(b["map"])
        method = str(b.get("method", "ours"))
        kind = METHODS.get(method, "points")
        if kind == "grid" and not (M["dir"] / "map.yaml").exists():
            kind = "points"
        if kind == "points" and not (M["dir"] / "map.pcd").exists():
            kind = "grid"
        log = self._datasets().get(str(b.get("log", "")))
        mode, note = str(b.get("init_mode", "start")), ""
        pose = None
        if mode == "start" and (M["dir"] / "trajectory.tum").exists():
            _, P = load_tum(M["dir"] / "trajectory.tum")
            pose = P[0] if len(P) else None
        elif mode == "start":
            note = "the map has no trajectory: set the start pose"
        elif mode == "gt" and log:
            _, P, note = self._gt_in_map(log, M)
            pose = P[0] if P is not None and len(P) else None
        if pose is None:
            x, y, yd = (float(v) for v in (b.get("init") or [0, 0, 0])[:3])
            pose = np.array([x, y, math.radians(yd)])
        self.pv_scan = None
        if log and Path(log["bin"]).exists():
            with open(log["bin"], "rb") as f:
                n, nb = (int(v) for v in np.fromfile(f, "<i4", 2))
                np.fromfile(f, "<f8", 1 + n)
                ang = np.fromfile(f, "<f8", nb)
                np.fromfile(f, "<f8", nb)
                r = np.fromfile(f, "<f4", nb).astype(float)
            ok = np.isfinite(r) & (r > 0.05) & (r < 40)
            self.pv_scan = np.c_[r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])]
        self.pv = {"id": f"preview:{M['id']}:{kind}", "map": M["id"], "map_name": M["name"], "map_dir": str(M["dir"]),
                   "dir": str(M["dir"] / "__no_job__"), "map_type": kind, "status": "preview"}
        self.pv_pose = (float(pose[0]), float(pose[1]), float(pose[2]))
        if mode != "manual" or b.get("move_handle"):
            self.pose.set(self.pv_pose[0], self.pv_pose[1], math.degrees(self.pv_pose[2]))
        if "edit" in b:
            self._handle_on = bool(b["edit"])
        if self.view != "loc":
            self.set_view("loc")  # draws
        else:
            self.pose.show(self._handle_on)
            self.draw(full=True)
        return {"pose": [self.pv_pose[0], self.pv_pose[1], math.degrees(self.pv_pose[2])], "note": note, "kind": kind}

    def set_view(self, mode: str) -> dict:
        """The 3D view: "slam" shows the SLAM run (this layer and the start-pose handle removed), "loc" this layer (the
        SLAM run hidden: it is in the SLAM frame, the map may be in another), "lio" the LIO tab's replay, "vslam" the Visual tab's (lio_view.py, vslam_view.py;
        both hidden). view_hooks are called with the new mode (the LIO layer draws or clears itself)."""
        if mode not in ("slam", "loc", "lio", "vslam"):
            raise ValueError("view: slam, loc, lio or vslam")
        self.view = mode
        self.feed.loc_hide_run = mode != "slam"
        self.feed._set_run_visible(mode == "slam")
        self.pose.show(mode == "loc" and self._handle_on)
        self.draw(full=True)
        for cb in getattr(self, "view_hooks", []):
            cb(mode)
        self.ui.publish("view3d", {"view": mode})
        return {"view": mode}

    def _pose_moved(self, p: dict):
        self.pv_pose = (p["x"], p["y"], math.radians(p["yaw_deg"]))
        if self.pv is not None and not self.shown:
            self.draw()

    # ---- analysis of a finished run -------------------------------------------------------------------------------
    def analysis(self, jid: str) -> dict:
        """The run against its references: the ground truth (map frame) and the map's own SLAM trajectory (the log the
        map was built from). Three comparisons: localization vs truth, SLAM vs truth, localization vs SLAM; their
        metrics, the error over time, the off segments (> ERR_BAD) and, for GICP / ICP, the scan fit."""
        job = self._job(jid)
        if not job:
            raise ValueError("no such localization run")
        if job["status"] != "done":
            raise ValueError("the run has not finished")
        if jid in self._ana:
            return self._ana[jid]
        jdir = self._jdir(job)
        te, E = load_tum(jdir / "out.tum")
        t0 = te[0]
        refs = {}
        if (jdir / "gt.tum").exists():
            refs["truth"] = load_tum(jdir / "gt.tum")
        if (jdir / "ref.tum").exists():
            refs["slam"] = load_tum(jdir / "ref.tum")
        A = {"job": jid, "method": job["method"], "n": int(len(te)), "duration_s": float(te[-1] - t0),
             "refs": list(refs), "table": {}, "series": {}, "segments": []}
        per = {}
        for name, (tr, R) in refs.items():
            m, e, ey, Ri = pose_errors(te, E, tr, R)
            per[name] = (m, e, Ri)
            A["table"][f"loc_{name}"] = metrics(e[m], ey[m], rel_error(te[m], E[m], Ri[m]))
        if "truth" in refs and "slam" in refs:
            (ts, S), (tg, G) = refs["slam"], refs["truth"]
            m, e, ey, Gi = pose_errors(ts, S, tg, G)
            A["table"]["slam_truth"] = metrics(e[m], ey[m], rel_error(ts[m], S[m], Gi[m]))
            A["_slam_truth_t"], A["_slam_truth_e"] = ts[m], e[m]
        # the primary reference: the truth when there is one, else the SLAM trajectory
        prim = "truth" if "truth" in per else ("slam" if "slam" in per else None)
        A["primary"] = prim
        scans = {}
        if (jdir / "out.tum.scans.npz").exists():
            z = np.load(jdir / "out.tum.scans.npz")
            if len(z["t"]) == len(te):
                scans = {k: z[k] for k in z.files}
        A["lost"] = int(scans["lost"].sum()) if scans else None
        A["rescued"] = int(scans["rescued"].sum()) if scans else None
        # the error over time: per time bin (about 300 over the run) its median and its maximum (cm)
        nb = 300
        edges = np.linspace(t0, te[-1] + 1e-6, nb + 1)

        def binned(t, v):
            b = np.clip(np.searchsorted(edges, t, side="right") - 1, 0, nb - 1)
            tc, p50, mx = [], [], []
            for q in np.unique(b):
                w = v[b == q]
                tc.append(round(float((edges[q] + edges[q + 1]) / 2 - t0), 1))
                p50.append(round(float(np.median(w)), 2))
                mx.append(round(float(w.max()), 2))
            return {"t": tc, "p50": p50, "max": mx}

        for name, (m, e, _) in per.items():
            if m.any():
                A["series"][f"loc_{name}"] = binned(te[m], e[m] * 100)
        if "_slam_truth_t" in A:
            ts, es = A.pop("_slam_truth_t"), A.pop("_slam_truth_e")
            A["series"]["slam_truth"] = binned(ts, es * 100)
        if scans:
            A["series"]["fit"] = binned(te, scans["fit"])
        # off segments against the primary reference: runs of scans > ERR_BAD (gaps under 5 scans merged)
        if prim:
            m, e, Ri = per[prim]
            bad = m & (e > ERR_BAD)
            dd = np.diff(np.r_[0, bad.astype(int), 0])
            st, en = list(np.flatnonzero(dd == 1)), list(np.flatnonzero(dd == -1))
            merged = []
            for a, b in zip(st, en, strict=True):
                if merged and a - merged[-1][1] < 5:
                    merged[-1][1] = b
                else:
                    merged.append([a, b])
            segs = []
            for a, b in merged:
                w = a + int(np.argmax(e[a:b]))
                sg = {"from_s": float(te[a] - t0), "to_s": float(te[b - 1] - t0), "scans": [int(a), int(b - 1)],
                      "max_cm": float(e[w] * 100), "x": float(E[w, 0]), "y": float(E[w, 1]),
                      "ref_x": float(Ri[w, 0]), "ref_y": float(Ri[w, 1])}
                if scans:
                    sg["fit_min"] = float(scans["fit"][a:b].min())
                    sg["fit_p50"] = float(np.median(scans["fit"][a:b]))
                    sg["lost"] = int(scans["lost"][a:b].sum())
                    # a good fit far from the reference: the scan matches the map somewhere else (a corridor slide or
                    # a map / reference disagreement), not a failed registration
                    sg["kind"] = "slid (good fit)" if sg["fit_p50"] >= 0.7 else "lost (poor fit)"
                segs.append(sg)
            A["segments"] = sorted(segs, key=lambda x: -x["max_cm"])[:12]
            A["n_segments"] = len(segs)
        # for the 3D view (not sent): per pose the primary error, the reference, the flags
        A["_err"] = per[prim][1] if prim else None
        A["_valid"] = per[prim][0] if prim else None
        A["_ref"] = per[prim][2] if prim else None
        A["_E"] = E
        A["_flags"] = (scans["lost"], scans["rescued"]) if scans else None
        self._ana[jid] = A
        return A

    def analysis_public(self, jid: str) -> dict:
        return {k: v for k, v in self.analysis(jid).items() if not k.startswith("_")}

    def compare_table(self, jid: str) -> dict:
        """Every finished run on the same map and log, against the shown run's primary reference."""
        job = self._job(jid)
        if not job:
            raise ValueError("no such localization run")
        rows = []
        for j in self.jobs:
            if j["status"] != "done" or j.get("map") != job.get("map") or j.get("log") != job.get("log"):
                continue
            try:
                A = self.analysis(j["id"])
            except (ValueError, OSError):
                continue
            prim = A.get("primary")
            t = A["table"].get(f"loc_{prim}") if prim else None
            rows.append({"id": j["id"], "method": j["method"], "preset": j.get("preset"), "ref": prim, "m": t,
                         "lost": A.get("lost"), "rescued": A.get("rescued"),
                         "wall_s": (j.get("result") or {}).get("wall_s"), "segments": A.get("n_segments"),
                         "shown": j["id"] == jid, "compared": j["id"] in self.compare})
        return {"rows": rows, "colours": {c: "#%02x%02x%02x" % CMP_COLOURS[i % len(CMP_COLOURS)]
                                          for i, c in enumerate(self.compare)}}

    def set_compare(self, ids: list) -> dict:
        self.compare = [str(i) for i in ids if self._job(str(i)) and str(i) != self.shown][:6]
        self.draw(full=True)
        return self.list()

    def focus(self, x: float, y: float, span: float = 15.0):
        self.ui.set_camera((x, y - 1e-3 * span, span), (x, y, 0.0), up=(0.0, 1.0, 0.0))
        return {"x": x, "y": y}

    def stop(self, jid: str) -> dict:
        with self.lock:
            p = self.procs.get(jid)
            job = next((j for j in self.jobs if j["id"] == jid), None)
        if not job or not p or job["status"] != "running":
            raise ValueError("not running")
        job["stopping"] = True
        p.terminate()
        return self._public(job)

    def _watch(self, job, p, logf, jdir):
        prog = jdir / "progress.jsonl"
        pos = 0
        buf = ""
        while True:
            alive = p.poll() is None
            if prog.exists():
                with open(prog) as f:
                    f.seek(pos)
                    chunk = f.read()
                    pos = f.tell()
                buf += chunk
                lines = buf.split("\n")
                buf = lines.pop()
                if lines:
                    self._progress(job, lines)
            job["elapsed"] = time.time() - job["started"]
            if not alive:
                break
            time.sleep(0.25)
        logf.close()
        rc = p.returncode
        self._ana.pop(job["id"], None)
        if rc == 0 and (jdir / "out.tum").exists():
            job["status"] = "done"
            job["result"] = self._result(jdir)
            job["k"] = job["n"]
        else:
            job["status"] = "stopped" if job.get("stopping") else "failed"
            tail = (jdir / "log.txt").read_text()[-600:] if (jdir / "log.txt").exists() else ""
            job["error"] = None if job.get("stopping") else (tail.strip().splitlines() or ["exit " + str(rc)])[-1]
        job.pop("stopping", None)
        (jdir / "job.json").write_text(json.dumps(job, indent=1))
        with self.lock:
            self.procs.pop(job["id"], None)
        if self.shown == job["id"]:
            self._load_final(job)
            self.draw(full=True)
        self.ui.publish("loc", {"job": job["id"], "status": job["status"]})

    def _progress(self, job, lines):
        L = self.live.setdefault(job["id"], {"xy": [], "scan": None, "parts": None, "pose": None})
        for ln in lines:
            if not ln.startswith("{"):
                continue
            if ln.startswith('{"e":') and not ln.startswith('{"e":"prog"'):
                continue  # ct_frontend: only its progress events
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get("e") == "prog":  # ct_frontend --events (ours): map-frame pose and scan (cm), path (x, y cm, yaw cdeg)
                pose, k, scan, parts = (e["x"], e["y"], e["th"]), int(e["i"]) // job["every"], e.get("scan"), None
                path = np.asarray(e.get("path") or [], float).reshape(-1, 3)[:, :2] / 100.0
            elif "pose" in e:
                pose, k, scan, parts = tuple(e["pose"]), int(e["k"]), e.get("scan"), e.get("parts")
                path = np.asarray(e.get("path") or [], float).reshape(-1, 2) / 100.0
            else:
                continue
            if len(path):  # every pose since the previous record (older writers: only the record's pose)
                L["xy"].extend(map(tuple, path))
            else:
                L["xy"].append((float(pose[0]), float(pose[1])))
            L["pose"] = pose
            if scan:
                L["scan"] = np.asarray(scan, np.float32).reshape(-1, 2) / 100.0
            if parts:
                L["parts"] = np.asarray(parts, np.float32).reshape(-1, 2) / 100.0
            job["k"] = k
        if self.shown == job["id"] and time.time() - self._last_draw > 0.3:
            self.draw()

    def _result(self, jdir: Path) -> dict:
        r = {}
        try:
            info = json.loads((jdir / "out.tum.json").read_text())
        except Exception:  # noqa: BLE001
            info = {}
        s = info.get("score") or {}
        if s:
            r["global_cm"] = s.get("global_cm_p50_p95_max")
            r["yaw_deg"] = s.get("global_yaw_deg_p50_p95")
            r["lost_pct"] = s.get("lost_pct")
            r["aligned_cm"] = s.get("aligned_cm_p50_p95")
            r["rel1s_cm"] = s.get("relative_1s_cm_p50_p95")
        for k in ("wall_s", "lost", "ms_p50", "ms_p99", "updates", "ms_per_update_p50", "particles_p50", "inlier_frac_p50"):
            if k in info:
                r[k] = info[k]
        if (jdir / "ref.tum").exists() and (jdir / "gt.tum").exists():  # the map's SLAM trajectory against the truth
            tg, G = load_tum(jdir / "gt.tum")
            tr, R = load_tum(jdir / "ref.tum")
            m = (tr >= tg[0]) & (tr <= tg[-1])
            if m.sum() > 10:
                Gi = np.c_[np.interp(tr[m], tg, G[:, 0]), np.interp(tr[m], tg, G[:, 1])]
                e = np.hypot(*(R[m, :2] - Gi).T)
                r["slam_gt_cm"] = [float(np.percentile(e, 50) * 100), float(np.percentile(e, 95) * 100), float(e.max() * 100)]
        if (jdir / "ref.tum").exists() and (jdir / "out.tum").exists():  # against the map's own SLAM trajectory
            tr, R = load_tum(jdir / "ref.tum")
            te, E = load_tum(jdir / "out.tum")
            m = (te >= tr[0]) & (te <= tr[-1])
            if m.sum() > 10:
                Ri = np.c_[np.interp(te[m], tr, R[:, 0]), np.interp(te[m], tr, R[:, 1])]
                e = np.hypot(*(E[m, :2] - Ri).T)
                r["vs_slam_cm"] = [float(np.percentile(e, 50) * 100), float(np.percentile(e, 95) * 100), float(e.max() * 100)]
        return r

    def _jdir(self, job) -> Path:
        return Path(job["dir"]) if job.get("dir") else self.runs.runs_dir / job["run"] / "localize" / job["id"]

    def _mdir(self, job) -> Path:
        return Path(job["map_dir"]) if job.get("map_dir") else \
            self.runs.runs_dir / job["run"] / "map_export" / job["map"].split("/", 1)[1]

    def _load(self):
        found = list(self.maps_dir.glob("*/localize/*/job.json")) if self.maps_dir.exists() else []
        found += list(self.runs.runs_dir.glob("*/localize/*/job.json")) + \
            list(self.runs.runs_dir.glob("*/map_export/*/localize/*/job.json"))
        for jj in sorted(found, key=lambda p: p.parent.name, reverse=True):
            try:
                job = json.loads(jj.read_text())
            except Exception:  # noqa: BLE001
                continue
            if job.get("status") == "running":  # the viewer was restarted while it ran
                job["status"] = "done" if (jj.parent / "out.tum.json").exists() else "stopped"
                if job["status"] == "done":
                    job["k"] = job.get("n", 0)
            if job["status"] == "done":
                job["result"] = self._result(jj.parent)  # recomputed: results added later appear for old jobs too
            self.jobs.append(job)

    def _public(self, j: dict) -> dict:
        return {k: v for k, v in j.items() if k != "cmd"}

    def list(self) -> dict:
        with self.lock:
            return {"jobs": [self._public(j) for j in self.jobs[:100]], "shown": self.shown, "layers": self.layers,
                    "view": self.view, "colour": self.colour, "compare": self.compare}

    def delete(self, jid: str) -> dict:
        import shutil

        with self.lock:
            job = next((j for j in self.jobs if j["id"] == jid), None)
            if not job or job["status"] == "running":
                raise ValueError("no such finished run")
            d = self._jdir(job)
            if JID_RE.match(jid) and d.name == jid and d.exists():
                shutil.rmtree(d)
            self.jobs.remove(job)
            self.live.pop(jid, None)
        if self.shown == jid:
            self.show(jid, False)
        return self.list()

    # ---- the 3D view ---------------------------------------------------------------------------------------------------
    def _job(self, jid):
        return next((j for j in self.jobs if j["id"] == jid), None)

    def _load_final(self, job):
        jdir = self._jdir(job)
        L = self.live.setdefault(job["id"], {"xy": [], "scan": None, "parts": None, "pose": None})
        if (jdir / "out.tum").exists():
            _, P = load_tum(jdir / "out.tum")
            if len(P):
                L["xy"] = [tuple(p) for p in P[:, :2]]
                L["pose"] = tuple(P[-1])

    def show(self, jid: str, on: bool = True) -> dict:
        with self.lock:
            if on:
                job = self._job(jid)
                if not job:
                    raise ValueError("no such localization run")
                self.shown = jid
                if job["status"] != "running":
                    self._load_final(job)
            else:
                self.shown = None
        if on and self.view != "loc":
            self.set_view("loc")
        else:
            self.draw(full=True)
        return self.list()

    def set_layers(self, b: dict) -> dict:
        with self.lock:
            for k, v in (b.get("layers") or {}).items():
                if k in self.layers:
                    self.layers[k] = bool(v)
            if b.get("colour") in COLOUR_MODES:
                self.colour = b["colour"]
        self.draw(full=True)
        return self.list()

    def _rm(self, k):
        h = self.h.pop(k, None)
        if h is not None:
            try:
                h.remove()
            except Exception:  # noqa: BLE001
                pass

    def _map_cloud(self, job):
        d = self._mdir(job)
        if job["map_type"] == "points":
            raw = (d / "map.pcd").read_bytes()
            i = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
            P = np.frombuffer(raw, "<f4", offset=i).reshape(-1, 3).copy()
            return P, None, None
        meta = dict(ln.split(":", 1) for ln in (d / "map.yaml").read_text().splitlines() if ":" in ln)
        res = float(meta["resolution"])
        org = [float(v) for v in meta["origin"].strip().strip("[]").split(",")]
        _, _, img = read_pgm(d / "map.pgm")
        img = np.flipud(img)
        v, u = np.nonzero(img == 0)
        occ = np.c_[org[0] + (u + 0.5) * res, org[1] + (v + 0.5) * res, np.zeros(len(u))].astype(np.float32)
        v, u = np.nonzero(img == 254)
        free = np.c_[org[0] + (u + 0.5) * res, org[1] + (v + 0.5) * res, np.full(len(u), -0.03)].astype(np.float32)
        return occ, free, res

    def draw(self, full: bool = False):
        sc = self.ui.scene
        with self.lock:
            self._last_draw = time.time()
            job = self._job(self.shown) if self.shown else self.pv
            if self.view != "loc":
                job = None  # the SLAM view: this layer is not drawn
            self._current = job["id"] if job else None
            if job is None:
                for k in list(self.h):
                    self._rm(k)
                self._drawn_map = None
                return
            on = self.layers
            ps = self.feed.display.get("point_size", 0.06)
            tw = self.feed.display.get("traj_width", 3.0)
            if full or getattr(self, "_drawn_map", None) != job["id"]:
                for k in ("map", "free", "gt", "slam"):
                    self._rm(k)
                st = self._mdir(job) / "trajectory.tum"
                if on["slam"] and st.exists():  # the map's own SLAM trajectory (map frame), orange as in the SLAM view
                    _, R = load_tum(st)
                    g = R[:: max(1, len(R) // 20000), :2].astype(np.float32)
                    if len(g) > 1:
                        seg = np.stack([np.c_[g[:-1], np.full(len(g) - 1, 0.04)], np.c_[g[1:], np.full(len(g) - 1, 0.04)]], 1)
                        # a wide band under the localized trajectory: where they agree both stay visible
                        self.h["slam"] = sc.add_line_segments("/loc/slam", points=seg, colors=(253, 205, 165),
                                                              thickness=tw + 3.0, thickness_units="screen")
                if on["map"]:
                    P, F, res = self._map_cloud(job)
                    if len(P):
                        lo, hi = P[:, :2].min(0) - 2, P[:, :2].max(0) + 2
                        self._bounds = (job["id"], ((float(lo[0]), float(lo[1]), 0.0), (float(hi[0]), float(hi[1]), 2.0)))
                    self.h["map"] = sc.add_point_cloud("/loc/map", points=P, colors=(60, 60, 60), point_size=ps,
                                                       point_shape="circle")
                    if F is not None and len(F):
                        self.h["free"] = sc.add_point_cloud("/loc/free", points=F, colors=(205, 228, 250),
                                                            point_size=res * 1.05, point_shape="square")
                gtp = self._jdir(job) / "gt.tum"
                if on["gt"] and gtp.exists():
                    _, G = load_tum(gtp)
                    g = G[:: max(1, len(G) // 20000), :2].astype(np.float32)
                    if len(g) > 1:
                        seg = np.stack([np.c_[g[:-1], np.full(len(g) - 1, 0.03)], np.c_[g[1:], np.full(len(g) - 1, 0.03)]], 1)
                        self.h["gt"] = sc.add_line_segments("/loc/gt", points=seg, colors=(21, 128, 61),
                                                            thickness=max(1.0, 0.6 * tw), thickness_units="screen")
                self._drawn_map = job["id"]
            L = self.live.get(job["id"]) or {}
            if job["status"] == "preview":  # the log's first scan at the start pose (the handle)
                x, y, th = self.pv_pose
                S = self.pv_scan if self.pv_scan is not None else np.zeros((0, 2))
                c, s_ = math.cos(th), math.sin(th)
                L = {"xy": [], "pose": self.pv_pose, "parts": None,
                     "scan": np.c_[x + c * S[:, 0] - s_ * S[:, 1], y + s_ * S[:, 0] + c * S[:, 1]]}
            xy = L.get("xy") or []
            for k in ("traj", "links", "lost", "rescued") + tuple(k for k in self.h if k.startswith("cmp_")):
                self._rm(k)
            A = None
            if job["status"] == "done":
                try:
                    A = self.analysis(job["id"])
                except (ValueError, OSError):
                    A = None
            if on["traj"] and len(xy) > 1:
                step = max(1, len(xy) // 20000)
                t = np.asarray(xy[::step], np.float32)
                seg = np.stack([np.c_[t[:-1], np.full(len(t) - 1, 0.05)], np.c_[t[1:], np.full(len(t) - 1, 0.05)]], 1)
                col = (37, 99, 235)
                if self.colour == "error" and A is not None and A["_err"] is not None and len(A["_err"]) == len(xy):
                    e = np.where(A["_valid"], A["_err"], np.nan)[::step]
                    c = err_colours(np.nan_to_num(e[:-1], nan=0.0))
                    c[np.isnan(e[:-1])] = (37, 99, 235)  # outside the reference: plain blue
                    col = np.repeat(c[:, None, :], 2, axis=1)
                self.h["traj"] = sc.add_line_segments("/loc/traj", points=seg, colors=col, thickness=tw + 0.5,
                                                      thickness_units="screen")
            if A is not None and on["links"] and A["_err"] is not None:  # where it disagrees: pose -> reference
                w = np.flatnonzero(A["_valid"] & (A["_err"] > 0.10))
                w = w[:: max(1, len(w) // 1500)]
                if len(w):
                    P0 = np.c_[A["_E"][w, :2], np.full(len(w), 0.06)]
                    P1 = np.c_[A["_ref"][w, :2], np.full(len(w), 0.06)]
                    self.h["links"] = sc.add_line_segments("/loc/links", points=np.stack([P0, P1], 1).astype(np.float32),
                                                           colors=(190, 24, 93), thickness=1.5, thickness_units="screen")
            if A is not None and on["flags"] and A["_flags"] is not None:  # GICP / ICP: lost and rescued scans
                for name, mask, col in (("lost", A["_flags"][0], (220, 38, 38)), ("rescued", A["_flags"][1], (124, 58, 237))):
                    if mask.any():
                        Q = np.c_[A["_E"][mask, :2], np.full(int(mask.sum()), 0.08)].astype(np.float32)
                        self.h[name] = sc.add_point_cloud(f"/loc/{name}", points=Q, colors=col, point_size=0.12,
                                                          point_shape="diamond" if name == "lost" else "circle")
            for ci, cid in enumerate(self.compare):  # other runs on the same map, one colour each
                cj = self._job(cid)
                if not cj or cj["status"] != "done" or not (self._jdir(cj) / "out.tum").exists():
                    continue
                _, C = load_tum(self._jdir(cj) / "out.tum")
                g = C[:: max(1, len(C) // 20000), :2].astype(np.float32)
                if len(g) > 1:
                    segc = np.stack([np.c_[g[:-1], np.full(len(g) - 1, 0.045)], np.c_[g[1:], np.full(len(g) - 1, 0.045)]], 1)
                    self.h[f"cmp_{cid}"] = sc.add_line_segments(f"/loc/cmp/{cid}", points=segc,
                                                                colors=CMP_COLOURS[ci % len(CMP_COLOURS)],
                                                                thickness=max(1.0, 0.7 * tw), thickness_units="screen")
            running = job["status"] in ("running", "preview")
            self._rm("scan")
            if on["scan"] and running and L.get("scan") is not None and len(L["scan"]):
                S = np.c_[L["scan"], np.full(len(L["scan"]), 0.06)].astype(np.float32)
                self.h["scan"] = sc.add_point_cloud("/loc/scan", points=S, colors=(220, 38, 38), point_size=0.08,
                                                    point_shape="circle")
            self._rm("parts")
            if on["parts"] and running and L.get("parts") is not None and len(L["parts"]):
                Q = np.c_[L["parts"], np.full(len(L["parts"]), 0.07)].astype(np.float32)
                self.h["parts"] = sc.add_point_cloud("/loc/parts", points=Q, colors=(234, 88, 12), point_size=0.07,
                                                     point_shape="circle")
            self._rm("robot")
            if on["robot"] and L.get("pose") is not None:
                x, y, th = L["pose"]
                self.h["robot"] = sc.add_frame("/loc/robot", wxyz=quat_z(th), position=(x, y, 0.08), axes_length=1.2,
                                               axes_radius=0.06)

    def bounds(self):
        """The shown job's map extent ((lo, hi) 3-tuples, for the camera presets), or None."""
        cur = getattr(self, "_current", None)
        if not cur or getattr(self, "_bounds", None) is None or self._bounds[0] != cur:
            return None
        return self._bounds[1]
