"""Map export for localisation (the viewer's Map tab): slam-dev's scripts/map_export.py on the shown run's scans and
trajectory. A point-cloud map (voxel-filtered, PCD / PLY) and / or an occupancy grid (PGM + YAML, ROS map_server), in a
chosen frame: aligned to the walls' axes, with a chosen origin pose, or with the origin at the map's lower-left corner.
Each export is kept with the run (<run>/map_export/<time>/), with a zip of all its files.
"""
from __future__ import annotations

import base64
import importlib.util
import json
import math
import subprocess
import threading
import sys
import time
from pathlib import Path

FILES = ("map_export.zip", "map.pcd", "map.ply", "map.pgm", "map.yaml", "export.json", "trajectory.tum", "preview.png")
TYPES = {"map_export.zip": "application/zip", "map.pcd": "application/octet-stream", "map.ply": "application/octet-stream",
         "map.pgm": "image/x-portable-graymap", "map.yaml": "text/yaml", "export.json": "application/json",
         "trajectory.tum": "text/plain", "preview.png": "image/png"}


class MapExporter:
    def __init__(self, runs, mod, script: Path):
        self.runs, self.mod, self.script = runs, mod, Path(script)
        self._me = None  # the exporter module (suggest() runs in-process)
        self._pv: dict[str, dict] = {}  # run -> its preview data (computed once)

    def _module(self):
        if self._me is None:
            spec = importlib.util.spec_from_file_location("slam_map_export", self.script)
            self._me = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self._me)
        return self._me

    def preview(self, rid: str) -> dict:
        """The run's wall points for the panel's live preview: voxel centroids in the SLAM frame (int32 cm) with their
        hit counts (uint16), and the trajectory (int32 cm), base64; the panel transforms and filters them itself."""
        if rid not in self._pv:
            import numpy as np

            _, scans, traj = self._inputs(rid)
            r = self._module().preview_points(str(scans), str(traj))
            b64 = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
            self._pv = {rid: {"run": rid, "res": r["res"], "n": int(len(r["points"])), "hits": r["hits"],
                              "pts": b64(np.round(r["points"] * 100).astype("<i4")),
                              "cnt": b64(np.minimum(r["counts"], 65535).astype("<u2")),
                              "traj": b64(np.round(r["trajectory"] * 100).astype("<i4"))}}
        return self._pv[rid]

    def suggest(self, rid: str, what: str, origin) -> dict:
        """An origin pose for the editor: "align" turns the yaw onto the walls, "corner" moves to the lower-left."""
        _, scans, traj = self._inputs(rid)
        return self._module().suggest(str(scans), str(traj), what, tuple(float(v) for v in origin[:3]))

    def info(self) -> dict:
        ok = self.script.exists()
        return {"available": ok, "why": None if ok else f"no {self.script}"}

    def _inputs(self, rid: str):
        if not rid or rid.startswith("record:") or not self.mod.NAME_RE.match(rid):
            raise ValueError("show a run first (the map is built from a run's scans and trajectory)")
        run = self.runs.runs_dir / rid
        argv = json.loads((run / "meta.json").read_text()).get("argv") or []
        if len(argv) < 2 or not Path(argv[1]).exists():
            raise ValueError("the run's input scans are not available")
        if not (run / "out.tum").exists():
            raise ValueError("the run has not finished (no out.tum yet): export when it ends")
        return run, Path(argv[1]), run / "out.tum"

    def export(self, rid: str, b: dict) -> dict:
        if not self.script.exists():
            raise ValueError(self.info()["why"])
        run, scans, traj = self._inputs(rid)
        kind = str(b.get("type", "both"))
        if kind not in ("points", "grid", "both"):
            raise ValueError("type: points, grid or both")
        voxel = min(1.0, max(0.01, float(b.get("voxel", 0.05))))
        res = min(1.0, max(0.01, float(b.get("grid_res", 0.05))))
        ox, oy, oyaw = (float(v) for v in (b.get("origin") or [0, 0, 0])[:3])
        out = run / "map_export" / time.strftime("%Y%m%d-%H%M%S")
        vmin = max(1, min(50, int(b.get("voxel_min", 2))))
        cmd = [sys.executable, str(self.script), str(scans), str(traj), str(out), "--type", kind, "--voxel", f"{voxel:g}",
               "--voxel-min", str(vmin), "--grid-res", f"{res:g}", "--origin", f"{ox:.6f}", f"{oy:.6f}", f"{oyaw:.6f}", "--zip"]
        if b.get("align"):
            cmd.append("--align-axes")
        if b.get("corner"):
            cmd.append("--origin-corner")
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
        if r.returncode != 0:
            raise RuntimeError(f"map export failed: {r.stderr.strip()[-400:]}")
        return self._result(rid, out)

    def _result(self, rid: str, out: Path) -> dict:
        J = json.loads((out / "export.json").read_text())
        files = [f for f in FILES if (out / f).exists()]
        sizes = {f: (out / f).stat().st_size for f in files}
        return {"run": rid, "id": out.name, "export": J, "files": files, "sizes": sizes}

    def latest(self, rid: str) -> dict | None:
        if not rid or not self.mod.NAME_RE.match(rid):
            return None
        d = self.runs.runs_dir / rid / "map_export"
        done = sorted(p for p in d.iterdir() if (p / "export.json").exists()) if d.exists() else []
        return self._result(rid, done[-1]) if done else None

    def file(self, rid: str, eid: str, name: str) -> tuple[Path, str]:
        if name not in FILES or not self.mod.NAME_RE.match(rid or "") or not eid.replace("-", "").isdigit():
            raise ValueError("a file of an export of the shown run")
        p = self.runs.runs_dir / rid / "map_export" / eid / name
        if not p.exists():
            raise ValueError("no such file: export the map first")
        return p, TYPES[name]


class OriginEditor:
    """The exported frame's origin as a gizmo in the 3D view (x, y and yaw: the other axes are locked). Dragging it
    publishes "mx-origin" {x, y, yaw_deg} to the panel; set() moves it from the panel's fields."""

    def __init__(self, ui):
        self.ui, self.handle, self.lock = ui, None, threading.Lock()
        self.pose = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}
        self.editing = False

    def state(self) -> dict:
        return {**self.pose, "edit": self.editing}

    def _quat(self):
        h = math.radians(self.pose["yaw_deg"]) / 2
        return (math.cos(h), 0.0, 0.0, math.sin(h))

    def show(self, on: bool):
        with self.lock:
            self.editing = bool(on)
            if not on:
                if self.handle is not None:
                    self.handle.remove()
                    self.handle = None
                return
            if self.handle is None:
                self.handle = self.ui.scene.add_transform_controls(
                    "/map_export_origin", scale=4.0, line_width=4.0, depth_test=False,
                    translation_limits=((-1e4, 1e4), (-1e4, 1e4), (0.05, 0.05)),
                    rotation_limits=((0.0, 0.0), (0.0, 0.0), (-1e4, 1e4)),
                    position=(self.pose["x"], self.pose["y"], 0.05), wxyz=self._quat())
                self.handle.on_update(self._dragged)

    def _dragged(self, _ev=None):
        h = self.handle
        if h is None:
            return
        w, x, y, z = (float(v) for v in h.wxyz)
        self.pose = {"x": float(h.position[0]), "y": float(h.position[1]),
                     "yaw_deg": math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))}
        self.ui.publish("mx-origin", self.state())

    def set(self, x: float, y: float, yaw_deg: float):
        with self.lock:
            self.pose = {"x": float(x), "y": float(y), "yaw_deg": float(yaw_deg)}
            if self.handle is not None:
                self.handle.position = (self.pose["x"], self.pose["y"], 0.05)
                self.handle.wxyz = self._quat()
        return self.state()
