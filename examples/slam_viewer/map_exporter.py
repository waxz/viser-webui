"""Map export for localisation (the viewer's Map tab): slam-dev's scripts/map_export.py on the shown run's scans and
trajectory. A point-cloud map (voxel-filtered, PCD / PLY) and / or an occupancy grid (PGM + YAML, ROS map_server), in a
chosen frame: aligned to the walls' axes, with a chosen origin pose, or with the origin at the map's lower-left corner.

Each export goes into the map library (--maps, default /mnt/disk-1/datasets/slam_maps) as a folder of its own,
<maps>/<name>/, which the Loc tab lists and loads: the map files, a zip of them, and map.json (where it came from: the
run, its dataset and that dataset's ground truth, the SLAM frame's start time; what the Loc tab needs to put a ground
truth into the map frame even after the run is deleted). Exports made before the library are still found in
<run>/map_export/<time>/.
"""
from __future__ import annotations

import base64
import importlib.util
import json
import math
import re
import subprocess
import threading
import sys
import time
from pathlib import Path

FILES = ("map_export.zip", "map.pcd", "map.ply", "map.pgm", "map.yaml", "export.json", "trajectory.tum", "preview.png")
TYPES = {"map_export.zip": "application/zip", "map.pcd": "application/octet-stream", "map.ply": "application/octet-stream",
         "map.pgm": "image/x-portable-graymap", "map.yaml": "text/yaml", "export.json": "application/json",
         "trajectory.tum": "text/plain", "preview.png": "image/png"}


MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")


def map_name(text: str) -> str:
    """A folder name for a map: letters, digits, _ . - (others become _)."""
    n = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(text or "").strip()).strip("._")[:80]
    return n


class MapExporter:
    def __init__(self, runs, mod, script: Path, maps_dir: Path):
        self.runs, self.mod, self.script = runs, mod, Path(script)
        self.maps_dir = Path(maps_dir)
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
                              "seen": b64(np.asarray(r.get("seen_through", np.zeros(len(r["points"]), bool)), np.uint8)),
                              "traj": b64(np.round(r["trajectory"] * 100).astype("<i4"))}}
        return self._pv[rid]

    def suggest(self, rid: str, what: str, origin) -> dict:
        """An origin pose for the editor: "align" turns the yaw onto the walls, "corner" moves to the lower-left."""
        _, scans, traj = self._inputs(rid)
        return self._module().suggest(str(scans), str(traj), what, tuple(float(v) for v in origin[:3]))

    def info(self) -> dict:
        ok = self.script.exists()
        return {"available": ok, "why": None if ok else f"no {self.script}", "maps_dir": str(self.maps_dir)}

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
        meta = json.loads((run / "meta.json").read_text())
        stamp = time.strftime("%Y%m%d-%H%M%S")
        base = map_name(b.get("name")) or map_name(f"{meta.get('dataset') or rid}-{stamp}")
        out, k = self.maps_dir / base, 2
        while out.exists():  # never overwrite a stored map
            out, k = self.maps_dir / f"{base}-{k}", k + 1
        self.maps_dir.mkdir(parents=True, exist_ok=True)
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
        with open(traj) as f:
            t0 = float(f.readline().split()[0])
        gt = next((d.get("gt") for d in self.mod.datasets(self.runs.extra) if d.get("name") == meta.get("dataset")), None)
        (out / "map.json").write_text(json.dumps({
            "name": out.name, "created": stamp, "run": rid, "dataset": meta.get("dataset"), "label": meta.get("label"),
            "scans": str(scans), "slam_t0": t0, "dataset_gt": gt,
            "note": "slam_t0: the first scan's stamp, where the SLAM frame is the zero pose; dataset_gt: that dataset's "
                    "ground truth (world frame), so a ground truth can be put into this map's frame"}, indent=1))
        return self._result(rid, out)

    def _result(self, rid: str, out: Path) -> dict:
        J = json.loads((out / "export.json").read_text())
        files = [f for f in FILES if (out / f).exists()]
        sizes = {f: (out / f).stat().st_size for f in files}
        lib = out.parent == self.maps_dir
        return {"run": rid, "id": out.name, "export": J, "files": files, "sizes": sizes, "dir": str(out), "library": lib}

    def latest(self, rid: str) -> dict | None:
        """The shown run's newest export: in the library (map.json names the run), else in its own folder."""
        if not rid or not self.mod.NAME_RE.match(rid):
            return None
        best = None
        for mj in self.maps_dir.glob("*/map.json") if self.maps_dir.exists() else []:
            try:
                m = json.loads(mj.read_text())
            except ValueError:
                continue
            if m.get("run") == rid and (mj.parent / "export.json").exists() and (best is None or m.get("created", "") > best[0]):
                best = (m.get("created", ""), mj.parent)
        if best:
            return self._result(rid, best[1])
        d = self.runs.runs_dir / rid / "map_export"
        done = sorted(p for p in d.iterdir() if (p / "export.json").exists()) if d.exists() else []
        return self._result(rid, done[-1]) if done else None

    def file(self, rid: str, eid: str, name: str) -> tuple[Path, str]:
        if name not in FILES:
            raise ValueError("a file of a map export")
        if MAP_NAME_RE.match(eid or "") and (self.maps_dir / eid / name).exists():  # the library
            return self.maps_dir / eid / name, TYPES[name]
        if not self.mod.NAME_RE.match(rid or "") or not eid.replace("-", "").isdigit():
            raise ValueError("a file of an export of the shown run")
        p = self.runs.runs_dir / rid / "map_export" / eid / name
        if not p.exists():
            raise ValueError("no such file: export the map first")
        return p, TYPES[name]


class OriginEditor:
    """The exported frame's origin as a gizmo in the 3D view (x, y and yaw: the other axes are locked). Dragging it
    publishes "mx-origin" {x, y, yaw_deg} to the panel; set() moves it from the panel's fields. The localization tab
    uses the same gizmo for its start pose (path "/loc_init_pose", topic "loc-pose")."""

    def __init__(self, ui, path: str = "/map_export_origin", topic: str = "mx-origin", on_change=None):
        self.ui, self.handle, self.lock = ui, None, threading.Lock()
        self.path, self.topic = path, topic
        self.on_change = on_change  # called with the new pose after a drag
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
                    self.path, scale=4.0, line_width=4.0, depth_test=False,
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
        self.ui.publish(self.topic, self.state())
        if self.on_change:
            self.on_change(dict(self.pose))

    def set(self, x: float, y: float, yaw_deg: float):
        with self.lock:
            self.pose = {"x": float(x), "y": float(y), "yaw_deg": float(yaw_deg)}
            if self.handle is not None:
                self.handle.position = (self.pose["x"], self.pose["y"], 0.05)
                self.handle.wxyz = self._quat()
        return self.state()
