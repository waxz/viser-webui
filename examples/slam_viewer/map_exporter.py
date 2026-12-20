"""Map export for localisation (the viewer's Map tab): slam-dev's scripts/map_export.py on the shown run's scans and
trajectory. A point-cloud map (voxel-filtered, PCD / PLY) and / or an occupancy grid (PGM + YAML, ROS map_server), in a
chosen frame: aligned to the walls' axes, with a chosen origin pose, or with the origin at the map's lower-left corner.
Each export is kept with the run (<run>/map_export/<time>/), with a zip of all its files.
"""
from __future__ import annotations

import json
import subprocess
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
        cmd = [sys.executable, str(self.script), str(scans), str(traj), str(out), "--type", kind, "--voxel", f"{voxel:g}",
               "--grid-res", f"{res:g}", "--origin", f"{ox:g}", f"{oy:g}", f"{oyaw:g}", "--zip"]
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
