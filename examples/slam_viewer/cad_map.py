"""The CAD map of a run (the viewer's "CAD" tab): slam-dev's cpp_frontend/cad_cv on the run's scans and trajectory.

cad_cv extracts walls by computer vision (free space and hits as images, Hough), refines them with the point cloud,
labels every point (structure, clutter, transient, other; none deleted) and applies CAD constraints (parallel,
perpendicular, collinear "virtual lines" with gaps: door, opening, occluded, blocked). Results are kept with the run
(<run>/cad/): the JSON, the point labels, and DXF / SVG exports.
"""
from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

import numpy as np

LABELS = ("other", "structure", "clutter", "transient")


class CadMap:
    def __init__(self, runs, mod, binary: Path):
        self.runs, self.mod, self.binary = runs, mod, Path(binary)

    def info(self) -> dict:
        return {"available": self.binary.exists(), "binary": str(self.binary),
                "why": None if self.binary.exists() else f"no {self.binary} (build cpp_frontend with OpenCV)"}

    def _inputs(self, rid: str, live: bool = False):
        if not rid or rid.startswith("record:") or not self.mod.NAME_RE.match(rid):
            raise ValueError("show a run first (the CAD map is built from a run's scans and trajectory)")
        run = self.runs.runs_dir / rid
        meta = json.loads((run / "meta.json").read_text())
        argv = meta.get("argv") or []
        if len(argv) < 2 or not Path(argv[1]).exists():
            raise ValueError("the run's input scans are not available")
        if not live and not (run / "out.tum").exists():
            raise ValueError("the run has not finished (no out.tum yet): use live")
        return run, Path(argv[1]), run / "out.tum"

    def build(self, rid: str, b: dict, traj_rows=None) -> dict:
        """traj_rows: (t, x, y, heading) so far, for a live map (the scans up to the last pose are used)."""
        if not self.binary.exists():
            raise ValueError(self.info()["why"])
        run, scans, traj = self._inputs(rid, live=traj_rows is not None)
        out = run / "cad"
        out.mkdir(exist_ok=True)
        if traj_rows is not None:
            traj = out / "live.tum"
            with open(traj, "w") as f:
                for t, x, y, h in traj_rows:
                    f.write(f"{t:.6f} {x:.6f} {y:.6f} 0 0 0 {np.sin(h / 2):.9f} {np.cos(h / 2):.9f}\n")
        args = []
        if b.get("chunk"):
            args += ["--chunk", str(max(3.0, min(100.0, float(b.get("chunk_m", 15)))))]
        if b.get("arcs"):
            args.append("--arcs")
        if not b.get("constraints", True):
            args.append("--no-constraints")
        if not b.get("corner", True):
            args.append("--no-corner-excl")
        t0 = time.time()
        r = subprocess.run([str(self.binary), str(scans), str(traj), str(out / "cad"), *args],
                           capture_output=True, text=True, timeout=600)
        if r.returncode != 0:
            raise RuntimeError(f"cad_cv failed: {r.stderr.strip()[-300:]}")
        J = json.loads((out / "cad.json").read_text())
        P = np.fromfile(out / "cad.pts", np.float32).reshape(-1, 2)
        L = np.fromfile(out / "cad.labels", np.uint8)
        self._export(out, J)
        J["_options"], J["_elapsed_s"] = {k: b.get(k) for k in ("chunk", "chunk_m", "arcs", "constraints", "corner")}, time.time() - t0
        return {"json": J, "pts": P, "labels": L}

    @staticmethod
    def _export(out: Path, J: dict):
        S = [w["p0"] + w["p1"] for w in J["walls"]]
        # DXF: one LINE per wall (layer WALLS), the virtual lines' doors (layer DOORS), arcs (layer ARCS)
        doors = []
        for v in J.get("virtual_lines", []):
            t = np.radians(v["theta_deg"]); dk = np.array([np.cos(t), np.sin(t)]); nk = np.array([np.sin(t), -np.cos(t)])
            for g in v["gaps"]:
                if g["type"] == "door":
                    a, c = nk * v["rho"] + dk * g["u0"], nk * v["rho"] + dk * g["u1"]
                    doors.append([*a, *c])
        with open(out / "cad.dxf", "w") as f:
            f.write("0\nSECTION\n2\nENTITIES\n")
            for layer, items in (("WALLS", S), ("DOORS", doors)):
                for x0, y0, x1, y1 in items:
                    f.write(f"0\nLINE\n8\n{layer}\n10\n{x0:.4f}\n20\n{y0:.4f}\n30\n0\n11\n{x1:.4f}\n21\n{y1:.4f}\n31\n0\n")
            for a in J.get("arcs", []):
                f.write(f"0\nARC\n8\nARCS\n10\n{a['c'][0]:.4f}\n20\n{a['c'][1]:.4f}\n30\n0\n40\n{a['r']:.4f}\n50\n{a['a0']:.3f}\n51\n{a['a1']:.3f}\n")
            f.write("0\nENDSEC\n0\nEOF\n")
        allxy = np.array(S + doors, float).reshape(-1, 2) if S else np.zeros((1, 2))
        lo, hi = allxy.min(0) - 1, allxy.max(0) + 1
        sc = 40.0
        w_, h_ = (hi - lo) * sc
        with open(out / "cad.svg", "w") as f:
            f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w_:.0f}" height="{h_:.0f}"><rect width="100%" height="100%" fill="white"/>\n')
            for col, wid, items in (("black", 3, S), ("#16a34a", 3, doors)):
                for x0, y0, x1, y1 in items:
                    f.write(f'<line x1="{(x0 - lo[0]) * sc:.1f}" y1="{(hi[1] - y0) * sc:.1f}" x2="{(x1 - lo[0]) * sc:.1f}" '
                            f'y2="{(hi[1] - y1) * sc:.1f}" stroke="{col}" stroke-width="{wid}"/>\n')
            f.write("</svg>\n")

    def file(self, rid: str, kind: str) -> Path:
        if kind not in ("dxf", "svg", "json") or not self.mod.NAME_RE.match(rid or ""):
            raise ValueError("kind: dxf, svg or json, of the shown run")
        p = self.runs.runs_dir / rid / "cad" / f"cad.{kind}"
        if not p.exists():
            raise ValueError("build the CAD map first")
        return p
