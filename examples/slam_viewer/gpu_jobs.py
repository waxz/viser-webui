"""Offline GPU jobs on finished SLAM runs (the viewer's "GPU" tab).

A job runs slam-dev's scripts/bench/gpu_loop_search.py on a run's input scans and trajectory: an exhaustive loop search
on the GPU (every revisit pair of keyframes), the accepted loops added to a robust pose graph, the refined trajectory
written to <run>/gpu/<job>.tum with a summary (<job>.json: pairs, accepted loops, error before / after against the
ground truth when the source has one). One job at a time (the GPU's memory); jobs are kept with the run.

The script needs PyTorch (with CUDA for speed): --gpu-python names the interpreter that has it.
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import threading
import time
from pathlib import Path

OPTS = {  # name -> (type, default, min, max, help)
    "window": (float, 4.0, 0.5, 10.0, "search window around the trajectory's relative pose (m)"),
    "window_deg": (float, 30.0, 2.0, 90.0, "search window in heading (deg)"),
    "win": (float, 3.0, 0.5, 10.0, "keyframe local map: scans within this path distance (m)"),
    "radius": (float, 6.0, 1.0, 30.0, "pairs within this distance by the trajectory (m)"),
    "min_sep": (float, 10.0, 1.0, 200.0, "pairs at least this far apart along the path (m)"),
    "min_inl": (float, 0.6, 0.1, 1.0, "accept: inlier share (< 5 cm)"),
    "gate_a": (float, 0.5, 0.0, 10.0, "drift gate: a loop may move the estimate by a + b x path (m)"),
    "gate_b": (float, 0.02, 0.0, 0.5, "drift gate: b (fraction of the path between the keyframes)"),
}
JOB_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")


class GpuJobs:
    def __init__(self, runs, mod, python: str, script: Path):
        self.runs, self.mod, self.python, self.script = runs, mod, python, Path(script)
        self.jobs: list[dict] = []
        self.lock = threading.Lock()
        self._load()

    # ---- what can run ------------------------------------------------------------------------------------------------
    def info(self) -> dict:
        ok = Path(self.python).exists() and self.script.exists()
        why = None if ok else (f"no interpreter {self.python}" if not Path(self.python).exists() else f"no script {self.script}")
        return {"available": ok, "why": why, "python": self.python, "script": str(self.script),
                "options": {k: {"default": v[1], "min": v[2], "max": v[3], "help": v[4]} for k, v in OPTS.items()}}

    def _inputs(self, rid: str):
        if not self.mod.NAME_RE.match(rid):
            raise ValueError("no such run")
        run = self.runs.runs_dir / rid
        meta_p = run / "meta.json"
        if not meta_p.exists():
            raise ValueError("no such run")
        meta = json.loads(meta_p.read_text())
        if meta.get("framework") not in (None, "ours"):
            raise ValueError("GPU jobs run on our own SLAM runs")
        argv = meta.get("argv") or []
        if len(argv) < 2 or not Path(argv[1]).exists():
            raise ValueError("the run's input scans are not available")
        traj = run / "out.tum"
        if not traj.exists() or self.runs.status(rid) == "running":
            raise ValueError("the run has not finished (no out.tum yet)")
        gt = None
        for d in self.mod.datasets(self.runs.extra):
            if d.get("name") == meta.get("dataset"):
                gt = d.get("gt")
        return run, Path(argv[1]), traj, gt

    # ---- jobs --------------------------------------------------------------------------------------------------------
    def start(self, b: dict) -> dict:
        rid = str(b.get("run", ""))
        run, scans, traj, gt = self._inputs(rid)
        if not self.info()["available"]:
            raise ValueError(self.info()["why"])
        with self.lock:
            if any(j["status"] == "running" for j in self.jobs):
                raise ValueError("a GPU job is running (one at a time)")
        args = []
        o = {}
        for k, (typ, dflt, lo, hi, _h) in OPTS.items():
            v = b.get(k, dflt)
            try:
                v = typ(v)
            except (TypeError, ValueError):
                raise ValueError(f"{k}: a number") from None
            if not lo <= v <= hi:
                raise ValueError(f"{k}: between {lo} and {hi}")
            o[k] = v
        args += ["--window", str(o["window"]), "--window-deg", str(o["window_deg"]), "--win", str(o["win"]),
                 "--radius", str(o["radius"]), "--min-sep", str(o["min_sep"]), "--min-inl", str(o["min_inl"]),
                 "--gate", str(o["gate_a"]), str(o["gate_b"])]
        if b.get("odom_dist"):
            args.append("--odom-dist")
            o["odom_dist"] = True
        jid = time.strftime("%Y%m%d-%H%M%S") + "-loops"
        out_dir = run / "gpu"
        out_dir.mkdir(exist_ok=True)
        out = out_dir / f"{jid}.tum"
        cmd = ["nice", "-n", "10", self.python, "-I", str(self.script), str(scans), str(traj), str(out),
               "--json", str(out_dir / f"{jid}.json"), "--compare", str(out_dir / f"{jid}.npz")] + args + (["--gt", gt] if gt else [])
        job = {"id": jid, "run": rid, "kind": "loop search", "status": "running", "started": time.time(), "options": o,
               "gt": bool(gt), "stage": "start", "progress": 0.0, "result": None, "error": None, "cmd": cmd}
        log = open(out_dir / f"{jid}.log", "w")
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, cwd=str(run),
                             env={**os.environ, "PYTHONUNBUFFERED": "1"})
        with self.lock:
            self.jobs.insert(0, job)
        threading.Thread(target=self._watch, args=(job, p, log, out_dir), daemon=True).start()
        return self._public(job)

    def _watch(self, job, p, log, out_dir):
        def read_err():
            for line in p.stderr:
                log.write(line)
                log.flush()
                m = re.match(r"progress (\w+) ([0-9.]+)", line)
                if m:
                    job["stage"], job["progress"] = m.group(1), float(m.group(2))
                elif line.strip():
                    job["last"] = line.strip()[-300:]
        t = threading.Thread(target=read_err, daemon=True)
        t.start()
        stdout = p.stdout.read()
        p.wait()
        t.join(timeout=5)
        log.write(stdout)
        log.close()
        res = out_dir / f"{job['id']}.json"
        if p.returncode == 0 and res.exists():
            job["result"] = json.loads(res.read_text())
            job["status"], job["stage"], job["progress"] = "done", "done", 1.0
        else:
            job["status"] = "failed"
            job["error"] = job.get("last") or f"exit {p.returncode}"
        job["ended"] = time.time()
        (out_dir / f"{job['id']}.job.json").write_text(json.dumps({k: v for k, v in job.items() if k != "cmd"}))

    def _load(self):  # the jobs kept with the runs
        for jp in sorted(self.runs.runs_dir.glob("*/gpu/*.job.json"), reverse=True)[:100]:
            try:
                self.jobs.append(json.loads(jp.read_text()))
            except (OSError, ValueError):
                pass
        self.jobs.sort(key=lambda j: j.get("started", 0), reverse=True)

    def _public(self, j: dict) -> dict:
        d = {k: j.get(k) for k in ("id", "run", "kind", "status", "stage", "progress", "options", "gt", "result",
                                   "error", "started", "ended")}
        if d.get("result"):  # the report (with its error series) is served on its own
            d["result"] = {k: v for k, v in d["result"].items() if k != "gt_report"}
            d["report"] = bool(j["result"].get("gt_report"))
        d["compare"] = j.get("status") == "done" and (self.runs.runs_dir / j["run"] / "gpu" / f"{j['id']}.npz").exists()
        return d

    def list(self, run: str | None = None) -> list[dict]:
        with self.lock:
            return [self._public(j) for j in self.jobs if not run or j["run"] == run]

    def report(self, run: str, jid: str) -> dict:
        """The job's ground-truth error report: before / after (absolute after a rigid fit, heading, relative over 1 m and
        10 m, path length) and the error along the path."""
        p = self.trajectory(run, jid).with_suffix(".json")
        r = json.loads(p.read_text()).get("gt_report") if p.exists() else None
        if not r:
            raise ValueError("no ground-truth report (the source has no ground truth, or the job predates reports)")
        return r

    def compare(self, run: str, jid: str) -> dict:
        """The job's comparison: maps and trajectories before / after, accepted loops, the aligned ground truth."""
        p = self.trajectory(run, jid).with_suffix(".npz")
        if not p.exists():
            raise ValueError("this job has no comparison data (run it again)")
        import numpy as np
        with np.load(p) as z:
            return {k: z[k] for k in z.files}

    def trajectory(self, run: str, jid: str) -> Path:
        if not self.mod.NAME_RE.match(run) or not JOB_RE.match(jid):
            raise ValueError("no such job")
        p = self.runs.runs_dir / run / "gpu" / f"{jid}.tum"
        if not p.exists():
            raise ValueError("no such job (or it has not finished)")
        return p
