"""Ground truth and the benchmark error report for the LIO tab's runs (slam-dev lio/tools: ate.py, diagnose.py).

Ground truth: any trajectory file under the LIO data folder in a folder named ground_truth* or named gt* (TUM, or
Newer College's sec,nsec,x,y,z,qx,qy,qz,qw CSV). A recording is matched to the one whose normalised name contains the
recording's (stairs.lid -> gt-nc-stairs.csv; the shortest name wins), or the user picks one.

The score is slam-dev's, the same as eval_ref.py and analyze.py:
- each trajectory (the front end's odometry; GLIM's back end when it ran) is interpolated at the ground-truth stamps;
- it is aligned by Umeyama SE(3), no scale, the estimated IMU against the ground truth directly (no lever arm: the
  published protocol on Newer College);
- ATE (RMSE, mean, max, rotation), RPE over 1 s and 10 s, the drift over 2 s windows split into horizontal, vertical and
  heading (diagnose.decompose), and the error over time.

The ground truth, moved into the estimate's frame by the inverse of the alignment, is what the 3D view draws.
Results are cached in the run's folder (benchmark.json), keyed by the ground truth file and the trajectories.
"""
from __future__ import annotations

import importlib
import json
import re
import sys
from pathlib import Path

import numpy as np

GT_SUFFIXES = (".csv", ".tum", ".txt")


def tools(slam_dev: Path):
    """slam-dev's lio/tools modules (ate, diagnose)"""
    p = str(Path(slam_dev) / "lio" / "tools")
    if p not in sys.path:
        sys.path.insert(0, p)
    return importlib.import_module("ate"), importlib.import_module("diagnose")


def _norm(s: str) -> str:
    return re.sub(r"[^a-z0-9]", "", s.lower())


def find_ground_truths(data: Path) -> list[Path]:
    out = []
    if not data.exists():
        return out
    for p in data.rglob("*"):
        if p.is_file() and p.suffix in GT_SUFFIXES and (any(q.name.startswith("ground_truth") for q in p.parents)
                                                         or p.name.lower().startswith("gt")):
            if "runs" in p.relative_to(data).parts or "eval" in p.relative_to(data).parts:
                continue
            out.append(p)
    return sorted(out)


def match_gt(recording: Path, gts: list[Path]) -> Path | None:
    key = _norm(Path(recording).stem)
    if not key:
        return None
    hits = [g for g in gts if key in _norm(g.stem)]
    return min(hits, key=lambda g: (len(g.name), str(g))) if hits else None


def _traj_key(t, T):
    return [len(t), float(t[0]) if len(t) else 0.0, float(t[-1]) if len(t) else 0.0,
            float(np.sum(T[:, :3, 3])) if len(T) else 0.0]


def _score(ate, diagnose, est, gt, win=2.0):
    r = ate.evaluate(est, gt, None, 0.02, 0.0, rpe_s=(1.0, 10.0), interp=True)
    tt, pa, pg, e = r.pop("_aligned")
    # the alignment (estimate -> ground truth) again, to draw the ground truth in the estimate's frame
    ig, Ta = ate.associate(gt[0], est[0], est[1], 0.02, True)
    R, t = ate.umeyama(Ta[:, :3, 3], gt[1][ig][:, :3, 3])
    P = (gt[1][:, :3, 3] - t) @ R  # R^T (p - t)
    step = max(1, len(P) // 3000)
    D, names = diagnose.decompose(est, gt, win)
    comp = {}
    for k, n in enumerate(names[1:], 1):
        x = D[:, k]
        comp[n] = {"mean": float(x.mean()), "p95": float(np.percentile(x, 95)), "max": float(x.max())}
    s = max(1, len(tt) // 800)
    sd = max(1, len(D) // 800)
    return {"ate": r["ate"], "rpe": r["rpe"], "coverage": r["coverage"], "duration_s": r["duration_s"],
            "gt_length_m": r["gt_length_m"], "associated": r["associated"], "drift_2s": comp,
            "series": {"t": (tt[::s] - gt[0][0]).round(2).tolist(), "err_m": e[::s].round(4).tolist()},
            "drift_series": {"t": (D[::sd, 0] - gt[0][0]).round(2).tolist(),
                             "horizontal_m": D[::sd, 1].round(4).tolist(), "vertical_m": D[::sd, 2].round(4).tolist(),
                             "heading_deg": D[::sd, 3].round(3).tolist()},
            "gt_in_est": P[::step].astype(np.float32).tolist()}


def benchmark(run, gt_path: Path, slam_dev: Path, force=False) -> dict:
    """the run's trajectories against gt_path; cached in run.dir/benchmark.json"""
    ate, diagnose = tools(slam_dev)
    trajs = {"odometry": (np.asarray(run.pose_t), np.stack(run.pose_T) if run.pose_T else np.zeros((0, 4, 4)))}
    if getattr(run, "backend_t", None) is not None and len(run.backend_t):
        trajs["back end"] = (np.asarray(run.backend_t), np.stack(run.backend_T))
    key = {"gt": str(gt_path), "gt_mtime": Path(gt_path).stat().st_mtime,
           "trajs": {k: _traj_key(*v) for k, v in trajs.items()}, "version": 1}
    shift = float(run.info.get("gt_shift") or 0.0)
    if shift:
        key["gt_shift"] = shift
    cache = run.dir / "benchmark.json"
    if not force and cache.exists():
        try:
            c = json.loads(cache.read_text())
            if c.get("key") == key:
                return c
        except ValueError:
            pass
    gt = ate.load(Path(gt_path))
    gt = (gt[0] + shift, gt[1])
    out = {"key": key, "gt": str(gt_path), "gt_name": Path(gt_path).name,
           "protocol": run.info.get("protocol") or "the estimated IMU against the ground truth, interpolated at its stamps, Umeyama SE(3) without "
                       "scale, no lever arm (the published Newer College protocol)", "trajectories": {}}
    for name, (t, T) in trajs.items():
        if len(t) < 3:
            continue
        try:
            out["trajectories"][name] = _score(ate, diagnose, (t, T), gt)
        except ValueError as e:  # no overlap: another recording's ground truth
            out["trajectories"][name] = {"error": str(e)}
    cache.write_text(json.dumps(out))
    return out


def summary(bench: dict | None) -> dict | None:
    """the benchmark without its long arrays: what the runs table and the state need"""
    if not bench:
        return None
    s = {"gt": bench.get("gt"), "gt_name": bench.get("gt_name"), "protocol": bench.get("protocol"), "trajectories": {}}
    for k, v in bench.get("trajectories", {}).items():
        s["trajectories"][k] = {kk: vv for kk, vv in v.items() if kk not in ("gt_in_est",)}
    return s
