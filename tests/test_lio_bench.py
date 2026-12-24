"""The LIO tab's ground truth and benchmark (examples/slam_viewer/lio_bench.py) on synthetic runs with known errors."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples" / "slam_viewer"))
import lio_bench  # noqa: E402
from lio_front import Run, T_of  # noqa: E402

SLAM_DEV = Path.home() / "dev" / "slam-dev"


def test_ground_truth_found_and_matched_by_name(tmp_path):
    g = tmp_path / "newer_college" / "ground_truth"
    g.mkdir(parents=True)
    for n in ("gt-nc-stairs.csv", "gt-nc-quad-easy.csv", "tum-gt-nc-quad-easy.csv", "gt_math_hard.csv"):
        (g / n).write_text("")
    (tmp_path / "runs" / "x").mkdir(parents=True)
    (tmp_path / "runs" / "x" / "gt_copy.csv").write_text("")  # not a ground truth: a run's folder
    gts = lio_bench.find_ground_truths(tmp_path)
    assert sorted(p.name for p in gts) == ["gt-nc-quad-easy.csv", "gt-nc-stairs.csv", "gt_math_hard.csv", "tum-gt-nc-quad-easy.csv"]
    assert lio_bench.match_gt(Path("x/stairs.lid"), gts).name == "gt-nc-stairs.csv"
    assert lio_bench.match_gt(Path("x/quad-easy.lid"), gts).name == "gt-nc-quad-easy.csv"  # the shortest
    assert lio_bench.match_gt(Path("x/math-hard.lid"), gts).name == "gt_math_hard.csv"
    assert lio_bench.match_gt(Path("x/husky_benches_fragment.lid"), gts) is None


def _write_tum(path, t, P):
    path.write_text("".join(f"{a:.6f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} 0 0 0 1\n" for a, p in zip(t, P)))


def test_benchmark_scores_a_known_error_and_caches(tmp_path):
    t = 1000.0 + np.arange(0, 60, 0.1)
    P = np.c_[np.cos(0.1 * t), np.sin(0.1 * t), 0.02 * (t - t[0])]
    gt = tmp_path / "gt.tum"
    _write_tum(gt, t, P)
    run = Run(tmp_path / "run", {})
    run.dir.mkdir()
    # the estimate: the ground truth moved rigidly (aligned away) plus a vertical drift of 1 cm/s after 30 s
    drift = np.where(t - t[0] > 30, 0.01 * (t - t[0] - 30), 0.0)
    run.pose_t = list(t)
    run.pose_T = [T_of(p + np.array([5.0, -2.0, 1.0 + d]), (0, 0, 0, 1)) for p, d in zip(P, drift)]
    b = lio_bench.benchmark(run, gt, SLAM_DEV)
    o = b["trajectories"]["odometry"]
    assert 0.02 < o["ate"]["rmse_m"] < 0.1  # the drift, not the 5 m offset
    assert o["drift_2s"]["vertical_m"]["max"] > 0.019 and o["drift_2s"]["horizontal_m"]["max"] < 1e-3
    assert abs(o["coverage"] - 1.0) < 0.01
    G = np.asarray(o["gt_in_est"])  # the ground truth in the estimate's frame: on top of the estimate early on
    assert np.linalg.norm(G[0] - run.pose_T[0][:3, 3]) < 3 * o["ate"]["rmse_m"]  # the fit spreads the drift over the run
    assert (run.dir / "benchmark.json").exists()
    assert lio_bench.benchmark(run, gt, SLAM_DEV)["key"] == b["key"]  # from the cache
    run.pose_T[-1] = T_of(np.zeros(3), (0, 0, 0, 1))  # the trajectory changed: scored again
    assert lio_bench.benchmark(run, gt, SLAM_DEV)["key"] != b["key"]
    s = lio_bench.summary(b)
    assert "gt_in_est" not in s["trajectories"]["odometry"] and s["trajectories"]["odometry"]["ate"]
