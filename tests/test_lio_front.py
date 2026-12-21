"""lio_front.Run: a front-end run recorded live, then loaded from its folder, gives the same report."""
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples" / "slam_viewer"))
from lio_front import LIDAR_HEAD, POINT, Run, VoxelMap, list_runs, quat_R, R_wxyz  # noqa: E402


def scan_payload(seq, stamp, X):
    pts = np.zeros(len(X), POINT)
    pts["x"], pts["y"], pts["z"] = X.T
    pts["intensity"] = 100
    return LIDAR_HEAD.pack(1, seq, len(X), 0, stamp, 0.0) + pts.tobytes()


def diag(seq, stamp, flags=()):
    return {"seq": seq, "stamp": stamp, "ms": {"imu": 1, "down": 0.1, "update": 2, "map": 0.5, "total": 3.6},
            "points_in": 0 if flags else 900, "points_down": 0 if flags else 500, "effective": 0 if flags else 300,
            "map_points": 1000, "imu_samples": 20, "imu_gap_max": 0.01, "res_mean": 0.0 if flags else 0.03,
            "info_t": [0, 0, 0] if flags else [10, 20, 30], "info_r": [0, 0, 0] if flags else [1, 2, 3],
            "p": [0, 0, 0], "v": [0, 0, 0], "rpy": [0, 0, 0], "bg": [0, 0, 0], "ba": [0, 0, 0], "grav_norm": 9.81,
            "sigma_p": [1, 1, 1] if flags else [0.01, 0.01, 0.01], "sigma_r": [0.01] * 3, "flags": 32 if flags else 0,
            "period_s": 0.1, "flag_names": list(flags)}


def test_quaternions():
    for q in [(0, 0, 0, 1), (0, 0, math.sin(0.4), math.cos(0.4)), (0.1, -0.3, 0.2, 0.927)]:
        q = np.array(q) / np.linalg.norm(q)
        w = R_wxyz(quat_R(q))
        assert np.allclose(np.abs(np.dot(w, [q[3], q[0], q[1], q[2]])), 1, atol=1e-9)


def test_voxel_map_keeps_one_point_per_voxel():
    m = VoxelMap(0.5)
    m.add(np.array([[0.1, 0.1, 0.1], [0.2, 0.2, 0.2], [1.1, 0, 0]], np.float32), np.zeros(3, np.uint16))
    m.compact()
    m.add(np.array([[0.3, 0.3, 0.3], [-0.1, 0, 0]], np.float32), np.zeros(2, np.uint16))
    m.compact()
    assert len(m.X) == 3 and m.version == 2


def test_run_record_and_load(tmp_path):
    T_base_imu = np.eye(4)
    T_base_imu[:3, 3] = (0.1, 0, 0.5)
    r = Run(tmp_path / "runs" / "r1", {"id": "r1", "source_name": "x.lid", "front": "lio_ref",
                                       "T_base_imu": T_base_imu.ravel().tolist()}, write=True)
    rng = np.random.default_rng(1)
    r.add_diag(diag(1, 10.0, ("no_points",)))
    tum = []
    for k in range(5):
        t = 10.1 + 0.1 * k
        p, q = (0.2 * k, 0, 0), (0, 0, 0, 1)
        r.add_diag(diag(k + 2, t))
        r.add_pose(t, p, q)
        tum.append(f"{t} {p[0]} 0 0 0 0 0 1")
        r.add_scan(scan_payload(k, t, rng.uniform(-5, 5, (200, 3)).astype(np.float32)))
        r.add_wheel(t, (0.2 * k, 0, 0), (0, 0, 0, 1))  # the base moves as the IMU does
    r.finish({"scans_processed": 5, "scans_skipped": 1, "mean_ms": 3.6, "flags": {"no_points": 1}}, {"stopped": False})
    (r.dir / "traj.tum").write_text("\n".join(tum) + "\n")  # the front end's own file
    live = r.report()
    back = Run.load(r.dir).report()
    for k in ("n", "processed", "skipped", "scans_recorded", "poses", "map_points", "flags", "mean"):
        assert live[k] == back[k], k
    assert live["n"] == 6 and live["processed"] == 5 and live["flags"] == {"no_points": 1}
    assert abs(back["wheel_check"]["gap_m"]) < 1e-9 and abs(back["wheel_check"]["wheel_m"] - 0.8) < 1e-9
    s = Run.load(r.dir).series()
    assert s["sigma_p_cm"][0] is None and s["sigma_p_cm"][1] == 1.0  # the skipped scan is a gap
    rr = Run.load(r.dir)
    stamp, X, _ = rr.scan_at(2)
    assert abs(stamp - 10.3) < 1e-9 and X.shape == (200, 3)
    runs = list_runs(tmp_path / "runs")
    assert runs[0]["id"] == "r1" and runs[0]["scans"] == 5 and runs[0]["finished"]
    assert json.loads((r.dir / "run.json").read_text())["recorded"]["scans"] == 5
    assert struct.unpack_from("<I", (r.dir / "scans.bin").read_bytes())[0] == LIDAR_HEAD.size + 200 * 20
