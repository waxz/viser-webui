"""A front end's output in the LIO tab (slam-dev docs/lio_design.md L2): slam3d (ours, slam-dev lidar3d_slam),
lio_ref (FAST-LIO2), glim_ref (GLIM).

The front end reads the sensor topics PREFIX.{meta,lidar,imu} and publishes, under OUT = PREFIX_ref:
  OUT.odom  OdomMsg, the body (IMU) pose in its world frame (the IMU at the start) at each scan end
  OUT.scan  LidarHead + Point[n], the registered downsampled scan in the world frame
  OUT.diag  LioDiag, one per processed scan (timings, matches, residual, information, state, sigmas, flags)

Run (this module) is what the viewer keeps of one run, live or loaded from its folder runs/<id>/:
  run.json      source, front end, config, speed, start and end, the front end's and the loader's JSON summaries,
                the extrinsic T_base_imu (for the wheel odometry), what was recorded and what was dropped
  diag.jsonl    the LioDiag records as received (lid.parse_diag)
  scans.bin     the registered scans as received: per scan u32 size, then the OUT.scan payload
  wheel.tum     the wheel odometry (base in its odometry frame), when the recording has it
  traj.tum, state.csv, scans.pcd, lio_ref.log   the front end's own outputs (GLIM: traj.tum, odom_marg.txt, config/)
  dump/traj_imu.txt  slam3d or GLIM with its back end: the trajectory after the global optimisation
  benchmark.json     the score against ground truth (lio_bench.py), when the run has one
OUT.* never block the front end, so a slow reader loses scans; run.json says how many were recorded of how many.
"""
from __future__ import annotations

import json
import math
import struct
import time
from pathlib import Path

import numpy as np

LIDAR_HEAD = struct.Struct("<IIIIdd")
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("t", "<f4"), ("intensity", "<u2"), ("ring", "<u2")])


def quat_R(q):
    """x y z w -> 3x3."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_wxyz(R):
    """3x3 -> w x y z."""
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        return (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(max(1 + R[i, i] - R[j, j] - R[k, k], 1e-12))
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return ((R[k, j] - R[j, k]) / s, *q)


def T_of(p, q):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = quat_R(q), p
    return T


def read_tum(path: Path):
    """-> (t[N], T[N,4,4]); empty arrays when the file is missing or empty."""
    if not path.exists() or path.stat().st_size == 0:
        return np.zeros(0), np.zeros((0, 4, 4))
    a = np.atleast_2d(np.loadtxt(path))
    return a[:, 0], np.stack([T_of(r[1:4], r[4:8]) for r in a])


class VoxelMap:
    """The registered scans kept one point per voxel (the first one in): the map the panel draws."""

    def __init__(self, voxel=0.2):
        self.v = voxel
        self.X = np.zeros((0, 3), np.float32)
        self.I = np.zeros(0, np.uint16)
        self.keys = np.zeros(0, np.int64)
        self.pending = []
        self.version = 0

    def add(self, X, I):
        if len(X):
            self.pending.append((X, I))

    def compact(self):
        if not self.pending:
            return False
        X = np.concatenate([P[0] for P in self.pending])
        I = np.concatenate([P[1] for P in self.pending])
        self.pending = []
        g = np.floor(X / self.v).astype(np.int64) + (1 << 20)
        k = (g[:, 0] << 42) | (g[:, 1] << 21) | g[:, 2]
        k, first = np.unique(k, return_index=True)
        new = ~np.isin(k, self.keys, assume_unique=True)
        sel = first[new]
        self.X = np.concatenate([self.X, X[sel]])
        self.I = np.concatenate([self.I, I[sel]])
        self.keys = np.union1d(self.keys, k[new])
        self.version += 1
        return True


class Run:
    """One front-end run: filled live from the topics (and written to its folder) or loaded from a finished folder."""

    def __init__(self, folder: Path, info: dict | None = None, write=False):
        self.dir = Path(folder)
        self.info = info or {}
        self.diag: list[dict] = []
        self.pose_t: list[float] = []
        self.pose_T: list[np.ndarray] = []
        self.scan_index: list[tuple[float, int, int]] = []  # (stamp, offset of the payload, size) in scans.bin
        self.latest_scan = None  # (stamp, X, I)
        self.wheel_t: list[float] = []
        self.wheel_T: list[np.ndarray] = []
        self.backend_t: list[float] = []  # GLIM's back end: the trajectory after the global optimisation
        self.backend_T: list[np.ndarray] = []
        self.bench = None  # lio_bench.benchmark(), when there is a ground truth
        self.map = VoxelMap()
        self.cursor = None
        self.summary = None
        self.write = write
        self.f = {}
        if write:
            self.dir.mkdir(parents=True, exist_ok=True)
            self.f = {k: open(self.dir / n, "ab" if k == "scans" else "a") for k, n in
                      (("diag", "diag.jsonl"), ("scans", "scans.bin"), ("wheel", "wheel.tum"))}
            self._offset = 0
            self.save_info()

    # ---- live: one message each -------------------------------------------------------------------------------------
    def add_diag(self, d):
        self.diag.append(d)
        if self.write:
            self.f["diag"].write(json.dumps(d) + "\n")

    def add_pose(self, t, p, q):
        self.pose_t.append(t)
        self.pose_T.append(T_of(p, q))

    def add_scan(self, payload: bytes):
        v, seq, n, sensor, stamp, _ = LIDAR_HEAD.unpack_from(payload)
        pts = np.frombuffer(payload, POINT, n, LIDAR_HEAD.size)
        X = np.c_[pts["x"], pts["y"], pts["z"]].astype(np.float32)
        I = pts["intensity"].copy()
        self.latest_scan = (stamp, X, I)
        self.map.add(X, I)
        if self.write:
            fs = self.f["scans"]
            fs.write(struct.pack("<I", len(payload)))
            self.scan_index.append((stamp, self._offset + 4, len(payload)))
            fs.write(payload)
            self._offset += 4 + len(payload)
        return stamp

    def add_wheel(self, t, p, q):
        self.wheel_t.append(t)
        self.wheel_T.append(T_of(p, q))
        if self.write:
            self.f["wheel"].write(f"{t:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")

    def flush(self):
        for f in self.f.values():
            f.flush()

    def save_info(self):
        (self.dir / "run.json").write_text(json.dumps(self.info, indent=1))

    def finish(self, summary=None, loader=None):
        self.summary = summary
        self.flush()
        for f in self.f.values():
            f.close()
        self.f, self.write = {}, False
        self.info.update({"ended": time.time(), "summary": summary, "loader": loader,
                          "recorded": {"diag": len(self.diag), "scans": len(self.scan_index), "poses": len(self.pose_t),
                                       "wheel": len(self.wheel_t)}})
        self.save_info()

    # ---- a finished run from its folder -----------------------------------------------------------------------------
    @classmethod
    def load(cls, folder: Path):
        folder = Path(folder)
        r = cls(folder, json.loads((folder / "run.json").read_text()))
        r.summary = r.info.get("summary")
        if (folder / "diag.jsonl").exists():
            r.diag = [json.loads(s) for s in (folder / "diag.jsonl").read_text().splitlines() if s.strip()]
        t, T = read_tum(folder / "traj.tum")  # the front end's own trajectory: every scan
        r.pose_t, r.pose_T = list(t), list(T)
        t, T = read_tum(folder / "wheel.tum")
        r.wheel_t, r.wheel_T = list(t), list(T)
        r.load_backend()
        p = folder / "scans.bin"
        if p.exists():
            b = p.read_bytes()
            off = 0
            while off + 4 <= len(b):
                n = struct.unpack_from("<I", b, off)[0]
                if off + 4 + n > len(b):
                    break
                stamp = LIDAR_HEAD.unpack_from(b, off + 4)[4]
                r.scan_index.append((stamp, off + 4, n))
                pts = np.frombuffer(b, POINT, LIDAR_HEAD.unpack_from(b, off + 4)[2], off + 4 + LIDAR_HEAD.size)
                r.map.add(np.c_[pts["x"], pts["y"], pts["z"]].astype(np.float32), pts["intensity"].copy())
                off += 4 + n
            r.map.compact()
        return r

    def load_final(self):
        """the front end's own trajectory file, when it wrote one: for GLIM the poses after its fixed-lag smoother (the
        live topic carries each frame's first estimate); for lio_ref the same poses as the topic"""
        t, T = read_tum(self.dir / "traj.tum")
        if len(t) > 2:
            self.pose_t, self.pose_T = list(t), list(T)

    def load_backend(self):
        t, T = read_tum(self.dir / "dump" / "traj_imu.txt")
        self.backend_t, self.backend_T = list(t), list(T)

    def scan_at(self, i_scan):
        stamp, off, n = self.scan_index[i_scan]
        with open(self.dir / "scans.bin", "rb") as f:
            f.seek(off)
            b = f.read(n)
        pts = np.frombuffer(b, POINT, LIDAR_HEAD.unpack_from(b)[2], LIDAR_HEAD.size)
        return stamp, np.c_[pts["x"], pts["y"], pts["z"]].astype(np.float32), pts["intensity"].copy()

    # ---- derived ----------------------------------------------------------------------------------------------------
    def T_base_imu(self):
        T = self.info.get("T_base_imu")
        return np.asarray(T, float).reshape(4, 4) if T else None

    def wheel_in_world(self):
        """The wheel odometry as base poses in the front end's world, anchored at the first front-end pose:
        T_w_base(t) = T_w_imu(ta) T_imu_base T_o_base(ta)^-1 T_o_base(t)."""
        Tbi = self.T_base_imu()
        if Tbi is None or not self.wheel_t or not self.pose_t:
            return None
        ta = self.pose_t[0]
        wt = np.asarray(self.wheel_t)
        k = int(np.clip(np.searchsorted(wt, ta), 0, len(wt) - 1))
        if abs(wt[k] - ta) > 0.5:
            return None
        A = self.pose_T[0] @ np.linalg.inv(Tbi) @ np.linalg.inv(self.wheel_T[k])
        return np.stack([(A @ T)[:3, 3] for T in self.wheel_T])

    def pose_at(self, t):
        if not self.pose_t:
            return None
        k = int(np.clip(np.searchsorted(self.pose_t, t), 0, len(self.pose_t) - 1))
        if k > 0 and abs(self.pose_t[k - 1] - t) < abs(self.pose_t[k] - t):
            k -= 1
        return self.pose_T[k]

    def series(self, max_n=1500):
        D = self.diag
        if not D:
            return None
        t0 = D[0]["stamp"]
        step = max(1, len(D) // max_n)
        S = D[::step]
        ratio = lambda a: (a[0] / a[2]) if a[2] > 0 else None  # noqa: E731

        def col(f):  # a skipped scan (no points) is a gap: its zeros and its prior's sigmas are no measurement
            return [None if "no_points" in d.get("flag_names", []) else f(d) for d in S]

        return {"t": [round(d["stamp"] - t0, 3) for d in S],
                "total_ms": [d["ms"]["total"] for d in S], "period_ms": [1e3 * d["period_s"] if d["period_s"] > 0 else None for d in S],
                "update_ms": col(lambda d: d["ms"]["update"]), "map_ms": col(lambda d: d["ms"]["map"]),
                "imu_ms": [d["ms"]["imu"] + d["ms"]["down"] for d in S],
                "effective": col(lambda d: d["effective"]), "points_down": col(lambda d: d["points_down"]),
                "res_mm": col(lambda d: 1e3 * d["res_mean"]),
                "info_t_ratio": col(lambda d: ratio(d["info_t"])), "info_r_ratio": col(lambda d: ratio(d["info_r"])),
                "sigma_p_cm": col(lambda d: 100 * max(d["sigma_p"])), "sigma_r_deg": col(lambda d: math.degrees(max(d["sigma_r"]))),
                "t0": t0, "step": step}

    def report(self):
        """What the panel shows: counts, means, flags, warnings, the cursor's record."""
        self.map.compact()
        D = self.diag
        flags: dict[str, int] = {}
        warn = []
        for d in D:
            for n in d.get("flag_names", []):
                flags[n] = flags.get(n, 0) + 1
            if d.get("flag_names"):
                warn.append({"i": len(warn), "seq": d["seq"], "t": round(d["stamp"] - D[0]["stamp"], 2), "flags": d["flag_names"]})
        ok = [d for d in D if "no_points" not in d.get("flag_names", [])]
        mean = lambda xs: float(np.mean(xs)) if xs else None  # noqa: E731
        cur = None
        if self.cursor is not None and 0 <= self.cursor < len(D):
            cur = dict(D[self.cursor])
            cur["t"] = round(cur["stamp"] - D[0]["stamp"], 3)
        wheel = self.wheel_in_world()
        drift = None
        if wheel is not None and len(self.pose_T) > 1:
            # where the wheel odometry and the front end end (the base): a sanity check, not an accuracy figure
            Tbi = self.T_base_imu()
            end = (self.pose_T[-1] @ np.linalg.inv(Tbi))[:3, 3]
            k = int(np.clip(np.searchsorted(self.wheel_t, self.pose_t[-1]), 0, len(self.wheel_t) - 1))
            start = (self.pose_T[0] @ np.linalg.inv(Tbi))[:3, 3]
            drift = {"front_end_m": float(np.linalg.norm(end[:2] - start[:2])),
                     "wheel_m": float(np.linalg.norm(wheel[k, :2] - wheel[0, :2])),
                     "gap_m": float(np.linalg.norm(end[:2] - wheel[k, :2]))}
        return {"dir": str(self.dir), "id": self.dir.name, "info": {k: v for k, v in self.info.items() if k != "T_base_imu"},
                "n": len(D), "processed": len(ok), "skipped": len(D) - len(ok),
                "scans_recorded": len(self.scan_index) or (1 if self.latest_scan else 0), "poses": len(self.pose_t),
                "map_points": int(len(self.map.X)), "flags": flags, "warnings": warn[-30:], "n_warnings": len(warn),
                "mean": {"total_ms": mean([d["ms"]["total"] for d in ok]), "effective": mean([d["effective"] for d in ok]),
                         "res_mm": mean([1e3 * d["res_mean"] for d in ok])},
                "last": D[-1] if D else None, "cursor": self.cursor, "cursor_diag": cur, "summary": self.summary,
                "wheel_check": drift}


def list_runs(runs_dir: Path):
    out = []
    if not runs_dir.exists():
        return out
    for p in sorted(runs_dir.iterdir(), reverse=True):
        j = p / "run.json"
        if not j.exists():
            continue
        try:
            i = json.loads(j.read_text())
        except Exception:  # noqa: BLE001
            continue
        s = i.get("summary") or {}
        ate = None
        b = p / "benchmark.json"
        if b.exists():
            try:
                tr = json.loads(b.read_text()).get("trajectories", {})
                ate = {k: v["ate"]["rmse_m"] for k, v in tr.items() if "ate" in v}
            except Exception:  # noqa: BLE001
                ate = None
        out.append({"id": p.name, "ate": ate, "source": i.get("source_name"), "front": i.get("front"), "config": i.get("config_name"),
                    "started": i.get("started"), "finished": bool(i.get("ended")), "stopped": bool((i.get("loader") or {}).get("stopped")),
                    "scans": s.get("scans_processed"), "skipped": s.get("scans_skipped"), "mean_ms": s.get("mean_ms"),
                    "flags": {k: v for k, v in (s.get("flags") or {}).items() if v}, "recorded": i.get("recorded")})
    return out
