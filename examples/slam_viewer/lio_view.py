"""The LIO tab (slam-dev lio/, docs/lio_design.md L0): a lidar-inertial recording replayed over fastmq and shown live.

Sources under --lio-data (default /mnt/disk-1/datasets/lio): LID1 recordings (*.lid), replayed by lio/build/loader3d,
and bags (ROS 1 .bag, ROS 2 directories, .mcap), played live by lio/tools/lid.py play-bag or converted to a recording
first (lid.py convert; --lio-python needs rosbags and fastmq). Both publish the same topics (lio_msgs.hpp) under the
prefix PREFIX; this module is their one subscriber, and publishes PREFIX.ctl (pause, resume, speed, stop).

A front end (lio_ref: FAST-LIO2 on fastmq, --lio-ref) can run on the replay instead: it is then the sensor topics' one
reader, and this module reads its outputs PREFIX_ref.{odom,scan,diag} (and the wheel odometry), records them to
runs/<id>/ under the data folder, and shows the registered scan, the map, the trajectory, the wheel odometry and the
per-scan diagnostics (lio_front.py). Finished runs are shown again from their folders, scan by scan with a cursor.

The 3D view (the "LIO" mode of the view switch, under /lio): the current scan (in the base frame, placed at the wheel
odometry pose at its stamp when there is odometry), the last N scans the same way, the odometry path and the robot's
axes. Points are coloured by height, intensity or ring. The panel polls state(): the replay's progress, rates and
gaps, and the IMU over the last 10 s.
"""
from __future__ import annotations

import collections
import importlib.util
import json
import math
import struct
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

from lio_front import R_wxyz, Run, list_runs

PREFIX = "lioui"
REF = PREFIX + "_ref"  # the front end's outputs
DISPLAY = {"colour": "height", "frame": "odom", "accumulate": 10, "point_size": 0.04,
           "layers": {"scan": True, "accumulated": True, "path": True, "wheel": True, "axes": True}}
MAP_MAX = 400_000  # map points drawn at most


def quat_z(th):
    return (math.cos(th / 2), 0.0, 0.0, math.sin(th / 2))


def turbo(v):
    """0..1 -> RGB uint8 (a compact approximation of the turbo colour map)."""
    v = np.clip(v, 0, 1)
    r = np.clip(0.13 + 4.6 * v - 6.1 * v * v + 2.4 * v ** 3, 0, 1)
    g = np.clip(0.09 + 2.2 * v - 1.6 * v * v * 1.3, 0, 1)
    b = np.clip(0.5 + 2.2 * v - 7.5 * v * v + 5.2 * v ** 3, 0, 1)
    return (np.c_[r, g, b] * 255).astype(np.uint8)


class LioView:
    def __init__(self, ui, loc, slam_dev: Path, python: str, data_dir: Path, lio_ref: Path | None = None):
        self.ui, self.loc = ui, loc
        self.root, self.python, self.data = Path(slam_dev), python, Path(data_dir)
        self.ref_root = Path(lio_ref) if lio_ref else Path.home() / "dev" / "lio_ref"
        self.ref_bin = self.ref_root / "build" / "bin" / "fast_lio_fastmq"
        self.runs_dir = self.data / "runs"
        self.front = "none"  # none: the sensors; lio_ref: a front end live; run: a finished run from its folder
        self.run: Run | None = None
        self.ref_proc = None
        self._map_key = None
        self.tool = self.root / "lio" / "tools" / "lid.py"
        self.loader = self.root / "lio" / "build" / "loader3d"
        spec = importlib.util.spec_from_file_location("lio_lid", self.tool)
        self.lid = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.lid)
        self.lock = threading.RLock()
        self.proc = None
        self.src = None
        self.ctl = None
        self.thread = None
        self.stop_ev = threading.Event()
        self.jobs: dict[str, dict] = {}  # conversions
        self.display = json.loads(json.dumps(DISPLAY))
        self.h: dict = {}
        self._reset_state()

    # ---- sources ---------------------------------------------------------------------------------------------------
    def _reset_state(self):
        self.st = {"meta": None, "frames": 0, "points": 0, "t_first": None, "t_now": None,
                   "wall0": None, "ended": False, "lidar_t": collections.deque(maxlen=50),
                   "imu_t": collections.deque(maxlen=400), "imu_gap_max": 0.0, "span": 0.0,
                   "imu": collections.deque(maxlen=2000), "odom_path": [], "odom_t": [], "odom_p": [],
                   "latest": None, "acc": collections.deque(maxlen=self.display["accumulate"] or 1),
                   "latency_ms": None, "paused": False}

    def sources(self) -> dict:
        recs, bags = [], []
        if self.data.exists():
            for p in sorted(self.data.rglob("*.lid")):
                try:
                    m = self.lid.LidFile(p).meta
                    c = m.get("checks", {})
                    recs.append({"path": str(p), "name": str(p.relative_to(self.data)), "size": p.stat().st_size,
                                 "duration": round(c.get("t_last", 0) - c.get("t_first", 0), 1),
                                 "lidar": c.get("lidar", {}), "imu": c.get("imu", {}), "odom": c.get("odom", {}),
                                 "topics": m.get("topics"), "source": m.get("source")})
                except Exception as e:  # noqa: BLE001  a broken or partial file
                    recs.append({"path": str(p), "name": str(p.relative_to(self.data)), "error": str(e)})
            seen = set()
            for p in sorted(list(self.data.rglob("*.mcap")) + list(self.data.rglob("*.bag")) +
                            [q.parent for q in self.data.rglob("metadata.yaml")]):
                if p in seen or (p.suffix == ".mcap" and (p.parent / "metadata.yaml").exists()):
                    continue
                seen.add(p)
                out = p.with_suffix(".lid") if p.is_file() else p.parent / (p.name + ".lid")
                bags.append({"path": str(p), "name": str(p.relative_to(self.data)), "converted": out.exists(),
                             "lid": str(out), "size": self.lid.source_bytes(p)})
        cfgs = sorted(q.name for q in (self.ref_root / "config").glob("*.yaml")) if (self.ref_root / "config").exists() else []
        return {"recordings": recs, "bags": bags, "data_dir": str(self.data), "jobs": list(self.jobs.values()),
                "loader": self.loader.exists(), "python": self.python,
                "front_ends": {"lio_ref": {"available": self.ref_bin.exists(), "bin": str(self.ref_bin), "configs": cfgs}},
                "runs": list_runs(self.runs_dir)}

    def runs(self) -> list:
        return list_runs(self.runs_dir)

    def convert(self, bag: str) -> dict:
        p = Path(bag).resolve()
        if self.data.resolve() not in p.parents:
            raise ValueError("a bag under the LIO data folder")
        out = p.with_suffix(".lid") if p.is_file() else p.parent / (p.name + ".lid")
        job = {"bag": str(p), "out": str(out), "status": "running", "started": time.time(), "result": None, "error": None}
        self.jobs[str(p)] = job

        def run():
            r = subprocess.run([self.python, "-I", str(self.tool), "convert", str(p), str(out)],
                               capture_output=True, text=True)
            if r.returncode == 0:
                job["status"], job["result"] = "done", json.loads(r.stdout)
            else:
                job["status"], job["error"] = "failed", (r.stderr.strip().splitlines() or ["?"])[-1]

        threading.Thread(target=run, daemon=True).start()
        return job

    # ---- replay ----------------------------------------------------------------------------------------------------
    def play(self, source: str, speed: float = 1.0, front: str = "none", config: str = "") -> dict:
        p = Path(source).resolve()
        if self.data.resolve() not in p.parents:
            raise ValueError("a source under the LIO data folder")
        if front not in ("none", "lio_ref"):
            raise ValueError("front end: none or lio_ref")
        cfg = None
        if front == "lio_ref":
            if not self.ref_bin.exists():
                raise ValueError(f"build lio_ref first: {self.ref_bin}")
            cfg = (self.ref_root / "config" / (config or "ouster64.yaml")).resolve()
            if cfg.parent != (self.ref_root / "config").resolve() or not cfg.exists():
                raise ValueError(f"no config {config} in {self.ref_root / 'config'}")
        self.stop()
        if p.suffix == ".lid":
            if not self.loader.exists():
                raise ValueError(f"build the loader first: {self.loader}")
            cmd = [str(self.loader), str(p), "--prefix", PREFIX, "--speed", f"{speed:g}"]
        else:
            cmd = [self.python, "-I", str(self.tool), "play-bag", str(p), "--prefix", PREFIX, "--speed", f"{speed:g}"]
        import fastmq

        with self.lock:
            self._reset_state()
            self.clear()
            self.run, self.front, self._map_key = None, front, None
            for t in [f"{PREFIX}.{x}" for x in ("meta", "lidar", "imu", "odom", "ctl")] + [f"{REF}.{x}" for x in ("odom", "scan", "diag")]:
                try:
                    fastmq.unlink(t)
                except Exception:  # noqa: BLE001
                    pass
            self.ctl = fastmq.Publisher(PREFIX + ".ctl", max_size=self.lid.CTL_BYTES, capacity=self.lid.CTL_CAP)
            self.src = {"path": str(p), "name": str(p.relative_to(self.data)), "speed": speed,
                        "live_bag": p.suffix != ".lid", "started": time.time(), "front": front}
            self.stop_ev = threading.Event()
            if front == "lio_ref":
                meta = self.lid.LidFile(p).meta if p.suffix == ".lid" else {}
                self.st["meta"] = meta or None  # the front end reads PREFIX.meta; the panel's copy comes from the file
                rid = time.strftime("%Y%m%d-%H%M%S") + "_" + p.stem
                info = {"id": rid, "source": str(p), "source_name": str(p.relative_to(self.data)), "front": "lio_ref",
                        "config": str(cfg), "config_name": cfg.name, "speed": speed, "started": time.time(),
                        "T_base_imu": (meta.get("extrinsics") or {}).get("T_base_imu") if meta else None,
                        "bin": str(self.ref_bin)}
                self.run = Run(self.runs_dir / rid, info, write=True)
                (self.run.dir / cfg.name).write_text(cfg.read_text())  # the config as run
                ready = threading.Event()
                self.ref_proc = subprocess.Popen([str(self.ref_bin), "--config", str(cfg), "--prefix", PREFIX, "--pub", REF,
                                                  "--out", str(self.run.dir)],
                                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                threading.Thread(target=self._ref_log, args=(self.ref_proc, self.run.dir, ready), daemon=True).start()
                self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                self.thread = threading.Thread(target=self._run_ref, args=(self.stop_ev, self.run, self.ref_proc, ready),
                                               daemon=True)
            else:
                self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                self.thread = threading.Thread(target=self._run, args=(self.stop_ev,), daemon=True)
            self.thread.start()
        if self.loc.view != "lio":
            self.loc.set_view("lio")
        return self.state()

    def control(self, cmd: str, value: float = 0.0) -> dict:
        codes = {"pause": self.lid.PAUSE, "resume": self.lid.RESUME, "speed": self.lid.SPEED, "stop": self.lid.STOP}
        if cmd not in codes:
            raise ValueError("pause, resume, speed or stop")
        if cmd == "stop":
            self.stop()
            return self.state()
        if self.ctl is None:
            raise ValueError("nothing is playing")
        self.ctl.publish(struct.pack("<IId", codes[cmd], 0, float(value)), type=self.lid.CTL, timeout=0.1)
        with self.lock:
            if cmd in ("pause", "resume"):
                self.st["paused"] = cmd == "pause"
            if cmd == "speed" and self.src:
                self.src["speed"] = value
        return self.state()

    def stop(self):
        with self.lock:
            if self.ctl is not None and self.proc is not None and self.proc.poll() is None:
                try:
                    self.ctl.publish(struct.pack("<IId", self.lid.STOP, 0, 0.0), type=self.lid.CTL, timeout=0.05)
                except Exception:  # noqa: BLE001
                    pass
            if self.ref_proc is None:
                self.stop_ev.set()
            p, r, th = self.proc, self.ref_proc, self.thread
        if p is not None and p.poll() is None:
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.terminate()
        if r is not None:  # the loader sent END: the front end finishes, writes its outputs and the recorder closes the run
            for sig, wait in (("int", 5), ("term", 2)):
                try:
                    r.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    r.send_signal(2) if sig == "int" else r.terminate()
            if th is not None:
                th.join(timeout=5)
        self.stop_ev.set()
        with self.lock:
            self.proc = None
            self.ctl = None
            self.ref_proc = None

    # ---- the subscriber --------------------------------------------------------------------------------------------
    def _run(self, stop_ev):
        import fastmq

        L = self.lid
        meta = fastmq.Subscriber(PREFIX + ".meta", max_size=L.META_BYTES, capacity=L.META_CAP)
        lidar = fastmq.ArenaSubscriber(PREFIX + ".lidar", capacity=L.ARENA_CAP, arena_mb=L.ARENA_MB)
        imu = fastmq.Subscriber(PREFIX + ".imu", max_size=L.SMALL_BYTES, capacity=L.SMALL_CAP)
        odom = fastmq.Subscriber(PREFIX + ".odom", max_size=L.SMALL_BYTES, capacity=L.SMALL_CAP)
        last_draw = 0.0
        ended = {"lidar": False, "imu": False, "odom": False}
        while not stop_ev.is_set():
            got = False
            if self.st["meta"] is None:
                m = meta.receive(timeout=0)
                if m is not None:
                    with self.lock:
                        self.st["meta"] = json.loads(bytes(m.data))
                    got = True
            for name, sub in (("imu", imu), ("odom", odom)):
                m = sub.receive(timeout=0)
                k = 0
                while m is not None and k < 2000:
                    got = True
                    if m.type == L.END:
                        ended[name] = True
                        break
                    self._small(name, bytes(m.data))
                    k += 1
                    m = sub.receive(timeout=0)
            fr = lidar.receive(timeout=0.005)
            if fr is not None:
                got = True
                if fr.type == L.END:
                    ended["lidar"] = True
                else:
                    self._frame(bytes(fr.data), fr.timestamp_ns)
            if ended["lidar"] and not self.st["ended"]:
                with self.lock:
                    self.st["ended"] = True
            now = time.time()
            if now - last_draw > 0.2 and (got or self.st["ended"]):
                last_draw = now
                if self.loc.view == "lio":
                    try:
                        self.draw()
                    except Exception as e:  # noqa: BLE001  keep receiving
                        print("lio_view draw:", e)
            if not got:
                time.sleep(0.002)

    @staticmethod
    def _ref_log(proc, folder, ready):
        with open(folder / "lio_ref.log", "w") as f:
            for line in proc.stderr:
                f.write(line)
                f.flush()
                if line.startswith("publishing on"):
                    ready.set()

    @staticmethod
    def _last_json(text):
        for line in reversed((text or "").splitlines()):
            if line.startswith("{"):
                try:
                    return json.loads(line)
                except ValueError:
                    return None
        return None

    def _run_ref(self, stop_ev, run, rproc, ready):
        """The front end's outputs (and the wheel odometry, which the loader would otherwise wait on), recorded."""
        import fastmq

        L = self.lid
        wheel = fastmq.Subscriber(PREFIX + ".odom", max_size=L.SMALL_BYTES, capacity=L.SMALL_CAP)
        odom = scan = diag = None
        last_draw = last_flush = 0.0
        while not stop_ev.is_set():
            got = False
            if odom is None and ready.is_set():
                odom = fastmq.Subscriber(REF + ".odom", max_size=L.SMALL_BYTES, capacity=L.SMALL_CAP)
                scan = fastmq.ArenaSubscriber(REF + ".scan", capacity=L.ARENA_CAP, arena_mb=L.ARENA_MB)
                diag = fastmq.Subscriber(REF + ".diag", max_size=L.DIAG_BYTES, capacity=L.DIAG_CAP)
            for _ in range(2000):
                m = wheel.receive(timeout=0)
                if m is None:
                    break
                got = True
                if m.type == L.END:
                    break
                d = bytes(m.data)
                v = L.ODOM_MSG.unpack_from(d)
                with self.lock:
                    run.add_wheel(v[0], v[1:4], v[4:8])
                self._small("odom", d)
            if odom is not None:
                for _ in range(500):
                    m = diag.receive(timeout=0)
                    if m is None:
                        break
                    got = True
                    dd = L.parse_diag(bytes(m.data))
                    if dd is not None:
                        with self.lock:
                            run.add_diag(dd)
                            self._clock(dd["stamp"])
                for _ in range(500):
                    m = odom.receive(timeout=0)
                    if m is None:
                        break
                    got = True
                    v = L.ODOM_MSG.unpack_from(bytes(m.data))
                    with self.lock:
                        run.add_pose(v[0], v[1:4], v[4:8])
                for k in range(8):
                    fr = scan.receive(timeout=0.002 if k == 0 else 0)
                    if fr is None:
                        break
                    got = True
                    with self.lock:
                        stamp = run.add_scan(bytes(fr.data))
                        self.st["frames"] += 1
                        self.st["latency_ms"] = (time.monotonic_ns() - fr.timestamp_ns) / 1e6 if fr.timestamp_ns else None
                        self.st["lidar_t"].append(stamp)
            now = time.time()
            done = rproc.poll() is not None
            if now - last_flush > 1.0 or done:
                last_flush = now
                with self.lock:
                    run.flush()
                    run.map.compact()
            if done and not got:  # the front end ended and everything it sent is in: close the run
                summary = self._last_json(rproc.stdout.read())
                lp, loader = self.proc, None
                if lp is not None:
                    try:
                        lp.wait(timeout=3)
                        loader = self._last_json(lp.stdout.read())
                    except Exception:  # noqa: BLE001
                        pass
                with self.lock:
                    run.finish(summary, loader)
                    self.st["ended"] = True
                if self.loc.view == "lio":
                    self.draw()
                return
            if now - last_draw > 0.25 and got and self.loc.view == "lio":
                last_draw = now
                try:
                    self.draw()
                except Exception as e:  # noqa: BLE001  keep receiving
                    print("lio_view draw:", e)
            if not got:
                time.sleep(0.003)

    # ---- finished runs ---------------------------------------------------------------------------------------------
    def load_run(self, rid: str) -> dict:
        d = (self.runs_dir / rid).resolve()
        if d.parent != self.runs_dir.resolve() or not (d / "run.json").exists():
            raise ValueError(f"no run {rid}")
        self.stop()
        r = Run.load(d)
        with self.lock:
            self._reset_state()
            self.clear()
            self.front, self.run, self._map_key = "run", r, None
            self.st["ended"] = True
            if r.diag:
                self.st["t_first"], self.st["t_now"] = r.diag[0]["stamp"], r.diag[-1]["stamp"]
            self.st["frames"] = len(r.scan_index)
            self.src = {"path": r.info.get("source"), "name": r.info.get("source_name"), "run": rid, "front": "run"}
        if self.loc.view != "lio":
            self.loc.set_view("lio")
        else:
            self.draw()
        return self.state()

    def set_cursor(self, i) -> dict:
        with self.lock:
            if self.run is not None:
                self.run.cursor = None if i is None or int(i) < 0 else min(int(i), max(0, len(self.run.diag) - 1))
        self.draw()
        return self.state()

    def _small(self, name, d):
        L, s = self.lid, self.st
        with self.lock:
            if name == "imu":
                v = L.IMU_MSG.unpack_from(d)
                t = v[0]
                if s["imu_t"]:
                    s["imu_gap_max"] = max(s["imu_gap_max"], t - s["imu_t"][-1])
                s["imu_t"].append(t)
                s["imu"].append((t, v[1], v[2], v[3], math.sqrt(v[4] ** 2 + v[5] ** 2 + v[6] ** 2)))
                s["imu_n"] = s.get("imu_n", 0) + 1
                self._clock(t)
            else:
                v = L.ODOM_MSG.unpack_from(d)
                t, p, q = v[0], v[1:4], v[4:8]
                yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
                s["odom_t"].append(t)
                s["odom_p"].append((p[0], p[1], p[2], yaw))
                s["odom_n"] = s.get("odom_n", 0) + 1
                self._clock(t)

    def _clock(self, t):
        s = self.st
        if s["t_first"] is None:
            s["t_first"], s["wall0"] = t, time.time()
        s["t_now"] = t if s["t_now"] is None else max(s["t_now"], t)

    def _odom_at(self, t):
        T, P = self.st["odom_t"], self.st["odom_p"]
        if not T:
            return None
        k = int(np.clip(np.searchsorted(T, t), 1, len(T) - 1)) if len(T) > 1 else 0
        if len(T) == 1:
            return P[0]
        a = min(max((t - T[k - 1]) / max(T[k] - T[k - 1], 1e-9), 0.0), 1.0)
        p0, p1 = P[k - 1], P[k]
        dyaw = math.remainder(p1[3] - p0[3], 2 * math.pi)
        return tuple(p0[i] + a * (p1[i] - p0[i]) for i in range(3)) + (p0[3] + a * dyaw,)

    def _frame(self, d, ts_ns):
        L = self.lid
        stamp, t_end, pts = L.parse_lidar(d)
        meta = self.st["meta"] or {}
        ext = (meta.get("extrinsics") or {}).get("T_base_lidar")
        X = np.c_[pts["x"], pts["y"], pts["z"]].astype(np.float32)
        if ext:
            T = np.asarray(ext, float).reshape(4, 4)
            X = (X @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        step = max(1, len(X) // 40000)
        X, inten, ring = X[::step], pts["intensity"][::step], pts["ring"][::step]
        with self.lock:
            s = self.st
            s["frames"] += 1
            s["points"] = len(pts)
            s["span"] = t_end
            s["lidar_t"].append(stamp)
            s["latency_ms"] = (time.monotonic_ns() - ts_ns) / 1e6 if ts_ns else None
            self._clock(stamp)
            pose = self._odom_at(stamp + 0.5 * t_end)
            fr = {"stamp": stamp, "X": X, "i": inten, "ring": ring, "pose": pose}
            s["latest"] = fr
            if s["acc"].maxlen != max(1, int(self.display["accumulate"])):
                s["acc"] = collections.deque(s["acc"], maxlen=max(1, int(self.display["accumulate"])))
            s["acc"].append(fr)

    # ---- the 3D view -----------------------------------------------------------------------------------------------
    def _world(self, fr):
        X = fr["X"]
        if self.display["frame"] == "odom" and fr["pose"] is not None:
            x, y, z, yaw = fr["pose"]
            c, s = math.cos(yaw), math.sin(yaw)
            X = np.c_[c * X[:, 0] - s * X[:, 1] + x, s * X[:, 0] + c * X[:, 1] + y, X[:, 2] + z].astype(np.float32)
        return X

    def _colours(self, frs, Xs):
        mode = self.display["colour"]
        if mode == "intensity":
            v = np.concatenate([f["i"] for f in frs]).astype(np.float64)
            hi = np.percentile(v, 99) if len(v) else 1
            return turbo(v / max(hi, 1))
        if mode == "ring":
            v = np.concatenate([f["ring"] for f in frs]).astype(np.float64)
            return turbo(v / max(v.max(), 1) if len(v) else v)
        z = np.concatenate([X[:, 2] for X in Xs])
        lo, hi = (np.percentile(z, 2), np.percentile(z, 98)) if len(z) else (0, 1)
        return turbo((z - lo) / max(hi - lo, 1e-3))

    def _rm(self, k):
        h = self.h.pop(k, None)
        if h is not None:
            try:
                h.remove()
            except Exception:  # noqa: BLE001
                pass

    def clear(self):
        for k in list(self.h):
            self._rm(k)

    def _draw_run(self, sc):
        r, lay, ps = self.run, self.display["layers"], float(self.display["point_size"])
        mode = "intensity" if self.display["colour"] == "intensity" else "height"

        def colours(X, I):
            if mode == "intensity":
                hi = np.percentile(I, 99) if len(I) else 1
                return turbo(I.astype(np.float64) / max(hi, 1))
            lo, hi = (np.percentile(X[:, 2], 2), np.percentile(X[:, 2], 98)) if len(X) else (0, 1)
            return turbo((X[:, 2] - lo) / max(hi - lo, 1e-3))

        # the scan: the cursor's, else the latest
        T, scan = None, None
        if r.cursor is not None and r.diag:
            st = r.diag[r.cursor]["stamp"]
            T = r.pose_at(st)
            if r.scan_index:
                k = int(np.argmin([abs(x[0] - st) for x in r.scan_index]))
                if abs(r.scan_index[k][0] - st) < 1e-3:
                    scan = r.scan_at(k)
        else:
            T = r.pose_T[-1] if r.pose_T else None
            scan = r.latest_scan
            if scan is None and r.scan_index:
                scan = r.scan_at(len(r.scan_index) - 1)
        if scan is not None and lay["scan"]:
            X = scan[1]
            col = np.tile(np.array([[236, 72, 153]], np.uint8), (len(X), 1)) if r.cursor is not None else colours(X, scan[2])
            self.h["scan"] = sc.add_point_cloud("/lio/scan", points=X, colors=col, point_size=ps * 1.3, point_shape="circle")
        else:
            self._rm("scan")
        key = (r.map.version, mode, ps)
        if lay["accumulated"] and len(r.map.X):
            if key != self._map_key or "map" not in self.h:
                X, I = r.map.X, r.map.I
                if len(X) > MAP_MAX:
                    sel = np.random.default_rng(0).choice(len(X), MAP_MAX, replace=False)
                    X, I = X[sel], I[sel]
                col = (colours(X, I).astype(np.float32) * 0.6 + 255 * 0.4).astype(np.uint8)
                self.h["map"] = sc.add_point_cloud("/lio/map", points=X, colors=col, point_size=ps * 0.8, point_shape="circle")
                self._map_key = key
        else:
            self._rm("map")
        if lay["path"] and len(r.pose_T) > 1:
            P = np.stack([T_[:3, 3] for T_ in r.pose_T]).astype(np.float32)
            self.h["path"] = sc.add_line_segments("/lio/path", points=np.stack([P[:-1], P[1:]], 1), colors=(37, 99, 235),
                                                  thickness=3.0, thickness_units="screen")
        else:
            self._rm("path")
        W = r.wheel_in_world() if lay["wheel"] else None
        if W is not None and len(W) > 1:
            W = W.astype(np.float32)
            self.h["wheel"] = sc.add_line_segments("/lio/wheel", points=np.stack([W[:-1], W[1:]], 1), colors=(244, 114, 48),
                                                   thickness=2.0, thickness_units="screen")
        else:
            self._rm("wheel")
        if lay["axes"] and T is not None:
            self.h["robot"] = sc.add_frame("/lio/robot", wxyz=R_wxyz(T[:3, :3]), position=tuple(float(v) for v in T[:3, 3]),
                                           axes_length=0.8, axes_radius=0.04)
        else:
            self._rm("robot")

    def draw(self):
        sc = self.ui.scene
        with self.lock:
            if self.loc.view != "lio":
                self.clear()
                self._map_key = None
                return
            if self.run is not None:
                self._draw_run(sc)
                return
            lay, ps = self.display["layers"], float(self.display["point_size"])
            s = self.st
            latest = s["latest"]
            acc = list(s["acc"])[:-1] if latest is not None else []
            path = np.asarray(s["odom_p"], np.float32)
            if latest is not None and lay["scan"]:
                X = self._world(latest)
                self.h["scan"] = sc.add_point_cloud("/lio/scan", points=X, colors=self._colours([latest], [X]),
                                                    point_size=ps, point_shape="circle")
            else:
                self._rm("scan")
            if acc and lay["accumulated"]:
                Xs = [self._world(f) for f in acc]
                X = np.concatenate(Xs)
                col = (self._colours(acc, Xs).astype(np.float32) * 0.55 + 255 * 0.45).astype(np.uint8)  # paler
                self.h["acc"] = sc.add_point_cloud("/lio/acc", points=X, colors=col, point_size=ps * 0.8,
                                                   point_shape="circle")
            else:
                self._rm("acc")
            if len(path) > 1 and lay["path"]:
                P = path[:, :3].copy()
                seg = np.stack([P[:-1], P[1:]], 1)
                self.h["path"] = sc.add_line_segments("/lio/path", points=seg, colors=(244, 114, 48), thickness=3.0,
                                                      thickness_units="screen")
            else:
                self._rm("path")
            if lay["axes"] and latest is not None and latest["pose"] is not None and self.display["frame"] == "odom":
                x, y, z, yaw = latest["pose"]
                self.h["robot"] = sc.add_frame("/lio/robot", wxyz=quat_z(yaw), position=(x, y, z), axes_length=0.8,
                                               axes_radius=0.04)
            elif lay["axes"]:
                self.h["robot"] = sc.add_frame("/lio/robot", wxyz=(1, 0, 0, 0), position=(0, 0, 0), axes_length=0.8,
                                               axes_radius=0.04)
            else:
                self._rm("robot")

    def set_display(self, b: dict) -> dict:
        with self.lock:
            for k in ("colour", "frame"):
                if k in b:
                    self.display[k] = str(b[k])
            if "accumulate" in b:
                self.display["accumulate"] = max(1, min(200, int(b["accumulate"])))
            if "point_size" in b:
                self.display["point_size"] = max(0.005, min(0.5, float(b["point_size"])))
            for k, v in (b.get("layers") or {}).items():
                if k in self.display["layers"]:
                    self.display["layers"][k] = bool(v)
        self.draw()
        return self.state()

    def bounds(self):
        with self.lock:
            if self.run is not None:
                X = self.run.map.X if len(self.run.map.X) else (self.run.latest_scan[1] if self.run.latest_scan else None)
                if X is None or not len(X):
                    return None
                lo, hi = np.percentile(X, 2, axis=0), np.percentile(X, 98, axis=0)
                return ((float(lo[0]), float(lo[1]), float(lo[2])), (float(hi[0]), float(hi[1]), float(hi[2])))
            fr = self.st["latest"]
            if fr is None:
                return None
            X = self._world(fr)
        lo, hi = np.percentile(X, 2, axis=0), np.percentile(X, 98, axis=0)
        return ((float(lo[0]), float(lo[1]), 0.0), (float(hi[0]), float(hi[1]), 2.0))

    # ---- state for the panel ---------------------------------------------------------------------------------------
    def state(self) -> dict:
        with self.lock:
            s = self.st
            meta = s["meta"] or {}
            c = meta.get("checks", {})
            dur = (c.get("t_last", 0) - c.get("t_first", 0)) if c else 0
            prog = None
            if s["t_now"] is not None and s["t_first"] is not None and dur > 0:
                prog = min(1.0, (s["t_now"] - c.get("t_first", s["t_first"])) / dur)
            rate = lambda q: (len(q) - 1) / (q[-1] - q[0]) if len(q) > 1 and q[-1] > q[0] else None  # noqa: E731
            elapsed = time.time() - s["wall0"] if s["wall0"] else None
            data_s = (s["t_now"] - s["t_first"]) if s["t_now"] is not None else None
            imu = list(s["imu"])
            series = None
            if imu:
                t_last = imu[-1][0]
                sel = [r for r in imu if r[0] >= t_last - 10.0][:: max(1, len(imu) // 600)]
                series = {"t": [round(r[0] - t_last, 3) for r in sel], "gx": [r[1] for r in sel], "gy": [r[2] for r in sel],
                          "gz": [r[3] for r in sel], "acc": [r[4] for r in sel]}
            running = (self.proc is not None and self.proc.poll() is None) or \
                (self.ref_proc is not None and self.ref_proc.poll() is None)
            run = self.run.report() if self.run is not None else None
            dser = self.run.series() if self.run is not None else None
            return {"source": self.src, "running": running, "paused": s["paused"], "ended": s["ended"],
                    "progress": prog, "duration": dur, "data_s": data_s, "elapsed_s": elapsed,
                    "speed_achieved": (data_s / elapsed) if data_s and elapsed else None,
                    "frames": s["frames"], "points": s["points"], "sweep_span_s": s["span"],
                    "lidar_hz": rate(list(s["lidar_t"])), "imu_n": s.get("imu_n", 0), "imu_hz": rate(list(s["imu_t"])),
                    "imu_gap_max_s": s["imu_gap_max"], "odom_n": s.get("odom_n", 0), "latency_ms": s["latency_ms"],
                    "meta": {"topics": meta.get("topics"), "frames": meta.get("frames"), "checks": c,
                             "extrinsics": meta.get("extrinsics"), "point_time_field": meta.get("point_time_field"),
                             "live": meta.get("live", False)} if meta else None,
                    "imu_series": series, "display": self.display,
                    "front": self.front, "run": run, "diag_series": dser}
