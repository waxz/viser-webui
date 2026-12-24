"""The Visual tab (slam-dev vslam/, docs/plan_visual_slam.md): a stereo camera recording played through a visual SLAM, shown live.

Recordings under --cam-data: NAME.cam (images and the camera's IMU) with NAME.json (calibration, ground truth); slam-dev vslam/README.md
describes both, and the stream VSO1. A front end is a program that plays a recording itself and writes that stream to its standard output:
the camera IMU's pose of every frame, the corners it follows, numbered map points, and at the end the corrected path. It takes pause, resume, speed and
stop on its standard input. Here: slam-dev's stereo odometry in C++, the cookbook's short one, and ORB-SLAM3 (--orbslam3, GPL, its own repository).

Everything that is not about cameras comes from the LIO tab (LioView): the 3D view (map, trajectory with error colours, ground truth), the
score against the ground truth, finished runs from their folders. A run folder (runs/<id>/ under the recordings) holds what the LIO tab's
holds, and tracks.bin: per record of diag.jsonl u32 n, n x f32 (u, v, age). Images are not copied: they are read from the recording.

Poses are kept as the ground truth's body ("base"): NAME.json's T_base_imu. A front end without gravity starts in its first camera's frame;
the first pose is then taken as level.
"""
from __future__ import annotations

import importlib.util
import io
import json
import struct
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

from lio_front import LIDAR_HEAD, POINT, R_wxyz, Run, T_of
from lio_view import LioView

REC = struct.Struct("<BBHId")
SETTLE_S = 20.0     # a jump of the pose in the first seconds is the start-up of an inertial system turning its map: the old points go
JUMP_M, FAST = 0.3, 3.0  # m, and m/s since the last good pose: a short loss is not a jump
FAR_M = 60.0        # map points farther than this from the camera are not kept
PROTOCOL = "the camera IMU's pose moved to the ground truth's body, interpolated at its stamps, Umeyama SE(3) without scale; odometry: the pose given at the time of each frame, back end: the path after all corrections"


class CamFile:
    """NAME.cam: where each image is (indexed once, kept beside it)."""

    def __init__(self, path: Path):
        self.path = Path(path)
        idx, st = self.path.with_suffix(".cam.idx.npy"), self.path.stat()
        if idx.exists() and idx.stat().st_mtime >= st.st_mtime:
            self.rows = np.load(idx)
        else:
            rows = []
            with open(self.path, "rb") as f:
                if f.read(8)[:4] != b"CAM1":
                    raise ValueError(f"{self.path.name}: not a CAM1 recording")
                while len(h := f.read(REC.size)) == REC.size:
                    kind, cam, _z, size, t = REC.unpack(h)
                    if f.tell() + size > st.st_size:
                        break  # cut
                    rows.append((t, cam if kind == 1 else -1, f.tell(), size))
                    f.seek(size, 1)
            self.rows = np.array(rows, float).reshape(-1, 4)
            try:
                np.save(idx, self.rows)
            except OSError:
                pass  # a read-only folder
        self.cams = {c: self.rows[self.rows[:, 1] == c] for c in (0, 1)}
        self.imu_n = int((self.rows[:, 1] < 0).sum())

    def jpeg(self, t: float, cam: int):
        """(stamp, bytes) of the image of this camera nearest to t"""
        R = self.cams.get(cam)
        if R is None or not len(R):
            return None
        k = int(np.clip(np.searchsorted(R[:, 0], t), 0, len(R) - 1))
        if k and abs(R[k - 1, 0] - t) < abs(R[k, 0] - t):
            k -= 1
        with open(self.path, "rb") as f:
            f.seek(int(R[k, 2]))
            return float(R[k, 0]), f.read(int(R[k, 3]))


class PointMap:
    """The map points by number: a point that is sent again replaces its older position."""

    def __init__(self):
        self.P = np.zeros((0, 3), np.float32)
        self.has = np.zeros(0, bool)
        self.X, self.I, self.version, self.dirty = self.P, np.zeros(0, np.uint16), 0, False

    def add(self, X, ids):
        if not len(X):
            return
        n = int(ids.max()) + 1
        if n > len(self.P):
            grow = max(n, 2 * len(self.P)) - len(self.P)
            self.P, self.has = np.concatenate([self.P, np.zeros((grow, 3), np.float32)]), np.concatenate([self.has, np.zeros(grow, bool)])
        self.P[ids], self.has[ids], self.dirty = X, True, True

    def compact(self):
        if self.dirty:
            self.X = self.P[self.has]
            self.I, self.dirty = np.zeros(len(self.X), np.uint16), False
            self.version += 1


class VRun(Run):
    """A run of a visual front end: one record per image {seq, stamp, ok, ms, tracked}, its corners, sparse map points."""

    def __init__(self, folder, info=None, write=False):
        super().__init__(folder, info, write)
        self.map = PointMap()
        self.tracks = []  # live: only the latest; loaded: offsets into tracks.bin
        if write:
            self.f["tracks"] = open(self.dir / "tracks.bin", "wb")

    def add_frame(self, stamp, ok, ms, tr):
        self.add_diag({"seq": len(self.diag), "stamp": stamp, "ok": bool(ok), "ms": round(float(ms), 2), "tracked": len(tr)})
        self.latest_tracks = tr
        if self.write:
            self.f["tracks"].write(struct.pack("<I", len(tr)) + np.asarray(tr, "<f4").tobytes())

    def add_points(self, stamp, X, ids):
        P = np.zeros(len(X), POINT)  # the LIO tab's record; the point's number in intensity (low half) and ring (high half)
        P["x"], P["y"], P["z"] = X.T
        P["intensity"], P["ring"] = ids & 0xFFFF, ids >> 16
        pl = LIDAR_HEAD.pack(1, len(self.scan_index), len(X), 0, stamp, 0.0) + P.tobytes()
        self.latest_scan = (stamp, X, P["intensity"])
        self.map.add(X, ids)
        if self.write:
            self.f["scans"].write(struct.pack("<I", len(pl)) + pl)
            self.scan_index.append((stamp, self._offset + 4, len(pl)))
            self._offset += 4 + len(pl)

    def new_map(self, stamp):
        self.info["map_from"] = stamp
        v = self.map.version
        self.map = PointMap()
        self.map.version = v + 1

    @classmethod
    def load(cls, folder):
        r = super().load(folder)
        r.map = PointMap()
        b = (r.dir / "scans.bin").read_bytes() if (r.dir / "scans.bin").exists() else b""
        for stamp, off, _n in r.scan_index:
            if stamp >= r.info.get("map_from", 0):  # not those from before the map was turned
                q = np.frombuffer(b, POINT, LIDAR_HEAD.unpack_from(b, off)[2], off + LIDAR_HEAD.size)
                r.map.add(np.c_[q["x"], q["y"], q["z"]], q["intensity"].astype(np.int64) | (q["ring"].astype(np.int64) << 16))
        r.map.compact()
        p, off = r.dir / "tracks.bin", 0
        if p.exists():
            b = np.memmap(p, np.uint8, "r") if p.stat().st_size else b""
            while off + 4 <= len(b):
                n = struct.unpack_from("<I", b, off)[0]
                r.tracks.append((off + 4, n))
                off += 4 + 12 * n
        return r

    def tracks_at(self, i):
        if i is None:
            if getattr(self, "latest_tracks", None) is not None:
                return self.latest_tracks
            i = len(self.tracks) - 1
        if not 0 <= i < len(self.tracks):
            return np.zeros((0, 3), np.float32)
        off, n = self.tracks[i]
        with open(self.dir / "tracks.bin", "rb") as f:
            f.seek(off)
            return np.frombuffer(f.read(12 * n), "<f4").reshape(-1, 3)

    def series(self, max_n=1500):
        D = self.diag
        if not D:
            return None
        S = D[:: max(1, len(D) // max_n)]
        return {"t": [round(d["stamp"] - D[0]["stamp"], 3) for d in S], "ms": [d["ms"] for d in S], "tracked": [d["tracked"] for d in S],
                "lost": [0 if d["ok"] else 1 for d in S], "t0": D[0]["stamp"]}

    def report(self):
        self.map.compact()
        D, cur = self.diag, None
        if self.cursor is not None and 0 <= self.cursor < len(D):
            cur = dict(D[self.cursor], t=round(D[self.cursor]["stamp"] - D[0]["stamp"], 3))
        ok = [d for d in D if d["ok"]]
        spans, a = [], None  # when it was lost: from, to (s)
        for d in D:
            if not d["ok"] and a is None:
                a = d["stamp"]
            if d["ok"] and a is not None:
                spans.append((round(a - D[0]["stamp"], 1), round(d["stamp"] - a, 2)))
                a = None
        if a is not None:
            spans.append((round(a - D[0]["stamp"], 1), round(D[-1]["stamp"] - a, 2)))
        T = self.pose_T
        return {"dir": str(self.dir), "id": self.dir.name, "info": {k: v for k, v in self.info.items() if k != "T_base_imu"}, "n": len(D),
                "lost": len(D) - len(ok), "lost_spans": sorted(spans, key=lambda s: -s[1])[:5], "poses": len(self.pose_t), "map_points": int(len(self.map.X)),
                "mean": {"ms": float(np.mean([d["ms"] for d in D])) if D else None, "tracked": float(np.mean([d["tracked"] for d in ok])) if ok else None},
                "path_m": float(np.linalg.norm(np.diff(np.stack([q[:3, 3] for q in T[::3]]), axis=0), axis=1).sum()) if len(T) > 6 else 0.0,
                "last": D[-1] if D else None, "cursor": self.cursor, "cursor_diag": cur, "summary": self.summary}


class VslamView(LioView):
    VIEW, RUN, SCAN_TOL = "vslam", VRun, 0.08

    def __init__(self, ui, loc, slam_dev: Path, cam_dir: Path, orb_dir: Path, python: str):
        super().__init__(ui, loc, slam_dev, python, cam_dir)
        self.orb = Path(orb_dir)
        spec = importlib.util.spec_from_file_location("vslam_vso", self.root / "vslam" / "vso.py")
        self.vso = None
        if spec and Path(spec.origin).exists():
            self.vso = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self.vso)
        self.display["layers"]["camera"] = True
        self.display["point_size"] = 0.05
        self._cams: dict[str, CamFile] = {}
        self._cam = None    # the recording that is shown
        self._show = {}     # {"cam": which image, "T_ic": body <- camera}

    # ---- sources ---------------------------------------------------------------------------------------------------
    def cam_file(self, path) -> CamFile:
        p = Path(path).resolve()
        if self.data.resolve() not in p.parents or p.suffix != ".cam" or not p.is_file():
            raise ValueError("a .cam recording under the Visual data folder")
        k = f"{p}:{p.stat().st_mtime}"
        if k not in self._cams:
            self._cams[k] = CamFile(p)
        return self._cams[k]

    def sources(self) -> dict:
        recs = []
        for p in sorted(self.data.glob("*.cam")) if self.data.exists() else []:
            r = {"path": str(p), "name": p.stem, "size": p.stat().st_size}
            try:
                c, info = self.cam_file(p), json.loads(p.with_suffix(".json").read_text())
                R = c.cams[0]
                r.update(duration=float(R[-1, 0] - R[0, 0]), images=len(R), hz=round((len(R) - 1) / (R[-1, 0] - R[0, 0]), 1), imu=c.imu_n,
                         gt=Path(info["gt"]).name if info.get("gt") else None, fix_deg=info.get("fix_deg"))
            except FileNotFoundError:
                r["error"] = f"{p.stem}.json is missing (calibration, ground truth)"
            except (ValueError, IndexError, KeyError) as e:
                r["error"] = str(e)
            recs.append(r)
        return {"data_dir": str(self.data), "recordings": recs, "front_ends": self.fronts(), "runs": self.runs()}

    def fronts(self) -> dict:
        py, vo = Path(self.python), self.root / "vslam" / "stereo_vo_stream.py"
        orb, voc = self.orb / "build" / "run_cam", self.orb / "ORB_SLAM3" / "Vocabulary" / "ORBvoc.txt"
        ours = {"available": self.vso is not None and vo.exists() and py.exists(), "needs": f"{vo} and a Python with OpenCV (--vslam-python: {py})"}
        o3 = {"available": self.vso is not None and orb.exists() and voc.exists(), "needs": f"{orb} (github.com/waxz/orbslam3-dev)"}
        cpp = self.root / "vslam" / "cpp" / "build" / "vslam"
        o1 = {"available": self.vso is not None and cpp.exists(), "needs": f"{cpp} (slam-dev, vslam/README.md: cmake)"}
        return {"stereo_map": {"label": "stereo odometry with a local map (ours, C++)", **o1, "cmd": lambda rec, info, out: [str(cpp), str(rec), "--stream", "--out", str(out)]},
                "stereo_vo": {"label": "stereo odometry (ours)", **ours, "cmd": lambda rec, info, out: [str(py), str(vo), str(rec)]},
                "stereo_vo_gyro": {"label": "stereo odometry + gyro (ours)", **ours, "cmd": lambda rec, info, out: [str(py), str(vo), str(rec), "--gyro"]},
                "orbslam3": {"label": "ORB-SLAM3 stereo", **o3, "cmd": lambda rec, info, out: [str(orb), str(voc), str(self.orb / "config" / info["orbslam3"]), str(rec), "stereo", str(out)]},
                "orbslam3_vi": {"label": "ORB-SLAM3 stereo + IMU", **o3, "cmd": lambda rec, info, out: [str(orb), str(voc), str(self.orb / "config" / info["orbslam3"]), str(rec), "inertial", str(out)]}}

    # ---- a run -----------------------------------------------------------------------------------------------------
    def play(self, source: str, speed: float = 1.0, front: str = "stereo_vo_gyro") -> dict:
        rec, cam = Path(source).resolve(), self.cam_file(source)
        fe = self.fronts().get(front)
        if fe is None:
            raise ValueError(f"front end: one of {', '.join(self.fronts())}")
        if not fe["available"]:
            raise ValueError(f"{fe['label']} needs {fe['needs']}")
        try:
            info = json.loads(rec.with_suffix(".json").read_text())
        except FileNotFoundError:
            raise ValueError(f"{rec.stem}.json is missing: calibration and ground truth (slam-dev vslam/README.md)") from None
        self.stop()
        gt = info.get("gt") and str((rec.parent / info["gt"]).resolve())
        rid = f"{time.strftime('%Y%m%d-%H%M%S')}_{rec.stem}_{front}"
        run = VRun(self.runs_dir / rid, {"id": rid, "source": str(rec), "source_name": rec.stem, "front": front, "front_label": fe["label"], "config_name": "", "speed": speed,
                                         "started": time.time(), "gt": gt, "gt_shift": info.get("gt_shift", 0.0), "T_base_imu": info["T_base_imu"], "protocol": PROTOCOL}, write=True)
        cmd = fe["cmd"](rec, info, run.dir / "orb")
        cmd += ["--speed", str(speed)] if front.startswith("stereo_") else [str(speed), "--stream"]
        log = open(run.dir / "front_end.log", "w")
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)
        log.close()
        R = cam.cams[0]
        with self.lock:
            self._reset_state()
            self.clear()
            self.front, self.run, self._map_key, self.proc, self._cam = front, run, None, proc, cam
            self._load_gt(gt)
            self._show = {"cam": 0}
            self.src = {"path": str(rec), "name": rec.stem, "speed": speed, "front": front}
            self.st.update(wall0=time.time(), meta={"checks": {"t_first": float(R[0, 0]), "t_last": float(R[-1, 0])}})
            self.stop_ev = threading.Event()
            self.thread = threading.Thread(target=self._read, args=(proc, run, info), daemon=True)
        self.thread.start()
        threading.Thread(target=self._drawer, args=(run,), daemon=True).start()
        if self.loc.view != self.VIEW:
            self.loc.set_view(self.VIEW)
        return self.state()

    def _read(self, proc, run, info):
        """The stream into the run. Quick: a front end waits when its pipe is full."""
        Tib = np.linalg.inv(np.asarray(info["T_base_imu"], float).reshape(4, 4))
        W, gravity, end, final, last = None, False, None, None, None
        try:
            for kind, stamp, d in self.vso.read(proc.stdout):
                with self.lock:
                    if kind == self.vso.START:
                        gravity = bool(d.get("gravity"))
                        run.info["cam"] = self._show["cam"] = int(d.get("cam", 0))
                    elif kind == self.vso.FRAME:
                        p, q, ok, ms, tr = d
                        run.add_frame(stamp, ok, ms, tr)
                        self.st["frames"] += 1
                        self._clock(stamp)
                        if ok:
                            T = T_of(p, q) @ Tib
                            W = (np.eye(4) if gravity else np.linalg.inv(T)) if W is None else W
                            T = W @ T
                            if last is not None and stamp - self.st["t_first"] < SETTLE_S and np.linalg.norm(T[:3, 3] - last) > JUMP_M + FAST * (stamp - run.pose_t[-1]):
                                run.new_map(stamp)
                            last = T[:3, 3]
                            run.pose_t.append(stamp)
                            run.pose_T.append(T)
                    elif kind == self.vso.POINTS and W is not None and len(d[0]):
                        X = d[0] @ W[:3, :3].T + W[:3, 3]
                        near = np.linalg.norm(X - last, axis=1) < FAR_M
                        run.add_points(stamp, X[near].astype(np.float32), d[1][near].astype(np.int64))
                    elif kind == self.vso.FINAL:
                        final = d
                    elif kind == self.vso.END:
                        end = d
        except (ValueError, OSError) as e:
            end = {"error": str(e)}
        code = proc.wait()
        with self.lock:
            D = run.diag
            s = {"scans_processed": len(D), "mean_ms": float(np.mean([d["ms"] for d in D])) if D else None, "flags": {"lost": sum(not d["ok"] for d in D)}, **(end or {})}
            if end is None or code:
                s["crashed"] = f"ended with code {code}" if code >= 0 else f"killed by signal {-code}"
            W = np.eye(4) if W is None else W
            tum(run.dir / "traj.tum", run.pose_t, run.pose_T)
            if final is not None and len(final):
                T = [W @ T_of(r[1:4], r[4:8]) @ Tib for r in final]
                (run.dir / "dump").mkdir(exist_ok=True)
                tum(run.dir / "dump" / "traj_imu.txt", final[:, 0], T)
                s["final_covers"] = len(final) / max(1, len(D))
            run.finish(s, {"stopped": bool((end or {}).get("stopped"))})
            run.load_backend()
            (run.dir / "orb.points.bin").unlink(missing_ok=True)  # the same points are in scans.bin
            self.st["ended"] = True
        self._score(run)
        self.draw()

    def _drawer(self, run):
        n = -1
        while self.run is run and not self.st["ended"]:
            if self.st["frames"] != n and self.loc.view == self.VIEW:
                n = self.st["frames"]
                try:
                    with self.lock:
                        run.map.compact()
                    self.draw()
                except Exception as e:  # noqa: BLE001  keep going
                    print("vslam_view draw:", e)
            time.sleep(0.25)

    def _say(self, line: str):
        p = self.proc
        if p is None or p.poll() is not None:
            raise ValueError("nothing is playing")
        p.stdin.write(line.encode() + b"\n")
        p.stdin.flush()

    def control(self, cmd: str, value: float = 0.0) -> dict:
        if cmd == "stop":
            self.stop()
            return self.state()
        if cmd not in ("pause", "resume", "speed"):
            raise ValueError("pause, resume, speed or stop")
        self._say(f"speed {value}" if cmd == "speed" else cmd)
        with self.lock:
            if cmd == "speed" and self.src:
                self.src["speed"] = value
            else:
                self.st["paused"] = cmd == "pause"
        return self.state()

    def stop(self):
        p, th = self.proc, self.thread
        if p is not None and p.poll() is None:
            try:
                self._say("stop")
                p.wait(timeout=20)  # ORB-SLAM3 finishes its map first
            except (ValueError, OSError, subprocess.TimeoutExpired):
                p.kill()
        if th is not None and th.is_alive():
            th.join(timeout=10)
        self.proc = None

    def load_run(self, rid: str) -> dict:
        self.stop()
        r = super().load_run(rid)
        with self.lock:
            self._show = {"cam": int(self.run.info.get("cam", 0))}
            try:
                self._cam = self.cam_file(self.run.info["source"])
            except (ValueError, OSError):
                self._cam = None  # the recording is gone: no images
        self.draw()
        return self.state() if r else r

    # ---- the image -------------------------------------------------------------------------------------------------
    def _record(self):
        r = self.run
        if r is None or not r.diag:
            return None, None
        return (r.diag[-1], None) if r.cursor is None else (r.diag[r.cursor], r.cursor)

    def image(self, t: float, cam: int) -> bytes:
        if self._cam is None:
            raise ValueError("no recording is shown")
        q = self._cam.jpeg(t, cam)
        if q is None:
            raise ValueError("no such image")
        return q[1]

    def _draw_run(self, sc):
        super()._draw_run(sc)
        d, _ = self._record()
        if not self.display["layers"].get("camera") or d is None or self._cam is None:
            return self._rm("camera")
        T = self.run.pose_at(d["stamp"])
        if T is None:
            return self._rm("camera")
        from PIL import Image

        _t, j = self._cam.jpeg(d["stamp"], self._show.get("cam", 0))
        im = Image.open(io.BytesIO(j)).convert("RGB")
        im.thumbnail((360, 270))
        C = T @ np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])  # looking ahead: z forward, y down
        self.h["camera"] = sc.add_camera_frustum(f"/{self.VIEW}/camera", fov=1.4, aspect=im.width / im.height, scale=0.6, image=np.asarray(im), wxyz=R_wxyz(C[:3, :3]),
                                                 position=tuple(float(v) for v in C[:3, 3]), color=(37, 99, 235) if d["ok"] else (220, 38, 38))

    def state(self) -> dict:
        s = super().state()
        with self.lock:
            d, i = self._record()
            s["image"] = None
            if d is not None and self._cam is not None:
                tr = np.asarray(self.run.tracks_at(i))[:1500]
                s["image"] = {"t": d["stamp"], "seq": d["seq"], "cam": self._show.get("cam", 0), "ok": d["ok"], "tracks": np.round(tr, 1).tolist()}
        return s


def tum(path, t, T):
    from scipy.spatial.transform import Rotation

    T = np.asarray(T, float).reshape(-1, 4, 4)
    q = Rotation.from_matrix(T[:, :3, :3]).as_quat() if len(T) else np.zeros((0, 4))
    np.savetxt(path, np.c_[np.asarray(t, float), T[:, :3, 3], q], fmt=["%.9f"] + ["%.6f"] * 3 + ["%.9f"] * 4)
