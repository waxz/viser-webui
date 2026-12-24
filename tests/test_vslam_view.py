"""The Visual tab with a small fake front end: a run live, its folder shown again, a crash, the image lookup. Needs slam-dev next to this repository."""
import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
SLAM_DEV = HERE.parents[1] / "slam-dev"
sys.path.insert(0, str(HERE.parent / "examples" / "slam_viewer"))
pytest.importorskip("scipy")
if not (SLAM_DEV / "vslam" / "vso.py").exists():
    pytest.skip("no slam-dev next to this repository", allow_module_level=True)
import vslam_view  # noqa: E402

FAKE = '''
import sys
sys.path.insert(0, sys.argv[1])
import numpy as np, vso
mode, N = sys.argv[2], 90
out, clock = vso.Writer("fake", cam=1, gravity=False), vso.Clock(float(sys.argv[3]))
print("this goes to the log")
rows = []
for k in range(N):
    t = 100 + k / 30
    if not clock.wait(t):
        break
    if mode == "crash" and k == 40:
        import os; os._exit(3)
    p = (0.05 * k, 0.3 * np.sin(k / 9), 0)
    ok = not 20 <= k < 26
    out.frame(t, p, (0, 0, 0, 1), ok, 5.0, [[100 + k, 200, k]] * (3 if ok else 0))
    if k % 10 == 0:
        out.points(t, [[1 + k / 10, 2, 3], [5, 5, 0.01 * k]], [k, 7])   # number 7 is refined again and again
    rows.append([t, *p, 0, 0, 0, 1])
out.final(rows)
out.end(frames=len(rows), stopped=clock.stopped)
'''


class Handle:
    def remove(self):
        pass


class Scene:
    def __getattr__(self, name):
        return lambda *a, **k: Handle()


class Fake:
    view, scene = "slam", Scene()

    def set_view(self, m):
        self.view = m


def recording(d: Path):
    with open(d / "rec.cam", "wb") as f:
        f.write(b"CAM1" + b"\0" * 4)
        for k in range(90):
            for cam in (0, 1):
                b = f"jpeg {k} {cam}".encode()
                f.write(struct.pack("<BBHId", 1, cam, 0, len(b), 100 + k / 30) + b)
            f.write(struct.pack("<BBHId", 2, 0, 0, 48, 100 + k / 30 + 0.01) + bytes(48))
    (d / "gt.csv").write_text("\n".join(f"{99.95 + k / 30:.6f} {0.05 * k} {0.3 * np.sin(k / 9)} 0 0 0 0 1" for k in range(90)))
    (d / "rec.json").write_text(json.dumps({"calib": "", "gt": "gt.csv", "gt_shift": 0.05, "T_base_imu": np.eye(4).ravel().tolist()}))


@pytest.fixture
def view(tmp_path, monkeypatch):
    recording(tmp_path)
    (tmp_path / "fake.py").write_text(FAKE)
    f = Fake()
    v = vslam_view.VslamView(f, f, SLAM_DEV, tmp_path, tmp_path, sys.executable)
    monkeypatch.setattr(v, "_draw_run", lambda sc: None)
    speed = {"v": "0"}
    fe = lambda mode: {"label": mode, "available": True, "cmd": lambda rec, info, out: [sys.executable, str(tmp_path / "fake.py"), str(SLAM_DEV / "vslam"), mode, speed["v"]]}  # noqa: E731
    monkeypatch.setattr(v, "fronts", lambda: {"good": fe("good"), "crash": fe("crash")})
    v.speed_of_fake = speed
    yield v
    v.stop()


def wait(v, cond, s=20):
    t = time.time()
    while not cond():
        assert time.time() - t < s, "too slow"
        time.sleep(0.02)


def test_a_run_and_its_folder(view, tmp_path):
    view.play(str(tmp_path / "rec.cam"), 1.0, "good")
    wait(view, lambda: view.st["ended"] and view.run.bench)
    s = view.state()
    R = s["run"]
    assert (R["n"], R["lost"]) == (90, 6) and R["lost_spans"][0][1] == pytest.approx(0.2, abs=0.01) and not s["running"]
    assert R["map_points"] == 10  # nine new ones and number 7, once
    assert np.allclose(view.run.map.P[7], [5, 5, 0.8], atol=1e-5)  # its newest position
    tr = R["bench"]["trajectories"]
    assert tr["odometry"]["ate"]["rmse_m"] < 5e-3 and tr["back end"]["ate"]["rmse_m"] < 5e-3  # the ground truth's clock is corrected
    assert s["image"]["cam"] == 1 and view.image(s["image"]["t"], 1) == b"jpeg 89 1"
    assert "this goes to the log" in (view.run.dir / "front_end.log").read_text()

    rid = R["id"]
    assert view.runs()[0]["ate"]["odometry"] < 5e-3
    s = view.load_run(rid)
    assert s["run"]["map_points"] == 10 and s["image"]["seq"] == 89
    s = view.set_cursor(50)
    assert s["image"]["tracks"][0] == [150.0, 200.0, 50.0] and view.image(s["image"]["t"], 0) == b"jpeg 50 0"
    assert view.set_cursor(22)["image"]["tracks"] == []


def test_a_crash_is_reported_and_kept(view, tmp_path):
    view.play(str(tmp_path / "rec.cam"), 1.0, "crash")
    wait(view, lambda: view.st["ended"])
    S = view.state()["run"]["summary"]
    assert "code 3" in S["crashed"] and view.run.report()["n"] == 40


def test_pause_and_stop(view, tmp_path):
    view.speed_of_fake["v"] = "1"
    view.play(str(tmp_path / "rec.cam"), 1.0, "good")
    wait(view, lambda: view.st["frames"] > 5)
    view.control("pause")
    time.sleep(0.2)
    n = view.st["frames"]
    time.sleep(0.4)
    assert view.st["frames"] == n
    view.control("resume")
    wait(view, lambda: view.st["frames"] > n + 5)
    view.stop()
    wait(view, lambda: view.st["ended"])
    s = view.state()
    assert s["run"]["n"] < 90 and s["run"]["summary"]["stopped"] and "crashed" not in s["run"]["summary"]


def test_paths_outside_the_folder_are_refused(view):
    for p in ("/etc/passwd", "../x.cam", ""):
        with pytest.raises(ValueError):
            view.play(p, 1.0, "good")
