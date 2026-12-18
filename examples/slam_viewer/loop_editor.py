"""The interactive loop editor (the final fallback after the automatic loop closure), after interactive_slam:
a finished run's pose graph, its loop events, edits by hand, re-optimised at once.

- pick in the 3D view (mode "event": the nearest loop marker; "submap": the submap under the click), into slot A or B
- an event: accept it (its match becomes a trusted loop edge), reject it (its loop edge out of the graph), or pair two
  events (both in: a manual confirmation of two big matches that agree)
- two submaps: a manual loop. B is nudged (dx, dy, dtheta) to a rough alignment, point-to-line ICP refines it, the
  preview shows B (magenta) where the result puts it, "add" puts the edge in (a corridor drops its along-axis part)
- every edit re-optimises (2-D pose graph), can be undone, and the result can be scored and exported
"""

from __future__ import annotations

import math
import sys
import threading
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from graph_edit import Graph, comp, icp2d, inv, wrap
from viser_webui import ApiError


def info(sig_t=0.04, sig_r=0.0105, along=None):
    """A loop edge's information (a's frame); along: the corridor's axis (radians, a's frame): nothing along it."""
    W = np.diag([1 / sig_t ** 2, 1 / sig_t ** 2, 1 / sig_r ** 2])
    if along is not None:
        u = np.array([math.cos(along), math.sin(along), 0.0])
        Q = np.eye(3) - np.outer(u, u)
        W = Q @ W @ Q + 1e-6 * np.eye(3)
    return W


class Editor:
    def __init__(self, ui, feed, runs, mod):
        self.ui, self.feed, self.runs, self.mod = ui, feed, runs, mod
        self.lock = threading.RLock()
        self.G: Graph | None = None
        self.run = None
        self.mode = "off"
        self.slots: dict[str, dict | None] = {"A": None, "B": None}
        self.next_slot = "A"
        self.nudge = np.zeros(3)  # dx, dy (world, m), dtheta (rad) applied to submap B
        self.icp = None
        self.auto = True
        self.score0 = self.score1 = None
        self.handles: dict[str, object] = {}
        ui.scene.on_click()(self._click)

    # ---- the graph -----------------------------------------------------------------------------------------------
    def load(self):
        """The shown run's graph (when it has ended and dumped one)."""
        with self.lock:
            run = self.feed.run
            path = self.runs.runs_dir / run / "graph.txt" if run else None
            if not path or not path.exists() or not self.feed.ended:
                raise ApiError("the graph comes with a finished run (runs started here dump it)")
            cauchy = float(self.feed.params().get("lc_cauchy", 2.0))
            self.G = Graph.load(path, cauchy=cauchy)
            self.run = run
            self.slots = {"A": None, "B": None}
            self.icp, self.nudge = None, np.zeros(3)
            self.score0 = self.score(original=True)
            self.score1 = None
            self._clear_preview()
            return self.status()

    def need(self) -> Graph:
        if self.G is None or self.run != self.feed.run:
            raise ApiError("load the graph first")
        return self.G

    def event_edge(self, L):
        """The keyframes of a loop event (origin of the matched submap, query) and its measured relative pose."""
        G = self.need()
        a, b = G.kf_of_scan(L.get("oi", -1)), G.kf_of_scan(L.get("i", -1))
        if a is None or b is None or "o" not in L or len(L["o"]) < 3:
            raise ApiError("this event has no keyframes in the graph (an older run's events)")
        z = comp(inv(np.array(L["o"][:3])), np.array(L["q"][:3]))
        return a, b, z

    def in_graph(self, L) -> bool:
        try:
            a, b, _ = self.event_edge(L)
        except ApiError:
            return False
        return any(e.loop and {e.a, e.b} == {a, b} for e in self.G.edges)

    # ---- edits ---------------------------------------------------------------------------------------------------
    def _event(self, slot):
        s = self.slots.get(slot)
        if not s or s["kind"] != "event":
            raise ApiError(f"pick an event into {slot} first")
        return self.feed.loops[s["n"]]

    def accept(self, slot="A", note="accepted"):
        L = self._event(slot)
        a, b, z = self.event_edge(L)
        along = L.get("ax") if L.get("dg") else None
        self.G.add_edge(a, b, z, info(along=along), trusted=True, manual="event", note=f"{note}: event {L['n']}")
        return self.after()

    def reject(self, slot="A"):
        L = self._event(slot)
        a, b, _ = self.event_edge(L)
        if not self.G.remove_edge(a, b):
            self.G.undo()  # nothing removed: no history entry
            raise ApiError("this event is not in the graph")
        return self.after()

    def pair(self):
        La, Lb = self._event("A"), self._event("B")
        for L in (La, Lb):
            a, b, z = self.event_edge(L)
            self.G.add_edge(a, b, z, info(along=L.get("ax") if L.get("dg") else None), trusted=True, manual="pair",
                            note=f"paired: events {La['n']} + {Lb['n']}")
        return self.after()

    def _submaps(self):
        A, B = self.slots["A"], self.slots["B"]
        if not (A and B and A["kind"] == "submap" and B["kind"] == "submap"):
            raise ApiError("pick two submaps (A and B)")
        if A["sm"] == B["sm"]:
            raise ApiError("two different submaps")
        return A["sm"], B["sm"]

    def _origin(self, sm):
        o = self.feed.sm_origin.get(sm)
        if o is None:
            raise ApiError(f"submap {sm}: its origin keyframe is unknown")
        return o

    def align(self, refine=True):
        """Submap B nudged, then (refine) ICP against A: the preview."""
        G = self.need()
        sa, sb = self._submaps()
        ka, kb = self._origin(sa), self._origin(sb)
        PA, PB = G.P[ka], G.P[kb]
        PBn = np.array([PB[0] + self.nudge[0], PB[1] + self.nudge[1], wrap(PB[2] + self.nudge[2])])
        z0 = comp(inv(PA), PBn)
        A, B = self.feed.sm[sa][:, :2], self.feed.sm[sb][:, :2]
        res = icp2d(A, B, z0) if refine else None
        if refine and res is None:
            raise ApiError("ICP found too few matches: nudge B closer")
        z = res["T"] if res else z0
        self.icp = {"ka": ka, "kb": kb, "z": z, "res": res, "sa": sa, "sb": sb}
        self._preview(sb, comp(PA, z))
        out = {"z": z.tolist()}
        if res:
            out.update({k: res[k] for k in ("inliers", "rms", "corridor", "n")})
            out["moved_m"] = float(np.hypot(*(comp(PA, z)[:2] - PB[:2])))
            out["turned_deg"] = float(np.degrees(wrap(comp(PA, z)[2] - PB[2])))
        return out

    def add_manual(self):
        if not self.icp or not self.icp["res"]:
            raise ApiError("align (ICP) first")
        r = self.icp["res"]
        along = r["axis"] if r["corridor"] < 0.1 else None
        self.G.add_edge(self.icp["ka"], self.icp["kb"], self.icp["z"], info(along=along), trusted=True, manual="icp",
                        note=f"manual: submaps {self.icp['sa']} + {self.icp['sb']}" + (" (corridor)" if along is not None else ""))
        self.icp, self.nudge = None, np.zeros(3)
        self._clear_preview()
        return self.after()

    def undo(self):
        if not self.need().undo():
            raise ApiError("nothing to undo")
        return self.after(optimise=False)

    def redo(self):
        if not self.need().redo():
            raise ApiError("nothing to redo")
        return self.after(optimise=False)

    def after(self, optimise=None):
        G = self.need()
        res = G.optimise() if (self.auto if optimise is None else optimise) else {}
        self.apply()
        out = self.status()
        out["optimised"] = res
        return out

    # ---- the scene and the result --------------------------------------------------------------------------------
    def apply(self):
        """The graph's poses into the view: submap frames, trajectory, every event's markers under the new map."""
        G, f = self.G, self.feed
        with f.lock:
            for sm, o in f.sm_origin.items():
                if sm < len(f.poses) and o < len(G.P):
                    f.poses[sm] = tuple(G.P[o])
            scans, Ps = G.scan_poses()
            f.traj = [tuple(p[:2]) for p in Ps[::4]]
            for L in f.loops:
                try:
                    a, b, z = self.event_edge(L)
                except ApiError:
                    continue
                L["p"], L["q"] = G.P[b].tolist(), comp(G.P[a], z).tolist()
            f.dirty_poses = f.dirty_traj = f.dirty_loops = True
        f._draw()

    def score(self, original=False):
        G = self.need()
        meta = __import__("json").loads((self.runs.runs_dir / self.run / "meta.json").read_text())
        ds = self.runs.dataset(meta.get("dataset", ""))
        if not ds or not ds.get("relations") or not ds.get("data"):
            return None
        root = Path(self.mod.__file__).resolve().parent.parent  # slam-dev: the evaluation modules in scripts/
        sys.path.insert(0, str(root / "scripts" if (root / "scripts").is_dir() else root))
        import eval_relations as ER

        R = np.loadtxt(ds["relations"], ndmin=2)
        t = np.load(ds["data"])["t"]
        if original:
            te, E = ER.load_tum(str(self.runs.runs_dir / self.run / "out.tum"))
        else:
            scans, Ps = G.scan_poses()
            o = np.argsort(t[scans])
            te, E = t[scans][o], Ps[o]
        ok = (R[:, 0] >= te[0]) & (R[:, 1] <= te[-1]) & (R[:, 1] >= te[0]) & (R[:, 0] <= te[-1])
        R = R[ok]
        if not len(R):
            return None
        k = lambda tq: np.clip(np.searchsorted(te, tq), 1, len(te) - 1)  # noqa: E731
        i0 = lambda tq: np.where(np.abs(te[k(tq) - 1] - tq) < np.abs(te[k(tq)] - tq), k(tq) - 1, k(tq))  # noqa: E731
        near = np.abs(te[i0(R[:, 0])] - R[:, 0]) < 0.5
        near &= np.abs(te[i0(R[:, 1])] - R[:, 1]) < 0.5  # both ends at scans this run has (segments)
        R = R[near]
        r = ER.rel(E, i0(R[:, 0]), i0(R[:, 1]))
        et = np.hypot(
            np.cos(R[:, 7]) * (r[:, 0] - R[:, 2]) + np.sin(R[:, 7]) * (r[:, 1] - R[:, 3]),
            -np.sin(R[:, 7]) * (r[:, 0] - R[:, 2]) + np.cos(R[:, 7]) * (r[:, 1] - R[:, 3]))
        er = np.degrees(np.abs(wrap(r[:, 2] - R[:, 7])))
        lng = np.abs(R[:, 1] - R[:, 0]) > 10
        return {"n": int(len(R)), "mean_cm": float(et.mean() * 100), "mean_deg": float(er.mean()),
                "revisit_cm": float(et[lng].mean() * 100) if lng.any() else None, "max_cm": float(et.max() * 100)}

    def export(self):
        G = self.need()
        scans, Ps = G.scan_poses()
        t = np.load(self.runs.dataset(__import__("json").loads((self.runs.runs_dir / self.run / "meta.json").read_text())["dataset"])["data"])["t"]
        out = self.runs.runs_dir / self.run / "edited.tum"
        with open(out, "w") as fh:
            for sc, p in sorted(zip(scans, Ps), key=lambda x: x[0]):
                fh.write(f"{t[sc]:.6f} {p[0]:.9f} {p[1]:.9f} 0 0 0 {math.sin(p[2] / 2):.12f} {math.cos(p[2] / 2):.12f}\n")
        self.score1 = self.score()
        return {"file": str(out), "score": self.score1, "score0": self.score0}

    def status(self):
        G = self.G
        if G is None or self.run != self.feed.run:
            return {"loaded": False, "mode": self.mode}
        L = G.loop_edges()
        return {"loaded": True, "mode": self.mode, "keyframes": len(G.P), "loop_edges": len(L),
                "manual": [{"a": e.a, "b": e.b, "kind": e.manual, "note": e.note} for e in L if e.manual],
                "undo": len(G.history), "redo": len(G.future), "auto": self.auto, "slots": self.slots,
                "nudge": self.nudge.tolist(), "score0": self.score0, "score1": self.score1,
                "icp": {k: v for k, v in (self.icp["res"] or {}).items() if k in ("inliers", "rms", "corridor", "n")}
                if self.icp and self.icp["res"] else None}

    def event_rows(self):
        """Every loop event with whether it is in the graph now."""
        rows = self.feed.loop_rows(limit=100000)
        if self.G is not None and self.run == self.feed.run:
            for r in rows:
                r["graph"] = self.in_graph(self.feed.loops[r["n"]])
        return rows

    # ---- picking in the 3D view ----------------------------------------------------------------------------------
    def _click(self, ev):
        if self.mode == "off":
            return
        o, d = np.array(ev.ray_origin), np.array(ev.ray_direction)
        if abs(d[2]) < 1e-9:
            return
        s = -o[2] / d[2]
        x, y = o[0] + s * d[0], o[1] + s * d[1]
        try:
            pick = self.pick_event(x, y) if self.mode == "event" else self.pick_submap(x, y)
        except ApiError as e:
            self.ui.publish("vw-toast", {"text": str(e)})
            return
        self.put(pick)

    def put(self, pick, slot=None):
        slot = slot or self.next_slot
        self.slots[slot] = pick
        self.next_slot = "B" if slot == "A" else "A"
        self._mark()
        self.ui.publish("editor", self.status())

    def pick_event(self, x, y, tol=3.0):
        f = self.feed
        best, bd = None, tol
        for L in f.loops:
            if not f.display["show"].get(L["k"], True):
                continue
            for P in (L["p"], L["q"]):
                dd = math.hypot(P[0] - x, P[1] - y)
                if dd < bd:
                    best, bd = L, dd
        if best is None:
            raise ApiError("no loop marker near the click (shown outcomes only)")
        return {"kind": "event", "n": best["n"], "k": best["k"], "i": best.get("i"), "sm": best.get("sm"),
                "x": best["p"][0], "y": best["p"][1]}

    def pick_submap(self, x, y, tol=1.5):
        f = self.feed
        best, bd = None, tol
        for sm, p in f.sm.items():
            if sm >= len(f.poses):
                continue
            P = f.poses[sm]
            c, s = math.cos(P[2]), math.sin(P[2])
            lx, ly = c * (x - P[0]) + s * (y - P[1]), -s * (x - P[0]) + c * (y - P[1])
            dd, _ = cKDTree(p[:, :2]).query((lx, ly))
            if dd < bd:
                best, bd = sm, dd
        if best is None:
            raise ApiError("no submap point near the click")
        return {"kind": "submap", "sm": int(best), "x": float(x), "y": float(y)}

    def _mark(self):
        sc = self.ui.scene
        for k in ("A", "B"):
            if "mark" + k in self.handles:
                self.handles.pop("mark" + k).remove()
            s = self.slots[k]
            if not s:
                continue
            col = (37, 125, 224) if k == "A" else (192, 38, 211)
            if s["kind"] == "submap" and s["sm"] in self.feed.sm and s["sm"] < len(self.feed.poses):
                P = self.feed.poses[s["sm"]]
                c, si = math.cos(P[2]), math.sin(P[2])
                p = self.feed.sm[s["sm"]]
                w = np.c_[P[0] + c * p[:, 0] - si * p[:, 1], P[1] + si * p[:, 0] + c * p[:, 1], p[:, 2] + 0.03]
                self.handles["mark" + k] = sc.add_point_cloud(f"/edit/mark{k}", points=w.astype(np.float32), colors=col,
                                                              point_size=0.12, point_shape="circle")
            else:
                self.handles["mark" + k] = sc.add_point_cloud(f"/edit/mark{k}", points=np.array([[s["x"], s["y"], 0.2]], np.float32),
                                                              colors=col, point_size=1.6, point_shape="sparkle")

    def _preview(self, sm, pose):
        p = self.feed.sm[sm]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        w = np.c_[pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1], p[:, 2] + 0.06]
        self.handles["preview"] = self.ui.scene.add_point_cloud("/edit/preview", points=w.astype(np.float32),
                                                                colors=(192, 38, 211), point_size=0.1, point_shape="circle")

    def _clear_preview(self):
        if "preview" in self.handles:
            self.handles.pop("preview").remove()
