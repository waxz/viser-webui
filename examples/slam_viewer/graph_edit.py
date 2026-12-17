"""The interactive loop editor's core: a run's pose graph (ct_frontend --dump-graph), edited and re-optimised.

    G = Graph.load("graph.txt")
    G.remove_edge(a, b)                        # a wrong loop out
    G.add_edge(a, b, z, W, trusted=True)       # a loop in (an event's match, or a manual one)
    G.optimise()                               # 2-D pose graph, Gauss-Newton, sparse; Cauchy on untrusted loops
    G.undo()

    T, H = icp2d(A, B, T0)                     # B's points into A's frame: point-to-line ICP, its information

Graph file lines: K k scan t x y th | E a b zx zy zt wt wr loop W(9, Cauchy-scaled) Hraw(9) sc trusted degen axis |
S scan kf rx ry rt (each scan in its keyframe's frame).
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
from scipy.spatial import cKDTree


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


@dataclass(eq=False)  # edges compare by identity (their arrays would not)
class Edge:
    a: int
    b: int
    z: np.ndarray            # pose of b in a's frame
    W: np.ndarray            # 3x3 information (x, y, theta in a's frame)
    loop: bool = False
    trusted: bool = False    # no robust kernel (a confirmed or a manual loop)
    manual: str = ""         # "" from the run; "event", "pair", "icp": added here
    note: str = ""


@dataclass
class Graph:
    P: np.ndarray                         # keyframe poses (N, 3)
    scan: np.ndarray                      # each keyframe's scan
    t: np.ndarray                         # each keyframe's time
    edges: list[Edge]
    S: np.ndarray                         # (M, 5): scan, kf, rx, ry, rt
    cauchy: float = 1.0
    history: list = field(default_factory=list)
    future: list = field(default_factory=list)

    # ---- loading -------------------------------------------------------------------------------------------------
    @staticmethod
    def load(path, cauchy: float = 1.0) -> "Graph":
        K, E, S = [], [], []
        with open(path) as f:
            for line in f:
                v = line.split()
                if not v:
                    continue
                if v[0] == "K":
                    K.append([float(x) for x in v[1:7]])
                elif v[0] == "E":
                    a, b = int(v[1]), int(v[2])
                    z = np.array([float(v[3]), float(v[4]), float(v[5])])
                    loop = v[8] == "1"
                    W = np.array([float(x) for x in v[9:18]]).reshape(3, 3)
                    sc, trusted = (float(v[27]), v[28] == "1") if len(v) > 28 else (1.0, False)
                    if sc > 0 and sc != 1.0:
                        W = W / sc  # the edge's own information (the dump carries it Cauchy-scaled)
                    E.append(Edge(a, b, z, W, loop, trusted))
                elif v[0] == "S":
                    S.append([float(x) for x in v[1:6]] if len(v) >= 6 else [float(v[1]), float(v[2]), 0, 0, 0])
        K = np.array(K)
        order = np.argsort(K[:, 0])
        K = K[order]
        return Graph(P=K[:, 3:6].copy(), scan=K[:, 1].astype(int), t=K[:, 2], edges=E, S=np.array(S), cauchy=cauchy)

    def kf_of_scan(self, scan: int) -> int | None:
        k = int(np.searchsorted(self.scan, scan))
        return k if k < len(self.scan) and self.scan[k] == scan else None

    # ---- edits (undoable) ----------------------------------------------------------------------------------------
    def _snap(self):
        self.history.append((copy.deepcopy(self.edges), self.P.copy()))
        self.future.clear()

    def add_edge(self, a, b, z, W, trusted=True, manual="manual", note="") -> Edge:
        self._snap()
        e = Edge(int(a), int(b), np.asarray(z, float), np.asarray(W, float), True, trusted, manual, note)
        self.edges.append(e)
        return e

    def remove_edge(self, a, b) -> int:
        """Every loop edge between keyframes a and b (either direction) out; how many."""
        self._snap()
        n0 = len(self.edges)
        self.edges = [e for e in self.edges if not (e.loop and {e.a, e.b} == {a, b})]
        return n0 - len(self.edges)

    def undo(self) -> bool:
        if not self.history:
            return False
        self.future.append((copy.deepcopy(self.edges), self.P.copy()))
        self.edges, self.P = self.history.pop()
        return True

    def redo(self) -> bool:
        if not self.future:
            return False
        self.history.append((copy.deepcopy(self.edges), self.P.copy()))
        self.edges, self.P = self.future.pop()
        return True

    def loop_edges(self):
        return [e for e in self.edges if e.loop]

    # ---- optimisation --------------------------------------------------------------------------------------------
    def residual(self, e: Edge, P=None):
        P = self.P if P is None else P
        A, B = P[e.a], P[e.b]
        c, s = math.cos(A[2]), math.sin(A[2])
        dx, dy = B[0] - A[0], B[1] - A[1]
        return np.array([c * dx + s * dy - e.z[0], -s * dx + c * dy - e.z[1], wrap(B[2] - A[2] - e.z[2])])

    def chi2(self, e: Edge) -> float:
        r = self.residual(e)
        return float(r @ e.W @ r)

    def optimise(self, iters: int = 10, tol: float = 1e-6) -> dict:
        """Gauss-Newton on all keyframe poses (the first fixed); loop edges not trusted get Cauchy weights."""
        N, E = len(self.P), self.edges
        a = np.array([e.a for e in E]); b = np.array([e.b for e in E])
        z = np.array([e.z for e in E]); W = np.array([e.W for e in E])
        robust = np.array([e.loop and not e.trusted for e in E])
        P = self.P.copy()
        info = {"iters": 0}
        # the sparsity pattern: per edge, the 2x2 grid of 3x3 blocks (a,a) (a,b) (b,a) (b,b)
        ii = np.arange(3)
        def idx(n):  # 3x3 block rows / cols of node arrays
            return (3 * n[:, None, None] + ii[None, :, None]).repeat(3, 2), (3 * n[:, None, None] + ii[None, None, :]).repeat(3, 1)
        for it in range(iters):
            A, B = P[a], P[b]
            c, s = np.cos(A[:, 2]), np.sin(A[:, 2])
            dx, dy = B[:, 0] - A[:, 0], B[:, 1] - A[:, 1]
            r = np.c_[c * dx + s * dy - z[:, 0], -s * dx + c * dy - z[:, 1], wrap(B[:, 2] - A[:, 2] - z[:, 2])]
            Ja = np.zeros((len(E), 3, 3)); Jb = np.zeros((len(E), 3, 3))
            Ja[:, 0, 0], Ja[:, 0, 1], Ja[:, 0, 2] = -c, -s, -s * dx + c * dy
            Ja[:, 1, 0], Ja[:, 1, 1], Ja[:, 1, 2] = s, -c, -c * dx - s * dy
            Ja[:, 2, 2] = -1
            Jb[:, 0, 0], Jb[:, 0, 1], Jb[:, 1, 0], Jb[:, 1, 1], Jb[:, 2, 2] = c, s, -s, c, 1
            q = np.einsum("ei,eij,ej->e", r, W, r)
            w = np.where(robust, 1.0 / (1.0 + q / self.cauchy ** 2), 1.0)
            Wr = W * w[:, None, None]
            cost = float((q * w).sum())
            g = np.zeros(3 * N)
            rows, cols, vals = [], [], []
            for (ni, Ji) in ((a, Ja), (b, Jb)):
                gi = np.einsum("eji,ejk,ek->ei", Ji, Wr, r)
                np.add.at(g, (3 * ni[:, None] + ii[None, :]), gi)
                for (nj, Jj) in ((a, Ja), (b, Jb)):
                    blk = np.einsum("eji,ejk,ekl->eil", Ji, Wr, Jj)
                    R_, C_ = 3 * ni[:, None, None] + ii[None, :, None], 3 * nj[:, None, None] + ii[None, None, :]
                    rows.append(np.broadcast_to(R_, blk.shape).ravel()); cols.append(np.broadcast_to(C_, blk.shape).ravel())
                    vals.append(blk.ravel())
            H = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * N, 3 * N))
            H = (H + sp.eye(3 * N) * 1e-9)[3:, 3:].tocsc()  # the first keyframe fixed
            d = np.zeros(3 * N)
            d[3:] = spla.spsolve(H, -g[3:])
            P[:, 0] += d[0::3]; P[:, 1] += d[1::3]; P[:, 2] = wrap(P[:, 2] + d[2::3])
            info = {"iters": it + 1, "cost": cost, "step": float(np.abs(d).max())}
            if info["step"] < tol:
                break
        self.P = P
        return info

    # ---- per scan ------------------------------------------------------------------------------------------------
    def scan_poses(self) -> tuple[np.ndarray, np.ndarray]:
        """Every scan that has a keyframe: its index and its pose through the keyframe's current pose."""
        scans = self.S[:, 0].astype(int)
        out = np.empty((len(self.S), 3))
        for j, (sc, k, rx, ry, rt) in enumerate(self.S):
            out[j] = comp(self.P[int(k)], (rx, ry, rt))
        return scans, out


# ---- 2-D point-to-line ICP -------------------------------------------------------------------------------------------
def icp2d(A: np.ndarray, B: np.ndarray, T0, iters: int = 60, gate: float = 3.0, k: int = 8):
    """B's points (in B's frame) into A's frame: point-to-line ICP from T0 = (x, y, th). Returns T, the 3x3
    information (H / sigma^2 of the final residuals), the inlier fraction, the rms, and the corridor test (the ratio of
    the line normals' weakest to strongest direction, and the weak axis)."""
    tree = cKDTree(A)
    _, nb = tree.query(A, k=min(k, len(A)))
    Q = A[nb] - A[nb].mean(1, keepdims=True)
    C = np.einsum("nki,nkj->nij", Q, Q)
    w_, v_ = np.linalg.eigh(C)
    nrm, lin = v_[:, :, 0], w_[:, 0] < 0.15 * np.maximum(w_[:, 1], 1e-12)
    T = np.array(T0, float)
    g = gate
    for it in range(iters):
        c, s = math.cos(T[2]), math.sin(T[2])
        X = B @ np.array([[c, s], [-s, c]]) + T[:2]
        d, j = tree.query(X, distance_upper_bound=g)
        m = np.isfinite(d)
        m[m] &= lin[j[m]]
        if m.sum() < 20:
            return None
        n = nrm[j[m]]
        r = np.einsum("ij,ij->i", X[m] - A[j[m]], n)
        dX = np.c_[-(X[m, 1] - T[1]), X[m, 0] - T[0]]
        J = np.c_[n, np.einsum("ij,ij->i", dX, n)]
        sig = max(1.4826 * np.median(np.abs(r)), 0.01)
        wts = 1.0 / (1.0 + (r / (2 * sig)) ** 2)  # Cauchy-like weights
        H = J.T @ (J * wts[:, None])
        dx = np.linalg.solve(H + 1e-9 * np.eye(3), -J.T @ (wts * r))
        T = T + dx
        T[2] = wrap(T[2])
        g = max(0.1, min(g, 5 * sig))
        if np.abs(dx).max() < 1e-6:
            break
    N = n.T @ n
    ev, evec = np.linalg.eigh(N)
    ratio = float(ev[0] / max(ev[1], 1e-12))
    axis = float(math.atan2(evec[1, 0], evec[0, 0]))  # the weak direction: along the corridor
    return {"T": T, "W": H / (sig * sig), "inliers": float(m.mean()), "rms": float(np.sqrt(np.mean(r ** 2))),
            "corridor": ratio, "axis": axis, "n": int(m.sum())}
