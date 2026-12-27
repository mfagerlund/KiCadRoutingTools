#!/usr/bin/env python3
"""The shove stage's raster search in the crate (shove_search) finds the path scipy's dijkstra finds on the graph the
stage used to build, node for node: on random rasters with many ties, with steps the exact check refused, and with a
target that is walled off."""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import rust_alloc  # noqa: E402,F401  (before grid_router loads, #419)
import grid_router  # noqa: E402
import numpy as np  # noqa: E402
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


def ref(T, V, A, Bm, land, step, banned):
    nl, ny, nx = T.shape
    n = ny * nx
    idx = np.arange(n, dtype=np.int32).reshape(ny, nx)
    rows, cols, vals = [], [], []

    def link(u, v, w):
        ok = np.isfinite(w)
        rows.append(u[ok].astype(np.int32)); cols.append(v[ok].astype(np.int32))
        vals.append(w[ok].astype(np.float32))
    r2 = math.sqrt(2.0)
    for l in range(nl):
        t = T[l]
        o = l * n
        link(idx[:, :-1] + o, idx[:, 1:] + o, (t[:, :-1] + t[:, 1:]) * (step / 2))
        link(idx[:-1] + o, idx[1:] + o, (t[:-1] + t[1:]) * (step / 2))
        link(idx[:-1, :-1] + o, idx[1:, 1:] + o, (t[:-1, :-1] + t[1:, 1:]) * (step * r2 / 2) + 1e-5)
        link(idx[:-1, 1:] + o, idx[1:, :-1] + o, (t[:-1, 1:] + t[1:, :-1]) * (step * r2 / 2) + 1e-5)
        link(idx + o, idx + nl * n, np.where(np.isfinite(t), V / 2, np.inf))
    S, D = (nl + 1) * n, (nl + 1) * n + 1
    for m, node in ((A, S), (Bm, D)):
        f = np.nonzero(m.ravel())[0]
        rows.append(np.full(len(f), node, np.int32)); cols.append(f.astype(np.int32))
        vals.append(np.full(len(f), 1e-4, np.float32))
    f = np.nonzero(land.ravel())[0]
    rows.append(np.full(len(f), D, np.int32)); cols.append((f + nl * n).astype(np.int32))
    vals.append(V.ravel()[f] / 2 + 1e-4)
    rows, cols, vals = map(np.concatenate, (rows, cols, vals))
    if banned:
        lo, hi = np.minimum(rows, cols), np.maximum(rows, cols)
        keep = ~np.isin(lo.astype(np.int64) * (D + 1) + hi, [u * (D + 1) + v for u, v in banned])
        rows, cols, vals = rows[keep], cols[keep], vals[keep]
    G = csr_matrix((vals, (rows, cols)), shape=(D + 1, D + 1))
    dist, pred = dijkstra(G, directed=False, indices=S, return_predecessors=True)
    if not np.isfinite(dist[D]):
        return None
    nodes, k = [], int(pred[D])
    while k != S and k >= 0:
        nodes.append(k)
        k = int(pred[k])
    return nodes[::-1]


same = none = 0
for i in range(400):
    rng = np.random.default_rng(i)
    nl = int(rng.integers(1, 7)); ny, nx = (int(v) for v in rng.integers(2, 90, 2))
    step = float(rng.choice([0.025, 0.05, 0.1]))
    T = np.ones((nl, ny, nx), np.float32)
    V = np.full((ny, nx), 1.5, np.float32)
    # as the stage's costs: strips, discs and walls, mostly flat (many ties)
    for _ in range(int(rng.integers(0, 40))):
        l, y, x = int(rng.integers(nl)), int(rng.integers(ny)), int(rng.integers(nx))
        h, w = (int(v) for v in rng.integers(1, 40, 2))
        what = int(rng.integers(4))
        if what == 0: T[l, y:y + h, x:x + w] = np.inf
        elif what == 1: T[l, y:y + h, x:x + w] += np.float32(rng.random() * 25)
        elif what == 2: V[y:y + h, x:x + w] += 2
        else: V[y:y + h, x:x + w] = np.inf
    if i % 3 == 0:
        T += rng.random(T.shape).astype(np.float32)
    A = np.zeros(T.shape, bool); B = np.zeros(T.shape, bool)
    land = np.zeros(V.shape, bool)
    for M in (A, B):
        for _ in range(int(rng.integers(1, 4))):
            l, y, x = int(rng.integers(nl)), int(rng.integers(ny)), int(rng.integers(nx))
            M[l, y:y + 4, x:x + 4] = True
        M &= np.isfinite(T)
    B &= ~A
    if i % 4 == 0:
        land[:int(rng.integers(1, ny + 1)), :3] = True; land &= np.isfinite(V)
    if i % 10 == 5:           # walled off: a full column on every layer
        x = nx // 2
        T[:, :, x] = np.inf
        V[:, x] = np.inf
        A[:, :, x:] = False
        B[:, :, :x + 1] = False
        land[:] = False
    if not A.any() or not (B.any() or land.any()): continue
    banned = []
    for turn in range(4):
        want = ref(T, V, A, B, land, step, banned)
        got = grid_router.shove_search(T, V, A, B, land, step, banned)
        assert want == got, (i, turn, want, got)
        if want is None: none += 1; break
        same += 1
        if len(want) < 2: break
        for j in rng.integers(0, len(want) - 1, 3):
            u, v = want[j], want[j + 1]
            banned.append((min(u, v), max(u, v)))
assert same > 200 and none > 5, (same, none)
print(f'PASS: {same} paths the same, {none} with no way')
