#!/usr/bin/env python3
"""`_Occ.block_poly` blocks exactly the cells it blocked before, while running
the per-cell distance test only in a thin band around each edge's keep-out.

The polygon keep-out (every lattice point within r of a polygon) used to call
point_to_segment_distance for every cell in each edge's thr-inflated bbox on
every row. A capsule's slice of a row is one interval, so `_seg_row_slice`
now gives it analytically at thr -/+ _SLICE_EPS: cells inside the inner slice
are accepted, cells outside the outer one rejected, and only the band between
them runs the exact test. Hit runs are written as strided slices.

Invariants gated here:
  1. Randomised polygons (rotated rects, triangles, octagons, vertices on
     lattice nodes, zero-length and sub-1e-10 edges, two-polygon pads, all
     layers / one layer, radii on and off whole cells, polygons clipped by
     the grid edge): every grid byte equals the reference implementation.
  2. The per-cell exact test runs on a small fraction of the cells the
     reference tested.

Run:
    python3 tests/test_bga_fanout_block_poly_slices.py
"""

import math
import os
import random
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, ROOT_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_router'))
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_tools'))

import geometry_utils
from bga_fanout import underpad
from bga_fanout.underpad import _Occ


def reference_block_poly(self, polys, r, li=None):
    """The implementation before the analytic row slices, verbatim."""
    from bisect import bisect_left, bisect_right
    from geometry_utils import point_to_segment_distance
    pts = [pt for poly in polys for pt in poly]
    if not pts:
        return
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ia, ja = self.cell(min(xs) - r, min(ys) - r)
    ib, jb = self.cell(max(xs) + r, max(ys) + r)
    thr = r + 1e-9
    edges = []
    for poly in polys:
        n = len(poly)
        e = []
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            e.append((min(x1, x2) - thr, max(x1, x2) + thr,
                      min(y1, y2) - thr, max(y1, y2) + thr,
                      x1, y1, x2, y2))
        edges.append((poly, e))
    a_lo = max(0, ia)
    a_hi = min(self.nx, ib + 1)
    if a_lo >= a_hi:
        return
    x0, y0, res, ny = self.x0, self.y0, self.res, self.ny
    xv = [x0 + a * res for a in range(a_lo, a_hi)]
    na = len(xv)
    grids = self.grid if li is None else [self.grid[li]]
    for b in range(max(0, ja), min(ny, jb + 1)):
        y = y0 + b * res
        hit = bytearray(na)
        for poly, e in edges:
            n = len(poly)
            cross = []
            j = n - 1
            for i in range(n):
                xi, yi = poly[i]
                xj, yj = poly[j]
                if (yi > y) != (yj > y):
                    cross.append((xj - xi) * (y - yi) / (yj - yi) + xi)
                j = i
            cross.sort()
            k = len(cross)
            for t in range(1, k + 1, 2):
                lo = bisect_left(xv, cross[k - t - 1]) if k - t - 1 >= 0 else 0
                hi = bisect_left(xv, cross[k - t])
                if hi > lo:
                    hit[lo:hi] = b'\x01' * (hi - lo)
            for (bx0, bx1e, by0, by1e, x1, y1, x2, y2) in e:
                if y < by0 or y > by1e:
                    continue
                for i in range(bisect_left(xv, bx0), bisect_right(xv, bx1e)):
                    if not hit[i] and \
                            point_to_segment_distance(xv[i], y, x1, y1, x2, y2) <= thr:
                        hit[i] = 1
        i = hit.find(1)
        while i >= 0:
            idx = (a_lo + i) * ny + b
            for g in grids:
                g[idx] = 1
            i = hit.find(1, i + 1)


def cases(seed=2026, count=300):
    rnd = random.Random(seed)
    out = []
    for k in range(count):
        cx, cy = 100.0 + rnd.random() * 3, 80.0 + rnd.random() * 3
        if k % 5 == 0:   # centre on a lattice node
            cx, cy = 100.0 + 0.025 * rnd.randint(0, 120), 80.0 + 0.025 * rnd.randint(0, 120)
        if k % 10 == 3:  # hanging over the grid's edge
            cx, cy = 99.05, 82.9
        if k % 3 == 1:   # a rotated rect pad, as _rect_poly gives
            w, h = rnd.uniform(0.2, 1.2), rnd.uniform(0.2, 1.2)
            a = rnd.choice([0.0, math.pi / 2, math.pi / 4, rnd.random() * math.pi])
            c, s = math.cos(a), math.sin(a)
            poly = [(cx + dx * c - dy * s, cy + dx * s + dy * c)
                    for dx, dy in ((-w / 2, -h / 2), (w / 2, -h / 2),
                                   (w / 2, h / 2), (-w / 2, h / 2))]
        else:
            n = rnd.choice([3, 5, 8])
            a0 = rnd.random() * 6.3
            rad = [rnd.uniform(0.05, 0.6) for _ in range(n)]
            poly = [(cx + rad[i] * math.cos(a0 + 2 * math.pi * i / n),
                     cy + rad[i] * math.sin(a0 + 2 * math.pi * i / n))
                    for i in range(n)]
        if k % 7 == 0:
            poly.insert(1, poly[0])                                  # zero length
        if k % 9 == 0:
            poly.insert(2, (poly[1][0] + 1e-6, poly[1][1] + 2e-6))   # under the floor
        if k % 4 == 2:
            poly = [(round(x / 0.025) * 0.025, round(y / 0.025) * 0.025) for x, y in poly]
        r = rnd.choice([0.025 * rnd.randint(2, 12), 0.0125 * rnd.randint(3, 20),
                        rnd.uniform(0.05, 0.4)])
        polys = [poly] if k % 4 else [poly, [(x + 0.7, y - 0.3) for x, y in poly]]
        out.append((polys, r, rnd.choice([None, 0, 2])))
    return out


def main():
    bounds = (99.0, 79.0, 103.0, 83.0)
    layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    calls = [0]
    real = geometry_utils.point_to_segment_distance

    def counted(*a):
        calls[0] += 1
        return real(*a)

    geometry_utils.point_to_segment_distance = counted
    try:
        mismatch = 0
        cells = 0
        ref_calls = new_calls = 0
        for polys, r, li in cases():
            a = _Occ(bounds, 0.025, layers)
            b = _Occ(bounds, 0.025, layers)
            calls[0] = 0
            reference_block_poly(a, polys, r, li)
            ref_calls += calls[0]
            calls[0] = 0
            b.block_poly(polys, r, li)
            new_calls += calls[0]
            if a.grid != b.grid:
                mismatch += 1
            cells += sum(sum(g) for g in a.grid)
    finally:
        geometry_utils.point_to_segment_distance = real
    checks = [
        (f"cells equal the reference ({cells} cells, {mismatch} mismatching calls)",
         mismatch == 0 and cells > 0),
        (f"exact tests {new_calls} vs reference {ref_calls} (< 1/4)",
         new_calls * 4 < ref_calls),
    ]
    ok = True
    for name, passed in checks:
        print(f"  [{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
