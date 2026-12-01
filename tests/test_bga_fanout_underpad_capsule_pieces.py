#!/usr/bin/env python3
"""_Occ._capsule_spans_raw walks each capsule piece over its own columns.

The two end disks and four body edges each write their slice only into the
columns they span. Pinned here:

  1. The spans equal the former every-piece-at-every-column slicing (kept
     below as the reference) exactly, on random, axis-aligned, zero-length,
     node-aligned and off-lattice capsules.
  2. The span memo keeps up to _SPAN_LATTICES lattices, least recently used
     dropped first, and at each lattice switch trims them to at most
     _SPAN_MEMO_TOTAL entries together.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import bga_fanout.underpad as up  # noqa: E402
from bga_fanout.underpad import _Occ  # noqa: E402

BOUNDS = (10.0, 20.0, 14.0, 23.5)
RES = 0.8 / 32
LAYERS = ['F.Cu', 'B.Cu']


def _reference(self, p, q, r):
    """Every piece sliced at every column (the pre-change form)."""
    inv = 1.0 / self.res
    fx0 = round((p[0] - self.x0) * inv, 9)
    fy0 = round((p[1] - self.y0) * inv, 9)
    fx1 = round((q[0] - self.x0) * inv, 9)
    fy1 = round((q[1] - self.y0) * inv, 9)
    R = r * inv
    thr = R * R
    a0 = max(0, int(min(fx0, fx1) - R) - 1)
    a1 = min(self.nx - 1, int(max(fx0, fx1) + R) + 1)
    dx = fx1 - fx0
    dy = fy1 - fy0
    seg_len2 = dx * dx + dy * dy
    rect = None
    if seg_len2 > 0.0:
        inv_len = 1.0 / (seg_len2 ** 0.5)
        nx_ = -dy * inv_len * R
        ny_ = dx * inv_len * R
        rect = ((fx0 + nx_, fy0 + ny_), (fx1 + nx_, fy1 + ny_),
                (fx1 - nx_, fy1 - ny_), (fx0 - nx_, fy0 - ny_))
    spans = []
    for a in range(a0, a1 + 1):
        lo, hi = 1e30, -1e30
        for cx, cy in ((fx0, fy0), (fx1, fy1)):
            d = thr - (a - cx) * (a - cx)
            if d >= 0.0:
                h = d ** 0.5
                lo = min(lo, cy - h)
                hi = max(hi, cy + h)
        if rect is not None:
            for i in range(4):
                xA, yA = rect[i]
                xB, yB = rect[(i + 1) & 3]
                if (xA <= a <= xB) or (xB <= a <= xA):
                    if xA != xB:
                        y = yA + (yB - yA) * ((a - xA) / (xB - xA))
                        lo = min(lo, y)
                        hi = max(hi, y)
                    else:
                        lo = min(lo, yA, yB)
                        hi = max(hi, yA, yB)
        if hi < lo:
            continue
        b0 = int(lo)
        if lo < 0 and lo != b0:
            b0 -= 1
        b1 = int(hi)
        if hi < 0 and hi != b1:
            b1 -= 1
        if b0 < lo:
            b0 += 1
        b0 = max(b0, 0)
        b1 = min(b1, self.ny - 1)
        if b0 <= b1:
            spans.append((a, b0, b1))
    return spans


def _cases(seed):
    rng = random.Random(seed)
    x0, y0, x1, y1 = BOUNDS

    def pt():
        return (round(rng.uniform(x0 - 0.4, x1 + 0.4), 4),
                round(rng.uniform(y0 - 0.4, y1 + 0.4), 4))

    def node():
        return (x0 + rng.randrange(-4, 170) * RES,
                y0 + rng.randrange(-4, 150) * RES)

    out = []
    for _ in range(300):
        r = rng.uniform(0.02, 0.35)
        p, q = pt(), pt()
        n, m = node(), node()
        out += [(p, q, r), (p, (p[0], q[1]), r), (p, (q[0], p[1]), r),
                (p, p, r), (n, m, r), (n, (n[0], m[1]), r),
                (n, (m[0], n[1]), 4 * RES), (n, n, 3 * RES)]
    out.append(((x0 - 2.0, y0), (x0 - 1.0, y1), 0.1))      # left of the grid
    out.append(((x1 + 1.0, y0), (x1 + 2.0, y1), 0.1))      # right of it
    return out


def test_capsule_spans_equal_reference():
    occ = _Occ(BOUNDS, RES, LAYERS)
    n = 0
    for seed in range(3):
        for p, q, r in _cases(seed):
            got = occ._capsule_spans_raw(p, q, r)
            assert got == _reference(occ, p, q, r), (p, q, r)
            n += len(got)
    assert n > 10000


def test_memo_keeps_recent_lattices_within_total():
    up._SPAN_MEMOS.clear()
    lat = [_Occ((10.0, 20.0, 14.0 + k * RES, 23.5), RES, LAYERS)
           for k in range(up._SPAN_LATTICES + 3)]
    for o in lat:
        o.span_memo()
    assert len(up._SPAN_MEMOS) == up._SPAN_LATTICES
    keep = up._SPAN_MEMO_TOTAL
    try:
        up._SPAN_MEMO_TOTAL = 10
        up._SPAN_MEMOS.clear()
        lm = up._lattice_memo
        lm('a').update({i: i for i in range(6)})
        lm('b').update({i: i for i in range(3)})
        lm('a')                    # a most recent, b oldest
        lm('c')                    # 0 + a 6 + b 3 fits
        assert list(up._SPAN_MEMOS) == ['b', 'a', 'c']
        lm('c').update({i: i for i in range(2)})
        lm('c')                    # c 2 + a 6 + b 3 > 10 at the next switch
        assert list(up._SPAN_MEMOS) == ['a', 'c']  # b, least recent, dropped
        lm('b')                    # new b 0 + c 2 + a 6 fits
        assert list(up._SPAN_MEMOS) == ['a', 'c', 'b']
    finally:
        up._SPAN_MEMO_TOTAL = keep
        up._SPAN_MEMOS.clear()

if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
