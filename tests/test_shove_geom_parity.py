#!/usr/bin/env python3
"""The shove stage's geometry in the crate gives, bit for bit, what the plain Python and numpy it replaced give:
distances (shove_pt_seg, shove_seg_seg, ShovePolys), cost rasters (shove_stamp) and connected groups (shove_groups)."""
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import rust_alloc  # noqa: E402,F401  (before grid_router loads, #419)
import grid_router as g  # noqa: E402
import numpy as np  # noqa: E402

EPS = 1e-4


def pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    d2 = dx * dx + dy * dy
    t = 0.0 if d2 == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / d2))
    return math.hypot(px - x1 - t * dx, py - y1 - t * dy)


def seg_seg(a, b):
    ax, ay, bx, by = a
    cx, cy, dx, dy = b

    def side(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)
    d1, d2 = side(cx, cy, dx, dy, ax, ay), side(cx, cy, dx, dy, bx, by)
    d3, d4 = side(ax, ay, bx, by, cx, cy), side(ax, ay, bx, by, dx, dy)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 * d2 != 0 and d3 * d4 != 0:
        return 0.0
    return min(pt_seg(ax, ay, *b), pt_seg(bx, by, *b), pt_seg(cx, cy, *a), pt_seg(dx, dy, *a))


def inside(x, y, poly):
    c, j = False, len(poly) - 1
    for i in range(len(poly)):
        (xi, yi), (xj, yj) = poly[i], poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def seg_polys(s, polys):
    best = math.inf
    for p in polys:
        if inside(s[0], s[1], p) or inside(s[2], s[3], p):
            return 0.0
        for i in range(len(p)):
            best = min(best, seg_seg(s, (*p[i], *p[(i + 1) % len(p)])))
    return best


def np_dist(X, Y, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    d2 = dx * dx + dy * dy
    if d2 == 0:
        return np.hypot(X - x1, Y - y1)
    t = np.clip(((X - x1) * dx + (Y - y1) * dy) / d2, 0.0, 1.0)
    return np.hypot(X - x1 - t * dx, Y - y1 - t * dy)


def raster(X, Y, polys):
    d = np.full(np.broadcast_shapes(X.shape, Y.shape), np.inf)
    for p in polys:
        for i in range(len(p)):
            d = np.minimum(d, np_dist(X, Y, *p[i], *p[(i + 1) % len(p)]))
        for j in range(d.shape[0]):
            for i in range(d.shape[1]):
                if inside(X[0, i], Y[j, 0], p):
                    d[j, i] = 0.0
    return d


def outline(r, x, y, a):
    """A star, a box or a rounded shape; whole tenths, so that cells lie on its edges."""
    n = r.choice([4, 5, 12])
    if n == 4:
        return [(x - a, y - a), (x + a, y - a), (x + a, y + a), (x - a, y + a)]
    return [(x + a * (1 - .5 * (i % 2) * (n == 5)) * math.cos(6.283 * i / n),
             y + a * math.sin(6.283 * i / n)) for i in range(n)]


def test_distances(r):
    q = lambda: r.choice([r.uniform(0, 5), r.randrange(50) / 10])       # noqa: E731
    for _ in range(20000):
        a, b = tuple(q() for _ in range(4)), tuple(q() for _ in range(4))
        if r.random() < .2:
            b = a[2:] + b[2:]
        if r.random() < .1:
            a = a[:2] * 2
        assert g.shove_seg_seg(a, b) == seg_seg(a, b), (a, b)
        assert g.shove_pt_seg(*a[:2], *b) == pt_seg(*a[:2], *b), (a, b)
    for _ in range(2000):
        ps = [outline(r, q(), q(), r.randrange(1, 20) / 10) for _ in range(r.randrange(1, 4))]
        s = tuple(q() for _ in range(4))
        c = g.ShovePolys(ps)
        assert c.seg(s) == seg_polys(s, ps), (s, ps)
        pts = [(q(), q()) for _ in range(3)]
        assert c.holds(pts) == any(inside(*p, o) for p in pts for o in ps), (pts, ps)


def test_stamp(r):
    hit = [0, 0, 0]
    for _ in range(120):
        nl, ny, nx, step = r.randrange(1, 4), r.randrange(5, 50), r.randrange(5, 50), r.choice([.05, .1])
        x0, y0 = r.uniform(0, 1), r.uniform(0, 1)
        T, V = np.ones((nl, ny, nx), np.float32), np.full((ny, nx), 1.5, np.float32)
        t, v = T.copy(), V.copy()
        X, Y = (x0 + step * np.arange(nx))[None, :], (y0 + step * np.arange(ny))[:, None]
        items, ops, cu = [], [], []
        for i in range(r.randrange(1, 12)):
            x, y = x0 + r.uniform(-1, nx * step), y0 + r.uniform(-1, ny * step)
            if r.random() < .4:
                ps = [outline(r, x, y, r.uniform(.1, 1))]
                xs, ys = [p[0] for p in ps[0]], [p[1] for p in ps[0]]
                s, d = (min(xs), min(ys), max(xs), max(ys)), raster(X, Y, ps)
                cu.append(g.ShovePolys(ps))
            else:
                s = (x, y, x + r.uniform(-2, 2), y + r.uniform(-2, 2)) if r.random() < .7 else (x, y, x, y)
                d = np_dist(X, Y, *s)
                cu.append(None)
            reach, less, slack = r.uniform(.05, 1), r.choice([0, .1]), r.choice([0, .01])
            items.append((*s, reach, less, slack))
            # the cells the stage looks at: those in the box grown by reach
            i0 = max(0, math.ceil((min(s[0], s[2]) - reach - x0) / step - 1e-9))
            i1 = min(nx, math.floor((max(s[0], s[2]) + reach - x0) / step + 1e-9) + 1)
            j0 = max(0, math.ceil((min(s[1], s[3]) - reach - y0) / step - 1e-9))
            j1 = min(ny, math.floor((max(s[1], s[3]) + reach - y0) / step + 1e-9) + 1)
            d = d - less - slack
            for _k in range(r.randrange(1, 4)):
                l, under, kind, much = r.randrange(nl + 1), r.uniform(.02, 1), r.randrange(3), r.choice([2.0, 6.0, 25.0])
                ops.append((i, l, under, kind, much))
                if i0 >= i1 or j0 >= j1:
                    continue
                sub = (v if l == nl else t[l])[j0:j1, i0:i1]
                e = d[j0:j1, i0:i1]
                on = e < under
                hit[kind] += int(on.sum())
                if kind == 0:
                    sub[on] = np.inf
                elif kind == 1:
                    sub[on] += much
                else:
                    sub[on] += (much * (under - e[on]) / under).astype(np.float32)
        g.shove_stamp(T, V, x0, y0, step, np.array(items, float), np.array(ops, float),
                      cu if any(c is not None for c in cu) else None)
        assert np.array_equal(T, t) and np.array_equal(V, v), (int((T != t).sum()), int((V != v).sum()))
    assert min(hit) > 1000, hit


def test_groups(r):
    sizes = set()
    for _ in range(150):
        n = r.choice([3, 20, 60])
        p = lambda: r.uniform(0, 6)       # noqa: E731
        segs = [(x, y, x + r.uniform(-1, 1), y + r.uniform(-1, 1), .2, r.randrange(3))
                for x, y in ((p(), p()) for _ in range(n))]
        vias = [(p(), p(), .5) for _ in range(n // 6)]
        pads = []
        for _k in range(n // 6):
            ps, rad = [outline(r, p(), p(), .3)], r.choice([0.0, .1])
            xs, ys = [q[0] for q in ps[0]], [q[1] for q in ps[0]]
            pads.append((ps, rad, r.randrange(1, 8), (min(xs) - rad, min(ys) - rad, max(xs) + rad, max(ys) + rad)))
        items = [('s', o) for o in segs] + [('v', o) for o in vias] + [('p', o) for o in pads]

        def touch(a, b):
            (ka, a), (kb, b) = sorted((a, b), key=lambda o: 'svp'.index(o[0]))
            if ka == 'p':
                return bool(a[2] & b[2]) and min(
                    seg_polys((*q[i], *q[(i + 1) % len(q)]), b[0])
                    for q in a[0] for i in range(len(q))) - a[1] - b[1] < EPS
            s, w = (a[:4], a[4]) if ka == 's' else ((a[0], a[1]) * 2, a[2])
            if kb == 'p':
                return (ka == 'v' or bool(b[2] >> a[5] & 1)) and seg_polys(s, b[0]) - b[1] < w / 2 - EPS
            if kb == 'v':
                d = math.hypot(a[0] - b[0], a[1] - b[1]) if ka == 'v' else pt_seg(b[0], b[1], *s)
                return d < (w + b[2]) / 2 - EPS
            return a[5] == b[5] and seg_seg(s, b[:4]) < (w + b[4]) / 2 - EPS
        want, k = [-1] * len(items), 0
        for i in range(len(items)):
            if want[i] >= 0:
                continue
            want[i], todo = k, [i]
            while todo:
                j = todo.pop()
                for m in range(len(items)):
                    if want[m] < 0 and touch(items[j], items[m]):
                        want[m] = k
                        todo.append(m)
            k += 1
        got = g.shove_groups(segs, vias, [(g.ShovePolys(a), b, c, d) for a, b, c, d in pads], EPS)
        assert list(got) == want, (list(got), want)
        sizes.add(k)
    assert len(sizes) > 10, sizes


if __name__ == '__main__':
    for f in (test_distances, test_stamp, test_groups):
        f(random.Random(7))
        print('PASS', f.__name__)
