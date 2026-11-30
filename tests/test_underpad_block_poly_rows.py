"""_Occ.block_poly scans lattice rows (crossings once per row, bisect parity);
the blocked cells must be bit-identical to the per-cell form it replaced
(kept below as the reference): rects, rotated rects, concave custom pads,
lattice-aligned vertices, multi-polygon pads, edge-clipped and per-layer."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

from bga_fanout.underpad import _Occ  # noqa: E402


def _reference_block_poly(self, polys, r, li=None):
    """The pre-row-scan _Occ.block_poly, verbatim."""
    from check_drc import _point_in_poly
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

    def _within(x, y):
        for poly, e in edges:
            if _point_in_poly(x, y, poly):
                return True
            for (bx0, bx1e, by0, by1e, x1, y1, x2, y2) in e:
                if x < bx0 or x > bx1e or y < by0 or y > by1e:
                    continue
                if point_to_segment_distance(x, y, x1, y1, x2, y2) <= thr:
                    return True
        return False
    for a in range(max(0, ia), min(self.nx, ib + 1)):
        for b in range(max(0, ja), min(self.ny, jb + 1)):
            x, y = self.xy(a, b)
            if _within(x, y):
                if li is None:
                    for k in range(self.nl):
                        self.grid[k][a * self.ny + b] = 1
                else:
                    self.grid[li][a * self.ny + b] = 1


def _occ():
    return _Occ((10.0, 20.0, 13.0, 22.5), 0.025, ['F.Cu', 'In1.Cu', 'B.Cu'])


def _rect(cx, cy, hx, hy, rot):
    c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
    return [(cx + lx * c - ly * s, cy + lx * s + ly * c)
            for lx, ly in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def _comb(cx, cy, w, h, teeth):
    # concave meander/comb outline: several crossings per row
    pts = [(cx, cy)]
    tw = w / (2 * teeth)
    for t in range(teeth):
        x = cx + 2 * t * tw
        pts += [(x, cy + h), (x + tw, cy + h), (x + tw, cy + 0.2 * h),
                (x + 2 * tw, cy + 0.2 * h)]
    pts += [(cx + w, cy)]
    return pts


def _check(polys, r, li):
    a, b = _occ(), _occ()
    a.block_poly(polys, r, li)
    _reference_block_poly(b, polys, r, li)
    assert a.grid == b.grid


def test_random_rects_match_reference():
    rng = random.Random(7)
    for _ in range(300):
        cx = rng.uniform(9.8, 13.2)
        cy = rng.uniform(19.8, 22.7)
        poly = _rect(cx, cy, rng.uniform(0.01, 0.6), rng.uniform(0.01, 0.6),
                     rng.choice((0.0, 0.0, 45.0, 90.0, rng.uniform(0, 360))))
        _check([poly], rng.uniform(0.0, 0.3), rng.choice((None, 0, 2)))


def test_lattice_aligned_vertices_match_reference():
    # vertices and edges exactly on lattice rows/columns: the straddle test
    # and the x < x_int comparison decide on ties
    occ = _occ()
    for i in range(3, occ.nx - 30, 11):
        for j in range(3, occ.ny - 30, 13):
            x, y = occ.xy(i, j)
            for k in (1, 4, 9):
                poly = [(x, y), (x + k * occ.res, y), (x + k * occ.res, y + 2 * k * occ.res),
                        (x, y + 2 * k * occ.res)]
                _check([poly], k * occ.res, None)
                tri = [(x, y), (x + k * occ.res, y + k * occ.res), (x, y + 3 * k * occ.res)]
                _check([tri], 0.5 * k * occ.res, 1)


def test_concave_and_multi_polygon_pads_match_reference():
    rng = random.Random(11)
    for _ in range(60):
        cx = rng.uniform(9.9, 12.5)
        cy = rng.uniform(19.9, 22.0)
        polys = [_comb(cx, cy, rng.uniform(0.3, 1.2), rng.uniform(0.2, 0.8),
                       rng.randint(1, 5))]
        if rng.random() < 0.5:
            polys.append(_rect(cx + 0.4, cy - 0.3, 0.15, 0.1, rng.uniform(0, 90)))
        _check(polys, rng.uniform(0.0, 0.25), rng.choice((None, 1)))


def test_off_window_pad_blocks_nothing_like_reference():
    _check([_rect(5.0, 5.0, 0.3, 0.3, 0.0)], 0.1, None)
    _check([], 0.1, None)
