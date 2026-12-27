"""Board edge and via discs stamped as column runs leave the map the cells one
by one leave: the edge band worked cell by cell here, on the first ask and from
the memo, with exempt pads and on a target that takes only cells; the discs
against _add_via_obstacle, on and off the grid."""
import os
import sys
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
import obstacle_map as om  # noqa: E402
from routing_config import GridCoord  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


class CellsOnly:
    """A target with no span methods."""

    def __init__(self, real):
        self.add_static_blocked_cells_batch = real.add_static_blocked_cells_batch
        self.add_static_blocked_vias_batch = real.add_static_blocked_vias_batch


def edge_by_cells(real, rings, coord, box, groups, via_reach, margin, exempt):
    x1, x2, y1, y2 = box
    gx, gy = np.meshgrid(np.arange(x1 - margin, x2 + margin + 1),
                         np.arange(y1 - margin, y2 + margin + 1))
    gx, gy = gx.ravel(), gy.ravel()
    px, py = gx * coord.grid_step, gy * coord.grid_step
    inside = np.zeros(len(px), dtype=bool)
    dist = np.full(len(px), np.inf)
    for r in rings:
        crossed = np.zeros(len(px), dtype=bool)
        for (ax, ay), (bx, by) in zip(r, r[1:] + r[:1]):
            if ay != by:
                crossed ^= ((ay > py) != (by > py)) & (px < (bx - ax) * (py - ay) / (by - ay) + ax)
            t = np.clip(((px - ax) * (bx - ax) + (py - ay) * (by - ay))
                        / ((bx - ax) ** 2 + (by - ay) ** 2), 0, 1)
            dist = np.minimum(dist, np.hypot(px - ax - t * (bx - ax), py - ay - t * (by - ay)))
        inside |= crossed
    for reach, layers in groups:
        for layer in layers:
            for i in np.flatnonzero(~inside | (dist < reach)).tolist():
                key = (int(gx[i]) << 32) + (int(gy[i]) & 0xFFFFFFFF)
                if inside[i] and key in exempt.get(layer, ()):
                    continue
                real.add_static_blocked_cell(int(gx[i]), int(gy[i]), layer)
    for i in np.flatnonzero(~inside | (dist < via_reach)).tolist():
        real.add_static_blocked_via(int(gx[i]), int(gy[i]))


def test_edge():
    coord = GridCoord(0.1)
    rng = np.random.default_rng(3)
    hits = 0
    for case in range(24):
        # odd vertices keep distances off the reaches
        a = 2 * np.pi * np.sort(rng.random(int(rng.integers(3, 9))))
        rad = rng.uniform(0.6, 2.4, len(a))
        rings = [[(float(x), float(y)) for x, y in
                  zip(rad * np.cos(a) + 0.0137, rad * np.sin(a) - 0.0071)]]
        if case % 3 == 0:
            rings.append([(3.013, -1.007), (4.411, -1.003), (4.017, 1.309)])
        box = (-20, 45, -22, 21)
        groups = [(0.2531, [0, 2]), (0.4177, [1])]
        exempt = {0: {(int(x) << 32) + (int(y) & 0xFFFFFFFF)
                      for x in range(-9, 0) for y in range(-25, 25)}} if case % 2 else {}
        margin = 10
        args = (rings, coord, len(LAYERS), 0.4177, 0.3313, 5, 4, *(box[0], box[2], box[1], box[3]))
        want = om.GridObstacleMap(len(LAYERS))
        edge_by_cells(want, rings, coord, box, groups, 0.3313, margin, exempt)
        got = []
        for wrap in (lambda m: m, lambda m: m, CellsOnly):
            m = om.GridObstacleMap(len(LAYERS))
            size = len(om._EDGE_RUNS_CACHE)
            stamp_edge(wrap(m), args, groups, exempt)
            hits += len(om._EDGE_RUNS_CACHE) == size
            got.append(m.content_digest())
        assert got == [want.content_digest()] * 3, case
    assert hits == 48, hits


def stamp_edge(target, args, groups, exempt):
    rings, coord, n, track, via, te, ve, x1, y1, x2, y2 = args
    import inspect
    names = inspect.signature(om._add_polygon_edge_obstacles).parameters
    given = dict(obstacles=target, polygons=rings, coord=coord, num_layers=n,
                 track_edge_clearance=track, via_edge_clearance=via, track_expand=te,
                 via_expand=ve, gmin_x=x1, gmin_y=y1, gmax_x=x2, gmax_y=y2,
                 track_groups=groups, layer_exempt=exempt)
    om._add_polygon_edge_obstacles(**{k: v for k, v in given.items() if k in names})


def test_budget():
    keep = om._EDGE_RUNS_BUDGET
    try:
        om._EDGE_RUNS_BUDGET = 20_000
        for i in range(20):
            om._polygon_edge_runs([[(0, 0), (5 + i, 0), (3, 7)]], 0.1, -5, 80, -5, 80, (0.3,), 0.4)
            assert om._EDGE_RUNS_BYTES <= 20_000
        om._EDGE_RUNS_BUDGET = 0
        om._polygon_edge_runs([[(0, 0), (5, 0), (3, 7)]], 0.1, -5, 60, -5, 60, (0.3,), 0.4)
    finally:
        om._EDGE_RUNS_BUDGET = keep


def test_vias():
    coord = GridCoord(0.05)
    rng = np.random.default_rng(4)
    for case in range(60):
        one, many = om.GridObstacleMap(3), om.GridObstacleMap(3)
        discs = om._ViaDiscs()
        for _ in range(int(rng.integers(0, 12))):
            x, y = (rng.integers(-40, 40, 2) * 0.05 if rng.random() < 0.5
                    else rng.uniform(-2, 2, 2))
            via = SimpleNamespace(x=float(x), y=float(y), size=0.5, drill=0.3, net_id=1,
                                  layers=[['F.Cu', 'B.Cu'], ['F.Cu', 'In1.Cu']][int(rng.integers(2))])
            track = [float(v) for v in rng.uniform(1, 9, 3)]
            if rng.random() < 0.3:
                track = track[0]
            reach = float(rng.uniform(1, 12))
            om._add_via_obstacle(one, via, coord, 3, track, reach, diagonal_margin=0.25,
                                 routing_layers=LAYERS)
            discs.add(via, coord, 3, track, reach, 0.25, LAYERS)
        discs.stamp_discs(many)
        assert one.content_digest() == many.content_digest(), case


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
