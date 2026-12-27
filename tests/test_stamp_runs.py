"""The batch stamps of the obstacle map take a column's cells a run at a time;
they must leave the map the cell-by-cell calls leave: the same counts, the
same blocked cells, the same digest, whatever the order of the rows."""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
from grid_router import GridObstacleMap  # noqa: E402

LAYERS = 3


def expand(spans):
    return [(int(r[0]), y, *map(int, r[3:])) for r in spans for y in range(r[1], r[2] + 1)]


def cells_of(rng, n, span, layers):
    """Rows as the stamps emit them (columns of consecutive cells), some of
    them shuffled, some twice, some on layers the map does not have."""
    x, lo = rng.integers(-span, span, n), rng.integers(-span, span, n)
    rows = np.column_stack([x, lo, lo + rng.integers(-1, 90, n)])
    if layers:
        rows = np.column_stack([rows, rng.integers(-1, LAYERS + 1, n)])
    return rows.astype(np.int32)


def test_batches_match_cells():
    rng = np.random.default_rng(3)
    for span in (60, 700):
        a, b = GridObstacleMap(LAYERS), GridObstacleMap(LAYERS)
        a.add_blocked_via_small(0, 0), b.add_blocked_via_small(0, 0)
        held_c, held_v = [], []
        for step in range(120):
            sp, vsp = cells_of(rng, 40, span, True), cells_of(rng, 40, span, False)
            c, v = expand(sp), expand(vsp)
            if step % 3 == 2:                               # any order of rows
                rng.shuffle(c), rng.shuffle(v)
            ca = np.array(c, np.int32).reshape(-1, 3)
            va = np.array(v, np.int32).reshape(-1, 2)
            if step % 4 == 3:                               # rows not contiguous in memory
                ca, va = np.asfortranarray(ca), np.repeat(va, 2, axis=0)[::2]
            for x, y, l in c:
                if 0 <= l < LAYERS:
                    a.add_blocked_cell(x, y, l)
            for x, y in v:
                a.add_blocked_via(x, y), a.add_blocked_via_small(x, y)
            if step % 2:
                b.add_blocked_cells_batch(ca), b.add_blocked_vias_batch(va)
            else:
                b.add_blocked_cell_spans_batch(sp), b.add_blocked_via_spans_batch(vsp)
            b.add_blocked_vias_small_batch(va)
            held_c.append((c, ca, sp)), held_v.append((v, va, vsp))
            if step % 5 == 4:
                k = int(rng.integers(len(held_c)))
                (c, ca, sp), (v, va, vsp) = held_c.pop(k), held_v.pop(k)
                # (one cell at a time in rows of one: no run to take)
                for r in ca:
                    a.remove_blocked_cells_batch(np.array([r], np.int32))
                for r in va:
                    a.remove_blocked_vias_batch(np.array([r], np.int32))
                    a.remove_blocked_via_small(int(r[0]), int(r[1]))
                if step % 2:
                    b.remove_blocked_cell_spans_batch(sp), b.remove_blocked_via_spans_batch(vsp)
                else:
                    b.remove_blocked_cells_batch(ca), b.remove_blocked_vias_batch(va)
                b.remove_blocked_vias_small_batch(va)
            if step % 20 == 19:
                assert a.get_stats() == b.get_stats()
                assert a.content_digest() == b.content_digest()
        xs, ys = rng.integers(-span, span, 5000), rng.integers(-span, span + 90, 5000)
        for x, y in zip(xs.tolist(), ys.tolist()):
            assert a.is_via_blocked(x, y) == b.is_via_blocked(x, y)
            assert all(a.is_blocked(x, y, l) == b.is_blocked(x, y, l) for l in range(LAYERS))


def test_static_batches_match_cells():
    rng = np.random.default_rng(4)
    a, b, d = (GridObstacleMap(LAYERS) for _ in range(3))
    for _ in range(40):
        sp, vsp = cells_of(rng, 40, 500, True), cells_of(rng, 40, 500, False)
        c, v = expand(sp), expand(vsp)
        for x, y, l in c:
            if 0 <= l < LAYERS:
                a.add_static_blocked_cell(x, y, l)
        for x, y in v:
            a.add_static_blocked_via(x, y)
        b.add_static_blocked_cells_batch(np.array(c, np.int32).reshape(-1, 3))
        b.add_static_blocked_vias_batch(np.array(v, np.int32).reshape(-1, 2))
        d.add_static_blocked_cell_spans_batch(sp)
        d.add_static_blocked_via_spans_batch(vsp)
    assert a.get_static_stats() == b.get_static_stats() == d.get_static_stats()
    assert a.content_digest() == b.content_digest() == d.content_digest()


def test_cells_past_the_window_cap():
    a, b = GridObstacleMap(1), GridObstacleMap(1)
    for x, lo in ((0, 0), (200000, 200000), (200000, -90)):
        sp = np.array([[x, lo, lo + 99, 0]], np.int32)
        for y in range(lo, lo + 100):
            a.add_blocked_cell(x, y, 0)
        b.add_blocked_cell_spans_batch(sp)
        for y in range(lo - 1, lo + 101):
            assert a.is_blocked(x, y, 0) == b.is_blocked(x, y, 0) == (lo <= y < lo + 100)
    b.remove_blocked_cell_spans_batch(np.array([[200000, 200000, 200099, 0]], np.int32))
    assert not any(b.is_blocked(200000, y, 0) for y in range(200000, 200100))


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print('PASS', name)
