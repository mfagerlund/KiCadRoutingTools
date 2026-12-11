"""SegmentIndex.add_strokes builds the grid add() builds, track by track.

Same cells, created in the same order (the crossing pass walks
grid.values()), each holding the same items in the same order, and one item
tuple per track shared by its cells. Checked below and above the numpy
threshold, with None strokes, negative and -0.0 coordinates, several layers,
and on a grid that already holds tracks.
"""
import os
import random
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))
from check_connected import SegmentIndex  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def _coord(r):
    return r.choice([r.uniform(-3, 3), round(r.uniform(-3, 3), 1), 0.0, -0.0,
                     r.choice([-2.5, 2.5, 1.0, -1.0])])


def _strokes(r, n, none_share=0.1):
    out = []
    for _ in range(n):
        if r.random() < none_share:
            out.append(None)
            continue
        x, y = _coord(r), _coord(r)
        if r.random() < 0.7:
            ex, ey = x + r.uniform(-0.8, 0.8), y + r.uniform(-0.8, 0.8)
        else:
            ex, ey = _coord(r), _coord(r)
        out.append(SimpleNamespace(start_x=x, start_y=y, end_x=ex, end_y=ey,
                                   width=0.2, layer=r.choice(LAYERS)))
    return out


def _ref(strokes, cs, pre=()):
    s = SegmentIndex(cell_size=cs)
    for seg, sid in pre:
        s.add(seg, sid)
    for i, seg in enumerate(strokes):
        if seg is not None:
            s.add(seg, 2 * i)
    return s


def _same(a, b):
    ia, ib = list(a.grid.items()), list(b.grid.items())
    if [k for k, _ in ia] != [k for k, _ in ib]:
        return 'cell order differs'
    for (k, la), (_, lb) in zip(ia, ib):
        if len(la) != len(lb):
            return f'cell {k}: {len(la)} vs {len(lb)} items'
        for x, y in zip(la, lb):
            if x[0] is not y[0] or x[1] != y[1]:
                return f'cell {k}: item differs'
    return None


def test_bulk_matches_add():
    r = random.Random(363)
    bulk_runs = 0
    for trial in range(60):
        cs = r.choice([0.05, 0.11, 0.31, 0.5, 1.0])
        n = r.choice([0, 1, 5, 50, 400, 3000])
        strokes = _strokes(r, n)
        new = SegmentIndex(cell_size=cs)
        new.add_strokes(strokes)
        err = _same(new, _ref(strokes, cs))
        assert err is None, f'trial {trial} cs={cs} n={n}: {err}'
        ents = sum(len(v) for v in new.grid.values())
        bulk_runs += ents >= SegmentIndex.BULK_MIN_ENTRIES
    assert bulk_runs >= 10, bulk_runs
    print(f'  60 random sets agree ({bulk_runs} through numpy)')


def test_items_shared_per_track():
    r = random.Random(7)
    strokes = _strokes(r, 3000, none_share=0.0)
    new = SegmentIndex(cell_size=0.11)
    new.add_strokes(strokes)
    seen = {}
    for items in new.grid.values():
        for it in items:
            assert seen.setdefault(it[1], id(it)) == id(it)
    print(f'  {len(seen)} tracks, one item tuple each')


def test_onto_filled_grid():
    r = random.Random(11)
    pre_s = _strokes(r, 200, none_share=0.0)
    pre = [(s, 10001 + 2 * i) for i, s in enumerate(pre_s)]
    strokes = _strokes(r, 3000)
    new = SegmentIndex(cell_size=0.31)
    for seg, sid in pre:
        new.add(seg, sid)
    new.add_strokes(strokes)
    assert _same(new, _ref(strokes, 0.31, pre)) is None
    print('  filled grid agrees')


def test_queries_agree():
    r = random.Random(5)
    strokes = _strokes(r, 3000)
    new = SegmentIndex(cell_size=0.11)
    new.add_strokes(strokes)
    old = _ref(strokes, 0.11)
    for _ in range(500):
        x, y, lay = r.uniform(-4, 4), r.uniform(-4, 4), r.choice(LAYERS)
        a = [(id(s), i) for s, i in new.query_near(x, y, lay, 0.2)]
        b = [(id(s), i) for s, i in old.query_near(x, y, lay, 0.2)]
        assert a == b
    print('  500 queries agree')


if __name__ == '__main__':
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print(f'PASS {name}')
            except AssertionError as e:
                fails += 1
                print(f'FAIL {name}: {e}')
    print('ALL PASSED' if not fails else f'{fails} FAILED')
    sys.exit(1 if fails else 0)
