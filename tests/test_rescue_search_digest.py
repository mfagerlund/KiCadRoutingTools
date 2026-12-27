#!/usr/bin/env python3
"""The digests that tell an exhausted rescue search from a new one.

`GridObstacleMap.search_digest` takes the map a tile or a bitmap word at a
time, `content_digest` a cell at a time: both must call the same maps equal
and the same maps different, however the cells were stamped. The window and
config digests take field values by marshal instead of repr: every field a
repr shows must still change them.
"""
import copy
import dataclasses
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, p))

import numpy as np                                             # noqa: E402
import grid_router                                             # noqa: E402
import net_rescue as nr                                        # noqa: E402
import pair_exchange                                           # noqa: E402
from kicad_parser import Pad, Segment, Via, Zone               # noqa: E402
from routing_config import GridRouteConfig                     # noqa: E402

LAYERS = 3


def ops(rng, n, span=400):
    out = []
    for _ in range(n):
        x, y, l = rng.randint(-span, span), rng.randint(-span, span), rng.randrange(LAYERS)
        out.append((rng.choice(('cell', 'cell', 'via', 'rung', 'static', 'svia', 'free')), x, y, l))
    return out


def stamp(m, todo):
    for k, x, y, l in todo:
        if k == 'cell':
            m.add_blocked_cell(x, y, l)
        elif k == 'via':
            m.add_blocked_via(x, y)
        elif k == 'rung':
            m.add_blocked_via_rung(1, x, y)
        elif k == 'static':
            m.add_static_blocked_cells_batch(np.array([[x, y, l]], dtype=np.int32))
        elif k == 'svia':
            m.add_static_blocked_vias_batch(np.array([[x, y]], dtype=np.int32))
        else:
            m.add_free_via(x, y)


def fresh(todo):
    m = grid_router.GridObstacleMap(LAYERS)
    stamp(m, todo)
    return m


def test_map_digests_agree():
    seen = {}
    for seed in range(40):
        rng = random.Random(seed)
        todo = ops(rng, 300)
        a = fresh(todo)
        shuffled = todo[:]
        rng.shuffle(shuffled)
        b = fresh(shuffled)
        assert a.search_digest() == b.search_digest(), f'order, seed {seed}'
        assert a.content_digest() == b.content_digest()
        assert a.search_digest() == a.clone_fresh().search_digest() or \
            a.content_digest() != a.clone_fresh().content_digest()
        # Any one stamp more is another map (a second static bit is not).
        for extra in ops(rng, 25):
            c = fresh(todo + [extra])
            same = c.content_digest() == a.content_digest()
            assert (c.search_digest() == a.search_digest()) == same, extra
        seen.setdefault(a.search_digest(), seed)
    assert len(seen) == 40


def test_stamp_taken_back():
    rng = random.Random(7)
    a = fresh(ops(rng, 300))
    d, c = a.search_digest(), a.content_digest()
    a.add_blocked_cells_batch(np.array([[5000, -5000, 1]], dtype=np.int32))
    assert a.search_digest() != d
    a.remove_blocked_cells_batch(np.array([[5000, -5000, 1]], dtype=np.int32))
    assert (a.content_digest(), a.search_digest()) == (c, d)


def other(v):
    if isinstance(v, bool):
        return not v
    if isinstance(v, (int, float)):
        return v + 1
    if isinstance(v, str):
        return v + 'x'
    if isinstance(v, list):
        return v + [(1.5, 2.5)]
    if isinstance(v, dict):
        return {**v, 'k': '(front yes)'}
    return 'something'


ITEMS = [
    Segment(1.0, 2.0, 3.0, 4.0, 0.1, 'F.Cu', 5),
    Via(1.0, 2.0, 0.5, 0.3, ['F.Cu', 'B.Cu'], 5),
    Zone(5, 'GND', 'F.Cu', [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]),
    Pad('U1', '1', 1.0, 2.0, 0.0, 0.0, 0.3, 0.3, 'rect', ['F.Cu'], 5, 'A'),
]


def test_every_shown_field_counts():
    for it in ITEMS:
        base = nr._items_bytes([it, copy.deepcopy(it)])
        assert base == nr._items_bytes([copy.deepcopy(it), it])
        for f in dataclasses.fields(it):
            if not f.repr or not f.init:
                continue
            e = copy.deepcopy(it)
            setattr(e, f.name, other(getattr(e, f.name)))
            assert nr._items_bytes([it, e]) != base, (type(it).__name__, f.name)
        # int and float of one value are told apart, as their reprs are
    assert nr._value_bytes(1) != nr._value_bytes(1.0)
    assert nr._value_bytes(0.0) != nr._value_bytes(-0.0)


def test_config_key_covers_nested_edits():
    real = pair_exchange.opt_in
    pair_exchange.opt_in = lambda: True
    try:
        cfg = GridRouteConfig()
        key = lambda c: nr._exhausted_key(5, c, [(1, 2, 0)], [(3, 4, 0)], (0, 0, 9, 9))
        base = key(cfg)
        assert base is not None and base == key(copy.deepcopy(cfg))
        n = 0
        for f in dataclasses.fields(cfg):
            v = getattr(cfg, f.name)
            if not f.init or dataclasses.is_dataclass(v):
                continue
            c = copy.deepcopy(cfg)
            setattr(c, f.name, other(v))
            assert key(c) != base, f.name
            n += 1
        assert n > 30, n
        if dataclasses.is_dataclass(getattr(cfg, 'rules', None)):
            c = copy.deepcopy(cfg)
            c.rules.net_keepouts = [{'polygon': [(0.0, 0.0), (1.0, 1.0)], 'nets': frozenset({'A'})}]
            k1 = key(c)
            c.rules.net_keepouts[0]['polygon'][0] = (0.0, 0.5)
            assert len({base, k1, key(c)}) == 3
    finally:
        pair_exchange.opt_in = real


def test_large_container_kept_bytes():
    """A large dict or list keeps its bytes only while it holds the same
    objects in the same order; each edit in place reads as a fresh one would."""
    def fresh(v):
        nr._LARGE.clear()
        return nr._value_bytes(v)

    names = {f'U{i}': frozenset({f'group {i}', f'sheet {i % 7}'}) for i in range(900)}
    rows = [(i, i / 7.0, f'net {i}') for i in range(900)]
    for v, edits in ((names, (lambda: names.update(U5=frozenset({'x'})),
                              lambda: names.pop('U6'),
                              lambda: names.update(U0=names.pop('U0')),
                              lambda: names.update(new=frozenset()))),
                     (rows, (lambda: rows.__setitem__(3, (3, 0.5, 'net 3')),
                             lambda: rows.append((1, 2.0, '')),
                             lambda: rows.reverse(),
                             lambda: rows.__setitem__(0, (rows[0][0], 0.0, ''))))):
        seen = {nr._value_bytes(v)}
        assert id(v) in nr._LARGE and nr._value_bytes(v) in seen
        for n, edit in enumerate(edits, 2):
            edit()
            got = nr._value_bytes(v)
            assert got == nr._value_bytes(v) == fresh(v)
            seen.add(got)
            assert len(seen) == n
    # What can change inside is written out each time
    deep = [[float(i)] for i in range(2000)]
    was = nr._value_bytes(deep)
    assert id(deep) not in nr._LARGE
    deep[7][0] = -1.0
    assert nr._value_bytes(deep) != was

if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print('PASS', name)
