#!/usr/bin/env python3
"""GridObstacleMap refcount stores vs a dict model.

The blocked-cell, blocked-via and via-rung refcounts live in a dense window
with a hash overflow (rust_router/src/ref_grid.rs). Every query that reads them
must answer exactly as the per-layer hash maps did. A seeded random sequence of
single/batch/span adds and removes (including removes of absent cells, far and
negative coordinates that land in the overflow, and growth in every direction)
is mirrored in a dict model; after each phase every touched cell is queried:
is_blocked, is_via_blocked, is_via_blocked_rung, blocked_via_cells_at_rung,
rung_len, get_stats, dynamic_refcount_stats. Then clone, clone_fresh,
merge_blocked_from and freeze_dynamic_to_static are checked against the model.

Run:  python3 tests/test_obstacle_refcount_model.py
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

import numpy as np

NL = 4
RUNGS = 2


class Model:
    def __init__(self):
        self.cells = {}   # (layer, gx, gy) -> count
        self.vias = {}    # (gx, gy) -> count
        self.rungs = [dict() for _ in range(RUNGS)]

    @staticmethod
    def inc(d, k, n=1):
        d[k] = d.get(k, 0) + n

    @staticmethod
    def dec(d, k):
        c = d.get(k, 0)
        if c > 1:
            d[k] = c - 1
        elif c == 1:
            del d[k]


def _coord(rng):
    r = rng.random()
    if r < 0.75:
        return rng.randint(-60, 60), rng.randint(-60, 60)
    if r < 0.95:
        return rng.randint(-5000, 5000), rng.randint(-5000, 5000)
    return rng.randint(-2**31, 2**31 - 2), rng.randint(-2**31, 2**31 - 1)  # overflow


def _mutate(m, model, rng, steps, touched):
    for _ in range(steps):
        op = rng.randrange(10)
        gx, gy = _coord(rng)
        layer = rng.randrange(NL)
        if op == 0:
            m.add_blocked_cell(gx, gy, layer)
            model.inc(model.cells, (layer, gx, gy))
            touched.add((gx, gy))
        elif op == 1:
            rows = [(gx + rng.randint(-3, 3), gy + rng.randint(-3, 3), rng.randrange(NL)) for _ in range(5)]
            m.add_blocked_cells_batch(np.array(rows, dtype=np.int32))
            for x, y, l in rows:
                model.inc(model.cells, (l, x, y))
                touched.add((x, y))
        elif op == 2:
            gy = max(gy, -2**31 + 10)
            hi = gy + rng.randint(-1, 8)   # hi < lo is skipped
            m.add_blocked_cell_spans_batch(np.array([[gx, gy, hi, layer]], dtype=np.int32))
            for y in range(gy, hi + 1):
                model.inc(model.cells, (layer, gx, y))
                touched.add((gx, y))
        elif op == 3:
            rows = [(gx, gy)] + [(rng.randint(-60, 60), rng.randint(-60, 60)) for _ in range(3)]
            m.remove_blocked_cells_batch(np.array([(x, y, layer) for x, y in rows], dtype=np.int32))
            for x, y in rows:
                model.dec(model.cells, (layer, x, y))
                touched.add((x, y))
        elif op == 4 and model.cells:
            l, x, y = rng.choice(sorted(model.cells))
            hi = y + rng.randint(0, 4)
            m.remove_blocked_cell_spans_batch(np.array([[x, y, hi, l]], dtype=np.int32))
            for yy in range(y, hi + 1):
                model.dec(model.cells, (l, x, yy))
                touched.add((x, yy))
        elif op == 5:
            m.add_blocked_via(gx, gy)
            model.inc(model.vias, (gx, gy))
            touched.add((gx, gy))
        elif op == 6:
            gy = max(gy, -2**31 + 10)
            hi = gy + rng.randint(0, 6)
            m.add_blocked_via_spans_batch(np.array([[gx, gy, hi]], dtype=np.int32))
            for y in range(gy, hi + 1):
                model.inc(model.vias, (gx, y))
                touched.add((gx, y))
        elif op == 7:
            if model.vias and rng.random() < 0.7:
                gx, gy = rng.choice(sorted(model.vias))
            if rng.random() < 0.5:
                m.remove_blocked_vias_batch(np.array([[gx, gy]], dtype=np.int32))
                model.dec(model.vias, (gx, gy))
            else:
                hi = gy + rng.randint(0, 3)
                m.remove_blocked_via_spans_batch(np.array([[gx, gy, hi]], dtype=np.int32))
                for y in range(gy, hi + 1):
                    model.dec(model.vias, (gx, y))
                    touched.add((gx, y))
            touched.add((gx, gy))
        elif op == 8:
            r = 1 + rng.randrange(RUNGS)
            if rng.random() < 0.5:
                m.add_blocked_via_rung(r, gx, gy)
                model.inc(model.rungs[r - 1], (gx, gy))
            else:
                rows = [(gx, gy), (gx + 1, gy), (gx, gy + 1)]
                m.add_blocked_vias_rung_batch(r, np.array(rows, dtype=np.int32))
                for k in rows:
                    model.inc(model.rungs[r - 1], k)
                    touched.add(k)
            touched.add((gx, gy))
        else:
            r = 1 + rng.randrange(RUNGS)
            d = model.rungs[r - 1]
            if d and rng.random() < 0.7:
                gx, gy = rng.choice(sorted(d))
            if rng.random() < 0.5:
                m.remove_blocked_via_rung(r, gx, gy)
            else:
                m.remove_blocked_vias_rung_batch(r, np.array([[gx, gy]], dtype=np.int32))
            model.dec(d, (gx, gy))
            touched.add((gx, gy))


def _check(m, model, touched, static_cells=(), static_vias=(), what=''):
    errs = []
    sc, sv = set(static_cells), set(static_vias)
    for (x, y) in touched:
        for l in range(NL):
            want = (l, x, y) in model.cells or (l, x, y) in sc
            if m.is_blocked(x, y, l) != want:
                errs.append(f'{what} is_blocked({x},{y},{l}) want {want}')
        vwant = (x, y) in model.vias or (x, y) in sv
        if m.is_via_blocked(x, y) != vwant:
            errs.append(f'{what} is_via_blocked({x},{y}) want {vwant}')
        for r in range(1, RUNGS + 1):
            d = model.rungs[r - 1]
            rwant = ((x, y) in d or (x, y) in sv) if d else vwant
            if m.is_via_blocked_rung(x, y, r) != rwant:
                errs.append(f'{what} is_via_blocked_rung({x},{y},{r}) want {rwant}')
    if list(m.blocked_via_cells_at_rung(0)) != sorted(model.vias):
        errs.append(f'{what} blocked_via_cells_at_rung(0)')
    for r in range(1, RUNGS + 1):
        if list(m.blocked_via_cells_at_rung(r)) != sorted(model.rungs[r - 1]):
            errs.append(f'{what} blocked_via_cells_at_rung({r})')
        if m.rung_len(r) != len(model.rungs[r - 1]):
            errs.append(f'{what} rung_len({r})')
    st = m.get_stats()
    if (st[0], st[1]) != (len(model.cells), len(model.vias)):
        errs.append(f'{what} get_stats {st[:2]} want {(len(model.cells), len(model.vias))}')
    c = list(model.cells.values())
    v = list(model.vias.values())
    want = (len(c), sum(1 for x in c if x >= 2), max(c, default=0), len(v), sum(1 for x in v if x >= 2))
    if tuple(m.dynamic_refcount_stats()) != want:
        errs.append(f'{what} dynamic_refcount_stats {m.dynamic_refcount_stats()} want {want}')
    return errs


def run():
    import grid_router
    errs = []
    for seed in range(6):
        rng = random.Random(seed)
        m = grid_router.GridObstacleMap(NL)
        model = Model()
        touched = set()
        for phase in range(4):
            _mutate(m, model, rng, 400, touched)
            errs += _check(m, model, touched, what=f's{seed}p{phase}')
        for cl, name in ((m.clone(), 'clone'), (m.clone_fresh(), 'clone_fresh')):
            errs += _check(cl, model, touched, what=f's{seed} {name}')
        # merge: a second map's refcounts add onto this one's
        o = grid_router.GridObstacleMap(NL)
        om = Model()
        _mutate(o, om, rng, 300, touched)
        m.merge_blocked_from(o)
        for k, n in om.cells.items():
            model.inc(model.cells, k, n)
        for k, n in om.vias.items():
            model.inc(model.vias, k, n)
        errs += _check(m, model, touched, what=f's{seed} merge')
        # freeze: dynamic cells/vias become static bits; rungs keep only the
        # cells not already static-via-blocked, with their counts
        m.freeze_dynamic_to_static()
        sc, sv = set(model.cells), set(model.vias)
        model.cells, model.vias = {}, {}
        model.rungs = [{k: n for k, n in d.items() if k not in sv} for d in model.rungs]
        errs += _check(m, model, touched, sc, sv, what=f's{seed} freeze')
        _mutate(m, model, rng, 300, touched)
        errs += _check(m, model, touched, sc, sv, what=f's{seed} after-freeze')
    return errs


def main():
    try:
        import grid_router  # noqa: F401
    except ImportError:
        print('SKIP: grid_router not built')
        return 0
    errs = run()
    for e in errs[:20]:
        print('FAIL', e)
    print('PASS' if not errs else f'FAIL ({len(errs)} mismatches)')
    return 0 if not errs else 1


if __name__ == '__main__':
    sys.exit(main())
