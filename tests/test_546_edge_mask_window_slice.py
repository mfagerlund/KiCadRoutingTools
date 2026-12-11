"""The board-edge cell mask of a tap window is a slice of one outline-wide mask.

_board_edge_cell_mask_cached builds the mask once per (outline, step,
clearance) and slices it per window. Every window must get exactly the bits
its own _board_edge_cell_mask build gives: windows inside the board, across
the edge and wholly off the board, single and multi-ring outlines, and an
outline edited in place between calls (the cache must miss, never go stale).
"""
import math
import os
import random
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))

import plane_obstacle_builder as pob  # noqa: E402
from routing_config import GridCoord  # noqa: E402


def _star(rng, cx, cy, r, n):
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n + rng.uniform(-0.1, 0.1)
        rr = r * rng.uniform(0.6, 1.0)
        pts.append((round(cx + rr * math.cos(a), 4), round(cy + rr * math.sin(a), 4)))
    return pts


def _check(pcb, coord, outline, win, margin, clr):
    gx, gy, m = pob._board_edge_cell_mask_cached(pcb, coord, outline, *win, margin, clr)
    rgx, rgy, rm = pob._board_edge_cell_mask(coord, outline, *win, margin, clr)
    assert np.array_equal(gx, rgx) and np.array_equal(gy, rgy)
    assert m.shape == rm.shape
    return int((m != rm).sum()), int(rm.sum())


def _windows(rng, step, lo, hi, n):
    out = []
    for _ in range(n):
        x0 = rng.uniform(lo - 8, hi + 2)
        y0 = rng.uniform(lo - 8, hi + 2)
        w = rng.uniform(0.5, 12)
        h = rng.uniform(0.5, 12)
        out.append((int(x0 / step), int(y0 / step), int((x0 + w) / step), int((y0 + h) / step)))
    return out


def test_slices_equal_window_builds():
    rng = random.Random(546)
    bad = blocked = checked = 0
    for step in (0.05, 0.1, 0.0635):
        coord = GridCoord(step)
        for case in range(6):
            if case % 3 == 2:   # multi-outline board (#304)
                outline = [_star(rng, 10, 10, 9, 17), _star(rng, 35, 12, 7, 11)]
            else:
                outline = _star(rng, 20, 20, 18, rng.randint(5, 40))
            pcb = SimpleNamespace()
            for clr in (0.2, 0.5, 0.3 + step):
                for win in _windows(rng, step, 0, 45, 12):
                    margin = rng.randint(0, 6)
                    b, n = _check(pcb, coord, outline, win, margin, clr)
                    bad += b
                    blocked += n
                    checked += 1
    assert bad == 0, bad
    assert blocked > 0
    print(f'PASS: {checked} windows, {blocked} blocked cells, 0 differ')


def test_in_place_outline_edit_misses():
    rng = random.Random(5461)
    coord = GridCoord(0.1)
    outline = _star(rng, 20, 20, 18, 24)
    pcb = SimpleNamespace()
    win = (50, 50, 250, 250)
    assert _check(pcb, coord, outline, win, 3, 0.3)[0] == 0
    # Edit a middle vertex in place: same list object, same first/mid/last.
    k = len(outline) // 2 - 3
    outline[k] = (outline[k][0] + 2.0, outline[k][1] - 1.5)
    assert _check(pcb, coord, outline, win, 3, 0.3)[0] == 0
    multi = [_star(rng, 10, 10, 9, 17), _star(rng, 35, 12, 7, 11)]
    assert _check(pcb, coord, multi, win, 3, 0.3)[0] == 0
    multi[1][4] = (multi[1][4][0] - 3.0, multi[1][4][1])
    assert _check(pcb, coord, multi, win, 3, 0.3)[0] == 0
    print('PASS: in-place outline edits miss the cache')


def test_huge_outline_falls_back():
    rng = random.Random(5462)
    coord = GridCoord(0.1)
    outline = _star(rng, 20, 20, 18, 30)
    pcb = SimpleNamespace()
    old = pob._EDGE_BOARD_MASK_MAX_CELLS
    pob._EDGE_BOARD_MASK_MAX_CELLS = 100
    pob._EDGE_BOARD_MASK_CACHE.clear()
    try:
        for win in _windows(rng, 0.1, 0, 40, 10):
            assert _check(pcb, coord, outline, win, 2, 0.4)[0] == 0
    finally:
        pob._EDGE_BOARD_MASK_MAX_CELLS = old
    assert not pob._EDGE_BOARD_MASK_CACHE
    print('PASS: small windows on a huge outline build alone')


def test_window_copies_share_one_build():
    # Every tap window is a fresh shallow copy of pcb_data: the board mask
    # must be built once for all of them, not once per window.
    rng = random.Random(5463)
    coord = GridCoord(0.1)
    outline = _star(rng, 20, 20, 18, 24)
    pob._EDGE_BOARD_MASK_CACHE.clear()
    calls = []
    real = pob._board_edge_cell_mask

    def counting(*a, **k):
        calls.append(a[2:6])
        return real(*a, **k)
    pob._board_edge_cell_mask = counting
    try:
        for win in _windows(rng, 0.1, 0, 40, 6):
            pob._board_edge_cell_mask_cached(
                SimpleNamespace(), coord, outline, *win, 2, 0.35)
    finally:
        pob._board_edge_cell_mask = real
    assert len(calls) == 1, calls
    print('PASS: 6 window copies, 1 board build')


if __name__ == '__main__':
    test_window_copies_share_one_build()
    test_slices_equal_window_builds()
    test_in_place_outline_edit_misses()
    test_huge_outline_falls_back()
