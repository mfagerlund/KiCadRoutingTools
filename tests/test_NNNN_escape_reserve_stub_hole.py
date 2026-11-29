#!/usr/bin/env python3
"""Escape stubs keep the board's hole clearance from other nets' via drills.

stub_ok held a stub only at ring + clearance from another net's via. When the
board's min_hole_clearance is large against the ring (a 0.7/0.4 via with a
0.3048 hole floor, 0.127 clearance), a stub that clears the ring still runs
inside the hole floor of the drill: DRC hole_clearance.

Fixture: a bare _Board with one other-net via at the origin; stubs pass it at
lateral offsets between the ring-only need and the hole need.

Checks:
  1. a stub at ring + clearance but inside drill/2 + hole + hw is refused,
     for an existing via and for a planned one;
  2. a stub outside the hole need is kept;
  3. with no hole floor the ring-only need still decides.
"""
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import escape_reserve as er  # noqa: E402

VIA, DRILL, CLR, HOLE, W = 0.7, 0.4, 0.127, 0.3048, 0.127


def board(hole, planned=False):
    b = er._Board.__new__(er._Board)
    b.cfg = SimpleNamespace(via_size=VIA, via_drill=DRILL, clearance=CLR)
    b.pads, b.segs, b.planned, b.vias = [], [], [], []
    b.hole = hole
    if planned:
        b.planned.append(('via', 0.0, 0.0, VIA, DRILL, 7))
    else:
        b.vias.append(SimpleNamespace(x=0.0, y=0.0, size=VIA, drill=DRILL, net_id=7))
    return b


def stub(b, dy):
    return b.stub_ok(3, (-2.0, dy), (2.0, dy), W, 'F.Cu', CLR, None)


def main():
    ring = VIA / 2 + W / 2 + CLR            # 0.5405
    hole = DRILL / 2 + HOLE + W / 2         # 0.5683
    mid = (ring + hole) / 2
    for planned in (False, True):
        assert not stub(board(HOLE, planned), mid), f'stub inside hole floor kept (planned={planned})'
        assert stub(board(HOLE, planned), hole + 0.001), f'stub outside hole floor refused (planned={planned})'
    assert stub(board(0.0), mid), 'no hole floor: ring need should decide'
    assert not stub(board(0.0), ring - 0.001), 'ring clearance not held'
    print('PASS: escape stubs keep the hole floor from via drills')


if __name__ == '__main__':
    main()
