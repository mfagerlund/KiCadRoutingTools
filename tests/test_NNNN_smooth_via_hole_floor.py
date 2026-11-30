"""KICAD_HOLE_FLOOR: the post-route geometry passes hold a foreign via's DRILL at
the board's copper-to-hole floor, as the router's via keep-out does.

The router keeps a track centre drill/2 + floor + w/2 off another net's via
(obstacle_map `_via_track_expansion_per_layer`). The octolinear smoother then
collapsed a staircase into a shortcut priced only against the via's RING at the
copper clearance: a 0.7/0.4 via at 0.127 clearance lets a 0.127 track centre
come 0.5405 from the via centre, 0.0278 inside a 0.3048 hole floor (0.5683).
Measured on a 3-layer board: 12 hole_clearance violations, all from smoothing
(0 with smoothing off).

The rig: a staircase jogging 0.1 away from a foreign 0.7/0.4 via; the direct
line runs 0.55 from the via centre, so its copper gap is 0.1365 (legal at
0.127) and its hole gap 0.2865 (below the declared 0.3048).

1. Knob on, board declares 0.3048: no smoothed copper comes inside the floor.
2. Knob off: the smoother still lays the shortcut (the knob-off path unchanged).

    python3 tests/test_NNNN_smooth_via_hole_floor.py
"""
from __future__ import annotations

RUN_ALL_FAST_OK = True

import json
import math
import os
import sys
import tempfile
import unittest

_TESTS = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_TESTS)
for _p in ('', 'py_router', 'py_tools'):
    _d = os.path.join(_ROOT, _p)
    if _d not in sys.path:
        sys.path.insert(0, _d)
if _TESTS not in sys.path:
    sys.path.insert(0, _TESTS)

import env_knobs
from kicad_parser import BoardInfo
from pcb_modification import smooth_octolinear_chains
from synth import make_pad, make_pcb, make_seg, make_via

W = 0.127
CLEARANCE = 0.127
FLOOR = 0.3048
VIA_SIZE, VIA_DRILL = 0.7, 0.4
VIA_D = 0.55                      # via centre to the direct line


def _board(tmp):
    d = os.path.join(tmp, 'b')
    os.makedirs(d, exist_ok=True)
    pcb = os.path.join(d, 'b.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20240108))\n')
    with open(os.path.join(d, 'b.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_hole_clearance': FLOOR}}}}, f)
    return pcb


def _hole_gap(pcb):
    v = pcb.vias[0]
    out = 1e9
    for s in pcb.segments:
        if s.net_id != 1:
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 <= 0 else max(0.0, min(1.0, ((v.x - s.start_x) * dx + (v.y - s.start_y) * dy) / l2))
        d = math.hypot(v.x - (s.start_x + t * dx), v.y - (s.start_y + t * dy))
        out = min(out, d - v.drill / 2.0 - s.width / 2.0)
    return out


def _run(knob_on):
    old = os.environ.get('KICAD_HOLE_FLOOR')
    if knob_on:
        os.environ['KICAD_HOLE_FLOOR'] = '1'
    else:
        os.environ.pop('KICAD_HOLE_FLOOR', None)
    env_knobs.refresh()
    try:
        tmp = tempfile.mkdtemp()
        segs = [make_seg(0.0, 0.0, 1.0, 0.0, width=W, net_id=1),
                make_seg(1.0, 0.0, 1.0, 0.1, width=W, net_id=1),
                make_seg(1.0, 0.1, 2.0, 0.1, width=W, net_id=1),
                make_seg(2.0, 0.1, 2.0, 0.0, width=W, net_id=1),
                make_seg(2.0, 0.0, 4.0, 0.0, width=W, net_id=1)]
        pads = {1: [make_pad(net_id=1, x=0.0, y=0.0, ref='U1', num='1', size_x=0.3, size_y=0.3),
                    make_pad(net_id=1, x=4.0, y=0.0, ref='U2', num='1', size_x=0.3, size_y=0.3)]}
        via = make_via(1.5, -VIA_D, net_id=2, size=VIA_SIZE, drill=VIA_DRILL)
        bi = BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-5.0, -5.0, 15.0, 15.0))
        pcb = make_pcb(board_info=bi, segments=segs, pads_by_net=pads, vias=[via],
                       source_path=_board(tmp), zones=[])
        before = _hole_gap(pcb)
        _n, nets, _strip, _added, _st = smooth_octolinear_chains([], pcb, clearance=CLEARANCE)
        return before, _hole_gap(pcb), nets
    finally:
        if old is None:
            os.environ.pop('KICAD_HOLE_FLOOR', None)
        else:
            os.environ['KICAD_HOLE_FLOOR'] = old
        env_knobs.refresh()


class SmoothViaHoleFloor(unittest.TestCase):
    def test_knob_on_holds_floor(self):
        before, after, _nets = _run(True)
        self.assertGreaterEqual(before, FLOOR)
        self.assertGreaterEqual(after, FLOOR - 1e-4,
                                f'smoothed copper {after:.4f} mm off a foreign via hole, floor {FLOOR}')

    def test_knob_off_unchanged(self):
        _before, after, nets = _run(False)
        self.assertEqual(nets, 1)
        self.assertAlmostEqual(after, VIA_D - VIA_DRILL / 2.0 - W / 2.0, places=3)


if __name__ == '__main__':
    unittest.main()
