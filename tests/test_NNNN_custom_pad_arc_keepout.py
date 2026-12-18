#!/usr/bin/env python3
"""A custom pad's round copper keeps a track a full clearance off its REAL curve, not off the inscribed polygon the
parser reads it as (obstacle_map.polygon_arc_sagitta; the custom-pad branches of obstacle_map._add_pad_obstacle and
obstacle_cache._collect_pad_obstacles).

  python3 tests/test_NNNN_custom_pad_arc_keepout.py

Measured on a routed board: a custom pad whose copper is its anchor alone, a 4 mm circle, read as a 45-gon inscribed
in it (the parser refines a circle to at most 5 um sagitta and keeps it inscribed, so check_drc grades no phantom
graze). The router's keep-out was measured from that polygon, so a track centre could stand up to the sagitta nearer
the real circle than track/2 + clearance: KiCad's DRC, which measures the true arc, graded seven tracks 0.0956-0.0994
mm off the pad against the board's 0.1 mm clearance.

1. polygon_arc_sagitta reads the parsed circle's chord sagitta (> 0, at most 5 um), and 0 for a rectangle;
2. the router's base map and the per-net cache close every cell whose centre stands inside the reach of the TRUE
   circle (R + track/2 + clearance from its centre), and close no cell more than a grid step past that reach.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))

BAD = []
N = [0]
STEP, TRACK, CLR = 0.1, 0.1, 0.1
REACH = TRACK / 2 + CLR
R = 2.0                                         # the anchor circle's radius: a 4 mm round pad
CENTRE = (50.0137, 50.0261)                     # off the grid, so the cells fall at every distance from the curve


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def board(path):
    """(40, 40)-(60, 60), F.Cu and B.Cu: a footprint at CENTRE with one custom pad (net GND) whose copper is its round
    anchor alone, and a net SIG to route"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "GND")', '\t(net 2 "SIG")',
         f'\t(footprint "synth:RP" (layer "F.Cu") (uuid "{U()}") (at {CENTRE[0]} {CENTRE[1]})',
         f'\t\t(property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(pad "1" smd custom (at 0 0) (size {2 * R} {2 * R}) (layers "F.Cu") (net 1 "GND") '
         f'(options (clearance outline) (anchor circle)) (primitives) (uuid "{U()}"))',
         '\t)']
    for (x1, y1), (x2, y2) in (((40, 40), (60, 40)), ((60, 40), (60, 60)), ((60, 60), (40, 60)), ((40, 60), (40, 40))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from obstacle_map import polygon_arc_sagitta, build_base_obstacle_map
    from obstacle_cache import _collect_pad_obstacles
    from routing_config import GridRouteConfig, GridCoord
    from routing_utils import build_layer_map

    b = os.path.join(td, 'round.kicad_pcb')
    board(b)
    pcb = quiet(parse_kicad_pcb, b)
    pad = pcb.footprints['U1'].pads[0]
    polys = getattr(pad, 'polygons', None) or []

    # ---- 1. the sagitta
    s = polygon_arc_sagitta(polys[0]) if polys else -1.0
    rmin = min(math.hypot(x - CENTRE[0], y - CENTRE[1]) for x, y in polys[0]) if polys else 0.0
    check('1. polygon_arc_sagitta reads a parsed round pad\'s chord sagitta (> 0, at most 5 um)',
          len(polys) == 1 and 0.0 < s <= 0.005 + 1e-12,
          f'BROKEN TEST: the pad parsed to {len(polys)} polygon(s)' if len(polys) != 1 else f'read {s:.6f} mm')
    check('   ...and 0 for a rectangle', polygon_arc_sagitta(((0, 0), (1, 0), (1, 1), (0, 1))) == 0.0)

    # ---- 2. the router's maps against the true circle
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLR, track_width=TRACK, via_size=0.45, via_drill=0.2,
                          grid_step=STEP)
    sig = {n.name: i for i, n in pcb.nets.items()}['SIG']
    base = quiet(build_base_obstacle_map, pcb, cfg, [sig])
    rows = []
    quiet(_collect_pad_obstacles, pad, GridCoord(STEP), build_layer_map(cfg.layers), cfg, 0.0, rows, [],
          obs_clearance=CLR)
    cache = {(int(r[0]), int(r[1])) for a in rows for r in a if int(r[2]) == 0}
    G = lambda v: int(round(v / STEP))  # noqa: E731
    span = R + REACH + 3 * STEP
    cells = [(i, j) for i in range(G(CENTRE[0] - span), G(CENTRE[0] + span) + 1)
             for j in range(G(CENTRE[1] - span), G(CENTRE[1] + span) + 1)]
    dist = {c: math.hypot(c[0] * STEP - CENTRE[0], c[1] * STEP - CENTRE[1]) for c in cells}
    near_band = [c for c in cells if R + REACH - 0.005 <= dist[c] < R + REACH]
    for what, closed in (('base map', lambda i, j: base.is_blocked(i, j, 0)),
                         ('per-net cache', lambda i, j: (i, j) in cache)):
        open_in = [c for c in cells if dist[c] < R + REACH - 1e-9 and not closed(*c)]
        far = [c for c in cells if closed(*c) and dist[c] > R + REACH + STEP]
        check(f'2. the {what}: every cell inside the true circle\'s reach is closed, none a step past it',
              not open_in and not far and near_band,
              'BROKEN TEST: no cell centre falls within 5 um inside the reach' if not near_band else
              (f'{len(open_in)} cell(s) open inside it, e.g. one {R + REACH - dist[open_in[0]]:.4f} mm inside'
               if open_in else '') +
              (f'; {len(far)} cell(s) closed past it, e.g. one {dist[far[0]] - R - REACH:.4f} mm out' if far else ''))

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
if BAD:
    print('FAILED: ' + '; '.join(BAD))
    sys.exit(1)
