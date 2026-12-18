#!/usr/bin/env python3
"""A custom pad's round copper keeps a track a full clearance off its REAL curve, not off the inscribed polygon the
parser reads it as (obstacle_map.polygon_arc_outset; the custom-pad branches of obstacle_map._add_pad_obstacle and
obstacle_cache._collect_pad_obstacles).

  python3 tests/test_NNNN_custom_pad_arc_keepout.py

Measured on a routed board: a custom pad whose copper is its anchor alone, a 4 mm circle, read as a 45-gon inscribed
in it (the parser refines a circle to at most 5 um sagitta and keeps it inscribed, so check_drc grades no phantom
graze). The router's keep-out was measured from that polygon, so a track centre could stand up to the sagitta nearer
the real circle than track/2 + clearance: KiCad's DRC, which measures the true arc, graded seven tracks 0.0956-0.0994
mm off the pad against the board's 0.1 mm clearance.

1. polygon_arc_sagitta reads the parsed circle's chord sagitta (> 0, at most 5 um), and 0 for a rectangle;
2. the router's base map and the per-net cache close every cell whose centre stands inside the reach of the TRUE
   circle (R + track/2 + clearance from its centre), and close no cell more than a grid step past that reach;
3. a rounded rect's straight sides stay where they are: the cell exactly track/2 + clearance off a long side stays
   open (#188's exact-tie channel), and its 1 um corner arcs read about 1 um, not a cap;
4. a small circle the way pcbnew tessellates it (radius 0.1 mm, a 10-gon, 36 deg steps) reads its sagitta, and the
   moved-out polygon holds the whole real circle.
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

    # ---- 3. straight sides keep their exact tie
    from obstacle_map import polygon_arc_outset, polygon_pad_track_mask, _box_masked_cells

    def rounded_rect(w, h, r, err):
        n = max(2, math.ceil((math.pi / 2) / (2 * math.acos(1 - err / r))))
        pts = []
        for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0.0), (-w / 2 + r, h / 2 - r, 90.0),
                           (-w / 2 + r, -h / 2 + r, 180.0), (w / 2 - r, -h / 2 + r, 270.0)):
            for k in range(n + 1):
                a = math.radians(a0 + 90.0 * k / n)
                pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        return pts

    rr = rounded_rect(0.3, 0.8, 0.075, 0.001)
    s_rr = polygon_arc_sagitta(rr)
    check('3. a rounded rect\'s 1 um corner arcs read about 1 um', 0.0 < s_rr <= 0.0011, f'read {s_rr * 1000:.2f} um')
    out = polygon_arc_outset(rr)
    for buf in (0.0, 0.025):
        ras = polygon_pad_track_mask(out, GridCoord(0.05), REACH, buf)
        tied = False
        if ras is not None:
            gxs, gys = _box_masked_cells(ras[0], ras[1], ras[2], ras[3])
            tied = (6, 0) not in set(zip(gxs.tolist(), gys.tolist()))
        check(f'   ...the cell exactly {REACH:.2f} mm off its long side stays open (corner buffer {buf})', tied)

    # ---- 4. a pcbnew-tessellated small circle
    r10 = 0.1
    deca = [(r10 * math.cos(2 * math.pi * k / 10), r10 * math.sin(2 * math.pi * k / 10)) for k in range(10)]
    s10 = polygon_arc_sagitta(deca)
    true10 = r10 * (1 - math.cos(math.pi / 10))
    o10 = polygon_arc_outset(deca)
    apo = min(abs((x2 - x1) * y1 - (y2 - y1) * x1) / math.hypot(x2 - x1, y2 - y1)
              for (x1, y1), (x2, y2) in zip(o10, o10[1:] + o10[:1]))
    check('4. a 10-gon circle of radius 0.1 mm reads its sagitta, and its moved-out polygon holds the circle',
          abs(s10 - true10) < 1e-6 and apo >= r10 - 1e-9,
          f'read {s10 * 1000:.2f} um (true {true10 * 1000:.2f}), nearest moved edge {apo:.6f} mm from the centre')

    # ---- 5. a curve meeting a straight edge at a sharp corner
    def holds(out, cx, cy, r, a0, a1):
        """The circle arc from a0 to a1 (radians) about (cx, cy) lies within
        `out`, to 1 nm (sampled finely)."""
        from shapely.geometry import Polygon, Point
        po = Polygon(out)
        worst = 0.0
        for k in range(2001):
            a = a0 + (a1 - a0) * k / 2000
            pt = Point(cx + r * math.cos(a), cy + r * math.sin(a))
            if not po.covers(pt):
                worst = max(worst, po.exterior.distance(pt))
        return worst

    R = 1.0
    half = [(R * math.cos(math.pi * k / 16), R * math.sin(math.pi * k / 16)) for k in range(17)]
    under = holds(polygon_arc_outset(half), 0.0, 0.0, R, 0.0, math.pi)
    check('5. a half disc (its arc ends at the diameter\'s sharp corners) holds its whole arc, end chords too',
          under < 1e-6, f'arc {under * 1000:.2f} um outside')

    from shapely.geometry import Polygon as _Poly
    from shapely.ops import unary_union
    circ = _Poly([(0.5 * math.cos(2 * math.pi * k / 22), 0.5 * math.sin(2 * math.pi * k / 22)) for k in range(22)])
    u = unary_union([circ, _Poly([(0, -0.3), (1.2, -0.3), (1.2, 0.3), (0, 0.3)])])
    uo = polygon_arc_outset(list(u.exterior.coords)[:-1])
    a_cut = math.asin(0.3 / 0.5)
    under = holds(uo, 0.0, 0.0, 0.5, a_cut, 2 * math.pi - a_cut)
    check('   ...and a circle cut by a rect (a clipped chord at a concave junction) holds its arc',
          under < 1e-6, f'arc {under * 1000:.2f} um outside')

    # ---- 6. a chamfered (non-custom) pad's octagon is not a curve
    from kicad_parser import chamfered_rect_polygon, CHAMFER_CORNERS
    octo = chamfered_rect_polygon(0.0, 0.0, 1.0, 1.0, 0.0, [c[0] for c in CHAMFER_CORNERS], 0.2929, 0.0)
    moved = max(math.dist(a, b) for a, b in zip(octo, polygon_arc_outset(octo, custom=False)))
    check('6. an Eagle octagon (chamfered rect, ratio 0.2929) read as a chamfered pad keeps every side',
          moved == 0.0 and polygon_arc_sagitta(octo, custom=False) == 0.0, f'moved {moved * 1000:.2f} um')

print(f'\n{N[0] - len(BAD)}/{N[0]} passed')
if BAD:
    print('FAILED: ' + '; '.join(BAD))
    sys.exit(1)
