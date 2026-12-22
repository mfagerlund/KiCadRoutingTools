#!/usr/bin/env python3
"""#2244: a gap end walled in on a coarse rescue grid is routed out on a small
fine tile, the rest on the rung's own grid (net_rescue._launch_tile). Only
under `--escalation board`; `fab` and `off` search as before.

Pad A sits in a U of net B. The way out is legal under the board's rules but
lies between the points of the rung's grid (0.1 mm here, by a small cell budget).

  1. the way out is a line of the 0.025 grid: fab and off leave the gap open
     and print no tile line; board closes it.
  2. it is a line of the 0.0125 grid only: the same, by the half-step retry.
  3. closed all round: board stays open, and says there is no way out.
  4. an open board: no tile, the search is the one fab runs.
  5. hostile: rows 1 to 3 under coarse board rules (0.3 mm track and clearance,
     the board's own minimums). A tile on the fab floor would close row 3's U.
  6. asked again, the gap is closed again: the exhausted cache remembers the
     coarse search, also from a run_grid probe, and not the tile's success. A
     tile that found nothing is not searched twice.
  7. a backward search launches the same end.
  8. a tile's via between the points of the rung's grid is no layer change at
     the point beside it: the copper of a closed gap is one piece.

The copper of each closed gap is checked against the board's rules exactly,
and joins the two pads.

    python3 tests/test_2244_launch_tile.py
"""
import contextlib
import io
import math
import os
import sys
import tempfile
from dataclasses import replace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import fab_tiers                                                # noqa: E402
import net_rescue                                               # noqa: E402
import pair_exchange as px                                      # noqa: E402
import routing_defaults as defaults                             # noqa: E402
import test_rescue_exhausted_cache as xc                        # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from routing_config import GridRouteConfig                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []
SAY = 'rescue launch tile'
W = 0.1         # the walls' width


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def _board(rule, off, slack, walls=True):
    """A's pads at (10, 10 + off) and (20, 10); B's U round the first, open to the
    right, its way out centred on y = 10 + off and `slack` wide either side
    for a `rule` track at `rule` clearance."""
    b = RoutingBoard(w=30, h=20, layers=('F.Cu',))
    h = 1.5 * rule + W / 2 + slack
    y, x0 = 10.0 + off, 10.0 - h - 0.05
    b.pad('U1', 10.0, y, 'A', sx=rule, sy=rule)
    b.pad('U2', 20.0, 10.0, 'A')
    if walls:
        b.seg(x0, y - h, 10.5, y - h, 'B', w=W)
        b.seg(x0, y - h, x0, y + h, 'B', w=W)
        b.seg(x0, y + h, 10.5, y + h, 'B', w=W)
    d = tempfile.mkdtemp(prefix='launch_')
    path = os.path.join(d, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return parse_kicad_pcb(path)


def _seg_gap(a, b):
    """Edge-to-edge distance of two segments that do not cross."""
    def pt(px_, py_, s):
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        n = dx * dx + dy * dy
        t = 0.0 if n == 0 else max(0.0, min(1.0, ((px_ - s.start_x) * dx + (py_ - s.start_y) * dy) / n))
        return math.hypot(px_ - s.start_x - t * dx, py_ - s.start_y - t * dy)
    return min(pt(a.start_x, a.start_y, b), pt(a.end_x, a.end_y, b),
               pt(b.start_x, b.start_y, a), pt(b.end_x, b.end_y, a)) - (a.width + b.width) / 2


def _legal(pcb, res, rule, off):
    segs = res.get('new_segments') or []
    gap = min((_seg_gap(s, f) for s in segs for f in pcb.segments), default=9.0)
    thin = min((s.width for s in segs), default=0.0)
    pts = {(round(x, 4), round(y, 4)) for s in segs
           for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))}
    # one connected chain from pad to pad
    seen, todo = set(), [p for p in pts if math.hypot(p[0] - 10, p[1] - 10 - off) < rule / 2]
    while todo:
        q = todo.pop()
        if q in seen:
            continue
        seen.add(q)
        for s in segs:
            e = [(round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))]
            if q in e:
                todo += e
    joined = any(math.hypot(p[0] - 20, p[1] - 10) < 0.4 for p in seen)
    return gap >= rule - 1e-4 and thin >= rule - 1e-6 and joined, f'gap {gap:.4f}, width {thin:g}, joined {joined}'


def _ask(pcb, pol, rule, off=0.0, again=False, order=None, **kw):
    # (as batch_route sets them: the board's own minimums under every policy)
    fab_tiers.set_escalation_policy(pol, {'clearance': rule, 'track_width': rule})
    px.opt_in_reset(pol)
    px.budget_reset()
    if not again:
        net_rescue.exhausted_reset()
    cfg = xc._cfg(track=rule, clearance=rule)
    if order:
        cfg = replace(cfg, direction_order=order)
    a, stats, buf = xc._net(pcb, 'A'), {}, io.StringIO()
    with contextlib.redirect_stdout(buf):
        res = net_rescue._attempt_edge(
            pcb, a, (10.0, 10.0, 10.0 + off, 20.0, 10.0),
            cfg, None, stats=stats, **kw)
    return res, stats.get('searches', 0), buf.getvalue()


def rows(rule, tag=''):
    for n, off, slack, step in (('1', 0.025, 0.02, '0.025'), ('2', 0.0125, 0.007, '0.0125')):
        print(f'{tag}{n}. a way out on the {step} grid')
        pcb = _board(rule, off, slack)
        for pol in ('fab', 'off'):
            (r, _c), _n, log = _ask(pcb, pol, rule, off)
            # (fab may step the clearance down to the fab floor instead)
            check(SAY not in log and (r is None or (pol == 'fab' and rule > 0.1)),
                  f'{pol}: no tile line, {"open" if r is None else "closed below the rule"}')
        (r, _c), _n, log = _ask(pcb, 'board', rule, off)
        check(r is not None and f'at {step} in' in log, 'board: the tile closes it at that step')
        ok, what = _legal(pcb, r or {}, rule, off)
        check(ok, f'its copper keeps the rules ({what})')
    print(f'{tag}3. a way out too narrow for the rules')
    off = 0.025
    pcb = _board(rule, off, -0.02)
    (r, _c), _n, log = _ask(pcb, 'board', rule, off)
    check(r is None and 'no way out of the tile' in log, 'board: open, and says so')


def again_rows():
    print('6. the same gap asked again')
    pcb = _board(0.1, 0.025, 0.02)
    _ask(pcb, 'board', 0.1, 0.025)
    (r, _c), n, _l = _ask(pcb, 'board', 0.1, 0.025, again=True)
    check(r is not None and n == 2, f'closed again, by the tile and the rest alone ({n} searches)')
    (r, _c), _n, _l = _ask(pcb, 'board', 0.1, 0.025, run_grid=True)
    check(r is None, 'a run_grid probe has no tile')
    (r, _c), _n, _l = _ask(pcb, 'board', 0.1, 0.025, again=True)
    check(r is not None, 'closed after that probe')
    shut = _board(0.1, 0.025, -0.02)
    _ask(shut, 'board', 0.1, 0.025)
    (r, _c), n, log = _ask(shut, 'board', 0.1, 0.025, again=True)
    check(r is None and n == 0 and SAY not in log, f'a shut one is not searched twice ({n} searches)')
    print('7. a backward search')
    for order in ('backward', 'backwards'):
        (r, _c), _n, log = _ask(pcb, 'board', 0.1, 0.025, order=order)
        check(r is not None and '(20.000, 10.000) out' not in log, f'{order}: the walled-in end is launched')


def via_row():
    print("8. a tile's via between the points of the rung's grid")
    b, y = RoutingBoard(w=32, h=24), 9.625
    b.pad('U1', 9.6, y, 'A', sx=0.1, sy=0.1)
    b.pad('U2', 20.8, 9.6, 'A')
    b.ring([(9, 8.8), (10.8, 8.8), (10.8, 10.4), (9, 10.4)], 'B', w=0.1)
    b.seg(9.3, y - 0.22, 10.1, y - 0.22, 'B', w=0.1)
    b.seg(9.3, y - 0.22, 9.3, y + 0.22, 'B', w=0.1)
    b.seg(9.3, y + 0.22, 10.1, y + 0.22, 'B', w=0.1)
    b.seg(9, y, 10.1, y, 'B', w=0.4, layer='B.Cu')
    path = os.path.join(tempfile.mkdtemp(prefix='launch_'), 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    pcb = parse_kicad_pcb(path)
    fab_tiers.set_escalation_policy('board', {'clearance': 0.1, 'track_width': 0.1,
                                              'via_diameter': 0.25, 'via_drill': 0.1})
    px.opt_in_reset('board')
    px.budget_reset()
    net_rescue.exhausted_reset()
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, track_width=0.1, clearance=0.1,
                          via_size=0.25, via_drill=0.1, layer_costs=[1, 4])
    a, buf = xc._net(pcb, 'A'), io.StringIO()
    with contextlib.redirect_stdout(buf):
        r, _c = net_rescue._attempt_edge(pcb, a, (11.2, 9.6, y, 20.8, 9.6), cfg, None)
    check('B.Cu at' in buf.getvalue(), 'the tile leaves by a via')
    if r is None:
        check(False, 'the gap is closed')
        return
    pcb.segments += r['new_segments']
    pcb.vias += r['new_vias']
    parts = net_rescue._net_component_info(pcb, a)[0]
    check(parts == 1, f'closed in one piece ({parts}, {len(r["new_vias"])} via(s))')


def main():
    saved = defaults.RESCUE_MAX_WINDOW_CELLS
    defaults.RESCUE_MAX_WINDOW_CELLS = 100_000
    try:
        rows(0.1)
        print('4. an open board')
        pcb = _board(0.1, 0.0, 0.0, walls=False)
        (_r, _c), n0, _l = _ask(pcb, 'fab', 0.1)
        (r, _c), n1, log = _ask(pcb, 'board', 0.1)
        check(r is not None and n0 == n1 and SAY not in log, f'board: no tile, {n1} search(es) as fab')
        rows(0.3, '5. hostile: ')
        again_rows()
        defaults.RESCUE_MAX_WINDOW_CELLS = 200      # (a 1.6 mm rung)
        via_row()
    finally:
        defaults.RESCUE_MAX_WINDOW_CELLS = saved
        fab_tiers.set_escalation_policy('fab', {})
        px.opt_in_reset('fab')
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAIL(S)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
