#!/usr/bin/env python3
"""Shove escape, copper a check refuses (#2244, --escalation board only): a way
that was found must not be thrown away for a detail of how it is laid.

Rows:
  1. a raster step that cuts the corner of a round clearance is taken out of
     the search and another way is found; every piece passes the exact check.
  2. _weld: a loose end that only overlaps the next track is run on to it; not
     where the tie meets another net, not for tracks of the file.
  3. the stage's router DRC has the exact check's own tolerance, which is
     under KiCad's.
  4. new copper KiCad refuses is laid round, once; refused again, the pad is
     given up and the file is byte-identical. Under fine rules and under the
     hostile (coarse) ones with a .kicad_dru; kicad-cli's DRC of the result
     under the board's own project is clean.

    python3 tests/test_2244_shove_refused_copper.py [row ...]
"""
import contextlib
import io
import math
import os
import sys
import types
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_shove_escape as base                                # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

check = base.check


def row1_corner(tmp):
    print('1. a step that cuts a corner')
    import shove_escape as sh
    from design_rules import install_design_rules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    import route
    real = sh._refused
    cut = clean = found = 0
    for k in range(12):                     # the disc at 12 raster offsets
        b = RoutingBoard(w=20, h=12)
        b.pad('U1', 8.0, 6.0, 'A')
        b.pad('U2', 12.0, 8.5, 'A')
        b.via(10.0 + 0.0137 * k, 7.25 + 0.0071 * k, 'H', size=1.7, drill=0.8)
        path = os.path.join(tmp, f'c{k}.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(b.text())
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            r = base.FINE
            cfg = GridRouteConfig(track_width=r['track'],
                                  clearance=r['clearance'], via_size=r['via'],
                                  via_drill=r['drill'],
                                  layers=['F.Cu', 'B.Cu'])
            install_design_rules(cfg, path, pcb)
            rules = route._shove_rules(pcb, cfg, path)
        ids = {n.name: i for i, n in pcb.nets.items()}

        def lay(refused):
            sh._refused = refused
            try:
                bd = sh.Board(pcb, rules, {}, {ids['H']})
                pads = bd.groups(ids['A'])[0]['pads']
                laid = sh._join(bd, ids['A'], [], None, pads)
                return laid and [o for it in laid for o in bd.conflicts(it)]
            finally:
                sh._refused = real
        cut += bool(lay(lambda *_a: set()))
        got = lay(real)
        found += got is not None
        clean += got == []
    check(cut > 0, f'without the check {cut} of 12 ways fail the exact check')
    check(found == clean == 12, f'with it {found} found, {clean} pass')


def row2_weld(_tmp):
    print('2. the weld')
    import shove_escape as sh
    for tag, orig, near, want in (('soft joint', None, [], 1),
                                  ('blocked', None, ['x'], 0),
                                  ("the file's own", object(), [], 0)):
        a = sh.Seg(1, 0.0, 0.0, 1.0, 0.0, 0.2, 0, False, orig)
        c = sh.Seg(1, 1.05, 0.08, 1.05, 2.0, 0.2, 0, False, object())
        bd = types.SimpleNamespace(segs=[a, c],
                                   conflicts=lambda _t, _n=near: _n)
        sh._weld(bd, 1)
        got = [(t.x1, t.y1, round(t.x2, 4), round(t.y2, 4), t.new)
               for t in bd.segs[2:]]
        check(got == [(1.0, 0.0, 1.05, 0.08, True)] * want, f'{tag}: {got}')


def row3_tolerance(tmp):
    print("3. the stage's DRC tolerance")
    import check_drc
    import shove_escape as sh
    from net_queries import KICAD_DRC_EPSILON_MM
    real, seen = check_drc.run_drc, []

    def spy(*a, **k):                    # run_drc calls itself with it set
        if sys._getframe(1).f_code is not real.__code__:
            seen.append(k)
        return real(*a, **k)
    check_drc.run_drc = spy
    try:
        base._stage(tmp)
    finally:
        check_drc.run_drc = real
    check(len(seen) >= 2 and all(k.get('clearance_margin_mm') == sh.EPS
                                 and 'clearance_margin' not in k for k in seen)
          and 0 < sh.EPS < KICAD_DRC_EPSILON_MM,
          f'{len(seen)} run(s): '
          f"{[k.get('clearance_margin_mm') for k in seen]}")


def row4_round_it(tmp):
    print('4. round what KiCad refuses')
    import kicad_oracle as ko
    import route
    from kicad_parser import parse_kicad_pcb
    if not ko.find_kicad_cli(warn=False):
        print('SKIP: no kicad-cli')
        return
    real = route._shove_kicad_drc
    for tag, r, dru in (('fine', base.FINE, None),
                        ('coarse', base.COARSE, base.DRU)):
        for always in (False, True):
            told = []

            def judge(path, project, cli):
                got = real(path, project, cli)
                if '.shove-' not in path or got is None or (
                        told and not always):
                    return got
                with contextlib.redirect_stdout(io.StringIO()):
                    pcb = parse_kicad_pcb(path)
                s = max((s for s in pcb.segments
                         if pcb.nets[s.net_id].name == 'A'),
                        key=lambda s: math.hypot(s.end_x - s.start_x,
                                                 s.end_y - s.start_y))
                told.append((s.start_x, s.start_y, s.end_x, s.end_y, s.layer))
                key = ('solder_mask_bridge', 'x')
                return (got[0] + Counter({key: 1}), {**got[1], key: {'A'}},
                        got[2], {**got[3], key: [('A', s.start_x, s.start_y)]})
            route._shove_kicad_drc = judge
            try:
                n, log, same, path = base._stage(tmp, r=r, dru=dru)
            finally:
                route._shove_kicad_drc = real
            check('again round' in log, f'{tag}: laid again')
            if always:
                check(n == 0 and same and len(told) == 2,
                      f'{tag}, refused twice: given up, byte-identical '
                      f'({n}, {len(told)})')
                continue
            check(n == 1 and not same, f'{tag}: closed {n}')
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
            check(told[0] not in {(s.start_x, s.start_y, s.end_x, s.end_y,
                                   s.layer) for s in pcb.segments},
                  f'{tag}: the refused piece is gone')
            got = base._referee(path)
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')
        check(not base._left(tmp), f'{tag}: no temporary file')


def main():
    rows = (row1_corner, row2_weld, row3_tolerance, row4_round_it)
    for n, row in enumerate(rows, 1):
        if not sys.argv[1:] or str(n) in sys.argv[1:]:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
