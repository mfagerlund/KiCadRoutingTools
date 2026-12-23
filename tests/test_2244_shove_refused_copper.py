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
  5. a pad refused twice is given up in the same pass in which another one is
     refused for the first time; that one is still laid round and closed.
  6. a long way along a clearance: the exact check of each step looks only at
     what is near, not at the whole board.
  7. an unplated hole whose pad asks for more room than the board does (a
     mounting hole's clearance override) is kept clear by the search and by
     the exact check, so KiCad has nothing to refuse. Under fine and under
     hostile (coarse) rules; kicad-cli's DRC of the result is clean.
  8. _weld and _tie end on the END of a track where they meet it beside one:
     a foot a hair short of the end leaves two ends that do not meet. Beside
     a track under the net's minimum width the joint has the minimum, and
     there is none where only a thinner one fits.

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
                                   conflicts=lambda _t, _n=near: _n,
                                   rules=types.SimpleNamespace(
                                       track=lambda _n: 0.2))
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


def row5_mixed(tmp):
    print('5. one pad refused twice, another once')
    import kicad_oracle as ko
    import route
    from kicad_parser import parse_kicad_pcb
    if not ko.find_kicad_cli(warn=False):
        print('SKIP: no kicad-cli')
        return
    real, board, laid = route._shove_kicad_drc, base._board, []

    def two(r, *_a):                     # A/B at the left, C/D at the right
        b = RoutingBoard(w=80, h=30)
        for dx, a, o, u in ((0, 'A', 'B', 1), (40, 'C', 'D', 5)):
            b.pad(f'U{u}', dx + 20.0, 8.0, a)
            b.pad(f'U{u + 1}', dx + 20.0, 22.0, a)
            b.pad(f'U{u + 2}', dx + 12.0, 10.0, o, tht=True, sx=1.6, sy=1.6)
            b.pad(f'U{u + 3}', dx + 28.0, 10.0, o, tht=True, sx=1.6, sy=1.6)
            for l in ('F.Cu', 'B.Cu'):
                b.seg(dx + 12.0, 10.0, dx + 28.0, 10.0, o, w=r['track'],
                      layer=l)
                b.ring([(dx + 10.0, 5.0), (dx + 30.0, 5.0),
                        (dx + 30.0, 25.0), (dx + 10.0, 25.0)],
                       f'HOLD_{a}{l}', w=0.5, layer=l, locked=True)
        return b.text()

    def judge(path, project, cli):
        got = real(path, project, cli)
        if '.shove-' not in path or got is None:
            return got
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        by = {n: [s for s in pcb.segments if pcb.nets[s.net_id].name == n]
              for n in 'AC'}
        laid.append({n for n in by if by[n]})
        for n in 'AC':                   # A always, C at the second pass
            if by[n] and (n == 'A' or len(laid) == 2):
                s = max(by[n], key=lambda s: math.hypot(
                    s.end_x - s.start_x, s.end_y - s.start_y))
                key = ('solder_mask_bridge', n)
                got = (got[0] + Counter({key: 1}), {**got[1], key: {n}},
                       got[2], {**got[3], key: [(n, s.start_x, s.start_y)]})
        return got
    route._shove_kicad_drc, base._board = judge, two
    try:
        n, _log, same, path = base._stage(tmp)
    finally:
        route._shove_kicad_drc, base._board = real, board
    check(laid == [{'A', 'C'}, {'A', 'C'}, {'C'}], f'laid per pass: {laid}')
    check(n == 1 and not same, f'closed {n}')
    got = base._referee(path)
    check(got == (1, []), f'A is left open, no error: {got}')


def row6_near(tmp):
    print('6. the exact check looks near')
    import shove_escape as sh
    from design_rules import install_design_rules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    import route
    b = RoutingBoard(w=50, h=40)
    b.pad('U1', 5.0, 5.0, 'A')
    b.pad('U2', 45.0, 5.0, 'A')
    b.seg(6.0, 4.66, 44.0, 4.66, 'H', w=0.2)     # 0.01 mm too near the way
    b.via(30.0, 5.55, 'H', size=0.6, drill=0.3)
    for n in range(3000):                # the rest of the board, far away
        x, y = 2.0 + n % 60 * 0.75, 12.0 + n // 60 * 0.5
        b.seg(x, y, x + 0.3, y, 'H', w=0.2)
    path = os.path.join(tmp, 'n.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
        cfg = GridRouteConfig(track_width=0.2, clearance=0.15, via_size=0.5,
                              via_drill=0.3, layers=['F.Cu', 'B.Cu'])
        install_design_rules(cfg, path, pcb)
        rules = route._shove_rules(pcb, cfg, path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    bd = sh.Board(pcb, rules, {}, {ids['H']})
    nx = 801                             # a row of steps from pad to pad
    win = types.SimpleNamespace(nx=nx, ny=9, step=0.05,
                                xs=[5.0 + 0.05 * k for k in range(nx)],
                                ys=[4.8 + 0.05 * k for k in range(9)])
    nodes = [4 * nx + k for k in range(nx)]
    real, part, seen = sh.Board.conflicts, sh.Board.part, []

    def spy(self, *a, **k):
        seen.append(len(self.segs))
        return real(self, *a, **k)
    sh.Board.conflicts = spy
    try:
        got = sh._refused(bd, ids['A'], win, nodes, {})
    finally:
        sh.Board.conflicts = real
    whole = sum(n >= 3000 for n in seen)
    check(len(seen) > 1000 and whole < 10,
          f'{len(seen)} checks, {whole} of them of the whole board')
    sh.Board.part = lambda self, *_a: self
    try:
        want = sh._refused(bd, ids['A'], win, nodes, {})
    finally:
        sh.Board.part = part
    check(got == want and len(got) > 1000,
          f'{len(got)} steps refused, the same as by the whole board '
          f'({len(want)})')


def row7_hole(tmp):
    print('7. a hole with its own clearance')
    import shove_escape as sh
    real, board, bds = sh.changes, base._board, []

    def holed(r, *a):                    # in the straight way of A
        return board(r, *a).replace('  (gr_rect', """\
  (footprint "synth:H" (layer "F.Cu") (uuid "synth-h1") (at 20 15)
    (property "Reference" "H1" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-h2")
      (effects (font (size 0.5 0.5) (thickness 0.1))))
    (pad "" np_thru_hole circle (at 0 0) (size 2 2) (drill 2)
      (layers "*.Cu" "*.Mask") (clearance 1.3) (uuid "synth-h3"))
  )
  (gr_rect""", 1)

    def spy(bd):
        bds.append(bd)
        return real(bd)
    sh.changes, base._board = spy, holed
    try:
        for tag, r, dru in (('fine', base.FINE, None),
                            ('coarse', base.COARSE, base.DRU)):
            n, log, same, path = base._stage(tmp, r=r, dru=dru)
            check(n == 1 and not same and 'again round' not in log,
                  f'{tag}: closed {n} at the first try')
            got = base._referee(path)
            if got is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(got == (0, []),
                      f'{tag}: kicad-cli DRC (open, errors) {got}')
            bd = bds[-1]
            net = next(i for i, n in bd.pcb.nets.items() if n.name == 'A')
            w = 2 * r['track']
            hit = [bool(bd.conflicts(sh.Seg(net, 18.0, y, 22.0, y, w, 0)))
                   for y in (15 + 2.29 + w / 2, 15 + 2.31 + w / 2)]
            check(hit == [True, False],
                  f'{tag}: a track 1.29 / 1.31 mm from the hole: {hit}')
    finally:
        sh.changes, base._board = real, board


def row8_joint(_tmp):
    print('8. a joint beside an end')
    import shove_escape as sh

    def board(segs, bad=()):
        return types.SimpleNamespace(
            segs=segs, rules=types.SimpleNamespace(track=lambda _n: 0.2),
            conflicts=lambda t: (t.x2, t.y2) in bad)
    # the new end lies on the other track's centre line, 0.065 before its end
    for tag, x, bad, want in (
            ('on the line, by the end', 1.935, (), [(2.0, 0.0)]),
            ('the end is blocked', 1.935, ((2.0, 0.0),), []),
            ('on the end', 2.0, (), []),
            ('mid track', 1.0, (), [])):
        a = sh.Seg(1, x, 2.0, x, 0.0, 0.2, 0, new=True)
        o = sh.Seg(1, 0.0, 0.0, 2.0, 0.0, 0.2, 0, False, object())
        bd = board([a, o], bad)
        sh._weld(bd, 1)
        got = [(s.x2, s.y2) for s in bd.segs[2:]]
        check(got == want, f'weld, {tag}: {got}')
    for tag, room, want in (('room', 9.0, [0.2]), ('no room', 0.1, [])):
        a = sh.Seg(1, 1.935, 2.0, 1.935, 0.0, 0.2, 0, new=True)
        o = sh.Seg(1, 0.0, 0.0, 2.0, 0.0, 0.1, 0, False, object())
        bd = board([a, o])
        bd.conflicts = lambda t, _r=room: t.w > _r
        sh._weld(bd, 1)
        got = [s.w for s in bd.segs[2:]]
        check(got == want, f'weld to a track under the minimum, {tag}: {got}')
    for tag, x, bad, want in (
            ('by the end', 1.935, (), [(2.0, 0.0)]),
            ('the end is blocked', 1.935, ((2.0, 0.0),), [(1.935, 0.0)]),
            ('mid track', 1.0, (), [(1.0, 0.0)])):
        o = sh.Seg(1, 0.0, 0.0, 2.0, 0.0, 0.2, 0, False, object())
        got = sh._tie(board([o], bad), 1, [('t', 0, [(x, 0.05), (x, 2.0)])],
                      [{'pads': [], 'segs': [o], 'vias': []}])
        check([(s.x2, round(s.y2, 6)) for s in got] == want,
              f'tie, {tag}: {[(s.x2, s.y2) for s in got]}')


def main():
    rows = (row1_corner, row2_weld, row3_tolerance, row4_round_it, row5_mixed,
            row6_near, row7_hole, row8_joint)
    for n, row in enumerate(rows, 1):
        if not sys.argv[1:] or str(n) in sys.argv[1:]:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
