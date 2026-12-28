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
  9. KiCad names one clearance error of a via and is silent on its others.
     When the named one goes, another between copper that stood there before
     shows: no reason to refuse the change. The same finding on copper the
     change laid is one. Under fine and under hostile (coarse) rules.
 10. what counts as copper that stood there before: the untouched items and
     the pieces left of a cut track, not a longer, wider or moved one.
 11. a pad of a fine row, left along its centre line or not at all, is
     reached from a pad whose raster misses that line. Under fine and under
     hostile (coarse) rules; kicad-cli's DRC of the result is clean.

    python3 tests/test_2244_shove_refused_copper.py [row ...]
"""
import contextlib
import io
import json
import math
import os
import re
import sys
import types
import uuid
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
                                  # both the file's own, their via cut away
                                  ("the file's own", object(), [], 1)):
        a = sh.Seg(1, 0.0, 0.0, 1.0, 0.0, 0.2, 0, False, orig)
        c = sh.Seg(1, 1.05, 0.08, 1.05, 2.0, 0.2, 0, False, object())
        bd = types.SimpleNamespace(segs=sh._Items([a, c]),
                                   vias=sh._Items(), layers=['F.Cu'],
                                   conflicts=lambda _t, _n=near: _n,
                                   rules=types.SimpleNamespace(
                                       track=lambda _n, _l=None: 0.2, floor_of={},
                                       floor=lambda _n, _l: None))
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
                check(n == 0 and same and len(told) == 3,   # and once alone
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
    # (the last: A once more, alone, on the board that holds C)
    check(laid == [{'A', 'C'}, {'A', 'C'}, {'C'}, {'A', 'C'}],
          f'laid per pass: {laid}')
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

    def board(segs, bad=(), floor=()):
        return types.SimpleNamespace(
            segs=sh._Items(segs), vias=sh._Items(), layers=['F.Cu'],
            rules=types.SimpleNamespace(track=lambda _n, _l=None: 0.2,
                                        floor_of=dict(floor),
                                        floor=lambda n, _l: dict(floor).get(n)),
            conflicts=lambda t: (t.x2, t.y2) in bad)
    # the new end lies on the other track's centre line, 0.065 before its end
    for tag, x, bad, want in (
            ('on the line, by the end', 1.935, (), [(2.0, 0.0)]),
            # the other track's end runs on to the new one instead
            ('the end is blocked', 1.935, ((2.0, 0.0),), [(1.935, 0.0)]),
            ('on the end', 2.0, (), []),
            ('mid track', 1.0, (), [])):
        a = sh.Seg(1, x, 2.0, x, 0.0, 0.2, 0, new=True)
        o = sh.Seg(1, 0.0, 0.0, 2.0, 0.0, 0.2, 0, False, object())
        bd = board([a, o], bad)
        sh._weld(bd, 1)
        got = [(s.x2, s.y2) for s in bd.segs[2:]]
        check(got == want, f'weld, {tag}: {got}')
    # Under a minimum the board's rules set, no joint thinner than it.
    for tag, room, floor, want in (('room', 9.0, {}, [0.2]),
                                   ('no room', 0.1, {}, [0.1]),
                                   ('no room, a rule', 0.1, {1: 0.2}, [])):
        a = sh.Seg(1, 1.935, 2.0, 1.935, 0.0, 0.2, 0, new=True)
        o = sh.Seg(1, 0.0, 0.0, 2.0, 0.0, 0.1, 0, False, object())
        bd = board([a, o], floor=floor)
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


def _drc(path):
    """kicad-cli's errors of the board as [(type, item uuids)], sorted."""
    base._referee(path)
    with open(path + '.drc.json', encoding='utf-8') as fh:
        return sorted((v['type'],) + tuple(sorted(i['uuid'] for i in v['items']))
                      for v in json.load(fh)['violations'])


def _uuid(name):
    return str(uuid.uuid5(uuid.NAMESPACE_OID, name))


def row9_masked(tmp):
    print('9. an old finding that shows when another goes')
    import kicad_oracle as ko
    import route
    if not ko.find_kicad_cli(warn=False):
        print('SKIP: no kicad-cli')
        return
    real, board = route._shove_kicad_drc, base._board

    def crowded(r, *_a):
        """B's track, a held via and a held pad, each too near the next. KiCad
        names one clearance error of the via: when B has moved, the other."""
        c, t, v = r['clearance'] - 0.03, r['track'], r['via'] + 0.2
        text = board(r)
        x, y = 18.9, 10.0 + t / 2 + c + v / 2
        extra = RoutingBoard()
        extra.via(x, y, 'V', size=v, drill=r['drill'], locked=True, uid='old-v')
        extra.pad('U9', x - v / 2 - c - 0.4, y + 0.3, 'P')
        body = '\n'.join(extra.items).replace('synth-', 'extra-')
        for n, name in ((1, 'V'), (2, 'P')):     # nets of their own
            body = body.replace(f'(net {n} "{name}")', f'(net {90 + n} "{name}")')
            body = body.replace(f'(net {n}) ', f'(net {90 + n}) ')
            text = text.replace('  (net 0 "")',
                                f'  (net 0 "")\n  (net {90 + n} "{name}")')
        text = text.replace('  (gr_rect', body + '\n  (gr_rect', 1)
        return re.sub(r'\(uuid "([^"]+)"\)',     # KiCad re-draws an id that is none
                      lambda m: '(uuid "%s")' % _uuid(m.group(1)), text)

    old_v = _uuid('old-v')
    for tag, r, dru in (('fine', base.FINE, None),
                        ('coarse', base.COARSE, base.DRU)):
        seen = []

        def judge(path, project, cli):
            got = real(path, project, cli)
            if '.shove-' not in path:    # which one it names is chance
                pad = [k for k in got[0] if old_v in k and 'P' in got[1][k]]
                got = (Counter({k: n for k, n in got[0].items()
                                if k not in pad}),) + got[1:]
            seen.append(('.shove-' in path, got[0]))
            return got
        route._shove_kicad_drc, base._board = judge, crowded
        try:
            n, log, same, path = base._stage(tmp, r=r, dru=dru)
        finally:
            route._shove_kicad_drc, base._board = real, board
        new = [k for a, f in seen if a for k in f
               if not any(k in g for b, g in seen if not b)]
        check(new and all(old_v in k for k in new),
              f'{tag}: KiCad shows a finding it had not named: {new}')
        check(n == 1 and not same, f'{tag}: closed {n} ({log.strip()[-160:]})')
        got = _drc(path)
        was = crowded(r)
        check(got and all(g[0] == 'clearance' and old_v in g
                          and all(u in was for u in g[1:]) for g in got),
              f'{tag}: kicad-cli DRC names old copper only: {got}')

        # the same kind of finding on an item the change laid is refused
        def laid(path, project, cli):
            got = real(path, project, cli)
            if '.shove-' not in path:
                return got
            from kicad_parser import parse_kicad_pcb
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
            s = next(s for s in pcb.segments
                     if pcb.nets[s.net_id].name == 'A')
            key = ('clearance',) + tuple(sorted((s.uuid, old_v)))
            return (got[0] + Counter({key: 1}), {**got[1], key: {'A'}},
                    got[2], {**got[3], key: [('A', s.start_x, s.start_y)]})
        route._shove_kicad_drc, base._board = laid, crowded
        try:
            n, _log, same, _p = base._stage(tmp, r=r, dru=dru)
        finally:
            route._shove_kicad_drc, base._board = real, board
        check(n == 0 and same, f'{tag}: a finding on new copper is refused')


def row10_old_items(tmp):
    print('10. what stood there before')
    import route
    from kicad_parser import parse_kicad_pcb

    def write(name, pieces, extra=''):
        b = RoutingBoard()
        b.pad('U1', 5.0, 5.0, 'A')
        for x1, x2, w, layer, net, uid in pieces:
            b.seg(x1, 9.0, x2, 9.0, net, w=w, layer=layer, uid=uid)
        path = os.path.join(tmp, name)
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(b.text().replace('  (gr_rect', extra + '  (gr_rect', 1))
        with contextlib.redirect_stdout(io.StringIO()):
            return path, parse_kicad_pcb(path)
    via = ('  (via (at 20 20) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu")%s '
           '(net 1) (uuid "%s"))\n')
    bare = ' (remove_unused_layers yes) (keep_end_layers yes)'
    path, was = write('was.kicad_pcb', [(2.0, 12.0, 0.2, 'F.Cu', 'A', 'cut'),
                                        (14.0, 16.0, 0.2, 'F.Cu', 'A', 'stay')],
                      via % ('', 'v-full') + via % (bare, 'v-bare'))
    _p, now = write('now.kicad_pcb', [
        (14.0, 16.0, 0.2, 'F.Cu', 'A', 'stay'),
        (2.0, 5.0, 0.2, 'F.Cu', 'A', 'left'),       # what the cut left
        (8.0, 12.5, 0.2, 'F.Cu', 'A', 'longer'),
        (8.0, 11.0, 0.3, 'F.Cu', 'A', 'wider'),
        (8.0, 11.0, 0.2, 'B.Cu', 'A', 'layer'),
        (8.0, 11.0, 0.2, 'F.Cu', 'B', 'net')], via % ('', 'v-full'))
    old = route._shove_old_items(
        path, now, [s for s in was.segments if s.uuid == 'cut'], [])
    got = {u for u in ('stay', 'left', 'longer', 'wider', 'layer', 'net',
                       'v-full', 'v-bare') if u in old}
    check(got == {'stay', 'left', 'v-full'}, f'old: {sorted(got)}')


def row11_fine_row(tmp):
    print('11. a pad of a fine row, off the raster of the other end')
    board = base._board
    # The search starts at the open pad the file names first: either end.
    for tag, r, dru, w, first in (
            ('fine', base.FINE, None, base.FINE['track'], 1),
            ('fine, turned', base.FINE, None, base.FINE['track'], 0),
            ('coarse', base.COARSE, base.DRU, 0.5, 1),
            ('coarse, turned', base.COARSE, base.DRU, 0.5, 0)):
        def row(_r, *_a, _c=r['clearance'], _w=w, _first=first):
            """Between its neighbours a track of A fits on the centre line of
            its pad only, 1 um of room at each side."""
            b = RoutingBoard()
            x, pitch = 20.0237, 0.1 + _c + _w / 2 + 0.001
            ends = [('U1', 20.0, 8.0, 'A'), ('U2', x, 22.0, 'A', 0.2, 0.8)]
            for e in ends if _first else ends[::-1]:
                b.pad(*e)
            for k, s in enumerate((-1, 1)):
                b.pad(f'U{3 + k}', x + s * pitch, 22.0, f'HOLD_{k}', sx=0.2,
                      sy=3.0)
            return b.text()
        base._board = row
        try:
            n, log, same, path = base._stage(tmp, r=r, dru=dru)
        finally:
            base._board = board
        check(n == 1 and not same, f'{tag}: closed {n} ({log.strip()[-160:]})')
        got = base._referee(path)
        if got is None:
            print(f'SKIP {tag}: no kicad-cli')
        else:
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


ART = """\
  (gr_rect (start 17 13) (end 23 17) (stroke (width 0.1) (type solid))
    (fill yes) (layer "F.Mask") (uuid "synth-art"))
"""


def row12_opening(tmp):
    print('12. two nets on one drawn mask opening')
    import kicad_oracle as ko
    import route
    import shove_escape as sh
    from kicad_parser import parse_kicad_pcb
    cli = ko.find_kicad_cli(warn=False)
    if not cli:
        print('SKIP: no kicad-cli')
        return
    for tag, r in (('fine', base.FINE), ('coarse', base.COARSE)):
        b = RoutingBoard(w=40, h=30)
        for x, n in ((18.2, 'A'), (21.8, 'B'), (30.0, 'C')):
            b.pad(f'U{n}1', x, 5.0, n)
            b.pad(f'U{n}2', x, 25.0, n)
            b.seg(x, 5.0, x, 25.0, n, w=r['track'])
        path = os.path.join(tmp, tag + '.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(b.text().replace('  (gr_rect', ART + '  (gr_rect', 1))
        with open(path[:-4] + '_pro', 'w', encoding='utf-8') as fh:
            json.dump(base._project(r), fh)
        found, nets, _o, where = route._shove_kicad_drc(path, path, cli)
        keys = [k for k in found if k[0] == 'solder_mask_bridge']
        check(len(keys) == 1 and len(keys[0]) == 2
              and {w[0] for w in where[keys[0]]} == {None}
              and nets[keys[0]] <= {'A', 'B'},
              f'{tag}: one finding, the opening\'s own: {keys}')
        if len(keys) != 1:
            continue
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        new = [sh.Seg(s.net_id, s.start_x, s.start_y, s.end_x, s.end_y,
                      s.width, 0) for s in pcb.segments]
        at = route._shove_on_openings(pcb, new)
        got = sorted(pcb.nets[o.net].name for o in at)
        check(got == ['A', 'B'],
              f'{tag}: both nets on it are at fault, whichever is named: {got}')


def row13_artwork(tmp):
    print('13. off the mask artwork')
    import route
    import shove_escape as sh
    real, board, stage = sh.changes, base._board, route._shove_escape_stage
    bds = []

    def spy(bd):
        bds.append(bd)
        return real(bd)
    sh.changes = spy
    base._board = lambda *a: board(*a).replace('  (gr_rect',
                                               ART + '  (gr_rect', 1)
    try:
        for keep in (True, False):
            def opted(*a, _keep=keep, **k):
                k['run_pcb'].board_info.mask_keepouts = _keep
                return stage(*a, **k)
            route._shove_escape_stage = opted
            for tag, r, dru in (('fine', base.FINE, None),
                                ('coarse', base.COARSE, base.DRU)):
                n, _log, same, path = base._stage(tmp, r=r, dru=dru)
                tag = f'{tag}, {"on" if keep else "--no-mask-keepouts"}'
                check(n == 1 and not same, f'{tag}: closed {n}')
                bd = bds[-1]
                net = next(i for i, p in bd.pcb.nets.items() if p.name == 'A')
                hit = [bool(bd.conflicts(sh.Seg(net, 18.0, 15.0, 22.0, 15.0,
                                                2 * r['track'], l)))
                       for l in (0, 1)]
                check(hit == [keep, False],
                      f'{tag}: a track on it refused, on F.Cu / B.Cu: {hit}')
                got = base._referee(path)
                if keep and got is not None:
                    check(got == (0, []),
                          f'{tag}: kicad-cli DRC (open, errors) {got}')
    finally:
        sh.changes, base._board = real, board
        route._shove_escape_stage = stage


def main():
    # the stand-ins for the DRCs note what they are asked: in this process
    import env_knobs
    env_knobs.CORES = 1
    rows = (row1_corner, row2_weld, row3_tolerance, row4_round_it, row5_mixed,
            row6_near, row7_hole, row8_joint, row9_masked,
            row10_old_items, row11_fine_row, row12_opening, row13_artwork)
    for n, row in enumerate(rows, 1):
        if not sys.argv[1:] or str(n) in sys.argv[1:]:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
