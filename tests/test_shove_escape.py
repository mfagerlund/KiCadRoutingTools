#!/usr/bin/env python3
"""Shove escape (shove_escape, route._shove_escape_stage): a pad walled in by
its neighbours' tracks is joined by moving the pieces of those tracks that are
in the way. Runs under --escalation board only (#2244).

The field case: scalenode-cm4, a 0.4 mm pitch connector whose pads were left
open behind a neighbour's track although the board's rules have room for all.

Rows:
  1. default path: under `fab` and `off` the stage closes none, the file is
     byte-identical and shove_escape is not even imported; route.py calls it
     behind the same gate; KICAD_SHOVE_ESCAPE=0 disables it under `board`.
  2. board: A walled in by B's track is joined, B stays whole, held copper is
     where it was, no temporary file stays.
  3. hostile (coarse) rules: the same board under limits twice as wide and a
     .kicad_dru that asks still more of one net. What is laid keeps to them.
  4. held copper round the far pad: nothing kept, file byte-identical.
  5. an exception inside the stage: file byte-identical, no temporary file.
  6. _tie: a path that ends on a pad's edge runs on to the pad's centre; not
     where that tie would come too near another net.
  7. KiCad's verdict: a rule the router does not grade (shortest track piece)
     refuses the result; so do a new finding, a connection lost elsewhere and
     no verdict at all; without kicad-cli the stage does not run.
  8. nets the run holds: one its --nets negates, one it matched itself.
  9. the user's files named like the stage's own stay; a failing last step
     leaves the board as it was.
 10. the run's failure lists and count after a closed net.
 11. the order: a pad that finds no way behind an earlier join is joined first
     in a second round, under fine and coarse rules; an order that leaves no
     fewer pads open is not taken, but the pads it left go first in the next.
 12. a fine row shut in on three sides: the net moved first lies across its
    neighbour's only exit until the neighbour goes first and that exit costs;
    clean under fine and coarse rules, and under the coarse ones not closed
    without that round.
 13. past a wide track whose axis is far away, under fine and coarse rules.
 14. a pour one join cuts in two is joined again and both joins stay; without
     that mending the join is given up and the other one kept, also where
     nothing but the pour is to blame. Fine and coarse rules.
 15. the same where both joins moved a track of the pour's net.
 16. the weld: ends that only overlap are joined, also two tracks of the board
     whose via went; thinner than the net's track only beside a thinner track
     and only where no board rule sets a minimum.
 17. loose copper of the pour's net goes, but none on a pad, on the pour or
     locked.
 18. a pad of the pour that is still off it after its join is tried again.
 19. a board that sets one track width on F.Cu and another on B.Cu, minimum and
     maximum, either one the wider, under fine and coarse rules: every new
     track has the width of its layer.
 20. the groups of joined copper, kept up to date, are those counted anew.
 21. pads every order leaves open are joined one by one from the start; where
    that joins no more, the board the orders kept stays.
 24. an order the check refuses for one of its joins is laid again without that
    join and kept, under fine and coarse rules.
 25. joins laid one by one are judged together: of three the one refused is
    found and taken back, the others stay, under fine and coarse rules.
  In rows 2, 3, 11 to 15, 18, 19, 21, 24 and 25 kicad-cli's own DRC under the board's project finds nothing
  open and nothing wrong (skipped, said so, where there is no kicad-cli).

    python3 tests/test_shove_escape.py [row number ...]
"""
import contextlib
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
os.environ['KICAD_SHOVE_AGAIN_JOINS'] = '0'      # the first lap's own rows
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import pair_exchange as px                                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


FINE = dict(clearance=0.15, track=0.2, via=0.5, drill=0.3, ring=0.1)
COARSE = dict(clearance=0.3, track=0.4, via=1.0, drill=0.5, ring=0.25)
DRU = '(version 1)\n(rule wide (condition "A.NetName == \'A\'") ' \
      '(constraint track_width (min 0.5mm)))\n'


def _board(r, wall_far=False, vias=False, twice=False, bar=0.0,
           gnd=False):
    """Two layers. HOLD: a held rectangle (x 10..30, y 5..25) on both. A: pads
    at (20, 8) and (20, 22). B: a track right under A's top pad and round it,
    on both layers, so that A has no exit without moving B. With `vias` B runs
    on F.Cu only and A's pads stand so near the rectangle that nothing passes
    behind them: one of the two nets has to change layer. `twice`: the same
    again beside it, with C for A and D for B (2: and once more, E and F).
    `bar`: held tracks this wide across A's way, on both layers. `gnd`: two
    pads joined by a pour across A's way, on F.Cu."""
    more = int(twice)
    b = RoutingBoard(w=40 + 40 * more, h=30)
    for k in range(more):
        x, n, m = 40.0 * (k + 1), 'CE'[k], 'DF'[k]
        b.pad(f'U{4 * k + 5}', x + 20.0, 8.0, n)
        b.pad(f'U{4 * k + 6}', x + 20.0, 22.0, n)
        b.pad(f'U{4 * k + 7}', x + 12.0, 10.0, m, tht=True, sx=1.6, sy=1.6)
        b.pad(f'U{4 * k + 8}', x + 28.0, 10.0, m, tht=True, sx=1.6, sy=1.6)
        for l in ('F.Cu', 'B.Cu'):
            b.seg(x + 12.0, 10.0, x + 28.0, 10.0, m, w=r['track'], layer=l)
            b.ring([(x + 10.0, 5.0), (x + 30.0, 5.0), (x + 30.0, 25.0),
                    (x + 10.0, 25.0)], f'HOLD{k + 2}_{l}', w=0.5, layer=l,
                   locked=True)
    b.pad('U1', 20.0, 6.0 if vias else 8.0, 'A')
    b.pad('U2', 20.0, 24.0 if vias else 22.0, 'A')
    b.pad('U3', 12.0, 10.0, 'B', tht=True, sx=1.6, sy=1.6)
    b.pad('U4', 28.0, 10.0, 'B', tht=True, sx=1.6, sy=1.6)
    for l in ('F.Cu', 'B.Cu'):
        if l == 'F.Cu' or not vias:
            b.seg(12.0, 10.0, 28.0, 10.0, 'B', w=r['track'], layer=l)
        b.ring([(10.0, 5.0), (30.0, 5.0), (30.0, 25.0), (10.0, 25.0)], 'HOLD_' + l,
               w=0.5, layer=l, locked=True)
        if wall_far:
            b.ring([(18.0, 20.0), (22.0, 20.0), (22.0, 24.0), (18.0, 24.0)],
                   'HOLD_FAR_' + l, w=0.5, layer=l, locked=True)
        if bar:
            b.seg(16.0, 15.0, 19.0, 15.0, 'HOLD_BAR_' + l, w=bar, layer=l,
                  locked=True)
    if gnd:
        b.pad('U21', 14.0, 16.0, 'GND', tht=True, sx=1.6, sy=1.6)
        b.pad('U22', 26.0, 16.0, 'GND', tht=True, sx=1.6, sy=1.6)
        b.items.append(
            f'  (zone (net {b.net("GND")}) (net_name "GND") (layer "F.Cu") '
            f'(uuid "{b._uid()}") (hatch edge 0.5) '
            f'(connect_pads yes (clearance {r["clearance"]})) '
            f'(min_thickness 0.25) (fill yes (thermal_gap 0.3) '
            f'(thermal_bridge_width 0.3)) (polygon (pts (xy 12 13) '
            f'(xy 28 13) (xy 28 19) (xy 12 19))))')
    return b.text()


def _row_board(r):
    """A row of three long pads P, Q, A side by side in a held U open at the
    top, held copper on B.Cu above it, so that each has to run straight up
    before it can change layer. The tracks of P and Q run to the right over
    A's way up to its far pad."""
    k = r['track'] / 0.2                       # everything grows with the rules
    b = RoutingBoard(w=16 * k, h=16 * k)

    def at(x, y):
        return (6 + x) * k, (12 + y) * k
    for i, n in enumerate('PQA'):
        b.pad(f'U{i + 1}', *at(0.5 * i, 0), n, sx=0.25 * k, sy=1.5 * k)
    b.pad('U4', *at(6.5, -1.5), 'P', sx=0.6 * k, sy=0.6 * k)
    b.pad('U5', *at(5, -0.6), 'Q', sx=0.6 * k, sy=0.6 * k)
    b.pad('U6', *at(1, -8), 'A', sx=0.6 * k, sy=0.6 * k)
    for n, pts in (('P', [(0, 0), (0, -1.5), (6.5, -1.5)]),
                   ('Q', [(0.5, 0), (0.5, -1.1), (5, -1.1), (5, -0.6)])):
        for p, q in zip(pts, pts[1:]):
            b.seg(*at(*p), *at(*q), n, w=r['track'])
    for l in ('F.Cu', 'B.Cu'):
        u = [at(-0.5, -0.7), at(-0.5, 1.2), at(1.5, 1.2), at(1.5, -0.6)]
        for p, q in zip(u, u[1:]):
            b.seg(*p, *q, 'HOLD_' + l, w=0.2 * k, layer=l, locked=True)
    b.seg(*at(-0.5, -1.4), *at(2, -1.4), 'HOLD_B.Cu', w=2 * k, layer='B.Cu',
          locked=True)
    return b.text()


def _project(r):
    return {'board': {'design_settings': {
        'rules': {'min_clearance': r['clearance'], 'min_track_width': r['track'],
                  'min_via_diameter': r['via'],
                  'min_through_hole_diameter': r['drill'],
                  'min_via_annular_width': r['ring'],
                  'min_hole_clearance': 0.25, 'min_hole_to_hole': 0.25,
                  'min_copper_edge_clearance': 0.5},
        # a footprint of a synthetic board is in no library
        'rule_severities': {'lib_footprint_issues': 'ignore'}}},
        'net_settings': {'classes': [{
            'name': 'Default', 'clearance': r['clearance'],
            'track_width': r.get('own', r['track']), 'via_diameter': r['via'],
            'via_drill': r['drill']}], 'meta': {'version': 4}},
        'meta': {'filename': 'b.kicad_pro', 'version': 3}}


def _stage(tmp, r=FINE, pol='board', dru=None, wall_far=False,
           vias=False, negated=(), twice=False, text=None):
    """(nets closed, log, file unchanged, path) of the stage on the board."""
    import route
    from design_rules import install_design_rules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    path = os.path.join(tmp, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text or _board(r, wall_far, vias, twice))
    with open(path[:-4] + '_pro', 'w', encoding='utf-8') as fh:
        json.dump(_project(r), fh)
    if dru:
        with open(path[:-4] + '_dru', 'w', encoding='utf-8') as fh:
            fh.write(dru)
    was = open(path, 'rb').read()
    px.opt_in_reset(pol)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        from fab_tiers import set_escalation_policy
        set_escalation_policy(pol)
        cfg = GridRouteConfig(track_width=r.get('own', r['track']), clearance=r['clearance'],
                              via_size=r['via'], via_drill=r['drill'],
                              layers=['F.Cu', 'B.Cu'])
        cfg.hole_to_hole_clearance = 0.25
        cfg.board_edge_clearance = 0.5
        run = parse_kicad_pcb(path)
        install_design_rules(cfg, path, run)
        from protected_nets import stash_hands_off
        stash_hands_off(run, negated)
        n = len(route._shove_escape_stage(path, cfg, project_from=path,
                                          run_pcb=run))
    return n, buf.getvalue(), open(path, 'rb').read() == was, path


def _left(tmp):
    return [os.path.basename(f) for f in glob.glob(os.path.join(tmp, '*.shove*'))]


def _copper(path):
    """[(net name, layer, width)] of the tracks, [(net, size, drill)] of the
    vias, set of the held items' geometry."""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    nm = {i: n.name for i, n in p.nets.items()}
    held = {(s.start_x, s.start_y, s.end_x, s.end_y, s.layer)
            for s in p.segments if nm.get(s.net_id, '').startswith('HOLD')}
    return ([(nm.get(s.net_id), s.layer, s.width) for s in p.segments],
            [(nm.get(v.net_id), v.size, v.drill) for v in p.vias], held)


def _referee(path):
    """kicad-cli's (open, errors) of the board under its project, or None."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    out = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error', '--refill-zones',
                    '-o', out, path], capture_output=True, timeout=120,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(out, encoding='utf-8') as fh:
        d = json.load(fh)
    return (len(d.get('unconnected_items', [])),
            sorted(v['type'] for v in d['violations']))


def _in_tmp(fn):
    tmp = tempfile.mkdtemp(prefix='shove-')
    try:
        return fn(tmp)
    finally:
        px.opt_in_reset('fab')
        shutil.rmtree(tmp, ignore_errors=True)


def row1_default_path(tmp):
    print('1. default path')
    sys.modules.pop('shove_escape', None)
    for pol in ('fab', 'off'):
        n, log, same, _p = _stage(tmp, pol=pol)
        check(n == 0 and same and 'Shove' not in log
              and 'shove_escape' not in sys.modules and not _left(tmp),
              f'{pol}: nothing ran, file byte-identical')
    os.environ['KICAD_SHOVE_ESCAPE'] = '0'
    try:
        n, log, same, _p = _stage(tmp)
        check(n == 0 and same and 'Shove' not in log,
              'board with KICAD_SHOVE_ESCAPE=0: nothing ran')
    finally:
        del os.environ['KICAD_SHOVE_ESCAPE']
    with open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8') as fh:
        src = fh.read()
    calls = re.findall(r'(?<!def )_shove_escape_stage\(', src)
    gated = re.findall(r'if _pxs2244\.opt_in\(\):\s+_nsh = set\('
                       r'_shove_escape_stage\(', src)
    check(len(calls) == 1 and len(gated) == 1,
          f'route.py: {len(calls)} call, {len(gated)} behind opt_in()')
    users = [f for f in glob.glob(os.path.join(ROOT, 'py_*', '**', '*.py'),
                                  recursive=True)
             if re.search(r'import shove_escape|from shove_escape',
                          open(f, encoding='utf-8').read())]
    check([os.path.basename(f) for f in users] == ['route.py'],
          f'imported by route.py only {users}')


def _closed(tmp, tag, r, dru, a_min, want_vias=False):
    n, log, same, path = _stage(tmp, r=r, dru=dru, vias=want_vias)
    check(n == 1 and not same and 'kept --' in log,
          f'{tag}: closed {n} ({log.strip()[-200:]})')
    segs, vias, held = _copper(path)
    with open(path + '.in.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(_board(r, vias=want_vias))
    check(held == _copper(path + '.in.kicad_pcb')[2], f'{tag}: held copper as it was')
    low = [s for s in segs if s[2] < (a_min if s[0] == 'A' else r['track']) - 1e-6]
    check(not low and any(s[0] == 'A' for s in segs),
          f'{tag}: no track under its net\'s minimum {low}')
    low = [v for v in vias if v[1] < r['via'] - 1e-6 or v[2] < r['drill'] - 1e-6]
    check(not low and bool(vias) == want_vias,
          f'{tag}: {len(vias)} via(s), none under the minimum {low}')
    check(not _left(tmp), f'{tag}: no temporary file {_left(tmp)}')
    got = _referee(path)
    if got is None:
        print(f'SKIP {tag}: no kicad-cli')
    else:
        check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def row2_board(tmp):
    print('2. board rules')
    _closed(tmp, 'board', FINE, None, FINE['track'])
    _closed(tmp, 'board, vias', FINE, None, FINE['track'], want_vias=True)


def row3_hostile(tmp):
    print('3. hostile rules')
    _closed(tmp, 'coarse', COARSE, DRU, 0.5)
    _closed(tmp, 'coarse, vias', COARSE, DRU, 0.5, want_vias=True)


def row4_held(tmp):
    print('4. held copper')
    n, log, same, _p = _stage(tmp, wall_far=True)
    check(n == 0 and same and not _left(tmp) and '1 open pad(s)' in log,
          f'nothing kept, byte-identical ({n}, {log.strip()[-120:]})')


def row5_exception(tmp):
    print('5. an exception')
    import shove_escape as sh
    real = sh.changes

    def boom(_bd):
        raise RuntimeError('boom')
    sh.changes = boom
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        sh.changes = real
    check(n == 0 and same and not _left(tmp) and 'boom' in log,
          f'byte-identical, said so ({n}, {log.strip()[-90:]})')


def row6_tie(_tmp):
    print('6. the tie to the pad centre')
    import types
    import shove_escape as sh
    pad = types.SimpleNamespace(layers={0}, r=0.0, x=0.0, y=0.0, polys=[
        [(-0.4, -0.1), (0.4, -0.1), (0.4, 0.1), (-0.4, 0.1)]])
    grp = [{'pads': [pad], 'segs': [], 'vias': []}]
    for tag, near, want in (('free', [], 1), ('blocked', ['x'], 0)):
        bd = types.SimpleNamespace(
            rules=types.SimpleNamespace(track=lambda *_n: 0.1), segs=[],
            conflicts=lambda _t, _near=near: _near)
        got = sh._tie(bd, 1, [('t', 0, [(0.4, 0.0), (0.4, 2.0)])], grp)
        ends = [(t.x2, t.y2) for t in got]
        check(ends == [(0.0, 0.0)] * want and bd.segs == got,
              f'{tag}: ties {ends}')


def row7_kicad(tmp):
    print("7. KiCad's verdict")
    from collections import Counter
    import kicad_oracle as ko
    import route
    if ko.find_kicad_cli(warn=False):
        n, log, same, _p = _stage(tmp, dru=(
            '(version 1)\n(rule long (constraint track_segment_length '
            '(min 50mm)))\n'))
        check(n == 0 and same and 'new track_segment_length' in log,
              f'a rule only KiCad grades: not kept ({log.strip()[-160:]})')
    none = (Counter(), {}, Counter({'A': 1}), {})
    bad = ('t', 'u1', 'u2')
    real, find = route._shove_kicad_drc, ko.find_kicad_cli
    ko.find_kicad_cli = lambda warn=True: 'kicad-cli'
    try:
        for tag, after, want in (
                ('clean', (Counter(), {}, Counter(), {}), 1),
                ('a new finding', (Counter({bad: 1}), {bad: {'B'}},
                                   Counter(), {}), 0),
                ('a pour cut elsewhere', (Counter(), {}, Counter({'GND': 1}), {}),
                 0),
                ('A still open', (Counter(), {}, Counter({'A': 1}), {}), 0),
                ('no verdict', None, 0)):
            route._shove_kicad_drc = lambda p, _f, _c, _a=after: (
                _a if '.shove-' in p else none)
            n, log, same, _p = _stage(tmp)
            check(n == want and same == (not want) and not _left(tmp),
                  f'{tag}: closed {n}')
        ko.find_kicad_cli = lambda warn=True: None
        n, log, same, _p = _stage(tmp)
        check(n == 0 and same and 'no kicad-cli' in log,
              'without kicad-cli: not run, said so')
    finally:
        route._shove_kicad_drc, ko.find_kicad_cli = real, find


def row8_held_by_the_run(tmp):
    print('8. nets the run holds')
    import protected_nets as pn
    n, log, same, _p = _stage(tmp, negated=('B',))
    check(n == 0 and same and '1 open pad(s)' in log, '--nets "!B": B stays')
    pn.note_protection_candidates({'B': 'match group'})
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        pn.consume_protection_candidates()
    check(n == 0 and same and '1 open pad(s)' in log,
          'B matched by this run: B stays')


def row9_files(tmp):
    print("9. the user's files, the last step")
    import route
    mine = [os.path.join(tmp, 'b.shove' + e) for e in ('.notes', '.kicad_pcb')]
    for f in mine:
        with open(f, 'w', encoding='utf-8') as fh:
            fh.write('mine')
    real = os.replace

    def full(*_a, **_k):
        raise OSError('no space left')
    route.os.replace = full
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        route.os.replace = real
    check(n == 0 and same and 'no space left' in log,
          f'last step fails: board as it was ({log.strip()[-90:]})')
    check(sorted(_left(tmp)) == ['b.shove.kicad_pcb', 'b.shove.notes']
          and all(open(f, encoding='utf-8').read() == 'mine' for f in mine),
          f'only the user\'s files are left {_left(tmp)}')


def row10_settle(_tmp):
    print('10. the failure lists')
    from route import _shove_settle
    n1, i1, n2, i2 = ['A', 'C'], [1, 3], ['D'], [4]
    mp = [{'net_name': 'A', 'net_id': 1}, {'net_name': 'E', 'net_id': 5}]
    got = _shove_settle({1, 9}, [(n1, i1), (n2, i2)], mp)
    check(got == 1 and (n1, i1, n2, i2) == (['C'], [3], ['D'], [4])
          and [m['net_id'] for m in mp] == [5],
          'A (1) leaves both lists and counts once; 9, not of this run, does '
          'not count')


def row11_order(tmp):
    print('11. the order')
    import route
    import shove_escape as sh
    real = sh.close

    def stub(stuck):
        def close(bd, net, pads, name=str, **kw):
            # `net` has no way once all the nets it is stuck behind have one
            if set(stuck.get(name(net), '-')) <= {name(s.net) for s in bd.segs}:
                return False
            return real(bd, net, pads, name, **kw)
        return close
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            sh.close = stub({'C': 'A'})
            n, log, same, path = _stage(tmp, r=r, twice=True)
            check(n == 2 and not same and 'again with 1 of them first' in log
                  and '2 pad(s) joined' in log and not _left(tmp),
                  f'{tag}: C first, both closed ({n}, {log.strip()[-160:]})')
            got = _referee(path)
            if got is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(got == (0, []),
                      f'{tag}: kicad-cli DRC (open, errors) {got}')
            # E behind A, C behind A and E: A C E leaves E, E A C leaves C,
            # C E A closes all three
            sh.close = stub({'E': 'A', 'C': 'AE'})
            n, log, same, path = _stage(tmp, r=r, twice=2)
            check(n == 3 and not same and 'leaves 1 or more open' in log
                  and log.count('of them first') == 2 and not _left(tmp),
                  f'{tag}: the pads of both orders first, all three closed '
                  f'({n}, {log.strip()[-160:]})')
            got = _referee(path)
            if got is not None:
                check(got == (0, []),
                      f'{tag}: three, kicad-cli DRC (open, errors) {got}')
        sh.close = stub({'C': 'A', 'A': 'C'})
        n, log, same, _p = _stage(tmp, twice=True)
        check(n == 1 and not same and 'leaves 1 or more open' in log
              and 'Net' not in log.split('kept --')[-1],
              f'no better order: the first stays ({n}, {log.strip()[-160:]})')
        nets = {s[0] for s in _copper(_p)[0]}
        check('A' in nets and 'C' not in nets, f'A joined, C open {sorted(nets)}')
        # The other orders come after a kept result, and only replace it
        # with one that passes the same checks.
        import kicad_oracle as ko
        from collections import Counter
        kd, find = route._shove_kicad_drc, ko.find_kicad_cli
        fine = (Counter(), {}, Counter(), {})
        bad = ('t', 'u1', 'u2')
        new = (Counter({bad: 1}), {bad: {'A', 'C'}}, Counter(), {})
        ko.find_kicad_cli = lambda warn=True: 'kicad-cli'
        sh.close = stub({'C': 'A'})
        try:
            for tag, verdicts, want, rounds in (
                    ('first result refused: no other order', [new], 0, 0),
                    ('better order refused: the first stays',
                     [fine, new], 1, 1),  # (A one by one: no more, unasked)
                    ('better order fails: the first stays', [fine, OSError],
                     1, 1),
                    ('better order passes: taken', [fine, fine], 2, 1)):
                left = list(verdicts)

                def drc(p, _f, _c):
                    if '.shove-' not in p:
                        return fine
                    got = left.pop(0)
                    if got is OSError:
                        raise OSError('no space left')
                    return got
                route._shove_kicad_drc = drc
                n, log, same, _p = _stage(tmp, twice=True)
                nets = {s[0] for s in _copper(_p)[0]}
                check(n == want and same == (not want) and not left
                      and log.count('of them first') == rounds
                      and ('A' in nets, 'C' in nets) == (want > 0, want > 1)
                      and not _left(tmp),
                      f'{tag} ({n}, {log.strip()[-160:]})')
        finally:
            route._shove_kicad_drc, ko.find_kicad_cli = kd, find
        # C has no way on any board: tried first once, nothing after it
        calls, none = [], stub({'C': ''})

        def counted(bd, net, *a, **kw):
            calls.append(net)
            return none(bd, net, *a, **kw)
        sh.close = counted
        n, log, same, _p = _stage(tmp, twice=2)
        check(n == 2 and not same and len(calls) == 4,
              f'a pad no order helps costs one more try ({n}, {len(calls)})')
    finally:
        sh.close = real


def row12_exit_lane(tmp):
    print('12. the way out of a fine row')
    import shove_escape as sh
    real = sh._close
    sh._close = lambda *a: (real(*a)[0], False)          # the first round only
    try:
        n, log, same, _p = _stage(tmp, r=COARSE, text=_row_board(COARSE))
    finally:
        sh._close = real
    check(n == 0 and same and 'Q no path after cuts of P, Q' in log,
          f'coarse: no way in the order of the cuts ({n}, {log.strip()[-160:]})')
    for tag, r in (('fine', FINE), ('coarse', COARSE)):
        n, log, same, path = _stage(tmp, r=r, text=_row_board(r))
        check(n == 1 and not same and not _left(tmp)
              and (r is FINE or 'order changed' in log),
              f'{tag}: closed ({n}, {log.strip()[-160:]})')
        got = _referee(path)
        if got is None:
            print(f'SKIP {tag}: no kicad-cli')
        else:
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def row13_wide_track(tmp):
    """A hugs the end of a wide held track at the board's minimum width and is
    then widened towards its class's: only the exact check sees the track,
    whose axis is far away."""
    print('13. past a wide track')
    import shove_escape as sh
    real = sh.Board.near
    for tag, r in (('fine', dict(FINE, own=0.4)), ('coarse', dict(COARSE, own=0.8))):
        text = _board(r, bar=3.03)
        sh.Board.near = lambda *a: sh.NEAR             # an axis within 1 mm only
        try:
            n, log, _same, _p = _stage(tmp, r=r, text=text)
        finally:
            sh.Board.near = real
        check(n == 0 and 'segment-segment' in log,
              f'{tag}: refused when the exact check looks 1 mm ({n}, '
              f'{log.strip()[-160:]})')
        n, log, same, path = _stage(tmp, r=r, text=text)
        check(n == 1 and not same and not _left(tmp),
              f'{tag}: closed ({n}, {log.strip()[-160:]})')
        got = _referee(path)
        if got is None:
            print(f'SKIP {tag}: no kicad-cli')
        else:
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def _pour_case(tmp, tag, r, want, said):
    """Row 14's board: `want` = (pads joined, nets with track, opens left)."""
    n, log, same, path = _stage(tmp, r=r, text=_board(r, twice=True, gnd=True))
    nets = {s[0] for s in _copper(path)[0]} & {'A', 'C'}
    check(n == want[0] and not same and nets == want[1] and said in log
          and not _left(tmp),
          f'{tag}: joined {n}, {sorted(nets)} ({log.strip()[-160:]})')
    got = _referee(path)
    if got is None:
        print(f'SKIP {tag}: no kicad-cli')
    else:
        check(got == (want[2], []),
              f'{tag}: kicad-cli DRC (open, errors) {got}')


def row14_cut_pour(tmp):
    """A's way down cuts the pour that joins two GND pads, which nothing else
    joins; C's way beside it cuts nothing."""
    print('14. a pour cut by one join')
    import routing_defaults as rd
    import shove_escape as sh
    real, rounds = sh.nearest, rd.SHOVE_MEND_ROUNDS
    for tag, r in (('fine', FINE), ('coarse', COARSE)):
        _pour_case(tmp, f'{tag}, mended', r, (2, {'A', 'C'}, 0), '')
        rd.SHOVE_MEND_ROUNDS = 0
        try:
            _pour_case(tmp, f'{tag}, not mended', r, (1, {'C'}, 1), 'GND worse')
            sh.nearest = lambda *a: []         # only the pour to blame
            _pour_case(tmp, f'{tag}, one by one', r, (1, {'C'}, 1),
                       'GND worse')
        finally:
            sh.nearest, rd.SHOVE_MEND_ROUNDS = real, rounds


def row15_moved_pour(tmp):
    """Row 14 with GND among the nets both joins moved, as a ground track in
    the way is on a real board."""
    print('15. a pour both joins moved, cut by one')
    import routing_defaults as rd
    import shove_escape as sh
    real, rounds = sh.close, rd.SHOVE_MEND_ROUNDS

    def close(bd, i, pads, *a, **k):
        ok = real(bd, i, pads, *a, **k)
        bd.moved = list(bd.moved) + [n for n, o in bd.pcb.nets.items()
                                     if o.name == 'GND']
        return ok
    sh.close = close
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            rd.SHOVE_MEND_ROUNDS = rounds
            _pour_case(tmp, f'{tag}, mended', r, (2, {'A', 'C'}, 0), '')
            rd.SHOVE_MEND_ROUNDS = 0
            _pour_case(tmp, f'{tag}, not mended', r, (1, {'C'}, 1), 'GND worse')
    finally:
        sh.close, rd.SHOVE_MEND_ROUNDS = real, rounds


def row16_weld(_tmp):
    """Ends that only overlap by their round caps are joined end to end."""
    print('16. the weld')
    import types
    import shove_escape as sh
    S = sh.Seg

    def weld(segs, floor=0.0, block=lambda s: False):
        bd = types.SimpleNamespace(
            rules=sh.Rules(*[0.2] * 7, floor_of={1: floor}),
            segs=sh._Items(segs), vias=sh._Items(), layers=['F', 'B'],
            conflicts=lambda s: ['x'] if block(s) else [])
        sh._weld(bd, 1)
        return [(round(s.x1, 3), round(s.y1, 3), round(s.x2, 3),
                 round(s.y2, 3), s.w) for s in bd.segs[len(segs):]]
    old = object()
    a = S(1, 0, 0, 0, 5, 0.127, 0, orig=old)
    b = S(1, -2, 1.55, 0, -0.05, 0.2, 0, orig=old)
    got = weld([a, b])
    check(len(got) == 1 and {got[0][:2], got[0][2:4]} == {(0, 0), (0, -0.05)},
          f'two tracks of the board whose via was cut away: {got}')
    side = S(1, -2, 2, 0, 2, 0.2, 0, orig=old)
    check(weld([a, side]) == [], "a track of the board that ends on another's "
          'side is left alone')
    # a new piece whose own next piece is nearer than the track it overlaps
    n1 = S(1, 0, -0.05, -0.02, -0.07, 0.2, 0, new=True)
    n2 = S(1, -0.02, -0.07, -3, -3, 0.2, 0, new=True)
    got = weld([a, n1, n2])
    check(any((0, 0) in (g[:2], g[2:4]) for g in got),
          f'beside its own short piece: {got}')
    thick = lambda s: s.w > 0.15
    n3 = S(1, -2, -2, 0, -0.05, 0.2, 0, new=True)
    got = weld([a, n3], block=thick)
    check([g[4] for g in got] == [0.127],
          f'no room, no minimum on the board: as thin as its neighbour {got}')
    got = weld([a, n3], floor=0.2, block=thick)
    check(got == [], f'no room, the board sets a minimum: none {got}')
    # every later weld of the net finds its own piece again: one is enough
    bd = types.SimpleNamespace(
        rules=sh.Rules(*[0.2] * 7), vias=sh._Items(), layers=['F', 'B'],
        conflicts=lambda s: [], segs=sh._Items([
            S(1, 0, 0, 0, 5, 0.2, 0, orig=old),
            S(1, 0.08, 2, 3, 2, 0.2, 0, new=True)]))
    n = []
    for _ in range(6):
        sh._weld(bd, 1)
        n.append(len(bd.segs))
    check(n == [n[0]] * 6 and n[0] > 2,
          f'welded six times, tracks after each: {n}')


def row17_loose(_tmp):
    """Copper of the pour's net that a cut left on no pad and no pour goes."""
    print('17. loose copper of the pour')
    import types
    import shove_escape as sh
    S = sh.Seg

    def left(pour=False, pads=(), locked=False):
        s = S(1, 0, 0, 1, 0, 0.2, 0, locked=locked)
        bd = types.SimpleNamespace(segs=sh._Items([s]), vias=sh._Items())
        bd.groups = lambda _n: [dict(pour=pour, pads=list(pads),
                                     segs=list(bd.segs), vias=[])]
        return sh.drop_loose(bd, [1]), len(bd.segs)
    for tag, kw, want in (('loose', {}, (True, 0)),
                          ('on the pour', {'pour': True}, (False, 1)),
                          ('on a pad', {'pads': ['p']}, (False, 1)),
                          ('locked', {'locked': True}, (False, 1))):
        got = left(**kw)
        check(got == want, f'{tag}: {got}')


def row18_again(tmp):
    """Row 14 where the first join of a cut-off GND pad does not hold: a net
    moved for it cuts the pour anew."""
    print('18. a mended pad that is off again')
    import shove_escape as sh
    real = sh.close
    for tag, r in (('fine', FINE), ('coarse', COARSE)):
        idle = []

        def close(bd, i, pads, *a, **k):
            if bd.pcb.nets[i].name == 'GND' and \
                    not any(b is bd for b in idle):    # once on each board
                idle.append(bd)
                return True
            return real(bd, i, pads, *a, **k)
        sh.close = close
        try:
            _pour_case(tmp, tag, r, (2, {'A', 'C'}, 0), '')
        finally:
            sh.close = real
        check(bool(idle), f'{tag}: the first join did nothing')


def _plug_board(r):
    """A card edge: four fingers of J1 on F.Cu, 1.4 mm short of the bottom
    edge. A's pads stand beside it, their straight way under the fingers'
    outer ends; C's pads far from it."""
    b = RoutingBoard(w=40, h=30)
    pads = ''.join(
        f'    (pad "{i + 1}" connect rect (at {x} 0) (size 1.5 6) '
        f'(layers "F.Cu" "F.Mask") (net {b.net(n)} "{n}") (uuid "{b._uid()}"))\n'
        for i, (x, n) in enumerate(zip((-3.75, -1.25, 1.25, 3.75), 'FGHI')))
    b.items.append(
        f'  (footprint "synth:Plug" (layer "F.Cu") (uuid "{b._uid()}") '
        f'(at 20 25.6)\n    (property "Reference" "J1" (at 0 -4 0) '
        f'(layer "F.SilkS") (uuid "{b._uid()}")\n      (effects (font '
        f'(size 0.5 0.5) (thickness 0.1))))\n'
        f'    (attr exclude_from_pos_files board_only)\n{pads}  )')
    b.pad('U1', 12.0, 28.9, 'A')
    b.pad('U2', 28.0, 28.9, 'A')
    b.pad('U3', 10.0, 5.0, 'C')
    b.pad('U4', 30.0, 5.0, 'C')
    return b.text()


def _plug_case(tmp, tag, r, want, said, none=False):
    """The stage on it: `want` = the nets joined, `said` in the log or, with
    `none`, not."""
    n, log, _same, path = _stage(tmp, r=r, text=_plug_board(r))
    nets = {s[0] for s in _copper(path)[0]} & {'A', 'C'}
    check(n == len(want) and nets == want and (said in log) != none
          and not _left(tmp),
          f'{tag}: joined {n}, {sorted(nets)} ({log.strip()[-200:]})')
    got = _referee(path)
    if got is None:
        print(f'SKIP {tag}: no kicad-cli')
    else:
        check(got == (2 - len(want), []),
              f'{tag}: kicad-cli DRC (open, errors) {got}')


def row19_fingers(tmp):
    """The stage's own search keeps out of a card edge's finger strip, which
    no rule area of the file draws and check_drc grades."""
    print('19. round a finger strip')
    for tag, r in (('fine', FINE), ('coarse', COARSE)):
        _plug_case(tmp, tag, r, {'A', 'C'}, 'keepout', none=True)


def row20_blame(tmp):
    """Row 19 with the search blind to the strip, and A among the nets C's
    join moved: only the join that laid the copper in the strip is dropped."""
    print('20. the join that laid it is blamed')
    import shove_escape as sh
    real, areas = sh.close, sh.derive_mating_keepouts

    def close(bd, i, pads, *a, **k):
        ok = real(bd, i, pads, *a, **k)
        if bd.pcb.nets[i].name == 'C':
            bd.moved = list(bd.moved) + [n for n, o in bd.pcb.nets.items()
                                         if o.name == 'A']
        return ok
    sh.close, sh.derive_mating_keepouts = close, lambda _pcb: []
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            _plug_case(tmp, tag, r, {'C'}, 'keepout')
    finally:
        sh.close, sh.derive_mating_keepouts = real, areas


def row21_width_per_layer(tmp):
    """A or B has to change layer, and each layer has a width of its own."""
    print('21. a width per layer')
    for tag, r in (('fine', FINE), ('coarse', COARSE)):
        thin, wide = r['track'], round(r['track'] * 1.7, 3)
        for front, back in ((wide, thin), (thin, wide)):
            dru = '(version 1)\n' + ''.join(
                f'(rule {l[0]} (layer "{l}") (condition "A.NetName == \'A\' || '
                f'A.NetName == \'B\'") (constraint track_width (min {w}mm) '
                f'(max {w}mm)))\n' for l, w in (('F.Cu', front), ('B.Cu', back)))
            n, log, same, path = _stage(
                tmp, r=dict(r, own=wide), dru=dru,
                text=_board(dict(r, track=front), vias=True))
            t = f'{tag}, F.Cu {front}, B.Cu {back}'
            check(n == 1 and not same and not _left(tmp),
                  f'{t}: closed ({n}, {log.strip()[-160:]})')
            got = {(l, w) for m, l, w in _copper(path)[0] if m in ('A', 'B')}
            check(got == {('F.Cu', front), ('B.Cu', back)}, f'{t}: {got}')
            got = _referee(path)
            if got is None:
                print(f'SKIP {t}: no kicad-cli')
            else:
                check(got == (0, []), f'{t}: kicad-cli DRC (open, errors) {got}')


def _touch(a, b):
    """Whether two items (0, Seg) or (1, Via) touch, asked one by one."""
    import shove_escape as sh
    (ka, a), (kb, b) = sorted((a, b), key=lambda o: o[0])
    if kb == 0:
        return a.layer == b.layer and sh._seg_seg(
            (a.x1, a.y1, a.x2, a.y2), (b.x1, b.y1, b.x2, b.y2)) \
            < (a.w + b.w) / 2 - sh.EPS
    if ka == 0:
        return sh._pt_seg(b.x, b.y, a.x1, a.y1, a.x2, a.y2) \
            < (a.w + b.size) / 2 - sh.EPS
    return math.hypot(a.x - b.x, a.y - b.y) < (a.size + b.size) / 2 - sh.EPS


def row22_groups(_tmp):
    """Board.groups gives the groups, in the order, a plain search finds."""
    print('22. connected groups')
    import random
    import shove_escape as sh
    rnd = random.Random(1)
    sizes = set()
    for _ in range(20):
        segs = []
        for _k in range(60):
            x, y = rnd.uniform(0, 7), rnd.uniform(0, 7)
            segs.append(sh.Seg(1, x, y, x + rnd.uniform(-2, 2),
                               y + rnd.uniform(-2, 2), 0.2, rnd.randrange(2)))
        vias = [sh.Via(1, rnd.uniform(0, 7), rnd.uniform(0, 7), 0.5, 0.3)
                for _k in range(8)]
        items = [(0, s) for s in segs] + [(1, v) for v in vias]
        left, want = list(range(len(items))), []
        while left:
            group, edge = set(), [left[0]]
            while edge:
                i = edge.pop()
                group.add(i)
                left.remove(i) if i in left else None
                edge += [j for j in left if j not in edge
                         and _touch(items[i], items[j])]
            want.append([id(items[i][1]) for i in sorted(group)])
        bd = object.__new__(sh.Board)
        bd.segs, bd.vias, bd.pads = segs, vias, []
        bd.pours, bd.grouped = {}, {}
        got = [[id(o) for o in g['segs'] + g['vias']]
               for g in bd.groups(1)]
        sizes.add(len(want))
        if got != want:
            check(False, f'{len(got)} groups, a plain search {len(want)}')
            return
    check(len(sizes) > 3, f'20 random nets, {min(sizes)}-{max(sizes)} groups')


def row23_from_the_start(tmp):
    """Two orders leave one pad open each; one by one from the start joins
    both, or joins no more than the orders did."""
    print('23. one by one after the orders')
    import shove_escape as sh
    real = sh.close
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            for boards, want in ((2, 2), (9, 1)):
                seen = []        # the boards the orders and the retry built

                def close(bd, net, pads, name=str, **kw):
                    if not any(b is bd for b in seen):
                        seen.append(bd)
                    other = {'A': 'C', 'C': 'A'}.get(name(net))
                    if len(seen) <= boards and other in {
                            name(s.net) for s in bd.segs}:
                        return False
                    return real(bd, net, pads, name, **kw)
                sh.close = close
                n, log, same, path = _stage(tmp, r=r, twice=True)
                check(n == want and not same and len(seen) == 3
                      and 'from the start, one by one' in log
                      and ('no more joined that way' in log) == (want == 1)
                      and f'{want} pad(s) joined' in log.split('kept --')[-1]
                      and not _left(tmp),
                      f'{tag}: {want} joined ({n}, {log.strip()[-200:]})')
                nets = {s[0] for s in _copper(path)[0]} & {'A', 'C'}
                check(nets == ({'A', 'C'} if want == 2 else {'A'}),
                      f'{tag}: the board holds {sorted(nets)}')
                got = _referee(path)
                if got is None:
                    print(f'SKIP {tag}: no kicad-cli')
                else:
                    check(got == (2 - want, []),
                          f'{tag}: kicad-cli DRC (open, errors) {got}')
    finally:
        sh.close = real


def row24_order_repaired(tmp):
    print('24. an order the check refuses for one of its joins')
    import route
    import shove_escape as sh
    from collections import Counter
    real, kd = sh.close, route._shove_kicad_drc
    fine = (Counter(), {}, Counter(), {})
    bad = ('t', 'u1', 'u2')
    new = (Counter({bad: 1}), {bad: {'E'}}, Counter(), {})

    def close(bd, net, pads, name=str, **kw):
        # C and E have no way once A has one
        if name(net) in 'CE' and 'A' in {name(s.net) for s in bd.segs}:
            return False
        return real(bd, net, pads, name, **kw)
    sh.close = close
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            # A alone; C E A, refused for E; C A
            left = [fine, new, fine]

            def drc(p, _f, _c):
                return left.pop(0) if '.shove-' in p and '.was.' not in p \
                    else fine
            route._shove_kicad_drc = drc
            n, log, same, path = _stage(tmp, r=r, twice=2)
            route._shove_kicad_drc = kd
            nets = {s[0] for s in _copper(path)[0]} & {'A', 'C', 'E'}
            check(n == 2 and not same and not left and nets == {'A', 'C'}
                  and 'again without 1 of 3 pad(s)' in log
                  and not _left(tmp),
                  f'{tag}: C and A stay, E is left out ({n}, {sorted(nets)}, '
                  f'{log.strip()[-200:]})')
            got = _referee(path)
            if got is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(got == (1, []),
                      f'{tag}: kicad-cli DRC (open, errors) {got}')
    finally:
        sh.close, route._shove_kicad_drc = real, kd


def row25_judged_together(tmp):
    print('25. one by one, judged together: the refused join in the middle')
    import route
    import shove_escape as sh
    from collections import Counter
    real, kd = sh.close, route._shove_kicad_drc
    fine = (Counter(), {}, Counter(), {})
    bad = ('t', 'u1', 'u2')
    new = (Counter({bad: 1}), {bad: {'C'}}, Counter(), {})
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            seen, asked = [], []

            def close(bd, net, pads, name=str, **kw):
                if not any(b is bd for b in seen):
                    seen.append(bd)
                # one of the three an order; from the start (last) all
                if len(seen) < 4 and {'A', 'C', 'E'} - {name(net)} & {
                        name(s.net) for s in bd.segs}:
                    return False
                return real(bd, net, pads, name, **kw)

            def drc(p, _f, _c):
                if '.shove-' not in p or '.was.' in p:
                    return fine
                nets = {s[0] for s in _copper(p)[0]} & {'A', 'C', 'E'}
                asked.append(''.join(sorted(nets)))
                return new if {'A', 'C'} <= nets else fine
            sh.close, route._shove_kicad_drc = close, drc
            n, log, same, path = _stage(tmp, r=r, twice=2)
            sh.close, route._shove_kicad_drc = real, kd
            nets = {s[0] for s in _copper(path)[0]} & {'A', 'C', 'E'}
            check(n == 2 and not same and nets == {'A', 'E'}
                  and log.count('alone not kept') == 1
                  and asked[-4:] == ['ACE', 'A', 'AC', 'AE']
                  and not _left(tmp),
                  f'{tag}: A and E stay, C is taken back ({n}, '
                  f'{sorted(nets)}, {asked}, {log.strip()[-200:]})')
            got = _referee(path)
            if got is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(got == (1, []),
                      f'{tag}: kicad-cli DRC (open, errors) {got}')
    finally:
        sh.close, route._shove_kicad_drc = real, kd


def row26_cores(tmp):
    print('26. searched ahead on six cores: the copper and the log of one')
    import re
    import env_knobs
    import par
    was = env_knobs.CORES, env_knobs.PAR_CHECK
    forks = hasattr(os, 'fork') and hasattr(os, 'memfd_create')
    try:
        for tag, r in (('fine', FINE), ('coarse', COARSE)):
            got = {}
            for cores, again in ((1, False), (6, False), (6, True)):
                env_knobs.CORES, env_knobs.PAR_CHECK = cores, again
                par.leaf_reset()
                # a folder each: some notes are printed once per board
                own = os.path.join(tmp, f'{tag}{cores}{again}')
                os.mkdir(own)
                n, log, _same, path = _stage(own, r=r, twice=2, wall_far=True)
                said = dict(par._SAID)
                got[cores, again] = (n, _geometry(path),
                                     re.sub(r'[0-9.]+ s\b', '', log))
                check(said['calls'] > 0 and said['wrong'] == 0
                      and (said['ahead'] > 0) == (cores > 1 and forks)
                      and (said['aside'] > 3) == (cores > 1 and forks)
                      and not par._ASIDE,
                      f'{tag}, {cores} core(s), check {again}: {said}')
                check(not _left(own), 'no file left')
            check(got[1, False][0] == 2
                  and all(g == got[1, False] for g in got.values()),
                  f'{tag}: the same copper and log, '
                  f'{got[1, False][0]} nets closed')
            ref = _referee(path)
            if ref is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(ref == (1, []),
                      f'{tag}: kicad-cli DRC (open, errors) {ref}')
    finally:
        env_knobs.CORES, env_knobs.PAR_CHECK = was


def _geometry(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    return ([(s.net_id, s.layer, s.width, s.start_x, s.start_y, s.end_x,
              s.end_y) for s in p.segments],
            [(v.net_id, v.x, v.y, v.size, v.drill) for v in p.vias])


def main():
    rows = (row1_default_path, row2_board, row3_hostile, row4_held,
                row5_exception, row6_tie, row7_kicad, row8_held_by_the_run,
                row9_files, row10_settle, row11_order,
                row12_exit_lane, row13_wide_track, row14_cut_pour,
                row15_moved_pour, row16_weld, row17_loose, row18_again,
                row19_fingers, row20_blame, row21_width_per_layer,
                row22_groups, row23_from_the_start,
                row24_order_repaired, row25_judged_together,
                row26_cores)
    want = set(sys.argv[1:])            # row numbers; none = all
    import env_knobs
    cores = env_knobs.CORES
    for n, row in enumerate(rows, 1):
        if not want or str(n) in want:
            # a stand-in for KiCad's DRC that counts its calls does so here
            env_knobs.CORES = 1 if n in (11, 24, 25) else cores
            _in_tmp(row)
    print(f'\n{len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
