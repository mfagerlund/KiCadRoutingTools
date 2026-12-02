#!/usr/bin/env python3
"""Shared-blocker lap: a routed net that several open nets all name as the
copper in their way is ripped, the open nets are routed, and the blocker is
routed again after them (shared_blocker.py, route._shared_blocker_lap).

The rip ladder ranks blockers per failing net, so a net that blocks many
others without being the worst blocker of any one is never ripped, and the
reconciliation laps may not touch copper they did not lay.

Rows:
  1. unit: merge_open keeps the blockers of earlier laps, drops a target a
     lap closed, and leaves targets the lap was not given.
  2. unit: shared_blockers reports a blocker named by MIN_SHARERS open
     targets or more, most sharers first; fewer sharers is not one; a target
     is never its own sharer.
  3. the lap: three nets cross a board left to right and one routed net runs
     top to bottom between their pads on the only layer. The lap rips it,
     routes the three, routes it around them and keeps the board: no open
     connection left.
  4. the lap keeps nothing when the targets cannot close anyway (their far
     pads walled by locked copper): the file is byte-identical.
  5. the lap skips a blocker the step may not rip (the rip filter drops
     it): nothing stripped, the file byte-identical.
  6. the lap is opt-in: without KICAD_SHARED_BLOCKER_LAP=1 it does nothing.

    python3 tests/test_NNNN_shared_blocker_lap.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import shared_blocker as sb                                     # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []
ROWS_Y = (11.0, 15.0, 19.0)
NAMES = ('/A', '/B', '/C')


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def row1_merge_open():
    acc = {}
    sb.merge_open(acc, ['/A', '/B', '/C'], {
        '/A': {'boxed_in': False, 'blockers': ['/X']},
        '/B': {'boxed_in': False, 'blockers': ['/X', '/Y']}})
    check(sorted(acc) == ['/A', '/B'], 'lap 1: /C closed, /A and /B open')
    sb.merge_open(acc, ['/B'], {'/B': {'boxed_in': True, 'blockers': ['/Z']}})
    check(acc['/A']['blockers'] == ['/X'], 'lap 2 (subset): /A kept')
    check(acc['/B']['blockers'] == ['/X', '/Y', '/Z'] and acc['/B']['boxed_in'],
          'lap 2: /B keeps earlier blockers and adds the new one')
    sb.merge_open(acc, ['/A', '/B'], {})
    check(acc == {}, 'lap 3: both closed')
    check(sb.merge_open({}, ['/A'], None) == {}, 'no verdict: nothing open')


def row2_shared_blockers():
    tlo = {'/A': {'blockers': ['/X', '/Y']},
           '/B': {'blockers': ['/Y', '/X']},
           '/C': {'blockers': ['/X']},
           '/X': {'blockers': ['/X', '/Y']}}
    got = sb.shared_blockers(tlo)
    check(got == [('/X', ['/A', '/B', '/C']), ('/Y', ['/A', '/B', '/X'])],
          f'most sharers first, no self-sharer {got}')
    check(sb.shared_blockers({'/A': {'blockers': ['/X']},
                              '/B': {'blockers': ['/X']}}) == [],
          'two sharers is below the threshold')
    check(sb.shared_blockers({}) == [] and sb.shared_blockers(None) == [],
          'nothing open: no blocker')
    check(sb.open_connections([1, 3, 2, 0]) == 3, 'opens from island counts')


def _board(wall=False):
    """/A /B /C: a pad at x 10 and one at x 30 on three rows, unrouted. /X:
    pads at (20, 4) and (20, 26) joined by a straight track between the
    rows' pads. F.Cu is the only routing layer, so the three cannot pass /X;
    with /X gone they run straight and /X fits around their ends."""
    b = RoutingBoard(w=40, h=30)
    for nm, y in zip(NAMES, ROWS_Y):
        b.pad('L' + nm[1:], 10.0, y, nm)
        b.pad('R' + nm[1:], 30.0, y, nm)
    b.pad('XT', 20.0, 4.0, '/X')
    b.pad('XB', 20.0, 26.0, '/X')
    b.seg(20.0, 4.0, 20.0, 26.0, '/X', w=0.25)
    if wall:
        for y in ROWS_Y:
            b.ring([(28.8, y - 1.2), (31.2, y - 1.2), (31.2, y + 1.2),
                    (28.8, y + 1.2)], 'WALL', w=0.3, locked=True)
    return b.text()


def _run_lap(text, tmp, filter_names=lambda c: list(c), env='1'):
    import route
    path = os.path.join(tmp, 'rows.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    before = open(path, 'rb').read()
    if not hasattr(route, '_shared_blocker_lap'):
        return None, '', before, before, path, []
    open_targets = {nm: {'boxed_in': False, 'blockers': ['/X']}
                    for nm in NAMES}
    route.batch_route._targets_left_open = dict(open_targets)
    route.batch_route._victims_left_open = None
    rk = dict(grid_step=0.1, track_width=0.25, clearance=0.2,
              layers=['F.Cu'], via_size=0.6, via_drill=0.3)
    old = os.environ.get('KICAD_SHARED_BLOCKER_LAP')
    if env is None:
        os.environ.pop('KICAD_SHARED_BLOCKER_LAP', None)
    else:
        os.environ['KICAD_SHARED_BLOCKER_LAP'] = env
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            n = route._shared_blocker_lap(path, rk, filter_names,
                                          open_targets)
    finally:
        if old is None:
            os.environ.pop('KICAD_SHARED_BLOCKER_LAP', None)
        else:
            os.environ['KICAD_SHARED_BLOCKER_LAP'] = old
    after = open(path, 'rb').read()
    left = [f for f in os.listdir(tmp) if 'sharedlap' in f]
    return n, buf.getvalue(), before, after, path, left


def _islands(path):
    import route
    from kicad_parser import parse_kicad_pcb
    return route._pad_island_counts(parse_kicad_pcb(path))


def row3_lap():
    tmp = tempfile.mkdtemp(prefix='sharedlap-')
    try:
        n, log, before, after, path, left = _run_lap(_board(), tmp)
        check(n == 3, f'lap closed the three open nets (returned {n})')
        if n is None:
            return
        check('ripped /X' in log and 'named by 3 open net(s)' in log,
              'log names the ripped blocker and its sharers')
        check('/X rerouted after 3 net(s)' in log and 'kept' in log
              and 'open connections 3 -> 0' in log, 'lap kept its copy')
        check(before != after, 'board file replaced')
        got = _islands(path)
        check(all(got.get(nm) == 1 for nm in NAMES + ('/X',)),
              f'every net in one island {got}')
        check(not left, f'no .sharedlap siblings left ({left})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row4_no_gain():
    tmp = tempfile.mkdtemp(prefix='sharedlap-')
    try:
        n, log, before, after, path, left = _run_lap(_board(wall=True), tmp)
        check(n == 0, f'walled pads: lap closes nothing (returned {n})')
        check('ripped /X' in log and 'not kept' in log,
              'walled pads: tried, copy rejected')
        check(before == after, 'walled pads: file byte-identical')
        check(not left, f'no .sharedlap siblings left ({left})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row5_blocker_not_rippable():
    tmp = tempfile.mkdtemp(prefix='sharedlap-')
    try:
        n, log, before, after, path, left = _run_lap(
            _board(), tmp, filter_names=lambda c: [x for x in c if x != '/X'])
        check(n == 0, f'blocker held: lap closes nothing (returned {n})')
        check('skipped' in log and '/X' in log and 'ripped /X' not in log,
              'blocker held: skipped before stripping')
        check(before == after, 'blocker held: file byte-identical')
        check(not left, f'no .sharedlap siblings left ({left})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def row6_opt_in():
    tmp = tempfile.mkdtemp(prefix='sharedlap-')
    try:
        n, log, before, after, path, left = _run_lap(_board(), tmp, env=None)
        check(n == 0 and log == '' and before == after,
              f'knob unset: nothing done (returned {n})')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    row1_merge_open()
    row2_shared_blockers()
    row3_lap()
    row4_no_gain()
    row5_blocker_not_rippable()
    row6_opt_in()
    print('FAILED: %d' % len(FAILS) if FAILS else 'ALL PASS')
    sys.exit(1 if FAILS else 0)
