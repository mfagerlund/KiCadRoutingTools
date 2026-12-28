#!/usr/bin/env python3
"""Shove escape, the walk (#2244, --escalation board only): an open connection
the laps give up moves over the board, one net giving way to the next, until
it stands where there is room.

Rows:
  1. a row of pads whose last one has no way out: closed by the walk, under
     fine rules and under the hostile (coarse) ones; kicad-cli's DRC of the
     result under the board's own project is clean.
  2. the same copper and log when run again, on one core and on four, and with
     the searched-ahead answers checked against the ones made in place.
  3. KICAD_SHOVE_WALK=0, KICAD_SHOVE_ESCAPE=0 and every policy but board:
     no walk, the file byte-identical.
  4. a joined pad whose board is worse is not kept: the file byte-identical.
  5. the pads take turns and share the steps; a closed one takes none more.
  6. a pad with no way at all: the walk ends, the file byte-identical.
  7. a pad cut off its pour by the joined one, and with no way back: joined by
     a walk of its own; without that the join is not kept.
  8. the walk ends by the joins its tries made, a count: the same end on every
     run, the file byte-identical; a pad joined within them is joined as ever.

    python3 tests/test_2244_shove_walk.py [row ...]
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_shove_escape as base                                # noqa: E402

check = base.check
RULES = ('fine', base.FINE), ('coarse', base.COARSE)


def _walked(tmp, steps=12, **kw):
    """base._stage with the walk in place of the laps."""
    import env_knobs
    import route
    was = env_knobs.SHOVE_WALK, route._shove_escape_stage
    env_knobs.SHOVE_WALK = steps
    route._shove_escape_stage = route._shove_walk_stage
    try:
        return base._stage(tmp, **kw)
    finally:
        env_knobs.SHOVE_WALK, route._shove_escape_stage = was


def row1_closes(tmp):
    print('1. closed by the walk')
    for tag, r in RULES:
        n, log, same, path = _walked(tmp, r=r, text=base._row_board(r))
        check(n == 1 and not same and '(walk, step ' in log
              and not base._left(tmp), f'{tag}: closed ({n}, {log[-200:]})')
        got = base._referee(path)
        if got is None:
            print(f'SKIP {tag}: no kicad-cli')
        else:
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def row2_same(tmp):
    print('2. the same copper on every run')
    for tag, r in RULES:
        got = []
        for turn in range(2):
            own = os.path.join(tmp, f'{tag}{turn}')
            os.mkdir(own)
            n, log, _same, path = _walked(own, r=r, text=base._row_board(r))
            got.append((n, base._geometry(path),
                        re.sub(r'[0-9.]+ s\b', '', log)))
        check(got[0][0] == 1 and got[0] == got[1],
              f'{tag}: one copper and one log')


def row3_off(tmp):
    print('3. switched off, and the default path')
    import shove_escape as sh
    real, calls = sh.walk, []
    sh.walk = lambda *a, **k: calls.append(a) or (False, 1, False)
    kw = dict(text=base._row_board(base.FINE))
    try:
        n, _log, same, _p = _walked(tmp, steps=0, **kw)
        check(n == 0 and same and not calls, 'KICAD_SHOVE_WALK=0')
        os.environ['KICAD_SHOVE_ESCAPE'] = '0'
        try:
            n, _log, same, _p = _walked(tmp, **kw)
        finally:
            del os.environ['KICAD_SHOVE_ESCAPE']
        check(n == 0 and same and not calls, 'KICAD_SHOVE_ESCAPE=0')
        for pol in ('fab', 'off'):
            n, _log, same, _p = _walked(tmp, pol=pol, **kw)
            check(n == 0 and same and not calls, f'policy {pol}')
        _walked(tmp, steps=1, **kw)
        check(len(calls) == 1, 'and with it on, a walk')
    finally:
        sh.walk = real


def row4_refused(tmp):
    print('4. a worse board is not kept')
    import shove_escape as sh
    real = sh.walk

    def walk(bd, net, pads, steps, *a, **k):
        got = real(bd, net, pads, steps, *a, **k)
        if got[0]:              # a net the walk moved loses its copper
            v = bd.moved[0]
            bd.segs = [o for o in bd.segs if o.net != v or o.locked]
        return got
    sh.walk = walk
    try:
        for tag, r in RULES:
            n, log, same, _p = _walked(tmp, r=r, text=base._row_board(r))
            check(n == 0 and same and 'not kept (' in log
                  and 'the walk joined none' in log and not base._left(tmp),
                  f'{tag}: refused ({n}, {log[-200:]})')
    finally:
        sh.walk = real


def row5_turns(tmp):
    print('5. turns')
    import routing_defaults as defaults
    import shove_escape as sh
    real, calls = sh.walk, []

    def walk(bd, net, pads, steps, tag=0, name=str, log=print, most=None):
        calls.append((name(net), steps, tag))
        if len(calls) == 2:
            return real(bd, net, pads, steps, tag, name, log, most)
        return False, steps, False, 0
    sh.walk = walk
    try:
        t = defaults.SHOVE_WALK_TURN
        n, _log, _same, _p = _walked(tmp, steps=3 * t + 1, twice=True)
    finally:
        sh.walk = real
    who = [c[0] for c in calls]
    check(n == 1 and who[0] != who[1] and set(who[2:]) == {who[0]}
          and [c[1] for c in calls[:2]] == [t, t]
          and [c[2] for c in calls[:3]] == [0, 0, 1],
          f'a turn each, then the open one alone ({calls})')
    check(sum(c[1] for c in calls if c[0] == who[0]) <= 3 * t + 1,
          'within the steps')


def row6_no_way(tmp):
    print('6. no way at all')
    import routing_defaults as defaults
    for tag, r in RULES:
        n, log, same, _p = _walked(tmp, steps=50, r=r, wall_far=True)
        check(n == 0 and same and f'ends open after {defaults.SHOVE_WALK_VISITS} steps' in log
              and not base._left(tmp), f'{tag}: open ({n}, {log[-160:]})')


def row7_pour(tmp):
    print('7. a pour cut by the join, joined again by a walk')
    import shove_escape as sh
    real = sh.close, sh.walk
    asked = []

    def walk(bd, net, pads, steps, tag=0, name=str, log=print, most=None):
        asked.append(name(net))
        if mend or name(net) != 'GND':
            return real[1](bd, net, pads, steps, tag, name, log, most)
        return False, 1, False, 0
    sh.close, sh.walk = (lambda *a, **k: False), walk
    try:
        for tag, r in RULES:
            for mend in (True, False):
                del asked[:]
                n, log, same, path = _walked(tmp, r=r,
                                             text=base._board(r, gnd=True))
                said = f'{tag}, {"" if mend else "not "}mended'
                check('GND' in asked and n == mend and same != mend
                      and ('GND worse' in log) != mend,
                      f'{said}: ({n}, {asked}, {log[-200:]})')
                got = base._referee(path) if mend else None
                if got is not None:
                    check(got == (0, []), f'{said}: kicad-cli DRC {got}')
    finally:
        sh.close, sh.walk = real


def row8_joins(tmp):
    print('8. bounded by the joins made')
    import routing_defaults as defaults
    was = defaults.SHOVE_WALK_JOINS_ALL
    try:
        for tag, r in RULES:
            logs = []
            defaults.SHOVE_WALK_JOINS_ALL = 1
            for _turn in range(2):
                n, log, same, _p = _walked(tmp, steps=50, r=r, wall_far=True)
                logs.append([re.sub(r'[0-9.]+ s\b', '', x) for x in
                             log.splitlines() if 'Shove escape: ' in x])
                check(n == 0 and same and 'ends open after 1 steps' in log
                      and 'ended by its 1 joins' in log and not base._left(tmp),
                      f'{tag}: ended by the joins ({n}, {log[-200:]})')
            check(logs[0] == logs[1], f'{tag}: one log')
            got = []
            for most in (was, 10 ** 9):
                defaults.SHOVE_WALK_JOINS_ALL = most
                own = os.path.join(tmp, f'{tag}{most}')
                os.mkdir(own)
                n, _log, _same, path = _walked(own, r=r, text=base._row_board(r))
                got.append((n, base._geometry(path)))
            check(got[0][0] == 1 and got[0] == got[1],
                  f'{tag}: joined as without a bound')
    finally:
        defaults.SHOVE_WALK_JOINS_ALL = was


def main():
    rows = [row1_closes, row2_same, row3_off, row4_refused, row5_turns,
            row6_no_way, row7_pour, row8_joins]
    want = {int(a) for a in sys.argv[1:] if a.isdigit()}
    for i, row in enumerate(rows, 1):
        if not want or i in want:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
