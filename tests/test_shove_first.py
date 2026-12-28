#!/usr/bin/env python3
"""The shove lap before the reconciliation laps (KICAD_SHOVE_FIRST,
--escalation board only).

Rows:
  1. off by default, and off without --escalation board: the file untouched.
  2. on: the open pad joined, under fine rules and under the hostile (coarse)
     ones; kicad-cli's DRC under the board's own project is clean; no file
     stays behind.
  3. the late stage after it finds nothing left and leaves the board alone.
  4. the late stage negotiates only on a board the first one did not hand on.

    python3 tests/test_shove_first.py [row ...]
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_shove_escape as base                                # noqa: E402

os.environ.pop('KICAD_SHOVE_AGAIN_JOINS', None)
check = base.check
RULES = ('fine', base.FINE), ('coarse', base.COARSE)


def _first(tmp, on=True, then_late=False, **kw):
    """base._stage with the first stage in the late one's place."""
    import env_knobs
    import route
    env_knobs.SHOVE_AGAIN_JOINS = -1
    late, was = route._shove_escape_stage, env_knobs.SHOVE_FIRST
    seen = []

    def stage(*a, **k):
        got = route._shove_first_stage(*a, **k)
        if then_late:
            before = open(a[0], 'rb').read()
            seen.append((late(*a, **k), open(a[0], 'rb').read() == before))
        return got
    route._shove_escape_stage, env_knobs.SHOVE_FIRST = stage, on
    try:
        return base._stage(tmp, **kw), seen
    finally:
        route._shove_escape_stage, env_knobs.SHOVE_FIRST = late, was


def row1_off(tmp):
    print('1. off')
    import env_knobs
    check(not env_knobs.SHOVE_FIRST, 'off by default')
    for on, pol in ((False, 'board'), (True, 'fab'), (True, 'off')):
        (n, log, same, _p), _s = _first(tmp, on, pol=pol)
        check(n == 0 and same and 'Shove escape: first' not in log,
              f'switch {on}, {pol}: nothing done')


def row2_joins(tmp):
    print('2. joins')
    for tag, r in RULES:
        (n, log, same, path), _s = _first(tmp, r=r, text=base._row_board(r))
        check(n == 1 and not same and 'Shove escape: first' in log
              and not base._left(tmp), f'{tag}: joined ({n})')
        got = base._referee(path)
        if got is None:
            print(f'SKIP {tag}: no kicad-cli')
        else:
            check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def row3_late_after(tmp):
    print('3. the late stage after it')
    for tag, r in RULES:
        (n, _log, _same, _p), seen = _first(tmp, then_late=True, r=r,
                                            text=base._row_board(r))
        check(n == 1 and seen == [([], True)], f'{tag}: nothing left ({seen})')


def row4_one_lap(tmp):
    print('4. no second negotiating lap on the same board')
    import env_knobs
    import route
    path = os.path.join(tmp, 'x.kicad_pcb')
    real, laps = route._shove_lap, []

    def lap(_out, _cfg, _from=None, _run=None, again=(0, 0), about=None, scope=None):
        laps.append(bool(again and again[0]))
        about.update(open=1, held=0, order=[])
        return []
    env_knobs.SHOVE_AGAIN_JOINS = -1
    route._shove_lap = lap
    try:
        for tag, then, want in (('the same board', 'one', [False]),
                                ('changed since', 'two', [False, True])):
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write('one')
            had = route._file_digest(path)
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(then)
            del laps[:]
            base.px.opt_in_reset('board')
            route._shove_escape_stage(path, None, negotiated=had)
            check(laps == want, f'{tag}: laps (negotiating?) {laps}')
    finally:
        route._shove_lap = real


def main():
    want = {int(a) for a in sys.argv[1:] if a.isdigit()}
    for i, row in enumerate((row1_off, row2_joins, row3_late_after,
                             row4_one_lap), 1):
        if not want or i in want:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
