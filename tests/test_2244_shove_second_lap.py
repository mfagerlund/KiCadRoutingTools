#!/usr/bin/env python3
"""Shove escape, the second lap (#2244, --escalation board only): pads the
first lap leaves open are tried once more from the board as it was, the nets
moved for them negotiating for their room.

Rows:
  1. a fine row whose first order of joins finds no way: open after the first
     lap alone (KICAD_SHOVE_AGAIN_JOINS=0, file byte-identical), closed by the
     second. Under fine rules and under the hostile (coarse) ones; kicad-cli's
     DRC of the result under the board's own project is clean.
  2. nothing left open by the first lap: no second one, and the board is the
     one the first lap alone gives. The same where only held pads stay open.
  3. the second lap's board is taken only when fewer pads are open on it, and
     a lap that stops leaves the first one's. No file stays behind. The
     second starts from the first one's order of joins and its open pads.
  4. no lap at all without --escalation board.
  5. copper laid in the same attempt is a wall in the first lap; in the second
     it can be cut, each cut of a net making the next one dearer. Held copper
     never moves.
  6. several orders of joins at once (KICAD_SHOVE_ORDERS): the one that
     leaves the fewest open is taken, the same board and log on one core and
     on six; DRC clean under fine and coarse rules.

    python3 tests/test_2244_shove_second_lap.py [row ...]
"""
import os
import re
import sys
import types
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_shove_escape as base                                # noqa: E402

os.environ.pop('KICAD_SHOVE_AGAIN_JOINS')       # off in the first lap's rows
check = base.check
RULES = ('fine', base.FINE), ('coarse', base.COARSE)


def _joins(n):
    """Set the second lap's joins; returns what puts them back."""
    import env_knobs
    was = env_knobs.SHOVE_AGAIN_JOINS
    env_knobs.SHOVE_AGAIN_JOINS = n
    return lambda: setattr(env_knobs, 'SHOVE_AGAIN_JOINS', was)


def _text(path):
    """The board without its random ids."""
    with open(path, encoding='utf-8') as fh:
        return re.sub(r'\((?:uuid|tstamp) [^)]*\)', '', fh.read())


def _alone(tmp, **kw):
    """_stage with the first lap alone, and the board it leaves."""
    back = _joins(0)
    try:
        got = base._stage(tmp, **kw)
        return got, _text(got[3])
    finally:
        back()


def row1_closes(tmp):
    print('1. closed by the second lap')
    import shove_escape as sh
    real = sh._close
    sh._close = lambda *a: (real(*a)[0], False)      # no other order of joins
    try:
        for tag, r in RULES:
            kw = dict(r=r, text=base._row_board(r))
            (n, log, same, _p), _b = _alone(tmp, **kw)
            first = n
            check('the moved nets negotiating' not in log
                  and (n == 1) == (not same), f'{tag}: first lap alone ({n})')
            n, log, same, path = base._stage(tmp, **kw)
            check(n == 1 and not same and not base._left(tmp)
                  and ("second lap's board taken" in log) == (not first),
                  f'{tag}: closed ({n}, {log.strip()[-160:]})')
            if r is base.COARSE:
                check(first == 0, f'{tag}: the first lap cannot ({first})')
            got = base._referee(path)
            if got is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(got == (0, []),
                      f'{tag}: kicad-cli DRC (open, errors) {got}')
    finally:
        sh._close = real


def row2_not_needed(tmp):
    print('2. not needed')
    for tag, r in RULES:
        (n0, _log, _s, _p), was = _alone(tmp, r=r)
        n, log, _same, path = base._stage(tmp, r=r)
        check(n == n0 == 1 and 'negotiating' not in log
              and _text(path) == was,
              f'{tag}: all closed, one lap, the same board')


def row3_only_better(tmp):
    print('3. only a better board')
    import route
    real = route._shove_lap

    def run(first, second, held=0):
        calls = []

        def lap(path, _c, _p=None, _r=None, again=(0, 0), about=None):
            calls.append(again)
            if again[0]:
                check(about.get('order') == 'the order'
                      and about.get('best') == first - held,
                      f"handed the first lap's order and count ({about})")
            else:
                about['order'] = 'the order'
            left = second if again[0] else first
            if isinstance(left, Exception):
                raise left
            about['open'], about['held'] = left, held
            with open(path, 'ab') as fh:
                fh.write(b'\n; second' if again[0] else b'\n; first')
            return [2] if again[0] else [1]
        route._shove_lap = lap
        try:
            _n, log, _s, path = base._stage(tmp)
        finally:
            route._shove_lap = real
        end = open(path, 'rb').read()
        return calls, end, log
    for tag, a, b, held, laps, want in (
            ('fewer open: taken', 5, 2, 0, 2, 'second'),
            ('as many open: not taken', 5, 5, 0, 2, 'first'),
            ('more open: not taken', 5, 6, 0, 2, 'first'),
            ('stopped: the first stays', 5, OSError('full'), 0, 2, 'first'),
            ('none open: one lap', 0, 0, 0, 1, 'first'),
            ('held pads only: one lap', 3, 0, 3, 1, 'first')):
        calls, end, log = run(a, b, held)
        check(len(calls) == laps and calls[0] == (0, 0)
              and end.endswith(want.encode())
              and (want == 'first') == (b'; first' in end)
              and not base._left(tmp), f'{tag} ({calls}, {log.strip()[-80:]})')


def row4_default_path(tmp):
    print('4. default path')
    import route
    real, calls = route._shove_lap, []
    route._shove_lap = lambda *a, **k: calls.append(a) or []
    try:
        for pol in ('fab', 'off'):
            n, _log, same, _p = base._stage(tmp, pol=pol)
            check(n == 0 and same and not calls, f'{pol}: no lap')
    finally:
        route._shove_lap = real


def row5_price(_tmp):
    print('5. the price of a cut')
    import shove_escape as sh
    price = sh.Board.price
    old, new, held = (types.SimpleNamespace(net=1, new=n, locked=k)
                      for n, k in ((False, False), (True, False), (True, True)))
    bd = types.SimpleNamespace(cuts=None)
    check([price(bd, o) for o in (old, new, held)] == [1, None, None],
          'first lap: what it laid is a wall')
    bd.cuts = Counter()
    a = [price(bd, o) for o in (old, new, held)]
    bd.cuts[1] += 3
    b = [price(bd, o) for o in (old, new, held)]
    check(a[2] is b[2] is None and a[0] < a[1] < b[1] and a[0] < b[0],
          f'second lap: dearer each time ({a}, {b})')


def row6_orders(tmp):
    print('6. several orders at once')
    import env_knobs
    import par
    import shove_escape as sh
    real, was = sh.close, (env_knobs.CORES, env_knobs.SHOVE_ORDERS)
    forks = hasattr(os, 'fork') and hasattr(os, 'memfd_create')

    def close(bd, net, pads, name=str, **kw):
        # all three join in one order only: E, C, A
        first = {'A': 'C', 'C': 'E'}.get(name(net))
        if first and first not in {name(s.net) for s in bd.segs}:
            return False
        return real(bd, net, pads, name, **kw)
    sh.close = close
    try:
        for tag, r in RULES:
            got = {}
            for n_orders, cores in ((0, 1), (6, 1), (6, 6)):
                env_knobs.SHOVE_ORDERS, env_knobs.CORES = n_orders, cores
                par.leaf_reset()
                own = os.path.join(tmp, f'{tag}{n_orders}{cores}')
                os.mkdir(own)
                n, log, _same, path = base._stage(own, r=r, twice=2)
                got[n_orders, cores] = (n, base._geometry(path),
                                        re.sub(r'\([0-9, ]+ s\)|[0-9.]+ s\b',
                                               '', log))
                fired = re.findall(r'(\d+) orders, open ([0-9, ]+)', log)
                check(bool(fired) == (n_orders > 1),
                      f'{tag}, {n_orders} orders, {cores} core(s): {fired}, '
                      f'{n} closed')
                check(not base._left(own), 'no file left')
            check(got[6, 1] == got[6, 6] and got[6, 1][0] > got[0, 1][0],
                  f'{tag}: more closed ({got[6, 1][0]}, {got[0, 1][0]} by one '
                  f'order), the same on six cores (forks: {forks})')
            ref = base._referee(path)
            if ref is None:
                print(f'SKIP {tag}: no kicad-cli')
            else:
                check(ref == (3 - got[6, 6][0], []),
                      f'{tag}: kicad-cli DRC (open, errors) {ref}')
    finally:
        sh.close = real
        env_knobs.CORES, env_knobs.SHOVE_ORDERS = was


def main():
    rows = [row1_closes, row2_not_needed, row3_only_better, row4_default_path,
            row5_price, row6_orders]
    want = {int(a) for a in sys.argv[1:] if a.isdigit()}
    for i, row in enumerate(rows, 1):
        if not want or i in want:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
