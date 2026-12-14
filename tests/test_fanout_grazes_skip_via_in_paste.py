#!/usr/bin/env python3
"""fanout_drc_grazes skips the via-in-paste pass, whose rows it drops anyway.

A fanout step's `drc_grazes` (check_drc.fanout_drc_grazes) runs run_drc on the
board it wrote and then drops every `via-in-paste` row. That pass resolves
which paste openings concern each net (fab_notes.via_paste_sites), which on a
board with large custom paste openings was nearly the whole call. It now asks
run_drc not to run the pass (`check_via_in_paste=False`).

Invariants, on a synthetic board (pad 1 opens F.Paste on /A; a new /A via sits
in that opening, a new /B via grazes pad 2):
1. run_drc with `check_via_in_paste=False` returns exactly the rows of the
   default run without its `via-in-paste` rows, in the same order; the
   default still reports the via in paste (the fixture exercises the pass).
2. fanout_drc_grazes does not call the pass, and returns the same dict as the
   same call made with the pass forced on.

Run:
    python3 tests/test_fanout_grazes_skip_via_in_paste.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _p))

import check_drc  # noqa: E402
from check_drc import copper_keys, fanout_drc_grazes, run_drc  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from test_962_check_drc_via_in_paste import board, via  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}"
          + (f"   [{detail}]" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def drc(path, **kw):
    with contextlib.redirect_stdout(io.StringIO()):
        return run_drc(path, clearance=0.1, clearance_margin=0.0,
                       check_sizes=False, quiet=True, print_summary=False, **kw)


def main():
    work = tempfile.mkdtemp(prefix='krt_grazes_vip_')
    try:
        src = board(work, 'in', [])
        # /A via in pad 1's paste opening; /B via 0.05 mm from pad 2's edge
        out = board(work, 'out', [via(10, 10, uid='v1'),
                                  via(20, 10.75, net='/B', uid='v2')])

        print('1. check_via_in_paste=False drops exactly the via-in-paste rows')
        on = drc(out)
        off = drc(out, check_via_in_paste=False)
        vip = [r for r in on if r.get('type') == 'via-in-paste']
        check('the default run reports the via in paste', len(vip) == 1, on)
        check('the default run has another row too (the graze)',
              len(on) > len(vip), on)
        check('off == default minus via-in-paste rows, same order',
              repr(off) == repr([r for r in on if r.get('type') != 'via-in-paste']),
              (on, off))

        print('2. fanout_drc_grazes skips the pass, same result')
        with contextlib.redirect_stdout(io.StringIO()):
            base = copper_keys(parse_kicad_pcb(src))
        calls = []
        real_pass = check_drc._via_in_paste_pass

        def counting(*a, **k):
            calls.append(1)
            return real_pass(*a, **k)
        check_drc._via_in_paste_pass = counting
        try:
            got = fanout_drc_grazes(out, 0.1, base, net_classes=True)
            check('the pass is not run', calls == [], len(calls))
            real_run = check_drc.run_drc

            def forced(*a, **k):
                k['check_via_in_paste'] = True
                return real_run(*a, **k)
            check_drc.run_drc = forced
            try:
                ref = fanout_drc_grazes(out, 0.1, base, net_classes=True)
            finally:
                check_drc.run_drc = real_run
            check('the reference call did run the pass', len(calls) == 1, len(calls))
        finally:
            check_drc._via_in_paste_pass = real_pass
        check('the grazes count the /B via graze', got.get('total', 0) >= 1, got)
        check('same dict as with the pass on', got == ref, (got, ref))
    finally:
        shutil.rmtree(work, ignore_errors=True)
    if FAILS:
        print(f"FAILED: {len(FAILS)}")
        sys.exit(1)
    print('ALL PASS')


if __name__ == '__main__':
    main()
