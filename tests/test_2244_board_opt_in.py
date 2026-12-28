#!/usr/bin/env python3
"""#2244: the passes that move other nets' routes to close a walled-in net run
only on a board routed under `--escalation board`; the default (`fab`) and
`off` paths are upstream's, the same code and no new work.

Each change, under fab and off (does not fire) and under board (fires):
  1. the switch: pair_exchange.opt_in follows the policy batch_route read at
     the top of the run.
  2. the opt-in ends with its run: after a board run that returned or raised,
     a sub-run called on its own is opted out; one inside the run is in.
  3. a lap granted rip authority over nothing but nets the run's plan routed
     (none of which a lap rips): laps as before; under board no such lap, while
     a grant with one other net, or none, is unaffected.

    python3 tests/test_2244_board_opt_in.py
"""
import contextlib
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import fab_tiers                                                # noqa: E402
import pair_exchange as px                                      # noqa: E402

FAILS = []
POLICIES = ('fab', 'off', 'board')


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def row1_switch():
    print('1. the switch')
    for pol in POLICIES:
        px.opt_in_reset(pol)
        check(px.opt_in() == (pol == 'board'), f'{pol}: opt_in {px.opt_in()}')
    # the top-level run reads it from the policy the CLI/GUI set
    import route
    src = open(route.__file__, encoding='utf-8').read()
    check('_pxb.opt_in_reset(_gep2244()[0])' in src, 'batch_route resets it from get_escalation_policy')


def row2_scope():
    print('2. the opt-in ends with its run')
    import route
    px.opt_in_reset('fab')
    seen = []
    sub_run = px.scoped_run(lambda: seen.append(px.opt_in()))

    def body(end):
        px.opt_in_reset('board')
        sub_run()
        if end == 'raise':
            raise RuntimeError('boom')
    for end in ('return', 'raise'):
        seen.clear()
        try:
            px.scoped_run(body)(end)
        except RuntimeError:
            pass
        sub_run()
        check(seen == [True, False] and not px.opt_in(), f'{end}: in the run, then on its own {seen}')
    # the real batch_route, ended by a missing input under board
    fab_tiers.set_escalation_policy('board', {})
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            route.batch_route(os.path.join(ROOT, 'no-such.kicad_pcb'), os.path.join(ROOT, 'no-out.kicad_pcb'), ['A'])
    except (Exception, SystemExit) as e:                        # noqa: BLE001
        print(f'        (ended by {type(e).__name__})')
    check(not px.opt_in() and hasattr(route.batch_route, '__wrapped__'), 'batch_route: opted out after it')


def row3_empty_grant():
    print('3. the lap whose grant names only plan-routed nets')
    from finer_grid_rung import grant_changes_nothing as gcn
    for pol in POLICIES:
        px.opt_in_reset(pol)
        got = [gcn(['A', 'B'], {'A', 'B', 'C'}), gcn(['A', 'X'], {'A', 'B'}),
               gcn(['X'], set()), gcn([], {'A'})]
        check(got == [pol == 'board', False, False, False], f'{pol}: {got}')
    with open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8') as fh:
        body = fh.read().split('def _harvest_lap_authority572')[1]
    i, j = body.find('_gcn572(_fresh, _plan_kept103())'), body.find("_rk['rip_existing_nets'] =")
    check(0 < i < j, 'the lap harvest asks it before it grants')


def main():
    pol0 = fab_tiers.get_escalation_policy()
    try:
        row1_switch()
        row2_scope()
        row3_empty_grant()
    finally:
        px.opt_in_reset('fab')
        fab_tiers.set_escalation_policy(pol0[0], {})
    print('ALL PASS' if not FAILS else f'FAILED: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
