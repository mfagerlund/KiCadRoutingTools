#!/usr/bin/env python3
"""The order of work of --escalation board (KICAD_BOARD_ORDER, pair_exchange.BOARD_ORDER).

Rows:
  1. the switch: on in a run that opted in and can run the shove, its sub-runs included; off without the opt-in,
     without the shove and with KICAD_BOARD_ORDER=0; a knob named in the environment keeps its own value; over with
     the run.
  2. route.py --escalation board on a row of pads whose last net has no way out (fine and hostile rules): the shove
     runs before the reconciliation and joins it, no reconciliation lap runs, the copper is the same at 1 and 4 cores,
     and kicad-cli's DRC under the board's own project is clean.
  3. ...on three nets that want the one gap a single track passes (fine and hostile rules): the rescue asks a gap in its
     own window alone, not the far window after it (KICAD_RESCUE_ASKS), the copper is the same at 1 and 4 cores, no more
     is open than with KICAD_BOARD_ORDER=0, and DRC finds no fault.
  4. --escalation fab: the copper of a run with KICAD_BOARD_ORDER=0.
  5. ...on five nets, two of a class with twice the clearance (fine and hostile rules): the joint plan leaves the two to the
     search (KICAD_PLAN_WIDE_CLASSES), and =1 or KICAD_BOARD_ORDER=0 or --escalation fab plans all five; every net joined
     and kicad-cli's DRC clean both ways.

    python3 tests/test_board_order.py [row ...]
"""
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_shove_escape as base                                # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

check = base.check
RULES = ('fine', base.FINE), ('hostile', base.COARSE)
ROUTE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router', 'route.py')


def _gap_board(r):
    """Three nets A, B, C from the top to the bottom through a held wall on both layers with one gap: one track passes"""
    k = r['track'] / 0.2
    b = RoutingBoard(w=24 * k, h=16 * k)
    room = r['track'] + 2 * r['clearance'] + 0.1 * k
    for i, n in enumerate('ABC'):
        b.pad(f'U{i}', (8 + 4 * i) * k, 3 * k, n, sx=0.8 * k, sy=0.8 * k)
        b.pad(f'V{i}', (8 + 4 * ((i + 1) % 3)) * k, 13 * k, n, sx=0.8 * k, sy=0.8 * k)
    w = 1.0 * k
    for l in ('F.Cu', 'B.Cu'):
        # (a round end stands half a width past its point)
        b.seg(0.5 + w / 2, 8 * k, 12 * k - room / 2 - w / 2, 8 * k, 'HOLD_L' + l, w=w, layer=l, locked=True)
        b.seg(12 * k + room / 2 + w / 2, 8 * k, 24 * k - 0.5 - w / 2, 8 * k, 'HOLD_R' + l, w=w, layer=l, locked=True)
    return b.text()


def _run(tmp, tag, text, r, policy='board', wide=(), **env):
    """route.py on the board -> (log, copper, path); the walk after it has a
    test of its own (test_2244_shove_walk.py)"""
    src, out = (os.path.join(tmp, f'{tag}{s}.kicad_pcb') for s in ('', '-out'))
    with open(src, 'w', encoding='utf-8') as fh:
        fh.write(text)
    for p in (src, out):
        with open(p[:-4] + '_pro', 'w', encoding='utf-8') as fh:
            pro = base._project(r)
            if wide:
                nets = pro['net_settings']
                nets['classes'].append(dict(nets['classes'][0], name='Wide', clearance=2 * r['clearance'], priority=0))
                nets['netclass_patterns'] = [dict(netclass='Wide', pattern=n) for n in wide]
            json.dump(pro, fh)
    e = {k: v for k, v in os.environ.items() if not k.startswith(('KICAD_', 'KRT_')) or k == 'KICAD_CLI'}
    p = subprocess.run([sys.executable, '-X', 'utf8', ROUTE, src, out, '--nets', '*', '--escalation', policy],
                       env={**e, 'KICAD_STAGE_CLOCK': '1', 'KICAD_SHOVE_WALK': '0', **env}, capture_output=True, text=True, encoding='utf-8',
                       timeout=600)
    log = p.stdout + p.stderr
    if not os.path.exists(out):
        check(False, f'{tag}: route.py wrote no board: {log[-400:]}')
        return log, None, None
    tracks, vias, held = base._copper(out)
    return log, (_placed(out), sorted(map(repr, tracks)), sorted(map(repr, vias)), sorted(map(repr, held))), out


def _placed(path):
    """where every track and via of the board stands"""
    from kicad_parser import parse_kicad_pcb
    p = base.contextlib.redirect_stdout(base.io.StringIO())
    with p:
        b = parse_kicad_pcb(path)
    return sorted([repr((b.nets[s.net_id].name, s.layer, s.start_x, s.start_y, s.end_x, s.end_y)) for s in b.segments]
                  + [repr((b.nets[v.net_id].name, v.x, v.y)) for v in b.vias])


def row1_switch(tmp):
    print('1. the switch')
    import env_knobs
    import pair_exchange as px
    B = px.BOARD_ORDER
    plain = {k: getattr(env_knobs, k) for k in B}
    seen = lambda: {k: px.order(k) for k in B}                   # noqa: E731
    was = env_knobs.BOARD_ORDER, env_knobs.ORDER_NAMED
    env_knobs.BOARD_ORDER, env_knobs.ORDER_NAMED = True, frozenset()
    try:
        check(any(plain[k] != B[k] for k in B) and seen() == plain, 'outside a run: the knobs\' own values')
        for pol, shoves, on in (('board', True, True), ('board', False, False), ('fab', True, False), ('off', True, False)):
            with px.run_scope():
                px.opt_in_reset(pol)
                px.order_reset(shoves)
                check(seen() == (B if on else plain), f'{pol}, shove {shoves}: {"on" if on else "off"}')
                with px.run_scope():
                    check(seen() == (B if on else plain), '   ...and in a sub-run')
            check(seen() == plain, '   ...and over with the run')
        with px.run_scope():
            px.opt_in_reset('board')
            env_knobs.ORDER_NAMED = frozenset({'RECONCILE_LAPS'})
            px.order_reset(True)
            check(seen() == dict(B, RECONCILE_LAPS=plain['RECONCILE_LAPS']), 'a knob the environment names: its own value')
            env_knobs.ORDER_NAMED = frozenset()
            many = px.PLAN_BATCH_NETS
            check((px.plan_batch(many - 1), px.plan_batch(many)) == (0, B['PLAN_BATCH']), 'batches for a plan of many nets only')
            check((px.plan_batch(many - 1, 'PLACE_BATCH'), px.plan_batch(many, 'PLACE_BATCH')) == (0, B['PLACE_BATCH']), '   ...and for its placing')
            env_knobs.ORDER_NAMED = frozenset({'PLAN_BATCH'})
            check(px.plan_batch(2) == plain['PLAN_BATCH'], '   ...but as KICAD_PLAN_BATCH says where it is named')
            env_knobs.BOARD_ORDER = False
            px.order_reset(True)
            check(seen() == plain, 'KICAD_BOARD_ORDER=0: off')
    finally:
        env_knobs.BOARD_ORDER, env_knobs.ORDER_NAMED = was


def _drc(path, tag, most):
    got = base._referee(path)
    if got is None:
        print(f'SKIP {tag}: no kicad-cli')
    else:
        check(got[0] <= most and not got[1], f'{tag}: kicad-cli DRC (open, errors) {got}, at most {most} open')
    return got


def row2_row(tmp):
    print('2. the shove first, no lap')
    for tag, r in RULES:
        text = base._row_board(r)
        still = dict(KICAD_RIP_PREEXISTING='0')   # (the router itself would rip P and Q for A)
        log, one, path = _run(tmp, tag + '1', text, r, KRT_CORES='1', **still)
        if base._referee(path) is None:
            print('SKIP: no kicad-cli, the order stays off')
            continue
        check('Shove escape: first: 1 net(s) closed' in log and 'shove first done' in log, f'{tag}: the shove first')
        check('reconcile lap' not in log, f'{tag}: no lap')
        _drc(path, tag, 0)
        check(_run(tmp, tag + '4', text, r, KRT_CORES='4', **still)[1] == one, f'{tag}: the same copper at 1 and 4 cores')
        log, _c, _p = _run(tmp, tag + 'old', text, r, KICAD_BOARD_ORDER='0', **still)
        check('Shove escape: first' not in log, f'{tag}: KICAD_BOARD_ORDER=0: no shove first')


def row3_gap(tmp):
    print('3. one ask')
    for tag, r in RULES:
        text = _gap_board(r)
        log, one, path = _run(tmp, tag + '1', text, r, KRT_CORES='1')
        old, _c, opath = _run(tmp, tag + 'old', text, r, KICAD_BOARD_ORDER='0')
        if base._referee(path) is None:
            print('SKIP: no kicad-cli, the order stays off')
            continue
        near, far = ([sum(f': no route{e}' in ln for ln in t.splitlines() if ln.startswith('    gap '))
                      for t in (log, old)] for e in (' in its own window;', ';'))
        check(near[0] > 0 and not far[0] and far[1] > 0,
              f'{tag}: gaps asked in their own window {near[0]}, further {far[0]}; with the order before {near[1]}, {far[1]}')
        was = base._referee(opath)
        _drc(path, tag, was[0])
        check(_run(tmp, tag + '4', text, r, KRT_CORES='4')[1] == one, f'{tag}: the same copper at 1 and 4 cores')


def row4_fab(tmp):
    print('4. --escalation fab')
    r = base.FINE
    text = base._row_board(r)
    log, new, _p = _run(tmp, 'new', text, r, policy='fab')
    _l, old, _p = _run(tmp, 'old', text, r, policy='fab', KICAD_BOARD_ORDER='0')
    check(new is not None and new == old and 'Shove escape' not in log, 'the switch changes nothing')


def _classes_board(r):
    """Five nets A to E, each from a pad on the left to one on the right, two of them in another order there"""
    k = r['track'] / 0.2
    b = RoutingBoard(w=24 * k, h=16 * k)
    for i, (n, j) in enumerate(zip('ABCDE', (0, 2, 1, 3, 4))):
        b.pad(f'U{i}', 4 * k, (3 + 2.5 * i) * k, n, sx=0.8 * k, sy=0.8 * k)
        b.pad(f'V{i}', 20 * k, (3 + 2.5 * j) * k, n, sx=0.8 * k, sy=0.8 * k)
    return b.text()


def row5_classes(tmp):
    print('5. the nets of a wider class')
    for tag, r in RULES:
        text = _classes_board(r)
        for name, planned, kw in (('board', 3, {}), ('all', 5, dict(KICAD_PLAN_WIDE_CLASSES='1')),
                                  ('old', 5, dict(KICAD_BOARD_ORDER='0')), ('fab', 5, dict(policy='fab'))):
            log, _c, path = _run(tmp, f'{tag}-{name}', text, r, wide='BD', **kw)
            if base._referee(path) is None and name == 'board':
                print('SKIP: no kicad-cli, the order stays off')
                break
            first = [ln.strip() for ln in log.splitlines() if 'plan round 1:' in ln]
            check(first and all(f': {planned} route(s) found' in ln for ln in first[:1]), f'{tag}, {name}: {planned} of 5 planned {first[:1]}')
            _drc(path, f'{tag}, {name}', 0)


def main():
    want = {int(a) for a in sys.argv[1:] if a.isdigit()}
    for i, row in enumerate((row1_switch, row2_row, row3_gap, row4_fab, row5_classes), 1):
        if not want or i in want:
            base._in_tmp(row)
    print(f'\n{len(base.FAILS)} failure(s)')
    return 1 if base.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
