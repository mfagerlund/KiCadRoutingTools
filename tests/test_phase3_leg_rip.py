#!/usr/bin/env python3
"""Phase 3 rips a many-pad net by the branch on an `--escalation board` run.

One tap of ecp5-dc-scm's U6-VDDIM ripped GND (659 pads) and routed all of it
again, six times in one run, 100-250 s each.

Checks:
  1. The rule: board mode and PHASE3_LEG_RIP_MIN_PADS pads; never by default.
  2. After the victim's re-route the net has ONE result holding all its copper
     (re-routed / re-route failed, branch back / branch refused), nothing is
     stranded, and the working map is balanced.
  3. An abandoned tap takes back only the copper the re-route laid.

    python3 tests/test_phase3_leg_rip.py
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import leg_rip                                                        # noqa: E402
import pair_exchange                                                  # noqa: E402
import phase3_routing as P3                                           # noqa: E402
import routing_defaults as defaults                                   # noqa: E402
from routing_state import RoutingState                                # noqa: E402
from test_806_rip_restore_working_map import _balanced, _legs, _setup  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


print("1. the rule")


class _Pcb:
    n = defaults.PHASE3_LEG_RIP_MIN_PADS
    pads_by_net = {1: [None] * n, 2: [None] * (n - 1)}


real = pair_exchange.opt_in
try:
    pair_exchange.opt_in = lambda: False
    check("default run: whole net, whatever its size",
          leg_rip.LEG_RIP_ENABLED or not leg_rip.phase3_rips_leg(_Pcb, 1))
    pair_exchange.opt_in = lambda: True
    check("board run, big net: the branch", leg_rip.phase3_rips_leg(_Pcb, 1))
    check("board run, one pad fewer: whole net",
          leg_rip.LEG_RIP_ENABLED or not leg_rip.phase3_rips_leg(_Pcb, 2))
finally:
    pair_exchange.opt_in = real


def run(outcome):
    """Rip a branch, then re-route the victim with a scripted router."""
    from obstacle_cache import refresh_net_obstacles
    from pcb_modification import add_route_to_pcb_data
    from rip_up_reroute import rip_up_net
    ctx = _setup()
    pcb, cfg, cache, working = ctx['pcb'], ctx['config'], ctx['cache'], ctx['working']
    nid = ctx['p']
    trunk, branch = _legs(ctx, nid, 0.9)
    _, fresh = _legs(ctx, nid, 1.2)
    owner = {'new_segments': [trunk, branch], 'new_vias': []}
    add_route_to_pcb_data(pcb, owner)
    refresh_net_obstacles(working, cache, pcb, cfg, [nid])
    st = {'ids': [nid], 'paths': {}, 'routed': {nid: owner}, 'rem': [], 'results': [owner]}
    cfg.max_rip_up_count = 0
    state = RoutingState(pcb_data=pcb, config=cfg)
    state.working_obstacles, state.net_obstacles_cache = working, cache
    pcb._rip_saved = {}
    partial, ids, was = rip_up_net(
        nid, pcb, st['ids'], st['paths'], st['routed'], {}, st['rem'], st['results'],
        cfg, None, working, cache, None, None, None, only_segments=[branch])
    names = ['build_incremental_obstacles', 'build_single_ended_obstacles',
             'get_multipoint_net_pads', 'route_net_with_obstacles',
             'compute_track_proximity_for_net']
    if outcome == 'refused':
        names.append('restore_net')
    saved = {n: getattr(P3, n) for n in names}
    for n in names[:2]:
        setattr(P3, n, lambda *a, **k: (None, None))
    P3.get_multipoint_net_pads = lambda *a, **k: None
    P3.compute_track_proximity_for_net = lambda *a, **k: {}
    P3.route_net_with_obstacles = lambda *a, **k: (
        {'new_segments': [fresh], 'new_vias': [], 'path': [(0, 0, 0)]}
        if outcome == 'routed' else {'failed': True})
    if outcome == 'refused':
        P3.restore_net = lambda *a, **k: None
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            stranded = P3._reroute_phase3_ripped_nets(
                [(nid, partial, ids, was)], pcb, cfg, state, st['ids'], st['rem'],
                [nid], st['paths'], st['routed'], {}, st['results'], {},
                ctx.get('layer_map', {'F.Cu': 0, 'B.Cu': 1}), None, None)
    finally:
        for n, f in saved.items():
            setattr(P3, n, f)
    return ctx, st, owner, stranded, nid, (trunk, branch, fresh)


print("2. one result after the re-route")
for outcome, want in (('routed', (0, 2)), ('failed', (0, 1)), ('refused', (0,))):
    ctx, st, owner, stranded, nid, segs = run(outcome)
    want_ids = {id(segs[i]) for i in want}
    board = {id(s) for s in ctx['pcb'].segments if s.net_id == nid}
    check(f"{outcome}: one result, the owner",
          len(st['results']) == 1 and st['results'][0] is owner
          and st['routed'].get(nid) is owner, len(st['results']))
    check(f"{outcome}: it holds the net's copper, all of it on the board",
          {id(s) for s in owner['new_segments']} == want_ids and want_ids <= board
          and not (board & ({id(s) for s in segs} - want_ids)))
    check(f"{outcome}: routed, not stranded",
          st['ids'] == [nid] and st['rem'] == [] and stranded == [], stranded)
    ok, why = _balanced(ctx['base'], ctx['working'], ctx['cache'])
    check(f"{outcome}: working map balanced", ok, why)
    rip, only = P3._fresh_copper(nid, st['routed'])
    if outcome == 'routed':
        check("3. an abandoned tap rips only the fresh copper",
              rip and [id(s) for s in only] == [id(segs[2])])
    else:
        check(f"3. {outcome}: an abandoned tap rips nothing", not rip)
check("3. a victim ripped whole is ripped whole again",
      P3._fresh_copper(1, {1: {'new_segments': []}}) == (True, None))

print(f"\nFAIL: {failures}" if failures else "\nPASS")
sys.exit(1 if failures else 0)
