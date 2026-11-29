#!/usr/bin/env python3
"""KICAD_PAIR_RIP, transactional: a partner rip that does not route the
half is undone.

When a ripped named-pair half fails to re-route alone, its partner is
ripped and both re-route together. If the half STILL fails, the partner
rip bought nothing, yet the partner was left on new copper (or none),
displacing neighbours or losing a pad it had before. The partner now goes
back on its own saved copper and is not reported stranded.

try_phase3_ripup is driven with its board-facing helpers stubbed.

Checks:
  1. Joint re-route routes the half: the partner keeps its new route.
  2. Joint re-route fails the half: the partner is restored to its saved
     copper, the abandon arbitration sees no partner strand.
  3. Joint re-route fails the half and strands the partner: same restore.

    python3 tests/test_pair_rip_transactional.py
"""
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import PCBData, BoardInfo, Net                      # noqa: E402
import env_knobs                                                      # noqa: E402
import blocking_analysis                                              # noqa: E402
import phase3_routing as P3                                           # noqa: E402

failures = []

ROOT_NET, SIG_P, SIG_N = 1, 2, 3


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def board():
    names = {ROOT_NET: '/TAPPED', SIG_P: '/SIG_P', SIG_N: '/SIG_N'}
    return PCBData(
        board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                             copper_layers=['F.Cu', 'B.Cu'],
                             board_bounds=(0.0, 0.0, 50.0, 50.0)),
        nets={i: Net(net_id=i, name=n) for i, n in names.items()},
        footprints={}, vias=[], segments=[], pads_by_net={}, zones=[])


def run(joint_routes_half, joint_strands_partner=False):
    log = []
    seen = {}
    pcb = board()
    routed_results = {SIG_P: {'path': ['old_p']}, SIG_N: {'path': ['old_n']}}
    blocker = SimpleNamespace(net_id=SIG_P, net_name='/SIG_P')

    def rip_up_net(nid, *a, **k):
        log.append(('rip', nid))
        prev = routed_results.pop(nid, None)
        return {'failed_pads_info': [], 'prev': prev}, [nid], True

    def restore_net(nid, saved, *a, **k):
        log.append(('restore', nid))
        routed_results[nid] = saved['prev']

    def reroute(items, *a, **k):
        ids = [it[0] for it in items]
        log.append(('reroute', ids))
        stranded = []
        for it in items:
            if it[0] == SIG_P and (ids == [SIG_P] or not joint_routes_half):
                stranded.append((it, 2))
            elif it[0] == SIG_N and joint_strands_partner:
                stranded.append((it, 1))
            else:
                routed_results[it[0]] = {'path': ['new']}
        return stranded

    def abandon(metric, pcb_data, config, state, net_id, completed, retry,
                stranded, *a, **k):
        seen['stranded'] = [st[0][0] for st in stranded]
        return False, ''

    stubs = {
        'analyze_frontier_blocking': lambda *a, **k: [blocker],
        'record_frontier_blocking': lambda *a, **k: None,
        'filter_rippable_blockers': lambda b, *a, **k: (list(b), {SIG_P}),
        'rip_refusal': lambda *a, **k: None,
        'rip_up_net': rip_up_net,
        'restore_net': restore_net,
        'build_single_ended_obstacles': lambda *a, **k: (None, None),
        'route_multipoint_taps': lambda *a, **k: {
            'tap_edges_failed': 0, 'new_segments': [], 'new_vias': []},
        '_reroute_phase3_ripped_nets': reroute,
        '_phase3_abandon_retry': abandon,
        'record_net_event': lambda *a, **k: None,
        'LEG_RIP_ENABLED': False,
    }
    saved = {n: getattr(P3, n) for n in stubs if hasattr(P3, n)}
    saved_ba = (blocking_analysis.apply_known_blockers,
                blocking_analysis.rank_blockers)
    saved_knob = env_knobs.PAIR_RIP
    try:
        for n, v in stubs.items():
            setattr(P3, n, v)
        blocking_analysis.apply_known_blockers = lambda *a, **k: None
        blocking_analysis.rank_blockers = lambda *a, **k: None
        env_knobs.PAIR_RIP = True
        config = SimpleNamespace(max_rip_up_count=1, ripup_blocker_select='count',
                                 ripup_abandon_metric='stranded', debug_lines=False)
        state = SimpleNamespace(working_obstacles=None, net_obstacles_cache=None,
                                ripped_route_layer_costs={},
                                ripped_route_via_positions={},
                                terminal_restores={}, pending_multipoint_nets={},
                                multipoint_taps_done=set(),
                                collision_refused_net_ids=set())
        completed = {'tap_edges_failed': 1, 'new_segments': [], 'new_vias': [],
                     'mst_edges': [(0, 1, 1.0)]}
        try:
            P3.try_phase3_ripup(
                ROOT_NET, completed, {('e', 0): ([(1, 1, 0)], (1.0, 1.0))}, [], [],
                pcb, config, state, [SIG_P, SIG_N], [], [], {}, routed_results,
                {}, [], {}, {}, None, None, [])
        except Exception as e:
            seen['error'] = repr(e)
    finally:
        for n, v in saved.items():
            setattr(P3, n, v)
        (blocking_analysis.apply_known_blockers,
         blocking_analysis.rank_blockers) = saved_ba
        env_knobs.PAIR_RIP = saved_knob
    seen['final'] = dict(routed_results)
    return log, seen


def main():
    print('check 1: joint re-route routes the half')
    log, seen = run(joint_routes_half=True)
    check('both re-routed together', ('reroute', [SIG_P, SIG_N]) in log, str(log))
    check('partner keeps its new route',
          seen['final'].get(SIG_N) == {'path': ['new']}, str(seen))
    check('partner not restored', ('restore', SIG_N) not in log, str(log))
    check('ran to the end', 'error' not in seen, str(seen))

    for label, strands in (('check 2: joint re-route fails the half', False),
                           ('check 3: ... and strands the partner', True)):
        print(label)
        log, seen = run(joint_routes_half=False, joint_strands_partner=strands)
        check('both re-routed together', ('reroute', [SIG_P, SIG_N]) in log, str(log))
        check('partner back on its own copper',
              seen['final'].get(SIG_N) == {'path': ['old_n']}, str(seen))
        check('partner not stranded', SIG_N not in seen.get('stranded', [SIG_N]),
              str(seen))
        check('ran to the end', 'error' not in seen, str(seen))


if __name__ == '__main__':
    main()
    if failures:
        print(f'FAILED: {len(failures)}')
        sys.exit(1)
    print('PASSED')
