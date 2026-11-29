#!/usr/bin/env python3
"""KICAD_PAIR_RIP, narrow: the partner of a ripped named-pair half comes out
only after the half has failed to re-route on its own.

Ripping the partner up front (with the blocker) tore up a pair half that
had nothing to do with the failure whenever the blocker re-routed fine by
itself; the extra re-route then moved or lost the partner. The partner rip
is now lazy: the tap rip-up rips the blocker, re-routes it, and only if it
is left with no route (or only its old copper restored, still open) does it
rip the routed partner and re-route both together.

try_phase3_ripup is driven with its board-facing helpers stubbed, so the
test sees exactly which nets are ripped and in which order.

Checks:
  1. The half re-routes alone: the partner is never ripped.
  2. The half fails alone: the partner is ripped AFTER that first re-route,
     both re-route together, and the abandon arbitration sees no strand.
  3. Knob off: the partner is never ripped, even when the half fails.

    python3 tests/test_pair_rip_lazy_partner.py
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


def run(half_reroutes_alone, knob=True):
    """Drive one tap rip-up whose single blocker is SIG_P. Returns the event
    log: ('rip', net) and ('reroute', [nets]) in call order, plus the
    stranded list the abandon arbitration saw."""
    log = []
    seen = {}
    pcb = board()
    routed_results = {SIG_P: {'path': [1]}, SIG_N: {'path': [1]}}
    blocker = SimpleNamespace(net_id=SIG_P, net_name='/SIG_P')

    def rip_up_net(nid, *a, **k):
        log.append(('rip', nid))
        routed_results.pop(nid, None)
        return {'failed_pads_info': []}, [nid], True

    def reroute(items, *a, **k):
        ids = [it[0] for it in items]
        log.append(('reroute', ids))
        stranded = []
        for it in items:
            if it[0] == SIG_P and ids == [SIG_P] and not half_reroutes_alone:
                stranded.append((it, 2))          # half boxed by its partner
            else:
                routed_results[it[0]] = {'path': [2]}
        return stranded

    def abandon(metric, pcb_data, config, state, net_id, completed, retry,
                stranded, *a, **k):
        seen['stranded'] = list(stranded)
        return False, ''

    stubs = {
        'analyze_frontier_blocking': lambda *a, **k: [blocker],
        'record_frontier_blocking': lambda *a, **k: None,
        'filter_rippable_blockers': lambda b, *a, **k: (list(b), {SIG_P}),
        'rip_refusal': lambda *a, **k: None,
        'rip_up_net': rip_up_net,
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
        env_knobs.PAIR_RIP = knob
        config = SimpleNamespace(max_rip_up_count=1, ripup_blocker_select='count',
                                 ripup_abandon_metric='stranded', debug_lines=False)
        state = SimpleNamespace(working_obstacles=None, net_obstacles_cache=None,
                                ripped_route_layer_costs={},
                                ripped_route_via_positions={},
                                terminal_restores={}, pending_multipoint_nets={},
                                multipoint_taps_done=set())
        completed = {'tap_edges_failed': 1, 'new_segments': [], 'new_vias': [],
                     'mst_edges': [(0, 1, 1.0)]}
        try:
            P3.try_phase3_ripup(
                ROOT_NET, completed, {('e', 0): ([(1, 1, 0)], (1.0, 1.0))}, [], [],
                pcb, config, state, [SIG_P, SIG_N], [], [], {}, routed_results,
                {}, [], {}, {}, None, None, [])
        except Exception as e:  # later bookkeeping may need more stubs
            seen['error'] = repr(e)
    finally:
        for n, v in saved.items():
            setattr(P3, n, v)
        (blocking_analysis.apply_known_blockers,
         blocking_analysis.rank_blockers) = saved_ba
        env_knobs.PAIR_RIP = saved_knob
    return log, seen


def main():
    print('check 1: half re-routes alone')
    log, seen = run(half_reroutes_alone=True)
    check('rip-up reached the re-route', ('reroute', [SIG_P]) in log
          or any(e[0] == 'reroute' for e in log), str(log))
    check('partner never ripped', ('rip', SIG_N) not in log, str(log))
    check('ran to the end', 'error' not in seen, str(seen))

    print('check 2: half fails alone')
    log, seen = run(half_reroutes_alone=False)
    i_first = log.index(('reroute', [SIG_P])) if ('reroute', [SIG_P]) in log else -1
    i_prip = log.index(('rip', SIG_N)) if ('rip', SIG_N) in log else -1
    check('half first re-routed alone', i_first >= 0, str(log))
    check('partner ripped after that failure', 0 <= i_first < i_prip, str(log))
    check('both re-routed together', ('reroute', [SIG_P, SIG_N]) in log, str(log))
    check('no strand left for the abandon check',
          seen.get('stranded') == [], str(seen))
    check('ran to the end', 'error' not in seen, str(seen))

    print('check 3: knob off')
    log, seen = run(half_reroutes_alone=False, knob=False)
    check('partner never ripped', ('rip', SIG_N) not in log, str(log))


if __name__ == '__main__':
    main()
    if failures:
        print(f'FAILED: {len(failures)}')
        sys.exit(1)
    print('PASSED')
