#!/usr/bin/env python3
"""KICAD_PAIR_RIP: a phase-3 tap rip-up that hits one half of a named P/N pair
rips the partner with it, so both re-route together.

A P/N pair routed as two single nets (no diff-pair run, or copper from an
earlier step) is not in diff_pair_by_net_id, so the tap rip-up took only the
blocking half. That half then re-routed against its partner, which still hugs
the old path, failed, and the rip was restored ("tap rip-up lost 2 pad(s) to
gain 1"). The fix picks the partner by name (same base and suffix convention,
other polarity), rips it whole with the blocker, and hands both to the
ripped-net re-route.

Checks:
  1. pair_partner_to_rip with the knob on: SIG_P -> SIG_N; SIG_N -> SIG_P;
     an unpaired net, an unrouted partner, an already-ripped partner, a pair
     already handled as a router diff pair, and a mixed convention (CLK+ vs
     CLK_N) give None.
  2. With the knob off it always gives None (behaviour unchanged).
  3. try_phase3_ripup consults it before choosing a partial (leg) rip and
     rips the partner it returns.

    python3 tests/test_pair_rip_named_partner.py
"""
import inspect
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import PCBData, BoardInfo, Net                      # noqa: E402
import env_knobs                                                      # noqa: E402
import phase3_routing as P3                                           # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def board():
    names = {1: '/SIG_P', 2: '/SIG_N', 3: '/LONE', 4: '/CLK+', 5: '/CLK_N',
             6: '/DAT_P', 7: '/DAT_N'}
    return PCBData(
        board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'},
                             copper_layers=['F.Cu', 'B.Cu'],
                             board_bounds=(0.0, 0.0, 50.0, 50.0)),
        nets={i: Net(net_id=i, name=n) for i, n in names.items()},
        footprints={}, vias=[], segments=[], pads_by_net={}, zones=[])


def main():
    if not hasattr(P3, 'pair_partner_to_rip'):
        check('pair_partner_to_rip exists', False, 'missing (pre-fix)')
        return
    pcb = board()
    routed = {i: {} for i in (1, 2, 3, 4, 5, 6)}   # 7 (/DAT_N) not routed
    f = P3.pair_partner_to_rip
    saved = env_knobs.PAIR_RIP
    try:
        env_knobs.PAIR_RIP = True
        print('check 1: knob on')
        check('SIG_P -> SIG_N', f(pcb, 1, routed, {}, set()) == 2)
        check('SIG_N -> SIG_P', f(pcb, 2, routed, {}, set()) == 1)
        check('unpaired net', f(pcb, 3, routed, {}, set()) is None)
        check('mixed convention CLK+ / CLK_N', f(pcb, 4, routed, {}, set()) is None)
        check('unrouted partner', f(pcb, 6, routed, {}, set()) is None)
        check('partner already ripped', f(pcb, 1, routed, {}, {2}) is None)
        check('router diff pair left to the pair machinery',
              f(pcb, 1, routed, {1: ('SIG', None), 2: ('SIG', None)}, set()) is None)
        env_knobs.PAIR_RIP = False
        print('check 2: knob off')
        check('off -> None', f(pcb, 1, routed, {}, set()) is None)
    finally:
        env_knobs.PAIR_RIP = saved
    print('check 3: wiring in try_phase3_ripup')
    src = inspect.getsource(P3.try_phase3_ripup)
    i_pick = src.find('pair_partner_to_rip(')
    i_leg = src.find('select_blocking_branch(')
    check('partner picked before the leg-rip choice', 0 <= i_pick < i_leg)
    check('leg rip skipped when a partner rips', '_partner is None' in src)
    check('partner ripped via rip_up_net',
          'rip_up_net(\n                _partner' in src)


if __name__ == '__main__':
    main()
    if failures:
        print(f'FAILED: {len(failures)}')
        sys.exit(1)
    print('PASSED')
