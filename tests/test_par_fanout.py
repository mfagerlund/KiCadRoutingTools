#!/usr/bin/env python3
"""The rescue's bare-ball fanout, kept per state (`net_rescue._fanout_of`), gives what `generate_bga_fanout` gives.

glasgow_revC's U30 with the copper of 12 of its nets lifted; each net's balls are fanned in turn, every fourth net's
copper on the board for the next, asked first with the foreign parts held and then with the movable ones free.
  1. the plain call, kept answers at one core and at six: the same copper, fab ledger rows and via rule floors; at six
     the answers come from children (Linux).
  2. every kept answer worked out again (KRT_PAR_CHECK) is the answer kept.
  3. asked again on the same board: all from the store, ledger rows added as the call adds them.
  4. a foreign track by the array moved: worked out again.
  5. off the board path nothing is kept.
  6. a store with room for a few answers only: the same copper, the newest kept, never over its room.

    python3 tests/test_par_fanout.py
"""
import contextlib
import copy
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import clearance_ledger                                         # noqa: E402
import env_knobs                                                # noqa: E402
import fab_tiers                                                # noqa: E402
import net_rescue                                               # noqa: E402
import pair_exchange                                            # noqa: E402
import par                                                      # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb          # noqa: E402
from routing_config import GridRouteConfig                      # noqa: E402

FAILS = []
FORKS = hasattr(os, 'fork') and hasattr(os, 'memfd_create')
BOARD = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
N = 12


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def _run(base, nets, cfg, cores, check_too=False):
    env_knobs.CORES, env_knobs.PAR_CHECK = cores, check_too
    pcb, out = copy.deepcopy(base), []
    fab_tiers._LEDGER.update(narrowed=[], fab_tier=[])
    fab_tiers.set_rule_via_floors({})
    clearance_ledger.reset()
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        net_rescue.exhausted_reset()
        for nid in par.spread(nets, par.copper_of(pcb)):
            for held in (True, False):
                ft, fv = net_rescue._fanout_of(pcb.footprints['U30'], pcb, nid, pcb.nets[nid].name, cfg, cfg.track_width, held)
                out.append(repr((ft, fv)))
            if nets.index(nid) % 4 != 1:         # the others are weighed and not taken, as a rescue that fails
                continue
            pcb.segments.extend(Segment(start_x=t['start'][0], start_y=t['start'][1], end_x=t['end'][0], end_y=t['end'][1],
                                        width=t['width'], layer=t['layer'], net_id=t['net_id']) for t in ft)
            pcb.vias.extend(Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=v['layers'], net_id=v['net_id'])
                            for v in fv)
    env_knobs.PAR_CHECK = False
    left = repr((fab_tiers._LEDGER['narrowed'], fab_tiers._LEDGER['fab_tier'], fab_tiers.get_rule_via_floors(),
                 clearance_ledger.get_min(), getattr(pcb.board_info, 'min_clearance_used', None),
                 pcb._fanout_immovable_refs))
    return (out, left), pcb, dict(par._SAID), log.getvalue()


def main():
    with contextlib.redirect_stdout(io.StringIO()):
        base = parse_kicad_pcb(BOARD)
    fp = base.footprints['U30']
    nets = [n for n in dict.fromkeys(p.net_id for p in fp.pads) if n and 2 <= len(base.pads_by_net[n]) <= 6][::3][:N]
    base.segments = [s for s in base.segments if s.net_id not in nets]
    base.vias = [v for v in base.vias if v.net_id not in nets]
    cfg = GridRouteConfig(layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], grid_step=0.05, track_width=0.1, clearance=0.1,
                          via_size=0.45, via_drill=0.2)
    pair_exchange.opt_in_reset(None)
    want, _pcb, said, _log = _run(base, nets, cfg, 6)
    check(said['calls'] == 0 and said['forks'] == 0, '5. off the board path: nothing kept, no fork')
    laid = sum(a != "([], [])" for a in want[0])
    check(len(nets) == N and laid > N, f'{laid} of {2 * len(nets)} fanouts laid copper')
    pair_exchange.opt_in_reset('board')
    for cores in (1, 6):
        got, pcb, said, _log = _run(base, nets, cfg, cores)
        check(got == want, f'1. {cores} core(s): the same copper, ledger and floors ({said})')
        check((said['ahead'] > 0) == (cores > 1 and FORKS), f"1. {cores} core(s): {said['ahead']} answer(s) run ahead")
    got, pcb, said, log = _run(base, nets, cfg, 6, True)
    check(got == want and said['wrong'] == 0 and 'PAR CHECK' not in log, '2. each kept answer is what the call gives')
    env_knobs.CORES = 1
    ask = (fp, pcb, nets[0], pcb.nets[nets[0]].name, cfg, cfg.track_width, True)
    rows = []
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(3):
            was = len(fab_tiers._LEDGER['fab_tier']), len(fab_tiers._LEDGER['narrowed'])
            kept = par._SAID['kept']
            a = net_rescue._fanout_of(*ask)
            rows.append((repr(a), fab_tiers._LEDGER['fab_tier'][was[0]:], fab_tiers._LEDGER['narrowed'][was[1]:]))
        again = rows[0] == rows[1] == rows[2] and par._SAID['kept'] == kept + 1
        box = [min(p.global_x for p in fp.pads), min(p.global_y for p in fp.pads)]
        near = min((s for s in pcb.segments if s.net_id != nets[0]),
                   key=lambda s: abs(s.start_x - box[0]) + abs(s.start_y - box[1]))
        near.start_x += 0.01
        kept = par._SAID['kept']
        net_rescue._fanout_of(*ask)
    check(again, '3. asked again: from the store, the same')
    check(par._SAID['kept'] == kept, '4. a moved track by the array is another question')
    room, par._KEPT_MAX = par._KEPT_MAX, 0
    try:
        par._KEPT_MAX = max(map(len, par._KEPT.values())) * 3
        for cores in (1, 6):
            got, pcb, said, _log = _run(base, nets, cfg, cores)
            held = sum(map(len, par._KEPT.values()))
            check(got == want and said['gone'] > 0 and held <= par._KEPT_MAX,
                  f"6. {cores} core(s), a small store: the same, {said['gone']} dropped, {held} of {par._KEPT_MAX} bytes")
        env_knobs.CORES = 1
        par.leaf_reset()
        third = par._KEPT_MAX // 3
        for k in (b'a', b'b', b'c'):
            par._keep(k, bytes(third))
        par._used(b'a')
        par._keep(b'd', bytes(third))
        check(list(par._KEPT) == [b'c', b'a', b'd'], '6. the one longest unused goes first')
        par._keep(b'e', bytes(par._KEPT_MAX + 1))
        check(list(par._KEPT) == [b'c', b'a', b'd'], '6. an answer larger than the store is not kept')
    finally:
        par._KEPT_MAX = room
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAIL(S)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
