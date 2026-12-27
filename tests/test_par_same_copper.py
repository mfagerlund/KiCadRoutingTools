#!/usr/bin/env python3
"""A pass whose items children run ahead (par.spread) lays the copper of the plain loop, at any number of cores.

Rows, on a board of 16 nets, six of whose joins cross each other and ten of which lie apart:
  1. the loop over `_attempt_edge`, each join's copper on the board for the next: the same copper and the same via
     ledgers and books with nothing kept, at one core, at two and at six; at six, answers did come from children (Linux).
  2. every kept answer worked out again (KRT_PAR_CHECK) is the answer kept.
  3. asked again on the finished board, each join is answered from the store, and as the call itself answers.
  4. a foreign track moved inside a join's window: another key, worked out again.
  5. the same under hostile (coarse) rules.
  6. off the board path nothing is kept and nothing forks.
  7. a loop left by `break`, and one whose body raises, leave no child behind and no child goes on as the parent.

    python3 tests/test_par_same_copper.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import clearance_ledger                                         # noqa: E402
import env_knobs                                                # noqa: E402
import fab_tiers                                                # noqa: E402
import net_rescue                                               # noqa: E402
import plane_pad_tap                                            # noqa: E402
import pair_exchange                                            # noqa: E402
import par                                                      # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from routing_config import GridRouteConfig                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []
FORKS = hasattr(os, 'fork') and hasattr(os, 'memfd_create')
N = 16


HERE = net_rescue._attempt_edge_here


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def _board():
    b = RoutingBoard(w=150, h=60, layers=('F.Cu', 'B.Cu'))
    ends = []
    for i in range(N):
        if i % 3 == 0:
            x, y, x2, y2 = 5.0 + i, 8.0, 5.0 + (i * 7) % 18, 20.0
        else:
            x, y = 40.0 + 20.0 * (i % 5), 10.0 + 20.0 * (i // 6)
            x2, y2 = x + 4.0, y + 1.0
        b.pad(f'U{i}', x, y, f'N{i}')
        b.pad(f'V{i}', x2, y2, f'N{i}')
        ends.append((x, y, x2, y2))
    b.ring([(2.0, 14.0), (18.0, 14.0), (18.0, 14.4), (2.0, 14.4)], 'WALL', w=0.2)
    d = tempfile.mkdtemp(prefix='par_')
    p = os.path.join(d, 'b.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return parse_kicad_pcb(p), ends


def _cfg(track=0.2, clearance=0.2):
    return GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, track_width=track, clearance=clearance, via_size=0.6,
                           via_drill=0.3)


def _copper(pcb):
    return ([(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id) for s in pcb.segments],
            [(v.x, v.y, v.size, v.drill, tuple(v.layers), v.net_id) for v in pcb.vias])


def _gap(e):
    return (((e[0] - e[2]) ** 2 + (e[1] - e[3]) ** 2) ** 0.5, *e)


def _writes(pcb, net_id, *a, **kw):
    """`_attempt_edge_here`, with the rows a join under the asked rules writes to the run's books: this board needs none."""
    plane_pad_tap.note_clearance_used(pcb, 0.2 - net_id / 1000, net_id=net_id, requested=0.2, site='test')
    if net_id % 3 == 0:
        fab_tiers.warn_fab_escalation(f'net {net_id % 2}')
    return HERE(pcb, net_id, *a, **kw)


def _run(cores, cfg, ask=None, keep=False):
    ask = ask or net_rescue._attempt_edge
    env_knobs.CORES = cores
    if not keep:
        with contextlib.redirect_stdout(io.StringIO()):
            net_rescue.exhausted_reset()
    pcb, ends = _board()
    fab_tiers.reset_ledger()
    clearance_ledger.reset()
    pcb._unblock_via_sizes, pcb._via_unblock_failed, pcb._via_place_fail_memo = {}, set(), set()
    ids = {n.name: i for i, n in pcb.nets.items()}
    out = []
    with contextlib.redirect_stdout(io.StringIO()) as log:
        for i in par.spread(range(N), par.copper_of(pcb)):
            r, used = ask(pcb, ids[f'N{i}'], _gap(ends[i]), cfg, None)
            out.append((r is not None, None if used is None else sorted((k, repr(v)) for k, v in vars(used).items())))
            if r is not None:
                pcb.segments.extend(r['new_segments'])
                pcb.vias.extend(r.get('new_vias') or [])
    led = (sorted(pcb._unblock_via_sizes.items()), sorted(pcb._via_unblock_failed), sorted(pcb._via_place_fail_memo),
           fab_tiers._LEDGER['narrowed'][:], fab_tiers._LEDGER['fab_tier'][:], clearance_ledger.get_min(),
           getattr(pcb.board_info, 'min_clearance_used', None))
    return (_copper(pcb), out, led), pcb, ends, ids, dict(par._SAID), log.getvalue()


def rows(cfg, tag):
    want, *_ = _run(1, cfg, ask=net_rescue._attempt_edge_here)
    n = sum(ok for ok, _u in want[1])
    print(f'{tag}: {n} of {N} joined, {len(want[0][0])} segments, {len(want[0][1])} vias, {len(want[2][3])} narrowing(s), least clearance {want[2][5]}')
    check(n > N // 2, 'the board routes')
    for cores in (1, 2, 6):
        got, pcb, ends, ids, said, _log = _run(cores, cfg)
        check(got == want, f'{cores} core(s): the same copper, sizes, ledgers and books')
        check((said['ahead'] > 0 and said['forks'] > 0) == (cores > 1 and FORKS),
              f"{cores} core(s): {said['forks']} fork(s), {said['ahead']} answer(s) run ahead")
    env_knobs.PAR_CHECK = True
    got, pcb, ends, ids, said, log = _run(6, cfg)
    env_knobs.PAR_CHECK = False
    check(got == want and said['wrong'] == 0 and 'PAR CHECK' not in log, 'each kept answer is what the call gives')
    env_knobs.CORES = 1
    same = 0
    with contextlib.redirect_stdout(io.StringIO()):
        for i in range(N):
            ask = (pcb, ids[f'N{i}'], _gap(ends[i]), cfg, None)
            a, b, c = net_rescue._attempt_edge(*ask), net_rescue._attempt_edge(*ask), net_rescue._attempt_edge_here(*ask)
            same += repr(a[0]) == repr(b[0]) == repr(c[0])
    check(same == N and par._SAID['kept'] >= N, f'asked again on the finished board: {same} of {N} the same')


def main():
    pair_exchange.opt_in_reset('board')
    net_rescue._attempt_edge_here = _writes
    rows(_cfg(), '1-3. plain rules')
    env_knobs.CORES = 1
    with contextlib.redirect_stdout(io.StringIO()):
        net_rescue.exhausted_reset()
        pcb, ends = _board()
        ids = {n.name: i for i, n in pcb.nets.items()}
        for nudge in (0.0, 0.0, 0.05):
            pcb.segments[0].start_x += nudge
            net_rescue._attempt_edge(pcb, ids['N0'], _gap(ends[0]), _cfg(), None)
    check((par._SAID['calls'], par._SAID['kept']) == (3, 1), f"4. a moved track is another question: {par._SAID['kept']} of 3 kept")
    rows(_cfg(track=0.5, clearance=0.4), '5. hostile rules')
    pair_exchange.opt_in_reset(None)
    *_, said, _log = _run(6, _cfg())
    check(said['calls'] == 0 and said['forks'] == 0, '6. off the board path: nothing kept, no fork')
    pair_exchange.opt_in_reset('board')
    env_knobs.CORES = 4
    me, seen = os.getpid(), []
    for i in par.spread(range(50)):
        seen.append(i)
        if i == 3 and os.getpid() == me:
            break
    try:
        for i in par.spread(range(50)):
            if i == 5:
                raise KeyError(i)
    except KeyError:
        pass
    left = False
    if FORKS:
        try:
            left = os.waitpid(-1, os.WNOHANG) is not None
        except ChildProcessError:
            pass
    check(os.getpid() == me and seen == [0, 1, 2, 3] and not left and par._HUB is None, '7. break and raise: no child left')
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAIL(S)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
