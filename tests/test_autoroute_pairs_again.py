#!/usr/bin/env python3
"""autoroute.pairs_again: a pair the pair step left open at pads of both members AND in a violation is laid again whole.

Laid again one member alone, the member closed the only way out of its partner's open pad, whose own copper stopped
short of it and was kept, protected. Checks, on a board written here (nets A and B a pair with an escape stub each that
the step continued, C a net of another pair):

1. both members lose what the step laid and keep the copper they came with, and the pair step runs on those two alone;
2. laid whole and clean, the pair stands: neither ripped nor laid again as a single;
3. still not whole, or whole but in a new violation, or no board at all: both members' copper is up and both are the
   route step's to rip, neither laid alone first;
4. a pair in a violation whose pads are all joined, or open but in no violation, is left as it was: no step runs.

    python3 tests/test_autoroute_pairs_again.py
"""
import contextlib
import io
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_autoroute_take_up_laid import AP, Ch, board, parse_kicad_pcb, seg, via   # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


STUBS = [seg(5, 7, 6, 7, 'A', 'a0'), seg(5, 9, 6, 9, 'B', 'b0'), seg(5, 11, 20, 11, 'C', 'c0')]
LAID = [seg(6, 7, 15, 7, 'A', 'a1'), via(15, 7, 'A', 'a2'), seg(6, 9, 15, 9, 'B', 'b1')]
AGAIN = [seg(6, 7, 25, 7, 'A', 'a8'), seg(6, 9, 25, 9, 'B', 'b8')]
A = {'globs': {n: '/' + n for n in 'ABCD'}, 'pair_nets': ['A', 'B', 'C', 'D']}


def run(td, reasons, reroute, outcome=None, incomplete=(), drc=()):
    """What pairs_again returns, the nets it laid again, and the uuids on the board it leaves"""
    before, after, again = (os.path.join(td, f'{n}.kicad_pcb') for n in ('in', 'pairs', 'again'))
    for path, items in ((before, STUBS), (after, STUBS + LAID), (again, STUBS + AGAIN)):
        with open(path, 'w') as fh:
            fh.write(board(items))
    ch, ran = Ch(td, drc={'again.kicad_pcb': drc}, cur=after), []

    def lay(nets):
        ran.append((list(nets), {x.uuid for x in parse_kicad_pcb(ch.cur).segments}))
        if outcome is None:
            return None, None, None
        return again, {'pair_reports': [{'p_net': 'A', 'n_net': 'B', 'outcome': outcome,
                                         'incomplete_members': list(incomplete)}]}, None

    with contextlib.redirect_stdout(io.StringIO()):
        got = AP.pairs_again(ch, A, before, {'single_ended_followup_reasons': reasons}, ['/D'], reroute, lay)
        p = parse_kicad_pcb(ch.cur)
    return got, ran, {x.uuid for x in list(p.segments) + list(p.vias)}


def main():
    peeled = {'A': 'peeled-terminals', 'B': 'peeled-terminals'}
    stubs = {'a0', 'b0', 'c0'}
    with tempfile.TemporaryDirectory() as td:
        got, ran, uu = run(td, peeled, ['B', 'C'], 'coupled')
        expect(ran == [(['A', 'B'], stubs)], f"both members taken up to their stubs, those two laid again ({ran})")
        expect(got == (['/D'], ['C']) and uu == stubs | {'a8', 'b8'},
               f"whole and clean: the pair stands, the other net still laid again ({got}, {sorted(uu)})")
        for kw, what in ((dict(outcome='partial', incomplete=['A']), "still open"),
                         (dict(outcome='coupled', drc=('B',)), "whole, in a new violation"),
                         (dict(), "no board")):
            got, ran, uu = run(td, peeled, ['B', 'C'], **kw)
            expect(got == (['/D', '/A', '/B'], ['C']) and uu == stubs,
                   f"{what}: both members up and the route step's to rip ({got}, {sorted(uu)})")
        for reasons, reroute, what in (({}, ['B'], "in a violation, every pad joined"),
                                       (peeled, ['C'], "open, in no violation"),
                                       ({'A': 'electrically-short', 'B': 'electrically-short'}, ['B'], "never laid coupled")):
            got, ran, uu = run(td, reasons, reroute, 'coupled')
            expect(got == (['/D'], reroute) and not ran and {'a1', 'a2', 'b1'} <= uu, f"{what}: left as it was ({got})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: a pair left open and in a violation is laid again whole")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
