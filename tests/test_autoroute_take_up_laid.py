#!/usr/bin/env python3
"""autoroute.take_up_laid: the copper a step laid for a pair it could not couple is taken up before the route step.

route_diff's single-ended fallback routes each member of a pair it could not couple on its own, one at a time, before
the route step routes the rest of the board; on an edge connector one such member ran along the finger row
just past the fingers' inner ends and sealed five fingers' only exit, which the route step could not take back. So
the chain takes that copper up and the route step routes those members with every other net. Checks, on a board
written here (the step's input: two nets with an escape stub each, a third net routed; its output: each stub
continued by a track and a via, the third net untouched):

1. the named nets lose exactly the tracks and vias the step laid, by uuid; the copper they came with stays;
2. a net not named keeps what the step laid;
3. the board is written as the chain's next board, its siblings beside it, and the choice said as a decision;
4. a step that laid the named nets nothing hands back its own board, and writes none;
5. the pair nets laid again single-ended first (autoroute.pair_step_followups) are graded on the board AFTER the
   take-up: a member whose violating copper was taken up is not laid alone after all, nor a coupled pair whose only
   violation was against that copper, while a coupled pair with a violation of its own still is;
6. a pair the step laid COUPLED, of which only pads beyond the trunk are still open (route_diff lists its nets among
   those left single-ended too, their reason 'peeled-terminals'), keeps its copper and is not on the route step's
   rip list, beside a pair the step could not couple, whose copper is taken up; a pair too short to couple has the
   fallback's copper alone and is taken up; a summary that gives no reasons takes up every net it lists;
7. a pair the step could not couple, whose fallback copper runs side by side for more than half of the two members'
   length together, keeps it too, at the pair gap of plain and of hostile rules; one further apart, or with a short
   leg beside a long lone one, is taken up, and so is a pair with one member laid, and one that runs side by side
   but whose one line takes a long way round to a connector's second contact;
8. ...but not where it would shut a net in: side by side along the inner ends of an edge connector's fingers, which can neither be passed
   between nor drilled, it is taken up, and the net is named; a hand's breadth further in it is kept. By plain and by hostile rules;
9. ...nor where it shuts them in only together: a little further in than that each finger still has its way when asked alone, but one's way takes the
   next one's. The whole chain is run, the pair step's output given: the first pass ends with nets open, the plan has fewer open without the pair, so it is
   taken up and every net is joined. Where the first pass joins them all, it is not. kicad-cli's DRC finds nothing on either
   (exit 77, skipped, without kicad-cli, once the rest has passed).

    python3 tests/test_autoroute_take_up_laid.py
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP                                        # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def seg(x1, y1, x2, y2, net, u):
    return (f'\t(segment\n\t\t(start {x1} {y1})\n\t\t(end {x2} {y2})\n\t\t(width 0.15)\n\t\t(layer "F.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def via(x, y, net, u):
    return (f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.45)\n\t\t(drill 0.2)\n\t\t(layers "F.Cu" "B.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def board(items, contacts=()):
    """CONTACTS: [(net, x, y)], pads of a second part"""
    pads = ''.join(f'\t\t(pad "{i}" smd rect (at 0 {i * 2}) (size 1 0.6) (layers "F.Cu") (net "{n}"))\n'
                   for i, n in enumerate(('A', 'B', 'C'), 1))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            '\t(net 0 "")\n\t(net 1 "A")\n\t(net 2 "B")\n\t(net 3 "C")\n'
            '\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 40 30)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n'
            '\t(footprint "t:u"\n\t\t(layer "F.Cu")\n\t\t(at 5 5)\n'
            '\t\t(property "Reference" "U1"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n' + pads + '\t)\n'
            + ('\t(footprint "t:j"\n\t\t(layer "F.Cu")\n\t\t(at 0 0)\n'
               '\t\t(property "Reference" "J1"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n'
               + ''.join(f'\t\t(pad "{i}" smd rect (at {x} {y}) (size 0.3 0.3) (layers "F.Cu") (net "{n}"))\n'
                         for i, (n, x, y) in enumerate(contacts, 1)) + '\t)\n' if contacts else '')
            + ''.join(items) + ')\n')


def edge_connector(r, items, k=7):
    """a row of K fingers at the board's edge, their gaps too narrow for a track and they for a via, each net (S1..) with a pad inside the
    board; A and B with a pad on either side"""
    w, pitch = r['finger'], r['finger'] + r['clearance'] * 1.2
    nets = ['A', 'B'] + [f'S{i}' for i in range(1, k + 1)]
    row = [(f'S{i}', 20 + (i - (k + 1) / 2) * pitch, 27, w, 4) for i in range(1, k + 1)]
    pads = row + [(f'S{i}', 20 + 3 * (i - (k + 1) / 2), 5, 1, 1) for i in range(1, k + 1)]
    pads += [(n, x, y, 0.4, r['track']) for n, y in (('A', r['y']), ('B', r['y'] - r['track'] - r['clearance'])) for x in (3, 37)]
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n\t(net 0 "")\n'
            + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(nets, 1))
            + '\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 40 29.3)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t)\n\t\t(layer "Edge.Cuts")\n\t)\n'
            '\t(footprint "t:j"\n\t\t(layer "F.Cu")\n\t\t(at 0 0)\n'
            '\t\t(property "Reference" "J1"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n'
            + ''.join(f'\t\t(pad "{j}" smd rect (at {x:.4f} {y:.4f}) (size {a:.4f} {b}) (layers "F.Cu") (net "{n}"))\n'
                      for j, (n, x, y, a, b) in enumerate(pads, 1)) + '\t)\n' + ''.join(items) + ')\n')


RULES = {'plain': dict(track=0.15, clearance=0.15, via=0.5, drill=0.3, finger=0.4, grid=0.05),
         'hostile': dict(track=0.5, clearance=0.45, via=1.2, drill=0.6, finger=1.0, grid=0.1)}


TOGETHER = "each finger has its way alone, not all together: taken up, all joined"
CHAINS = (('plain', 0.56, 7, True, TOGETHER), ('plain', 0.8, 7, False, "the first pass joins them all: not taken up"),
          ('hostile', 1.7, 12, True, TOGETHER), ('hostile', 2.2, 7, False, "the first pass joins them all: not taken up"))


def project(path, r):
    """the board's own rules, beside it"""
    rules = {'min_clearance': r['clearance'], 'min_track_width': r['track'], 'min_via_diameter': r['via'], 'min_through_hole_diameter': r['drill'],
             'min_via_annular_width': 0.05, 'min_copper_edge_clearance': 0.1}
    cls = {'name': 'Default', 'clearance': r['clearance'], 'track_width': r['track'], 'via_diameter': r['via'], 'via_drill': r['drill']}
    with open(path[:-3] + 'pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': rules}}, 'net_settings': {'classes': [cls]}}, fh)


def chain(kind, off, k, work):
    """(in a process of its own) autoroute on the edge connector's board with the pair OFF inside the fingers' ends, route_diff's place taken by that copper:
    routed.kicad_pcb in WORK, and the last line printed says the nets open and whether the pair was taken up"""
    from check_connected import run_connectivity_check
    r = dict(RULES[kind], y=25 - off)
    y2 = r['y'] - r['track'] - r['clearance']
    name = lambda t: t.replace('"A"', '"D_P"').replace('"B"', '"D_N"')                                    # noqa: E731
    src, dst = os.path.join(work, 'in.kicad_pcb'), os.path.join(work, 'routed.kicad_pcb')
    open(src, 'w').write(name(edge_connector(r, [], k)))
    project(src, r)
    laid = name(edge_connector(r, [seg(3, y, 37, y, n, u).replace('(width 0.15)', f"(width {r['track']})")
                                   for n, y, u in (('A', r['y'], 'a1'), ('B', y2, 'b1'))], k))
    run = AP.Chain.run

    def pair_step(self, kind_, args, tag, *more, **kw):
        if kind_ != 'diff':
            return run(self, kind_, args, tag, *more, **kw)
        self.n += 1
        out = os.path.join(self.work, f'step{self.n:02d}_{tag}.kicad_pcb')
        open(out, 'w').write(laid)
        shutil.copy(self.cur[:-3] + 'pro', out[:-3] + 'pro')
        self.started.add(tag)
        return out, {'single_ended_followup_nets': ['D_P', 'D_N']}, None
    AP.Chain.run = pair_step
    sys.argv = ['autoroute.py', src, dst, '--no-bus-step', '--board-rules']
    AP.main()
    taken = any(f.endswith(('_pairs_beside.kicad_pcb', '_diffpairs_uncoupled.kicad_pcb')) for f in os.listdir(dst + '.autoroute'))
    with contextlib.redirect_stdout(io.StringIO()):
        left = run_connectivity_check(dst, quiet=True)
    print('CHAIN: ' + json.dumps([len(left), taken]), flush=True)
    return 0


def kicad_drc(path):
    """kinds of copper violation kicad-cli finds on the board under its own project's rules; None without kicad-cli"""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    rep = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error', '--output', rep, path], capture_output=True,
                   check=True, timeout=300, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(rep, encoding='utf-8') as fh:
        return sorted(v['type'] for v in json.load(fh)['violations'])


class Ch:
    def __init__(self, work, drc=None, cur=None):
        self.work, self.n, self.said = work, 3, []
        self.drc, self.cur = drc or {}, cur

    def accept(self, out):
        if out:
            self.cur = out

    def drc_nets(self, b):
        return set(self.drc.get(os.path.basename(b), ()))

    def end_step(self):
        pass

    def decide(self, tag, kept, why, **kw):
        self.said.append((tag, kept, why, kw))

    def shut_by_pairs(self, board, before, pairs, gone, sizes):
        import ways_on
        return ways_on.shut_by_pairs(board, before, pairs, gone, **sizes)


def main():
    stubs = [seg(5, 7, 6, 7, 'A', 'a0'), seg(5, 9, 6, 9, 'B', 'b0'), seg(5, 11, 20, 11, 'C', 'c0')]
    laid = [seg(6, 7, 15, 7, 'A', 'a1'), via(15, 7, 'A', 'a2'), seg(6, 9, 15, 9, 'B', 'b1'), via(15, 9, 'B', 'b2'),
            seg(20, 11, 25, 11, 'C', 'c1')]
    no_kicad = False
    with tempfile.TemporaryDirectory() as td:
        before, after = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'pairs.kicad_pcb')
        open(before, 'w').write(board(stubs))
        open(after, 'w').write(board(stubs + laid))
        open(after[:-len('.kicad_pcb')] + '.kicad_pro', 'w').write('{}')
        ch = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            out = AP.take_up_laid(ch, before, after, ['A', 'B'], 'diffpairs_uncoupled', 'diffpairs')
            p = parse_kicad_pcb(out)
        ids = {n.name: i for i, n in p.nets.items()}
        uu = {x.uuid for x in list(p.segments) + list(p.vias)}
        expect(out != after and os.path.basename(out) == 'step04_diffpairs_uncoupled.kicad_pcb',
               f"a new board, the chain's next ({os.path.basename(out)})")
        expect(os.path.exists(out[:-len('.kicad_pcb')] + '.kicad_pro'), "...its project beside it")
        expect({'a0', 'b0'} <= uu and not {'a1', 'a2', 'b1', 'b2'} & uu,
               f"the named nets keep the copper they came with and lose what the step laid ({sorted(uu)})")
        expect({'c0', 'c1'} <= uu, "a net not named keeps what the step laid")
        expect(len([s for s in p.segments if s.net_id == ids['A']]) == 1
               and not [v for v in p.vias if v.net_id in (ids['A'], ids['B'])], "...counted on the parsed board")
        # (a decision is the PAIR step's: the Autorouter tab puts a decision on the row of its tag, and no row is
        # named for the take-up's own step file)
        expect(ch.said and ch.said[0][0] == 'diffpairs' and ch.said[0][3].get('step') == 'diffpairs_uncoupled'
               and ch.said[0][3].get('nets') == ['A', 'B'] and '2 track(s), 2 via(s)' in ch.said[0][2],
               f"said as the pair step's decision ({ch.said and ch.said[0][:1] + ch.said[0][2:3]})")
        ch2 = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            same = AP.take_up_laid(ch2, after, after, ['A', 'B'], 'diffpairs_uncoupled', 'diffpairs')
        expect(same == after and not ch2.said, "a step that laid the named nets nothing: its own board, no decision")
        # 5. A and B are the members the pair step could not couple; C is a coupled pair net. On the step's own board
        # A's laid track violates C; the take-up removes it.
        a = {'globs': {'A': '/A', 'B': '/B', 'C': '/C'}, 'pair_nets': ['A', 'B', 'C'], 'track': 0.15, 'clearance': 0.15, 'via': 0.45, 'drill': 0.2,
             'grid': 0.1}
        summ = {'single_ended_followup_nets': ['A', 'B']}
        for taken_drc, want, what in (
                ((), [], "a violation only the taken-up copper made: nothing laid again first"),
                (('C',), ['C'], "a coupled pair's own violation, still there after the take-up: laid again")):
            ch5 = Ch(td, drc={'pairs.kicad_pcb': ('A', 'C'),
                              'step04_diffpairs_uncoupled.kicad_pcb': taken_drc}, cur=after)
            with contextlib.redirect_stdout(io.StringIO()):
                rip, reroute = AP.pair_step_followups(ch5, a, before, after, summ, set())
            expect(rip == ['/A', '/B'] and reroute == want
                   and os.path.basename(ch5.cur) == 'step04_diffpairs_uncoupled.kicad_pcb'
                   and ch5.said[-1][0] == 'diffpairs' and ch5.said[-1][3].get('reroute') == want,
                   f"{what} (rip {rip}, reroute {reroute})")
        # 6. A is a net of a pair laid coupled, a pad of it beyond the trunk still open; B of one the step could not
        # couple.
        both = {'single_ended_followup_nets': ['A', 'B']}
        for reasons, stays, what in (
                ({'A': 'peeled-terminals', 'B': 'coupled-route-failed'}, {'A'},
                 "a pair laid coupled with pads still to join keeps its copper, off the rip list"),
                ({'A': 'peeled-terminals', 'B': 'peeled-terminals'}, {'A', 'B'},
                 "nothing but such pairs: the step's own board goes on, and nothing may be ripped"),
                ({'A': 'electrically-short', 'B': 'no-escape-path'}, set(),
                 "a pair too short to couple has the fallback's copper alone: taken up"),
                (None, set(), "a summary without the reasons: every net it lists is taken up")):
            ch6 = Ch(td, cur=after)
            with contextlib.redirect_stdout(io.StringIO()):
                rip, reroute = AP.pair_step_followups(
                    ch6, a, before, after, dict(both, **({'single_ended_followup_reasons': reasons} if reasons else {})),
                    set())
                p = parse_kicad_pcb(ch6.cur)
            uu = {x.uuid for x in list(p.segments) + list(p.vias)}
            kept = {n for n, u in (('A', {'a1', 'a2'}), ('B', {'b1', 'b2'})) if u <= uu}
            gone = {n for n, u in (('A', {'a1', 'a2'}), ('B', {'b1', 'b2'})) if not u & uu}
            expect(kept == stays and gone == {'A', 'B'} - stays and {'a0', 'b0', 'c0', 'c1'} <= uu
                   and rip == [a['globs'][n] for n in ('A', 'B') if n not in stays] and reroute == []
                   and (ch6.cur == after) == (stays == {'A', 'B'}),
                   f"{what} (kept {sorted(kept)}, rip {rip})")
        # 7. The same two nets, their fallback copper beside each other or not, by the board's own pair gap.
        def l(net, x1, y, x2, w):
            return seg(x1, y, x2, y, net, f'{net.lower()}1').replace('(width 0.15)', f'(width {w})')
        for rules, w, gap in (('plain', 0.15, 0.15), ('hostile', 0.5, 0.45)):
            step = w + gap
            for copper, stays, what in (
                    ([l('A', 6, 15, 26, w), l('B', 6, 15 + step, 26, w)], True, "side by side all the way: kept"),
                    ([l('A', 6, 15, 26, w), l('B', 6, 15 + step + 2 * gap, 26, w)], False, "three gaps apart: taken up"),
                    ([l('A', 6, 15, 36, w), l('B', 6, 15 + step, 12, w)], False,
                     "a short leg beside a long one: taken up"),
                    ([l('A', 6, 15, 26, w)], False, "one member laid: taken up")):
                open(before, 'w').write(board([]))
                open(after, 'w').write(board(copper))
                ch7 = Ch(td, cur=after)
                with contextlib.redirect_stdout(io.StringIO()):
                    rip, _ = AP.pair_step_followups(ch7, dict(a, pair_nets=['A', 'B'], clearance=gap), before, after,
                                                    both, set())
                expect((ch7.cur == after) == stays and rip == ([] if stays else ['/A', '/B'])
                       and ('side by side' in ch7.said[-1][2]) == stays, f"{rules} rules, {what} (rip {rip})")
            # (a line's two contacts at the pair's far end, 4 mm apart; B's joined straight, or round three sides of a square)
            far = [(n, x, y) for n, y in (('A', 15), ('B', 15 + step)) for x in (6, 26, 30)]
            for detour, stays, what in ((0, True, "both lines straight to their second contacts: kept"),
                                        (8, False, "one line a long way round to its second contact: taken up")):
                y2 = 15 + step
                loop = [(26, y2), (26, y2 + detour), (30, y2 + detour), (30, y2)] if detour else [(26, y2), (30, y2)]
                open(before, 'w').write(board([], far))
                open(after, 'w').write(board([l('A', 6, 15, 26, w), l('A', 26, 15, 30, w), l('B', 6, y2, 26, w)] + [
                    seg(*p, *q, 'B', 'b1').replace('(width 0.15)', f'(width {w})') for p, q in zip(loop, loop[1:])], far))
                ch7 = Ch(td, cur=after)
                with contextlib.redirect_stdout(io.StringIO()):
                    rip, _ = AP.pair_step_followups(ch7, dict(a, pair_nets=['A', 'B'], clearance=gap), before, after,
                                                    both, set())
                expect((ch7.cur == after) == stays and rip == ([] if stays else ['/A', '/B']), f"{rules} rules, {what} (rip {rip})")
        # 8. An edge connector: its fingers end at y = 25, and the pair runs past them just clear of them, or far enough in.
        for kind, r in RULES.items():
            for off, stays, what in ((r['clearance'] + r['track'] / 2 + 0.03, False, "along the fingers' inner ends: taken up"),
                                     (8.0, True, "further in, room for a via before it: kept")):
                r['y'] = 25 - off
                w, y2 = r['track'], r['y'] - r['track'] - r['clearance']
                open(before, 'w').write(edge_connector(r, []))
                for b in (before, after):
                    project(b, r)
                open(after, 'w').write(edge_connector(r, [l('A', 3, r['y'], 37, w), l('B', 3, y2, 37, w)]))
                ch8 = Ch(td, cur=after)
                a8 = dict(a, pair_nets=['A', 'B'], pair_gap=r['clearance'], board_rules=True,
                          **{k: r[k] for k in ('track', 'clearance', 'via', 'drill', 'grid')})
                with contextlib.redirect_stdout(io.StringIO()):
                    rip, _ = AP.pair_step_followups(ch8, a8, before, after, both, set())
                expect((ch8.cur == after) == stays and rip == ([] if stays else ['/A', '/B'])
                       and ('shut in S' in ch8.said[-1][2]) != stays, f"{kind} rules, {what} ({ch8.said[-1][2][:150]})")
        # 9. The same board through the whole chain (four at a time, half a minute each).
        runs = []
        for kind, off, k, taken, what in CHAINS:
            work = tempfile.mkdtemp(dir=td)
            runs.append((f'{kind} rules, {what}', taken, work, subprocess.Popen(
                [sys.executable, os.path.abspath(__file__), '--chain', kind, str(off), str(k), work], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
                encoding='utf-8', errors='replace')))
        for what, taken, work, p in runs:
            text = p.communicate()[0]
            got = [json.loads(t[7:]) for t in text.splitlines() if t.startswith('CHAIN: ')]
            expect(got == [[0, taken]], f"{what} ([nets open, pair taken up] {got or text[-600:]})")
            bad = kicad_drc(os.path.join(work, 'routed.kicad_pcb')) if got else []
            no_kicad = no_kicad or bad is None
            expect(not bad, f"...and kicad-cli's DRC finds nothing ({bad})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute takes up the copper the pair step laid for a pair it could not couple" + (" (no kicad-cli: its DRC not run)" if no_kicad else ""))
    return 77 if no_kicad else 0


if __name__ == '__main__':
    raise SystemExit(chain(sys.argv[2], float(sys.argv[3]), int(sys.argv[4]), sys.argv[5]) if sys.argv[1:2] == ['--chain'] else main())
