#!/usr/bin/env python3
"""make_way.py: a net a finished board has left open is joined over ground that other nets hold, and those are laid again
round it (pour_cut_exchange with every_net).

  python3 tests/test_2285_open_net_joined_over_others.py

The board of test_pour_cut_exchange.py without its pour: GND is a net like any other, with three pads, and the one in the
middle stands in a pocket between the routes A and B. No way leads out of it but over one of them.

  1. asked as before, for poured nets alone, the repair leaves the net as it is; asked for every net it joins it, and A and B
     are whole after, by KiCad's own check.
  2. the command does the same, on the board as KiCad reads it from the disk, and says what it joined.
  3. a route that the board given has too stays as it is drawn: with A in it, A's copper is as it was. With both in it
     nothing moves: the file is the one that went in.
  4. where the routes have no way back, all copper stands where it was; the tries for one piece and for all nets have an end.
  5. under rules of the board that are wider than the router's own (copper 0.3 mm from copper, holes 0.45 mm from copper and
     0.6 mm apart), on two layers, KiCad finds the net joined and no violation.
  6. autoroute.make_way: the board ships with fewer nets open and no violation more, else the one before; with no net open
     nothing runs, and the step says why; nor for a net that no track can join as the board is drawn.
  7. a via it lays in a pad is declared filled and capped, as each routing step declares its own.
  8. wider routes are laid again as wide as they were; a plan that has them come back thinner is no way.

Needs KiCad; exits 77 (a skip, not a pass) without it.
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                                        # noqa: E402
import test_pour_cut_exchange as T                                                          # noqa: E402
from test_pour_cut_exchange import BAD, N, WIDTH, check, copper, links, parsed              # noqa: E402

SIZES = ['--track-width', str(WIDTH), '--via-size', '0.6', '--via-drill', '0.3', '--grid-step', '0.1']


def build(path, clearance=0.2, dru='', drop='', wide=WIDTH, **how):
    """the pocket without the pour, with a project of its own; `drop`: a net whose tracks are left out; `wide`: its tracks"""
    T.build(path, **how)
    text = open(path, encoding='utf-8').read()
    text = text[:text.index('\t(zone ')] + ')\n'
    text = text.replace(f'(width {WIDTH})', f'(width {wide})')
    if drop:
        text = ''.join(ln for ln in text.splitlines(True) if not (ln.startswith('\t(segment') and f'(net "{drop}")' in ln))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': clearance, 'min_track_width': 0.2, 'min_via_diameter': 0.5,
                                                           'min_through_hole_diameter': 0.3, 'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance, 'track_width': WIDTH, 'via_diameter': 0.6,
                                                 'via_drill': 0.3}]}}, f)
    if dru:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    return path


def way(board, out, *more):
    """make_way.py run on BOARD for GND -> (what its summary says, all it said)"""
    r = subprocess.run([sys.executable, tool('make_way.py'), board, out, '--nets', 'GND', *SIZES, *more], capture_output=True, text=True,
                       encoding='utf-8', errors='replace')
    said = [ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')]
    if r.returncode or not said:
        return {}, r.stdout + r.stderr
    evidence(out, 'the net joined')
    return json.loads(said[-1][len('JSON_SUMMARY: '):]), r.stdout


@contextlib.contextmanager
def every_net(**more):
    """T.run's repair asked for every net (a repair that cannot be asked is left as it is, and check 1 says so)"""
    import inspect
    import pour_cut_exchange as X
    real = X.repair_cut_pieces
    asked = {'every_net': True, **more} if 'every_net' in inspect.signature(real).parameters else {}
    X.repair_cut_pieces = lambda *a, **k: real(*a, **asked, **k)
    try:
        yield
    finally:
        X.repair_cut_pieces = real


def marked(board, out):
    """the text of the via that a repair of BOARD lays in the middle of GND's pad, in the file make_way.py writes"""
    import make_way
    import pour_cut_exchange as X

    def lays(board_file, *_a, **_k):
        text = open(board_file, encoding='utf-8').read().rstrip()
        via = f'\t(via (at 10 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "GND") (uuid "{T._u()}"))\n'
        with open(board_file, 'w', encoding='utf-8') as f:
            f.write(text[:-1] + via + ')\n')
        return {'whole': ['GND'], 'tried': 1, 'time': 0.0, 'new_vias': parsed(board_file).vias}
    real, argv = X.repair_cut_pieces, sys.argv
    X.repair_cut_pieces, sys.argv = lays, ['make_way.py', board, out, '--nets', 'GND', *SIZES]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            make_way.main()
    finally:
        X.repair_cut_pieces, sys.argv = real, argv
    return open(out, encoding='utf-8').read().split('(via', 1)[1]


def violations(board, tmp):
    """{kind: how many} by KiCad's own check, the drawing of the parts aside"""
    from collections import Counter
    from kicad_oracle import find_kicad_cli
    rep = os.path.join(tmp, 'drc.json')
    subprocess.run([find_kicad_cli(), 'pcb', 'drc', '--format', 'json', '--severity-error', '-o', rep, board], capture_output=True)
    got = json.load(open(rep, encoding='utf-8'))
    return dict(Counter(v['type'] for v in got['violations'])), len(got['unconnected_items'])


def the_step():
    """6."""
    import autoroute as AP
    a = {'track': 0.25, 'via': 0.6, 'drill': 0.3, 'grid': 0.1, 'clearance': 0.2, 'board_rules': True}
    old = {'open': 1, 'open_nets': ['V'], 'drc': 0}
    for why, joined, grade, want in (
            ('joined', ['V'], {'open': 0, 'open_nets': [], 'drc': 0}, 'new'), ('joined with a violation more', ['V'], {'open': 0, 'open_nets': [], 'drc': 1}, 'old'),
            ('another open for it', ['V'], {'open': 1, 'open_nets': ['W'], 'drc': 0}, 'old'), ('none joined', [], None, 'old'), ('the step failed', None, None, 'old')):
        asked, ended = [], []
        ch = SimpleNamespace(cur=None, given='the given', frame=None, started=set(), grade=lambda board, before=None, grade=grade: grade,
                             end_step=lambda **kw: ended.append(kw),
                             run=lambda kind, args, tag, hold=False, joined=joined: (asked.append(args), (None if joined is None else 'new',
                                                                                                           None if joined is None else {'joined': joined}, None))[1])
        got = AP.make_way(ch, a, 'old', old)
        check(f'6. {why}: {want} ships', got == (want, grade if want == 'new' else old) and len(ended) == 1 and ended[0]['kept'] == (want == 'new'), f'{got} {ended}')
        check('6. the step is told the net, the board given and the sizes of the run', asked == [[
            '{IN}', '{OUT}', '--nets', 'V', '--given', 'the given', '--clearance', '0.2', *SIZES]], str(asked))
    said = io.StringIO()
    ch = SimpleNamespace(cur=None, given=None, frame=None, started=set())
    drawn = {**old, 'as_drawn': {'nets': {'V': ['beside the board', '']}}}
    with contextlib.redirect_stdout(io.StringIO()):
        check('6. nor for a net no track can join as the board is drawn', AP.make_way(ch, a, 'old', drawn) == ('old', drawn))
    done = {'open': 0, 'open_nets': [], 'drc': 0}
    with contextlib.redirect_stdout(said):
        got = AP.make_way(ch, a, 'old', done)
    check('6. nothing runs where no net is open, and the step says so', got == ('old', done) and 'no net is open' in said.getvalue(), said.getvalue())


def main():
    from kicad_oracle import find_kicad_cli
    if find_kicad_cli(warn=False) is None:
        print('SKIP: no KiCad')
        return 77
    tmp = tempfile.mkdtemp(prefix='make_way_')
    path = lambda name: os.path.join(tmp, name + '.kicad_pcb')                              # noqa: E731
    try:
        board = build(path('pocket'), without='G3')
        was = parsed(board)
        assert links(board) == {'GND': 1}, links(board)
        out, _log = T.run(board, ('A', 'B'))
        check('1. asked for poured nets alone the repair leaves it', not out['repaired'] and links(board) == {'GND': 1}, str(out['tried']))
        with every_net():
            out, log = T.run(board, ('A', 'B'))
        check('1. asked for every net it joins it, and the routes are whole', out['whole'] == ['GND'] and not links(board), f'{links(board)} {log[-1:]}')
        if BAD:
            return 1

        build(board, without='G3')
        said, text = way(board, path('joined'))
        check('2. the command joins it and says so', said.get('joined') == ['GND'] and not links(path('joined')), text[-600:])

        given = build(path('given'), without='G3', drop='B')
        said, text = way(board, path('b_moves'), '--given', given)
        now = parsed(path('b_moves'))
        check('3. a route of the board given stays, the other makes way', said.get('joined') == ['GND'] and not links(path('b_moves'))
              and copper(now, 'A') == copper(was, 'A') and copper(now, 'B') != copper(was, 'B'), text[-600:])
        said, text = way(board, path('none'), '--given', board)
        check('3. with both in it the board is the one that went in', said.get('joined') == [] and open(path('none'), 'rb').read() == open(board, 'rb').read(), text[-600:])

        shut = build(path('shut'), own=2.9, edge='GA', without='G3')
        before = open(shut, 'rb').read()
        with every_net():
            out, log = T.run(shut, ('B',))                  # (on the one layer: A stays, GND's pads fill the rest)
        check('4. where no route has a way back the board is the one that went in', not out['repaired'] and out['tried'] >= 1
              and open(shut, 'rb').read() == before and not out['new_segments'], f"tried {out['tried']}; {log[-1:]}")
        import pour_cut_exchange as X
        for limit in ('TRIES', 'ALL_TRIES'):
            real = getattr(X, limit)
            setattr(X, limit, 1)
            try:
                with every_net():
                    cut, log = T.run(shut, ('B',))
            finally:
                setattr(X, limit, real)
            check(f'4. {limit} ends the search', cut['tried'] == 1 < out['tried'], f"{cut['tried']} of {out['tried']}; {log[-1:]}")

        rules = ('(version 1)\n(rule "hole to copper"\n  (constraint hole_clearance (min 0.45mm))\n  (condition "A.NetName != B.NetName"))\n'
                 '(rule "hole to hole"\n  (constraint hole_to_hole (min 0.6mm)))\n')
        hard = build(path('hard'), clearance=0.3, dru=rules, without='G3')
        first = violations(hard, tmp)
        said, text = way(hard, path('hard_out'), '--clearance', '0.3')
        kinds, open_ = violations(path('hard_out'), tmp)
        check('5. under the wider rules of the board it is joined and KiCad finds no violation more', said.get('joined') == ['GND'] and open_ == 0
              and all(n <= first[0].get(k, 0) for k, n in kinds.items()), f'{first} -> {kinds}, {open_} open; {text[-400:]}')
        check('5. ... and none of clearance, holes or widths at all', not [k for k in kinds if re.search('clearance|hole|width|short|cross|annular', k)], str(kinds))
        via = marked(board, path('marked'))
        check('7. a via laid in a pad is declared filled and capped', '(filling yes)' in via and '(capping yes)' in via, via[:400])
        the_step()
        wide = build(path('wide'), wide=0.3, without='G3')
        before = open(wide, 'rb').read()
        with every_net():
            out, log = T.run(wide, ('A', 'B'))
        check('8. where the routes would come back thinner the board is the one that went in', not out['repaired'] and out['tried'] >= 1
              and open(wide, 'rb').read() == before, f"tried {out['tried']}; {log[-1:]}")
        was = parsed(wide)
        with every_net(net_widths_by_name={'net_track_widths': {'A': 0.3, 'B': 0.3}}):
            out, log = T.run(wide, ('A', 'B'))
        now = parsed(wide)
        check('8. told their widths it lays them again as wide as they were', out['whole'] == ['GND'] and not links(wide)
              and all(copper(now, n) != copper(was, n) and {t[-1] for t in copper(now, n)} == {0.3} for n in 'AB'), f'{links(wide)} {log[-1:]}')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
