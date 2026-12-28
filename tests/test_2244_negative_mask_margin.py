#!/usr/bin/env python3
"""Issue 2244, --escalation board: copper keeps off a pad whose mask opening is smaller than the pad (py_router/mask_openings.py).

  python3 tests/test_2244_negative_mask_margin.py

A thermal pad opened over its middle has a negative mask expansion. KiCad's solder_mask_bridge check names another net's copper
beside such a pad, within twice the board's widest expansion, though none of it lies bare: a clearance that is right by the
rules still gives a faulty board.

1. how far the pad reaches: that distance under --escalation board, the least mask web and the silk clearance (project and
   .kicad_dru) read, never more than the size of the expansion; nothing under any other policy; and the same where the board
   was read before the policy was set, as the plugin's Differential and Planes tabs do;
2. under fine and under coarse rules, a track goes round it with --escalation board and kicad-cli's DRC finds nothing at all of
   copper or mask; under --escalation fab it goes straight past;
3. a net whose only way lies there is still joined.
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
import run_utils                                                # noqa: E402
from synth import RoutingBoard                                  # noqa: E402
import fab_tiers                                                # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402

RULES = dict(fine=dict(track=0.127, clearance=0.15, via=0.45, drill=0.2, h2h=0.2),
             hostile=dict(track=0.2, clearance=0.2, via=0.6, drill=0.3, h2h=0.25))
KINDS = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'hole_to_hole', 'track_width',
         'via_diameter', 'drill_out_of_range', 'annular_width', 'copper_edge_clearance'}
BAD = []


def project(r):
    return dict(
        board=dict(design_settings=dict(rules=dict(
            min_clearance=r['clearance'], min_track_width=r['track'], min_via_diameter=r['via'],
            min_through_hole_diameter=r['drill'], min_hole_clearance=0.2, min_hole_to_hole=r['h2h'],
            min_copper_edge_clearance=0.2))),
        meta=dict(filename='b.kicad_pro', version=1),
        net_settings=dict(classes=[dict(name='Default', clearance=r['clearance'], track_width=r['track'],
                                        via_diameter=r['via'], via_drill=r['drill'])], meta=dict(version=3)))


def check(ok, what):
    print(('   ok   ' if ok else '   FAIL ') + what)
    if not ok:
        BAD.append(what)


def board(path, r, margin=-2.0, widest=None, web=0.0, silk=0.0, dru='', walls=False, own=0):
    """A from left to right; the thermal pad of B 0.03 mm past the clearance from its straight way, one pad of A opened by
    WIDEST. WALLS: B's locked tracks leave no other way. OWN: the board's expansion, which no pad has"""
    widest = r['clearance'] if widest is None else widest
    top = 10 + r['track'] / 2 + r['clearance'] + 0.03
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('U1', 20, round(top + 3, 4), 'B', sx=6, sy=6)
    if walls:
        up = 10 - r['track'] / 2 - r['clearance'] - 0.03
        b.seg(20, 0.6, 20, round(up - 0.2, 4), 'B', w=0.4, locked=True)
        b.seg(20, round(top + 3, 4), 20, 19.4, 'B', w=0.4, locked=True)
        b.seg(20, 0.6, 20, 19.4, 'B', w=0.4, layer='B.Cu', locked=True)
        b.via(20, 0.9, 'B', size=r['via'], drill=r['drill'], locked=True)
        b.via(20, 19.1, 'B', size=r['via'], drill=r['drill'], locked=True)
    t = b.text().replace('(pad_to_mask_clearance 0)', f'(pad_to_mask_clearance {own}) (solder_mask_min_width {web})')
    for ref, m in (('R1', widest), ('U1', margin)) + ((('R2', widest),) if own else ()):
        t = t.replace(f'(property "Reference" "{ref}"', f'(solder_mask_margin {m})\n    (property "Reference" "{ref}"')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(t)
    p = project(r)
    p['board']['design_settings']['rules']['min_silk_clearance'] = silk
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(p, f)
    if dru:
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    return path


def reach(path, policy):
    was = fab_tiers._ESCALATION
    fab_tiers._ESCALATION = policy
    try:
        return round(parse_kicad_pcb(path).footprints['U1'].pads[0].mask_reach, 4)
    finally:
        fab_tiers._ESCALATION = was


def reach_read_first(path, run):
    """The same under --escalation board for a board read under 'off' and handed to RUN"""
    was = fab_tiers._ESCALATION
    fab_tiers._ESCALATION = 'off'
    try:
        pcb = parse_kicad_pcb(path)
        fab_tiers._ESCALATION = 'board'
        with contextlib.redirect_stdout(io.StringIO()):
            run(path, pcb)
        return round(pcb.footprints['U1'].pads[0].mask_reach, 4)
    finally:
        fab_tiers._ESCALATION = was


def route(src, dst, r, policy):
    shutil.copy(src[:-3] + 'pro', dst[:-3] + 'pro')
    run = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), src, dst, '--nets', 'A',
                          '--escalation', policy, '--track-width', str(r['track']), '--clearance', str(r['clearance']),
                          '--via-size', str(r['via']), '--via-drill', str(r['drill']),
                          '--hole-to-hole-clearance', str(r['h2h']), '--board-edge-clearance', '0.2'],
                         capture_output=True, text=True, encoding='utf-8')
    if run.returncode or not os.path.exists(dst):
        raise SystemExit(f'BROKEN TEST: route.py rc {run.returncode}: {run.stdout[-600:]} {run.stderr[-600:]}')
    return dst


def drc(path):
    """(copper and mask faults by kind, open), or None without kicad-cli"""
    cli = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli')
    if not cli:
        return None
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '-o', path + '.json', path], capture_output=True)
    with open(path + '.json', encoding='utf-8') as f:
        d = json.load(f)
    n = {}
    for v in d['violations']:
        if v['type'] in KINDS | {'solder_mask_bridge'}:
            n[v['type']] = n.get(v['type'], 0) + 1
    # (B's pads and walls are not what is routed)
    return n, sum('[A]' in i['description'] for v in d['unconnected_items'] for i in v['items'])


def main():
    with tempfile.TemporaryDirectory() as td:
        r = RULES['fine']
        rule = '(version 1)\n(rule "s" (constraint silk_clearance (min 0.4mm)))\n'
        for i, (kw, want) in enumerate([(dict(widest=0.1), 0.2), (dict(widest=0.1, web=0.05), 0.25),
                                        (dict(widest=0.1, silk=0.3), 0.3), (dict(widest=0.1, dru=rule), 0.4),
                                        (dict(widest=0.1, margin=-0.12), 0.12), (dict(widest=0), 0.0),
                                        (dict(widest=0.1, margin=0.07), 0.07),
                                        (dict(widest=0.01, own=0.15), 0.3)]):
            p = board(os.path.join(td, f'r{i}.kicad_pcb'), r, **kw)
            got = reach(p, 'board')
            check(got == want, f'1. {kw}: reaches {got}, expected {want}')
            other = [reach(p, q) for q in ('off', 'fab')]
            check(other == [max(kw.get('margin', -2), 0)] * 2, f'1. {kw}: other policies {other}')
        from route_diff import batch_route_diff_pairs
        from route_planes import create_plane
        p = board(os.path.join(td, 'first.kicad_pcb'), r, widest=0.1)
        out = os.path.join(td, 'out.kicad_pcb')
        for what, run in (('pairs', lambda f, pcb: batch_route_diff_pairs(f, out, ['A'], layers=['F.Cu', 'B.Cu'], pcb_data=pcb)),
                          ('planes', lambda f, pcb: create_plane(f, out, ['B'], ['B.Cu'], pcb_data=pcb, dry_run=True))):
            got = reach_read_first(p, run)
            check(got == 0.2, f'1. {what}, board read before the policy: reaches {got}, expected 0.2')
        jobs = []
        for tag, r in RULES.items():
            for walls in (False, True):
                src = board(os.path.join(td, f'{tag}{walls:d}.kicad_pcb'), r, walls=walls)
                jobs += [(tag, walls, q, src, src[:-10] + f'-{q}.kicad_pcb', r) for q in ('board', 'fab')]
        with ThreadPoolExecutor(4) as pool:
            res = list(pool.map(lambda j: drc(route(j[3], j[4], j[5], j[2])), jobs))
        for (tag, walls, q, *_), got in zip(jobs, res):
            if got is None:
                print(f'   SKIP 2, 3. {tag}: no kicad-cli')
            elif walls:
                check(not got[1] and not set(got[0]) - {'solder_mask_bridge'}, f'3. {tag}, {q}: joined: {got}')
            elif q == 'board':
                check(got == ({}, 0), f'2. {tag}, {q}: clean: {got}')
            else:
                check(set(got[0]) == {'solder_mask_bridge'} and not got[1], f'2. {tag}, {q}: straight past: {got}')
    print(f'{len(BAD)} failed' if BAD else 'all passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
