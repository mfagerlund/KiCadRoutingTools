#!/usr/bin/env python3
"""KICAD_JOINED_PADS=0: under --escalation board, and only there, every queued plane pad gets a tap of its own.

  python3 tests/test_joined_pads_knob.py

The board of test_plane_repair_joined_pads (two pairs of pads joined by locked copper), poured, then repaired under
fine rules and under hostile (coarse) ones, both the board's own:
1. --escalation board: a pad an earlier tap joined is skipped;
2. ...with the knob at 0: no pad is skipped, and each joined pad has copper of its own;
3. --escalation fab with the knob at 0: the file --escalation fab writes without it;
4. kicad-cli's DRC finds no fault in 1 or 2 that the unrouted board does not have, and nothing open.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS_DIR)
import test_plane_repair_joined_pads as base                    # noqa: E402
import run_utils                                                # noqa: E402

RULES = dict(fine=dict(track=0.127, clearance=0.15, via=0.45, drill=0.2, h2h=0.2),
             hostile=dict(track=0.2, clearance=0.2, via=0.6, drill=0.3, h2h=0.25))
SKIPPED = 'already reaches the plane through an earlier tap'
KINDS = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'hole_to_hole', 'track_width',
         'via_diameter', 'drill_out_of_range', 'annular_width', 'copper_edge_clearance'}
BAD = []


def check(ok, what):
    print(('   ok   ' if ok else '   FAIL ') + what)
    if not ok:
        BAD.append(what)


def project(r):
    return json.dumps(dict(
        board=dict(design_settings=dict(rules=dict(
            min_clearance=r['clearance'], min_track_width=r['track'], min_via_diameter=r['via'],
            min_through_hole_diameter=r['drill'], min_hole_clearance=0.2, min_hole_to_hole=r['h2h'],
            min_copper_edge_clearance=0.2))),
        meta=dict(filename='b.kicad_pro', version=1),
        net_settings=dict(classes=[dict(name='Default', clearance=r['clearance'], track_width=r['track'],
                                        via_diameter=r['via'], via_drill=r['drill'])], meta=dict(version=3))))


def step(tool, src, dst, r, args, knob):
    """One tool on `src`, the board's project beside both files; its log"""
    for p in (src, dst):
        with open(p[:-len('pcb')] + 'pro', 'w', encoding='utf-8') as f:
            f.write(project(r))
    env = {k: v for k, v in os.environ.items() if k != 'KICAD_JOINED_PADS'}
    if knob is not None:
        env['KICAD_JOINED_PADS'] = knob
    run = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool(tool), src, dst, *args], env=env,
                         capture_output=True, text=True, encoding='utf-8')
    if run.returncode or not os.path.exists(dst):
        raise SystemExit(f'BROKEN TEST: {tool} rc {run.returncode}: {run.stdout[-600:]} {run.stderr[-600:]}')
    return run.stdout


def repaired(td, tag, poured, r, policy, knob):
    """(the board after both repairs, their logs)"""
    log, src = '', poured
    for net, layer in (('GND', 'In1.Cu'), ('VCC', 'In2.Cu')):
        dst = os.path.join(td, f'{tag}-{net}.kicad_pcb')
        log += step('repair_planes.py', src, dst, r, [
            '--nets', net, '--plane-layers', layer, '--escalation', policy, '--track-width', str(r['track']),
            '--max-track-width', str(r['track']), '--min-track-width', str(r['track']), '--max-search-radius', '2',
            '--clearance', str(r['clearance']), '--via-size', str(r['via']), '--via-drill', str(r['drill']),
            '--hole-to-hole-clearance', str(r['h2h']), '--board-edge-clearance', '0.2',
            '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu', '--layer-costs', '1', '-1', '-1', '1'], knob)
        src = dst
    return src, log


def own_copper(before, after):
    """The joined pads with a new via or track end in them"""
    was, now = base.load(before), base.load(after)
    vias, ends = base.added_copper(was, now)
    return [f'{p.component_ref}.{p.pad_number}' for p in base.joined_pads(now)
            if any(base.point_in_pad_rect(v.x, v.y, p) for v in vias)
            or any(la in p.layers and base.point_in_pad_rect(x, y, p) for x, y, la in ends)]


def copper(path):
    b = base.load(path)
    return (sorted((s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id) for s in b.segments),
            sorted((v.x, v.y, v.size, v.drill, v.net_id) for v in b.vias))


def drc(path):
    """(faults by kind, open), the zones filled first"""
    cli = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli')
    if not cli:
        return None
    rep = path + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--format', 'json', '-o', rep, path], capture_output=True)
    with open(rep, encoding='utf-8') as f:
        d = json.load(f)
    n = {}
    for v in d['violations']:
        if v['type'] in KINDS:
            n[v['type']] = n.get(v['type'], 0) + 1
    return n, len(d['unconnected_items'])


def main():
    with tempfile.TemporaryDirectory() as td:
        for tag, r in RULES.items():
            raw = os.path.join(td, f'{tag}.kicad_pcb')
            with open(raw, 'w', encoding='utf-8') as f:
                f.write(base.board_text())
            pour = ['--via-size', str(r['via']), '--via-drill', str(r['drill']), '--clearance', str(r['clearance'])]
            one, two = (os.path.join(td, f'{tag}-{n}.kicad_pcb') for n in ('p1', 'p2'))
            step('route_planes.py', raw, one, r, ['--nets', 'GND', '--plane-layers', 'In1.Cu', *pour], None)
            step('route_planes.py', one, two, r, ['--nets', 'VCC', '--plane-layers', 'In2.Cu', *pour], None)
            runs = [('on', 'board', None), ('off', 'board', '0'), ('fab', 'fab', None), ('fab0', 'fab', '0')]
            with ThreadPoolExecutor(4) as pool:
                (on, said), (off, quiet), *fab = pool.map(
                    lambda w: repaired(td, f'{tag}-{w[0]}', two, r, *w[1:]), runs)
            check(SKIPPED in said, f'1. {tag}: a pad an earlier tap joined is skipped')
            check(SKIPPED not in quiet, f'2. {tag}: the knob at 0: none is')
            # (under the coarse rules C1.2 gets copper with the skip too)
            own, less = own_copper(two, off), own_copper(two, on)
            check(own == list(base.JOINED) and set(less) < set(own),
                  f'2. {tag}: joined pads with copper of their own: {own}, with the skip {less}')
            check(copper(fab[0][0]) == copper(fab[1][0]), f'3. {tag}: --escalation fab lays the same copper with the knob at 0')
            was = drc(raw)
            if was is None:
                print(f'   SKIP 4. {tag}: no kicad-cli')
                continue
            for name, path in (('on', on), ('off', off)):
                got, still = drc(path)
                new = {k: n for k, n in got.items() if n > was[0].get(k, 0)}
                check(not new and not still, f'4. {tag}, {name}: kicad-cli DRC: new faults {new}, {still} open')
    print(f'\n{len(BAD)} check(s) FAILED' if BAD else '\nall checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
