#!/usr/bin/env python3
"""A POURED SUPPLY'S COPPER GIVES WAY TO A LANE THE LATTICE LEFT WITH NO WAY (qfn_fanout/lattice_method.py
supply_gives_way). A signal pin between two pins of a poured supply: their vias stand on both sides of it in front of
the part, its lane has no gap to go out by at any rung, and the stub the pin gets instead ends in the same box. The
supply pin has its pour wherever a via of it stands; the signal has nothing. So the supply piece in the way comes off,
its pin left to the route, and the lane goes straight out.

  python3 tests/test_622_supply_gives_way.py

A built fixture: a 0.5 mm QFN-32 (5 x 5) whose exposed pad leaves no room for a via inside its pins, on a four-layer
board with a plane of GND and one of VDD. One signal of its north face has a VDD pin on each side of it.

At a board's usual rules, and at hostile ones (clearance, hole to hole, copper to hole and copper to edge off every
default), each in Board Setup alone:
1. every lane is out on the lattice; the copper not laid is one piece, of VDD, from a pin beside the boxed one, its
   reason named; the other supply pins keep theirs. (The reason is the witness: the rule is asked only for a lane that
   had no way out at any rung.)
2. KiCad's own DRC finds nothing the board did not have but the ends the route has still to join.
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

CLI = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli')
FAILS = []
N, PITCH, C, PAD = 8, 0.5, 2.45, (0.8, 0.25)                    # pins a face; the pads' row; the pad's length and width
FINE = dict(clearance=0.2, track=0.2, via=0.6, drill=0.3, h2h=0.25, hole=0.25, edge=0.3)
HOSTILE = dict(clearance=0.21, track=0.2, via=0.6, drill=0.3, h2h=0.45, hole=0.33, edge=0.6)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def pins():
    """[(number, x, y, size x, size y)] from the part's middle, pin 1 at the top of the west face, counter-clockwise"""
    out, k = [], 0
    offs = [(i - (N - 1) / 2) * PITCH for i in range(N)]
    for face in 'WSEN':
        for o in (offs[::-1] if face in 'EN' else offs):
            k += 1
            if face in 'WE':
                out.append((k, -C if face == 'W' else C, o, PAD[0], PAD[1]))
            else:
                out.append((k, o, C if face == 'S' else -C, PAD[1], PAD[0]))
    return out


NETS = {32: 'VDD', 31: 'SIDE', 30: 'VDD', 29: 'BOXED', 28: 'VDD', 1: 'S1',
        3: 'S3', 6: 'S6', 10: 'S10', 12: 'S12', 18: 'S18', 21: 'S21'}
FAR = 7.0                                                       # the signals' other ends, from the part's middle
BACK = (-0.25, -2.7, 0.3, 1.2)     # a pad of a part on the back, under the pin between: no via beside it


def build(path, r):
    """the fixture at `path` with rules `r` in its .kicad_pro"""
    uid = iter(range(1, 10 ** 6))
    u = lambda: '(uuid "00000000-0000-4000-8000-%012d")' % next(uid)        # noqa: E731
    names = [''] + sorted(set(NETS.values()) | {'GND'})
    net = lambda n: f'(net {names.index(n)} "{n}")'                 # noqa: E731
    cx = cy = 20.0

    def part(ref, x, y, pads, side='F'):
        return (f'  (footprint "fixture:{ref}" (layer "{side}.Cu") {u()} (at {x:g} {y:g}) (attr smd)\n'
                f'    (property "Reference" "{ref}" (at 0 0) (layer "{side}.Fab") {u()} (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                + '\n'.join(f'    (pad "{k}" smd rect (at {px:g} {py:g}) (size {sx:g} {sy:g}) (layers "{side}.Cu" "{side}.Mask" "{side}.Paste") '
                            f'{net(n) if n else ""} {u()})' for k, px, py, sx, sy, n in pads) + '\n  )')
    items = [part('U1', cx, cy, [(k, x, y, sx, sy, NETS.get(k)) for k, x, y, sx, sy in pins()] + [(33, 0, 0, 3.6, 3.6, 'GND')])]
    for k, x, y, _sx, _sy in pins():
        if NETS.get(k, 'VDD') != 'VDD':
            far = FAR / C
            items.append(part(f'TP{k}', cx + x * (far if abs(x) > C - 1e-6 else 1), cy + y * (far if abs(y) > C - 1e-6 else 1),
                              [(1, 0, 0, 0.3, 0.3, NETS[k])]))
    items.append(part('C1', cx - 9, cy - 9, [(1, -0.5, 0, 0.6, 0.6, 'VDD'), (2, 0.5, 0, 0.6, 0.6, 'GND')]))
    items.append(part('J1', cx + BACK[0], cy + BACK[1], [(1, 0, 0, BACK[2], BACK[3], 'GND')], side='B'))
    for n, layer in (('GND', 'In1.Cu'), ('VDD', 'In2.Cu')):
        items.append(f'  (zone (net {names.index(n)}) (net_name "{n}") (layer "{layer}") {u()} (hatch edge 0.5) (connect_pads (clearance {r["clearance"]}))\n'
                     f'    (min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))\n'
                     f'    (polygon (pts (xy 1 1) (xy 39 1) (xy 39 39) (xy 1 39))))')
    with open(path, 'w') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "fixture") (generator_version "9.0")\n  (general (thickness 1.6))\n  (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) '
                 '(13 "F.Paste" user) (15 "B.Paste" user) (25 "Edge.Cuts" user) (35 "F.Fab" user) (33 "B.Fab" user))\n  (setup (pad_to_mask_clearance 0))\n'
                 + '\n'.join(f'  (net {i} "{n}")' for i, n in enumerate(names)) + '\n' + '\n'.join(items) + '\n'
                 f'  (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) {u()})\n)\n')
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': r['clearance'], 'min_track_width': r['track'], 'min_via_diameter': r['via'], 'min_through_hole_diameter': r['drill'],
            'min_via_annular_width': 0.1, 'min_hole_to_hole': r['h2h'], 'min_hole_clearance': r['hole'], 'min_copper_edge_clearance': r['edge']}}},
            'net_settings': {'classes': [{'name': 'Default', 'clearance': r['clearance'], 'track_width': r['track'],
                                          'via_diameter': r['via'], 'via_drill': r['drill']}], 'meta': {'version': 3}}}, fh, indent=1)
    return run_utils.evidence(path, 'the fixture')


def fan(path, r):
    """qfn_fanout.py's own command on the fixture, at the board's rules: (the part's record, tracks, vias, the board, the text)"""
    import qfn_fanout
    from kicad_parser import parse_kicad_pcb
    from qfn_fanout import lattice_method as LM
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        pcb = parse_kicad_pcb(path)
        tr, vi, _failed = qfn_fanout.generate_qfn_fanout(pcb.footprints['U1'], pcb, method='lattice', clearance=r['clearance'],
                                                         track_width=r['track'], via_size=r['via'], via_drill=r['drill'], grid_step=0.1)
    return dict(LM.LAST_PARTS.get('U1') or {}), tr, vi, pcb, said.getvalue()


def reach(tr, pcb, name):
    """how far north of the part's middle the net's tracks go"""
    return max([20.0 - y for t in tr if pcb.nets[t['net_id']].name == name for _x, y in (t['start'], t['end'])] or [0.0])


def supply_vias(vi, pcb):
    return sorted((round(v['x'] - 20, 2), round(v['y'] - 20, 2)) for v in vi if pcb.nets[v['net_id']].name == 'VDD')


def drc(path):
    """{violation type: count} of KiCad's own DRC, the board's rules beside it"""
    subprocess.run([CLI, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', path + '.json', path], capture_output=True)
    with open(path + '.json', encoding='utf-8') as fh:
        return Counter(v['type'] for v in json.load(fh)['violations'])


def check(td, tag, r):
    from kicad_writer import add_tracks_and_vias_to_pcb
    print(f'{tag}:')
    path = build(os.path.join(td, f'{tag}.kicad_pcb'), r)
    lanes = sorted(n for n in NETS.values() if n != 'VDD')

    # 1. the lane, and the supply copper that boxed it in
    rec, tr, vi, pcb, said = fan(path, r)
    ok('every lane is out on the lattice', rec.get('path') == 'lattice' and not rec.get('no_way') and rec.get('out') == len(lanes),
       {k: rec.get(k) for k in ('path', 'no_way', 'out', 'lanes')})
    ok('... the pin between past the vias beside it', reach(tr, pcb, 'BOXED') > -min(y for _x, y in supply_vias(vi, pcb)),
       reach(tr, pcb, 'BOXED'))
    gone = rec.get('ties_dropped') or []
    ok('one piece is not laid, and it is the poured supply', [g['net'] for g in gone] == ['VDD'], gone)
    ok('... from a pin beside it', [abs(g['at'][0] - 19.75) < PITCH + 1e-6 for g in gone] == [True], gone)
    ok('... named with its reason: the pin had no way out', 'it left BOXED no way out' in said, gone)
    ok('the other supply pins keep their vias', len(supply_vias(vi, pcb)) == 2, supply_vias(vi, pcb))

    # 2. KiCad's word
    if CLI:
        out = os.path.join(td, f'{tag}_out.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(path, out, tr, vi, net_id_to_name={i: n.name for i, n in pcb.nets.items()})
        shutil.copyfile(path[:-len('.kicad_pcb')] + '.kicad_pro', out[:-len('.kicad_pcb')] + '.kicad_pro')
        more = drc(out) - drc(path)
        ok('KiCad finds nothing new but ends the route has still to join', not set(more) - {'track_dangling', 'via_dangling'}, dict(more))
    else:
        print('  SKIP: no kicad-cli')


def main():
    with tempfile.TemporaryDirectory() as td:
        for tag, r in (('fine', FINE), ('hostile', HOSTILE)):
            check(td, tag, r)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'all passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
