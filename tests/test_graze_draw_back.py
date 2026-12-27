#!/usr/bin/env python3
"""A track end that lands past its own pad's centre is drawn back along the track.

RP2040-class QFN row turned 45 degrees: pads 0.2 wide at 0.4 pitch, a 0.2 track
running along the row's direction into the last pad. The grid point it ends on
lies 0.05 mm past the pad's centre, so its cap stands 0.1466 mm from the next
pad where the board asks 0.2. The shortfall is above half a grid step, the
micro-shift's cap, so the graze stayed on the board (rp2040-devboard, GPIO18).

  1. as upstream has it (no --escalation board): nothing moves;
  2. under --escalation board: the end is drawn back, still in its pad, and
     both check_drc and kicad-cli find the board clean;
  3. hostile rules (0.26 clearance, the row as tight as they allow): the same;
  4. control: an end with a second track on it stays where it is.

    python3 tests/test_graze_draw_back.py
"""
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import pair_exchange                                     # noqa: E402
from kicad_parser import parse_kicad_pcb                 # noqa: E402
from check_drc import run_drc                            # noqa: E402
from routing_config import GridRouteConfig               # noqa: E402
from pcb_modification import nudge_grazing_microshift    # noqa: E402

FAILS = []
PAD = (23.050843, 25.673573)
R = math.sqrt(0.5)
TAP = (22.8, 25.4, 23.1, 25.7, 0.2, 'A')
LEAD = (22.0, 25.4, 22.8, 25.4, 0.2, 'A')


def check(name, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        FAILS.append(name)


def board(path, segments, clearance):
    d = (clearance + 0.2005) * R        # the pads themselves just clear each other
    beside = (PAD[0] + d, PAD[1] + d)
    pads = [('R1', 22.0, 25.4, 0, 0.4, 0.4, 'A'), ('U1', *PAD, 45, 0.875, 0.2, 'A'),
            ('U2', *beside, 45, 0.875, 0.2, 'B')]
    fps = ''.join(f'''
  (footprint "T:P" (layer "F.Cu") (at {x} {y})
    (property "Reference" "{ref}" (at 0 -1.5 0) (layer "F.SilkS"))
    (attr smd)
    (pad "1" smd rect (at 0 0 {a}) (size {w} {h}) (layers "F.Cu") (net "{n}")))'''
                  for ref, x, y, a, w, h, n in pads)
    segs = ''.join(f'\n  (segment (start {a} {b}) (end {c} {d}) (width {w}) (layer "F.Cu") (net "{n}"))'
                   for a, b, c, d, w, n in segments)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'''(kicad_pcb (version 20250114) (generator "pcbnew") (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (gr_rect (start 10 15) (end 40 35) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")){fps}{segs}
)
''')
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.05, 'min_track_width': 0.1}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance, 'track_width': 0.2,
                                                 'via_diameter': 0.6, 'via_drill': 0.3}]}}, f)


def run(tmp, tag, policy, clearance, extra=()):
    path = os.path.join(tmp, tag + '.kicad_pcb')
    board(path, [LEAD, TAP, *extra], clearance)
    pcb = parse_kicad_pcb(path)
    results = [{'new_segments': list(pcb.segments), 'new_vias': []}]
    cfg = GridRouteConfig(clearance=clearance, track_width=0.2, via_size=0.6, via_drill=0.3,
                          layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    pair_exchange.opt_in_reset(policy)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            nudge_grazing_microshift(results, pcb, None, clearance=clearance, max_shift=0.05,
                                     keep_input_copper=True, config=cfg)
    finally:
        pair_exchange.opt_in_reset('off')
    names = {nid: n.name for nid, n in pcb.nets.items()}
    segs = [(s.start_x, s.start_y, s.end_x, s.end_y, s.width, names[s.net_id]) for s in pcb.segments]
    out = os.path.join(tmp, tag + '_out.kicad_pcb')
    board(out, segs, clearance)
    with contextlib.redirect_stdout(io.StringIO()):
        errors = [v for v in run_drc(out, clearance=clearance, quiet=True, print_summary=False)
                  if 'gap' not in str(v.get('type'))]
    return segs, errors, out


def cli(path):
    exe = shutil.which('kicad-cli')
    if not exe:
        return None
    rep = path + '.json'
    subprocess.run([exe, 'pcb', 'drc', '--format', 'json', '--severity-error', '-o', rep, path],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    d = json.load(open(rep, encoding='utf-8'))
    return [v['type'] for v in d['violations'] if 'courtyard' not in v['type']], len(d['unconnected_items'])


def main():
    with tempfile.TemporaryDirectory() as tmp:
        print('1. as upstream has it')
        segs, errors, _ = run(tmp, 'off', 'off', 0.2)
        check('the track is unchanged', TAP in segs, str(segs))
        check('and stands too near the next pad', len(errors) == 1, str(errors))
        for n, (tag, clr) in enumerate((('fine', 0.2), ('hostile', 0.26)), 2):
            print(f'{n}. --escalation board, clearance {clr}')
            segs, errors, out = run(tmp, tag, 'board', clr)
            tap = [s for s in segs if s[:2] == TAP[:2]]
            check('the end is drawn back', TAP not in segs and len(segs) == 2 and tap[0][2] < TAP[2], str(segs))
            check('check_drc finds nothing', not errors, str(errors))
            got = cli(out)
            if got is None:
                print('  SKIP kicad-cli')
            else:
                check('kicad-cli: no error, nothing open', got == ([], 0), str(got))
        print('4. control: a second track on the end')
        segs, _, _ = run(tmp, 'joint', 'board', 0.2, [(23.1, 25.7, 22.7, 26.1, 0.2, 'A')])
        check('the end stays', TAP in segs, str(segs))
    print(f'{len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
