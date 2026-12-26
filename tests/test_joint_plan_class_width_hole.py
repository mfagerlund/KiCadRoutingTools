"""The joint plan and a net class wider than the run's track, beside an unplated hole (--escalation board).

The plan searches such a net at the run's track width. Drawn at the class width unasked, the track ends inside the
hole clearance. It is widened only where it fits, like a power net's."""
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_parser import parse_kicad_pcb

HOLE_R, HOLE_CLEARANCE, WIDE = 1.6, 0.19, 0.3


def _pad(ref, x, y, net, name, n):
    return (f'(footprint "t:P" (layer "F.Cu") (uuid "00000000-0000-0000-0000-0000000000{n:02d}") (at {x} {y})\n'
            f'(property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS"))\n'
            f'(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {net} "{name}")))\n')


def _board(folder, y):
    """/W (class WIDE) between two pads whose straight way at `y` passes a 3.2 mm unplated hole at (100, 100)."""
    text = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
            '(general (thickness 1.6)) (paper "A4")\n'
            '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) '
            '(25 "Edge.Cuts" user))\n(setup (pad_to_mask_clearance 0))\n(net 0 "") (net 1 "/W") (net 2 "/N")\n'
            + _pad('A1', 90, y, 1, '/W', 1) + _pad('A2', 110, y, 1, '/W', 2)
            + _pad('B1', 90, 110, 2, '/N', 3) + _pad('B2', 110, 110, 2, '/N', 4)
            + '(footprint "t:H" (layer "F.Cu") (at 100 100)\n(property "Reference" "H1" (at 0 -3 0) (layer "F.SilkS"))\n'
            '(pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask")))\n'
            '(gr_rect (start 80 85) (end 120 115) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))\n)\n')
    path = os.path.join(folder, 'in.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)

    def cls(name, w):
        return {'name': name, 'track_width': w, 'clearance': 0.1, 'via_diameter': 0.45, 'via_drill': 0.2,
                'diff_pair_width': 0.13, 'diff_pair_gap': 0.13, 'priority': 2147483647 if name == 'Default' else 0}
    rules = {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_hole_clearance': HOLE_CLEARANCE,
             'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.2, 'min_via_diameter': 0.4,
             'min_through_hole_diameter': 0.2, 'min_via_annular_width': 0.075}
    with open(os.path.join(folder, 'in.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': rules}},
                   'net_settings': {'classes': [cls('Default', 0.13), cls('WIDE', WIDE)],
                                    'netclass_patterns': [{'netclass': 'WIDE', 'pattern': '/W'}]}}, f)
    return path


def _gap(s):
    """mm from the track's edge to the hole's."""
    dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
    t = max(0.0, min(1.0, ((100 - s.start_x) * dx + (100 - s.start_y) * dy) / (dx * dx + dy * dy)))
    return math.hypot(s.start_x + t * dx - 100, s.start_y + t * dy - 100) - s.width / 2 - HOLE_R


def main():
    env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_')}
    bad = 0
    for y in (98.0, 98.1, 98.2):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, 'out.kicad_pcb')
            r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'), _board(d, y), out,
                                '--escalation', 'board'], env=env, capture_output=True, text=True, encoding='utf-8',
                               errors='replace')
            segs = [s for s in parse_kicad_pcb(out).segments if s.net_id == 1] if r.returncode == 0 else []
            near = min((_gap(s) for s in segs), default=-1.0)
            wide = any(abs(s.width - WIDE) < 1e-6 for s in segs)
            ok = near >= HOLE_CLEARANCE - 1e-4 and wide
            bad += not ok
            print(f"{'PASS' if ok else 'FAIL'}: way at y {y}: {near:.4f} mm to the hole (asks {HOLE_CLEARANCE}), "
                  f"class width {'used' if wide else 'not used'}")
    print('ALL PASSED' if not bad else f'{bad} FAILED')
    return bool(bad)


if __name__ == '__main__':
    sys.exit(main())
