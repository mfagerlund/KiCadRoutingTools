"""#666: the bare-ball escape relocates a movable 2-pad cap; the new pose may
not open a courtyard overlap with another footprint (KiCad courtyards_overlap).

C1 (courtyard 2.0 x 1.0) is relocated; its nearest candidate pose is 0.1 mm
to the right. C2's courtyard lies 0.05 mm right of C1's, so that pose overlaps it: the relocation must pick a pose that does not
(or decline). With C2 far away the 0.1 mm move stands, and an overlap that
already exists where C1 stands does not block a move.
"""
import math
import os
import sys
import tempfile
from types import SimpleNamespace as NS

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from kicad_parser import BoardInfo                        # noqa: E402
from routing_config import GridRouteConfig                # noqa: E402
from synth import make_pad, make_seg, make_pcb            # noqa: E402

FOREIGN, CAP_A, CAP_B, C2_NET = 99, 5, 6, 7
BI = BoardInfo(layers={}, board_bounds=None, copper_layers=['F.Cu', 'B.Cu'])
FAILS = []


def check(label, ok):
    print(f"  {'PASS' if ok else 'FAIL'}: {label}")
    if not ok:
        FAILS.append(label)


def cfg():
    c = GridRouteConfig(clearance=0.2, track_width=0.2, via_size=0.6,
                        via_drill=0.3, layers=['F.Cu', 'B.Cu'], grid_step=0.05)
    c.hole_to_hole_clearance = 0.2
    return c


def fp_text(ref, x, y, net):
    return (f'  (footprint "t:{ref}" (layer "F.Cu") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            '    (fp_rect (start -1 -0.5) (end 1 0.5) (stroke (width 0.05)'
            ' (type default)) (layer "F.CrtYd"))\n'
            f'    (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu")'
            f' (net {net} "N{net}"))\n'
            f'    (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu")'
            f' (net {net + 1} "N{net + 1}")))\n')


def relocate(td, c2_x):
    """C1 at the origin, C2 at (c2_x, 0); returns C1's new pose or None."""
    from net_rescue import _find_cap_relocation
    text = ('(kicad_pcb (version 20240108) (generator pcbnew)\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))\n'
            + fp_text('C1', 0, 0, CAP_A) + fp_text('C2', c2_x, 0, C2_NET)
            + ')\n')
    path = os.path.join(td, f'b_{c2_x}.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    c1 = NS(reference='C1', x=0.0, y=0.0, rotation=0.0, locked=False,
            layer='F.Cu',
            pads=[make_pad(CAP_A, -0.5, 0.0, ref='C1', num='1'),
                  make_pad(CAP_B, 0.5, 0.0, ref='C1', num='2')])
    c2 = NS(reference='C2', x=c2_x, y=0.0, rotation=0.0, locked=False,
            layer='F.Cu',
            pads=[make_pad(C2_NET, c2_x - 0.5, 0.0, ref='C2', num='1'),
                  make_pad(C2_NET + 1, c2_x + 0.5, 0.0, ref='C2', num='2')])
    by_net = {}
    for p in c1.pads + c2.pads:
        by_net.setdefault(p.net_id, []).append(p)
    board = make_pcb(segments=[make_seg(-3, 0.58, 3, 0.58, net_id=FOREIGN)],
                     pads_by_net=by_net, footprints={'C1': c1, 'C2': c2},
                     board_info=BI, source_path=path)
    return _find_cap_relocation(board, c1, [], [], 0.2, config=cfg())


def c1_overlaps_c2(pos, c2_x):
    """C1's 2.0 x 1.0 courtyard at pos vs C2's at (c2_x, 0): positive-area
    overlap."""
    ox = 2.0 - abs(pos[0] - c2_x)
    oy = 1.0 - abs(pos[1])
    return ox > 1e-6 and oy > 1e-6


def main():
    with tempfile.TemporaryDirectory() as td:
        far = relocate(td, 5.0)
        check(f'C2 far away: the nearest pose stands (moved '
              f'{None if far is None else round(math.hypot(*far), 3)})',
              far is not None and abs(math.hypot(*far) - 0.1) < 1e-6)
        near_x = 2.05
        pos = relocate(td, near_x)
        check(f'C2 courtyard 0.05 mm to the right: the pose {pos} opens no '
              'courtyard overlap',
              pos is None or not c1_overlaps_c2(pos, near_x))
        # C2 already overlapping C1 by 0.1 mm where C1 stands: not a blocker
        pre_x = 1.9
        pos = relocate(td, pre_x)
        check(f'C2 already overlapping: the move still happens ({pos})',
              pos is not None and abs(math.hypot(*pos) - 0.1) < 1e-6)
    print('FAILED' if FAILS else 'ALL PASSED')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
