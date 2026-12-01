#!/usr/bin/env python3
"""Escape reservation gives each far part of a bus net its own exit.

A bus net (SDRAM address/data) lands on a fine-pitch pin of each of several
memory chips placed centimetres apart. A dog-bone reserved at one chip
reaches every layer there but does nothing for the pin on the next chip:
that pin still has to leave its row, and without a reservation its
neighbours' exits box it in. A pin whose net already holds a reserved via
close by (within the local radius) still needs no second one.

Fixture: two identical columns of N signal pads, 0.5 mm pitch, each with an
exposed GND pad behind it. Net k lands on pin k of both parts.

Checks:
  1. parts 11 mm apart on F.Cu: every pin of both parts is reserved;
  2. second part 2 mm away on B.Cu: each net is reserved once, on one part
     or the other, never on both (a via within reach serves both pins).
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

PITCH = 0.5
N = 6
VIA, DRILL = 0.6, 0.3
ROW_X = 110.0


def _smd(num, x, y, sx, sy, net, name, shape, layer):
    return (f'\t\t(pad "{num}" smd {shape}\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {sx} {sy})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, x, y, pads, layer='F.Cu'):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def _row(layer):
    span = (N - 1) * PITCH
    pads = [_smd('EP', -1.6, 0, 2.0, span + 0.6, 1, 'GND', 'rect', layer)]
    for k in range(N):
        pads.append(_smd(str(k + 1), 0, -span / 2 + k * PITCH, 0.8, 0.25,
                         2 + k, f'S{k + 1}', 'roundrect', layer))
    return pads


def board_text(dx, layer2):
    nets = ['(net 0 "")', '(net 1 "GND")']
    nets += [f'(net {2 + k} "S{k + 1}")' for k in range(N)]
    half_h = (N - 1) * 0.75 + 1.5
    body = (_fp('U1', ROW_X, 110, _row('F.Cu'))
            + _fp('U2', ROW_X + dx, 110, _row(layer2), layer2))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_escape_reserve_multi_part")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n'
            '\t\t(44 "Edge.Cuts" user)\n\t)\n\t' + '\n\t'.join(nets) + '\n'
            + body +
            f'\t(gr_rect\n\t\t(start {ROW_X - 4:.4f} {110 - half_h:.4f})\n'
            f'\t\t(end {ROW_X + dx + 4:.4f} {110 + half_h:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _planned_per_part(d, name, dx, layer2):
    import escape_reserve as er
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    p = os.path.join(d, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(board_text(dx, layer2))
    pcb = parse_kicad_pcb(evidence(p))
    cfg = GridRouteConfig(track_width=0.2, clearance=0.15, via_size=VIA,
                          via_drill=DRILL, grid_step=0.05,
                          layers=['F.Cu', 'B.Cu'])
    ids = [nid for nid, n in pcb.nets.items() if n.name.startswith('S')]
    with contextlib.redirect_stdout(io.StringIO()):
        planned, _ = er.plan(pcb, cfg, ids)
    got = {'U1': 0, 'U2': 0}
    for v in planned.values():
        for t in v:
            got[t[0].component_ref] += 1
    return got


def check_far(d):
    got = _planned_per_part(d, 'far.kicad_pcb', 11.0, 'F.Cu')
    print(f"  parts 11 mm apart: reserved U1 {got['U1']}, U2 {got['U2']} (want {N} each)")
    if got != {'U1': N, 'U2': N}:
        return [f"far: reserved {got}, want {N} pins on each part"]
    return []


def check_near(d):
    got = _planned_per_part(d, 'near.kicad_pcb', 2.0, 'B.Cu')
    print(f"  second part 2 mm away on B.Cu: reserved U1 {got['U1']}, U2 {got['U2']} (want {N} in total)")
    if got['U1'] + got['U2'] != N:
        return [f"near: reserved {got}, want one pin per net ({N} in total)"]
    return []


def main():
    d = tempfile.mkdtemp(prefix='t_er_multi_')
    try:
        errs = check_far(d) + check_near(d)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
