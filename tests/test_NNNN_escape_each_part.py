#!/usr/bin/env python3
"""Escape reservation: a row pin closed in on its outward side.

A net class held at its width by a board rule is fine at a row where the
gap between pads is under the track plus two clearances: no track passes
beside the pin, so it leaves through the pad end only. Where a part sits
right in front of the row (a decoupling capacitor between two memory
chips), no via fits there either and the pin has no reservation at all.

KICAD_ESCAPE_EACH_PART reserves a dog-bone for every such pin at every
part, and where the row front has no legal site the dog-bone goes behind
the row, under the part's body.

Fixture: a two-column part, 0.8 mm pitch, pads 1.5 x 0.458 (gap 0.342
under 0.18 + 2 x 0.1016). A wide pad of another net closes the front of
the right column. Each net ends on a B.Cu pad 12 mm away.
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

PITCH = 0.8
COL = 5.0           # column offset from the part centre
PAD = (1.5, 0.458)
CX = CY = 110.0
KNOB = 'KICAD_ESCAPE_EACH_PART'


def _smd(num, x, y, sx, sy, net, name, shape, layer):
    return (f'\t\t(pad "{num}" smd {shape}\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {sx} {sy})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, pads):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "F.Cu")\n'
            f'\t\t(at {CX:.4f} {CY:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def board_text():
    names = [f'L{k}' for k in range(3)] + [f'R{k}' for k in range(3)] + ['BLK']
    ids = {n: 1 + i for i, n in enumerate(names)}
    nets = ['(net 0 "")'] + [f'(net {ids[n]} "{n}")' for n in names]
    u1, j1 = [], []
    for k in range(3):
        y = (k - 1) * PITCH
        for side, sgn in (('L', -1), ('R', 1)):
            n = f'{side}{k}'
            num = str(1 + k + (3 if sgn > 0 else 0))
            u1.append(_smd(num, sgn * COL, y, PAD[0], PAD[1], ids[n], n, 'rect', 'F.Cu'))
            j1.append(_smd(num, sgn * (COL + 12.0), y, 0.3, 0.3, ids[n], n, 'circle', 'B.Cu'))
    # The part in front of the right column: 0.15 mm off the pad ends, 6 mm
    # deep, past every site the planner tries on that side.
    x0 = COL + PAD[0] / 2 + 0.15
    c1 = [_smd('1', x0 + 3.0, 0, 6.0, 8.0, ids['BLK'], 'BLK', 'rect', 'F.Cu')]
    body = _fp('U1', u1) + _fp('J1', j1) + _fp('C1', c1)
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_escape_each_part")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n'
            '\t\t(44 "Edge.Cuts" user)\n\t)\n\t' + '\n\t'.join(nets) + '\n'
            + body +
            f'\t(gr_rect\n\t\t(start {CX - 20:.4f} {CY - 8:.4f})\n'
            f'\t\t(end {CX + 20:.4f} {CY + 8:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _plan(d, on):
    """{U1 pad number: via x} of the dog-bones planned with the knob on/off."""
    import env_knobs
    import escape_reserve as er
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    if on:
        os.environ[KNOB] = '1'
    else:
        os.environ.pop(KNOB, None)
    env_knobs.refresh()
    try:
        p = os.path.join(d, f"each_{'on' if on else 'off'}.kicad_pcb")
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board_text())
        pcb = parse_kicad_pcb(evidence(p))
        cfg = GridRouteConfig(track_width=0.18, clearance=0.1016, via_size=0.6,
                              via_drill=0.3, grid_step=0.1, layers=['F.Cu', 'B.Cu'])
        with contextlib.redirect_stdout(io.StringIO()):
            planned, _ = er.plan(pcb, cfg, [nid for nid in pcb.nets if nid])
    finally:
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    return {q.pad_number: via[0] for items in planned.values()
            for q, via, *_ in items if q.component_ref == 'U1'}


def main():
    d = tempfile.mkdtemp(prefix='t_er_each_')
    try:
        off, on = _plan(d, False), _plan(d, True)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    errs = []
    right = ['4', '5', '6']
    inner = CX + COL - PAD[0] / 2   # the right column's inner pad edge
    print(f"  knob off: dog-bones at pins {', '.join(sorted(off)) or '-'}")
    print("  knob on:  " + ', '.join(f"{n} via x {on[n]:.1f}" for n in sorted(on)))
    if any(n in off for n in right):
        errs.append(f"fixture: a closed-in pin got a dog-bone without the knob ({sorted(off)})")
    for n in right:
        if n not in on:
            errs.append(f"pin {n}: closed in on its outward side, no dog-bone reserved")
        elif not on[n] < inner:
            errs.append(f"pin {n}: via at x {on[n]:.2f}, not behind the row (x < {inner:.2f})")
    for n in ('1', '2', '3'):
        if n not in on or not on[n] < CX - COL - PAD[0] / 2:
            errs.append(f"pin {n}: free row front, its dog-bone must stay in front ({on.get(n)})")
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
