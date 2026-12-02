#!/usr/bin/env python3
"""Supply first: per part, only the unpoured net with the most fine pins is
a supply net.

Fixture: two single-row parts at 0.5 mm pitch, nothing poured.
  U1: P on five pins, Q on three, four signals between them.
  U2: A on three pins, B on three, two signals.

Checks:
  1. on U1 the supply set is P alone: Q has enough pins to pass the pin
     count, but it is the part's second rail and stays a signal;
  2. on U2 the two rails tie and both are supply nets;
  3. the supply planner reserves no dog-bone for Q.
"""
import os
import sys
import tempfile
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

PITCH = 0.5
U1 = ['P', 'S1', 'Q', 'P', 'S2', 'Q', 'P', 'S3', 'P', 'Q', 'S4', 'P']
U2 = ['A', 'B', 'T1', 'A', 'B', 'T2', 'A', 'B']


def _pad(num, x, y, sx, sy, net, name, shape='roundrect', layer='F.Cu'):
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


def board_text():
    names = sorted(set(U1) | set(U2))
    ids = {n: i + 1 for i, n in enumerate(names)}
    nets = ['(net 0 "")'] + [f'(net {i} "{n}")' for n, i in
                             sorted(ids.items(), key=lambda t: t[1])]

    def row(seq):
        span = (len(seq) - 1) * PITCH
        return [_pad(str(k + 1), 0, -span / 2 + k * PITCH, 0.8, 0.25, ids[n], n)
                for k, n in enumerate(seq)]

    # every net ends on a back-side pad, so each fine pin has to leave F.Cu
    j1 = [_pad(str(k + 1), 0, -(len(names) - 1) * 0.8 + k * 1.6, 0.8, 0.8,
               ids[n], n, 'circle', 'B.Cu') for k, n in enumerate(names)]
    body = (_fp('U1', 110, 106, row(U1)) + _fp('U2', 110, 116, row(U2))
            + _fp('J1', 100, 110, j1, 'B.Cu'))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_supply_main_net")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n'
            '\t\t(44 "Edge.Cuts" user)\n\t)\n\t' + '\n\t'.join(nets) + '\n'
            + body +
            '\t(gr_rect\n\t\t(start 96.0000 96.0000)\n'
            '\t\t(end 118.0000 124.0000)\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _config():
    from routing_config import GridRouteConfig
    return GridRouteConfig(track_width=0.2, clearance=0.15, via_size=0.6,
                           via_drill=0.3, grid_step=0.05,
                           layers=['F.Cu', 'B.Cu'])


def check(d):
    from kicad_parser import parse_kicad_pcb
    import escape_reserve as er
    import fine_escape as fe
    path = os.path.join(d, 'main.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board_text())
    pcb = parse_kicad_pcb(evidence(path))
    cfg = _config()
    net_ids = [nid for nid, n in pcb.nets.items() if n.name]
    name = {nid: n.name for nid, n in pcb.nets.items()}
    sup = er.supply_nets(pcb, cfg, net_ids, fe._footprints(pcb), er._zone_nets(pcb))
    per_part = {}
    for nid, parts in sup.items():
        for ref, _pads, pins in parts:
            per_part.setdefault(ref, {})[name[nid]] = len(pins)
    print(f"  supply nets per part: {per_part}")
    errs = []
    if per_part.get('U1') != {'P': 5}:
        errs.append(f"U1: supply set {per_part.get('U1')}, expected P alone "
                    "on its five pins")
    if per_part.get('U2') != {'A': 3, 'B': 3}:
        errs.append(f"U2: supply set {per_part.get('U2')}, expected the tied "
                    "rails A and B")
    planned, _un = er.plan_supply(pcb, cfg, net_ids)
    got = sorted(name[n] for n in planned)
    print(f"  dog-bones planned on: {got}")
    if 'Q' in got:
        errs.append("plan: the second rail Q got an inward dog-bone")
    if 'P' not in got:
        errs.append("plan: the main rail P got no inward dog-bone")
    return errs


def main():
    d = tempfile.mkdtemp(prefix='tNNNN_sm_')
    try:
        errs = check(d)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else f"{len(errs)} failure(s)")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
