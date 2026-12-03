#!/usr/bin/env python3
"""Mirror bus: one shared via per bus net under a mirrored part pair.

Two two-column parts sit at the same place, one on the front and one on
the back. Mirroring swaps the columns, so a bus net has its front pin in
one column and its back pin on the same row in the other column. Routed
pin by pin, each pin takes its own via.

KICAD_MIRROR_BUS gives every bus net of a pair one via on the package
centre line, in row order in two staggered columns, with an inward stub
from each pin and one straight inner track per net through the pairs.

Fixture: two such pairs side by side. Five rows carry ten bus nets that
run through all four parts. Two more rows carry nets whose front and back
pins face each other at the same place; they are not part of the template.
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

KNOB = 'KICAD_MIRROR_BUS'
CX, CY = 110.0, 110.0
PITCH, COL, PAD = 0.8, 5.0, (1.5, 0.458)
ROWS = 5
DATA = 2
PAIR_DX = 15.0
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


def _smd(num, x, y, net, name, layer):
    return (f'\t\t(pad "{num}" smd rect\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {PAD[0]} {PAD[1]})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, x, pads, layer):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {CY:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def board_text():
    names = ([f'A{k}' for k in range(ROWS)] + [f'B{k}' for k in range(ROWS)]
             + [f'D{i}_{c}{k}' for i in range(2) for c in 'LR' for k in range(DATA)])
    ids = {n: 1 + i for i, n in enumerate(names)}
    nets = ['(net 0 "")'] + [f'(net {ids[n]} "{n}")' for n in names]
    body = ''
    for i in range(2):
        front, back = [], []
        for k in range(ROWS + DATA):
            y = (k - (ROWS + DATA - 1) / 2) * PITCH
            if k < ROWS:
                # The back part is the same part seen from below: a bus net
                # is on the same row in the other column.
                left, right = f'A{k}', f'B{k}'
                bleft, bright = right, left
            else:
                # Data: the facing pins carry the same net.
                left, right = f'D{i}_L{k - ROWS}', f'D{i}_R{k - ROWS}'
                bleft, bright = left, right
            n = ROWS + DATA
            front.append(_smd(str(1 + k), -COL, y, ids[left], left, 'F.Cu'))
            front.append(_smd(str(1 + k + n), COL, y, ids[right], right, 'F.Cu'))
            back.append(_smd(str(1 + k), COL, y, ids[bright], bright, 'B.Cu'))
            back.append(_smd(str(1 + k + n), -COL, y, ids[bleft], bleft, 'B.Cu'))
        x = CX + i * PAIR_DX
        body += _fp(f'U{1 + 2 * i}', x, front, 'F.Cu') + _fp(f'U{2 + 2 * i}', x, back, 'B.Cu')
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_mirror_bus")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(2 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)\n\t'
            + '\n\t'.join(nets) + '\n' + body +
            f'\t(gr_rect\n\t\t(start {CX - 12:.4f} {CY - 8:.4f})\n'
            f'\t\t(end {CX + PAIR_DX + 12:.4f} {CY + 8:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _run(d, value):
    """(pcb, added vias, added segments, log) after the prepass as route.py
    calls it, with the knob at `value`."""
    import env_knobs
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    os.environ[KNOB] = value
    env_knobs.refresh()
    try:
        mode = env_knobs.MIRROR_BUS
        p = os.path.join(d, 'mirror.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board_text())
        pcb = parse_kicad_pcb(evidence(p))
        cfg = GridRouteConfig(track_width=0.18, clearance=0.1016, via_size=0.6,
                              via_drill=0.3, grid_step=0.1,
                              # A plane layer follows the back layer in a real run's list.
                              layers=list(LAYERS) + ['In2.Cu'])
        vias, segs, log = [], [], io.StringIO()
        from mirror_bus import mirror_bus_prepass
        with contextlib.redirect_stdout(log):
            mirror_bus_prepass(pcb, cfg, [n for n in pcb.nets if n], vias, segs)
            again = mirror_bus_prepass(pcb, cfg, [n for n in pcb.nets if n], [], [])
    finally:
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    return pcb, cfg, vias, segs, log.getvalue(), mode, again


def _groups(pcb, nid):
    """Connected groups of a net's pads over its vias and segments."""
    pts = [(p.global_x, p.global_y, set(p.layers)) for p in pcb.pads_by_net[nid]]
    n_pads = len(pts)
    pts += [(v.x, v.y, None) for v in pcb.vias if v.net_id == nid]
    segs = [s for s in pcb.segments if s.net_id == nid]
    parent = list(range(len(pts) + len(segs)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for j, s in enumerate(segs):
        for ex, ey in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            for i, (x, y, layers) in enumerate(pts):
                if math.hypot(x - ex, y - ey) < 1e-3 and (layers is None or s.layer in layers):
                    parent[find(i)] = find(len(pts) + j)
            for k, t in enumerate(segs):
                if t.layer == s.layer and any(math.hypot(tx - ex, ty - ey) < 1e-3 for tx, ty in (
                        (t.start_x, t.start_y), (t.end_x, t.end_y))):
                    parent[find(len(pts) + k)] = find(len(pts) + j)
    return len({find(i) for i in range(n_pads)})


def main():
    import escape_reserve as er
    d = tempfile.mkdtemp(prefix='t_mirror_bus_')
    try:
        pcb, cfg, vias, segs, log, mode, again = _run(d, 'plan')
        import env_knobs
        os.environ.pop(KNOB, None)
        env_knobs.refresh()
        off = env_knobs.MIRROR_BUS
    finally:
        shutil.rmtree(d, ignore_errors=True)
    errs = []
    for line in log.splitlines()[:1]:
        print(f"  {line}")
    name = {nid: n.name for nid, n in pcb.nets.items()}
    bus = sorted(nid for nid in name if name[nid][:1] in ('A', 'B'))
    if mode != 'plan' or off:
        errs.append(f"knob: 'plan' reads as {mode!r}, unset as {off!r}")
    if any(name[v.net_id].startswith('D') for v in vias):
        errs.append("a net whose pins face each other at the same place got a template via")
    by_net = {nid: sorted((v.x, v.y) for v in vias if v.net_id == nid) for nid in bus}
    if any(len(by_net[nid]) != 2 for nid in bus):
        errs.append(f"vias per bus net: {[len(by_net[n]) for n in bus]}, want one per pair (2)")
    else:
        # Staggered columns at the package centre, row order kept.
        for i in range(2):
            c = CX + i * PAIR_DX
            col = [by_net[nid][i] for nid in sorted(bus, key=lambda n: (name[n][1:], name[n][0]))]
            if any(abs(x - c) > 1.0 for x, _ in col):
                errs.append(f"pair {i}: a via is off the package centre line ({col})")
            if len({round(x, 3) for x, _ in col}) != 2:
                errs.append(f"pair {i}: the vias are not in two columns ({col})")
            if any(b[1] <= a[1] for a, b in zip(col, col[1:])):
                errs.append(f"pair {i}: the vias are not in row order ({col})")
        if any(abs(by_net[nid][0][1] - by_net[nid][1][1]) > 1e-6 for nid in bus):
            errs.append("a net's vias are not at the same height in both pairs")
    trunks = [s for s in segs if s.layer == 'In1.Cu']
    if len(trunks) != len(bus) or any(abs(s.start_y - s.end_y) > 1e-6 for s in trunks):
        errs.append(f"trunks: {len(trunks)} on In1.Cu, want {len(bus)} straight ones")
    if any(s.layer not in LAYERS for s in segs):
        errs.append("a segment is on a layer outside the run")
    open_nets = [name[nid] for nid in bus if _groups(pcb, nid) != 1]
    if open_nets:
        errs.append(f"bus nets not joined by the template alone: {open_nets}")
    # No two nets' copper closer than the clearance, on any layer.
    worst = None
    for i, s in enumerate(segs):
        for t in segs[i + 1:]:
            if s.net_id == t.net_id or s.layer != t.layer:
                continue
            gap = er._seg_seg((s.start_x, s.start_y), (s.end_x, s.end_y),
                              (t.start_x, t.start_y), (t.end_x, t.end_y)) - s.width / 2 - t.width / 2
            worst = gap if worst is None else min(worst, gap)
        for v in vias:
            if v.net_id == s.net_id:
                continue
            gap = er._pt_seg(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) - v.size / 2 - s.width / 2
            worst = gap if worst is None else min(worst, gap)
    print(f"  {len(vias)} via(s), {len(segs)} segment(s), smallest gap between nets "
          f"{'-' if worst is None else format(worst, '.3f')} mm")
    if worst is None or worst < cfg.clearance - 1e-6:
        errs.append(f"copper of two nets is closer than the clearance ({worst})")
    if again['vias'] or again['stubs'] or again['trunks']:
        errs.append(f"a second pass over the laid template adds copper ({again})")
    if 'Mirror bus: 2 mirrored pair(s), 20 shared via(s), 40 inward stub(s), 10 trunk span(s)' not in log:
        errs.append("log: the count of pairs, vias, stubs and trunk spans is missing")
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
