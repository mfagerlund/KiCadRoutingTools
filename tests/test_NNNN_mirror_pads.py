#!/usr/bin/env python3
"""Mirror pads: one shared via for a front pad and a back pad of one net.

A pad on the front and a pad on the back that carry the same net and sit
close to each other need one via between them, whatever their parts are.
Routed pin by pin, each pad takes its own via.

KICAD_MIRROR_PADS gives every such pair one through via beside the pads and
a short stub from each pad on its own layer, before the main route. The
reach is 2 * (via size + clearance) + the pads' pitch, centre to centre.

Fixture: one two-column part on the front, with no mirror of it on the back.
  * PA: a pin of the part and a pad of a two-pad part on the back, one pin
    pitch to the side (a mirrored pad pair on a single part);
  * PB: a pin of the part and a capacitor pad on the back right under it;
  * PC: a pin of the part and a back pad 6 mm away, which must NOT share.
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

KNOB = 'KICAD_MIRROR_PADS'
CX, CY = 110.0, 110.0
PITCH, COL, PAD = 0.8, 3.0, (1.5, 0.458)
ROWS = 8
SMALL = (0.6, 0.6)
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
VIA, CLR = 0.6, 0.1016


def _smd(num, x, y, net, name, layer, size=PAD):
    return (f'\t\t(pad "{num}" smd rect\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {size[0]} {size[1]})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, x, y, pads, layer):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def _row(k):
    return (k - (ROWS - 1) / 2) * PITCH


def board_text():
    names = ([f'N{k}' for k in range(2 * ROWS)] + ['PA', 'PB', 'PC', 'XA', 'XB', 'XC'])
    ids = {n: 1 + i for i, n in enumerate(names)}
    nets = ['(net 0 "")'] + [f'(net {ids[n]} "{n}")' for n in names]
    special = {(0, 2): 'PA', (1, 5): 'PB', (0, 6): 'PC'}     # (column, row) of U1
    u1 = []
    for k in range(ROWS):
        for c in (0, 1):
            net = special.get((c, k), f'N{k + c * ROWS}')
            u1.append(_smd(str(1 + k + c * ROWS), (-COL, COL)[c], _row(k), ids[net], net, 'F.Cu'))
    body = _fp('U1', CX, CY, u1, 'F.Cu')
    # J1 on the back: its PA pad sits one pin pitch below U1's PA pin.
    body += _fp('J1', CX - COL, CY + _row(3), [
        _smd('1', 0.0, 0.0, ids['PA'], 'PA', 'B.Cu', SMALL),
        _smd('2', 0.0, 1.0, ids['XA'], 'XA', 'B.Cu', SMALL)], 'B.Cu')
    # C1 on the back: its PB pad sits right under U1's PB pin.
    body += _fp('C1', CX + COL, CY + _row(5), [
        _smd('1', 0.0, 0.0, ids['PB'], 'PB', 'B.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XB'], 'XB', 'B.Cu', SMALL)], 'B.Cu')
    # R1 on the back: its PC pad is 6 mm from U1's PC pin.
    body += _fp('R1', CX - COL - 6.0, CY + _row(6), [
        _smd('1', 0.0, 0.0, ids['PC'], 'PC', 'B.Cu', SMALL),
        _smd('2', -1.0, 0.0, ids['XC'], 'XC', 'B.Cu', SMALL)], 'B.Cu')
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_mirror_pads")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(2 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)\n\t'
            + '\n\t'.join(nets) + '\n' + body +
            f'\t(gr_rect\n\t\t(start {CX - 14:.4f} {CY - 8:.4f})\n'
            f'\t\t(end {CX + 10:.4f} {CY + 8:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _run(d, value):
    import env_knobs
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    os.environ[KNOB] = value
    env_knobs.refresh()
    try:
        mode = env_knobs.MIRROR_PADS
        p = os.path.join(d, 'pads.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board_text())
        pcb = parse_kicad_pcb(evidence(p))
        cfg = GridRouteConfig(track_width=0.18, clearance=CLR, via_size=VIA,
                              via_drill=0.3, grid_step=0.1,
                              layers=list(LAYERS) + ['In2.Cu'])
        vias, segs, log = [], [], io.StringIO()
        from mirror_pads import mirror_pads_prepass
        with contextlib.redirect_stdout(log):
            mirror_pads_prepass(pcb, cfg, [n for n in pcb.nets if n], vias, segs)
            again = mirror_pads_prepass(pcb, cfg, [n for n in pcb.nets if n], [], [])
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
    d = tempfile.mkdtemp(prefix='t_mirror_pads_')
    try:
        pcb, cfg, vias, segs, log, mode, again = _run(d, 'plan')
        import env_knobs
        os.environ.pop(KNOB, None)
        env_knobs.refresh()
        off = env_knobs.MIRROR_PADS
    finally:
        shutil.rmtree(d, ignore_errors=True)
    errs = []
    for line in log.splitlines()[:1]:
        print(f"  {line}")
    name = {nid: n.name for nid, n in pcb.nets.items()}
    ids = {n: nid for nid, n in name.items()}
    if mode != 'plan' or off:
        errs.append(f"knob: 'plan' reads as {mode!r}, unset as {off!r}")
    got = sorted(name[v.net_id] for v in vias)
    if got != ['PA', 'PB']:
        errs.append(f"shared vias on {got}, want one each on PA and PB")
    if any(name[s.net_id] not in ('PA', 'PB') for s in segs):
        errs.append("a stub is on a net without a pair in reach")
    if any(name[c.net_id] == 'PC' for c in vias + segs):
        errs.append("the pair 6 mm apart shares a via")
    for n in ('PA', 'PB'):
        if _groups(pcb, ids[n]) != 1:
            errs.append(f"{n}: the front and the back pad are not joined by the shared via alone")
    if _groups(pcb, ids['PC']) != 2:
        errs.append("PC: the far pair is joined")
    reach = 2 * (VIA + CLR) + PITCH
    pads = [p for plist in pcb.pads_by_net.values() for p in plist]
    for v in vias:
        own = [p for p in pads if p.net_id == v.net_id]
        if any(er._pad_dist_pt(p, v.x, v.y) < v.size / 2 - 1e-6 for p in own):
            errs.append(f"{name[v.net_id]}: the via overlaps a pad of its pair")
        far = max(math.hypot(p.global_x - v.x, p.global_y - v.y) for p in own)
        if far > reach + 1e-6:
            errs.append(f"{name[v.net_id]}: the via is {far:.2f} mm from a pad, reach is {reach:.2f}")
    if any(s.layer not in ('F.Cu', 'B.Cu') for s in segs):
        errs.append("a stub is on an inner layer")
    # No copper closer to another net's copper than the clearance.
    worst = None
    for v in vias:
        for p in pads:
            if p.net_id != v.net_id:
                gap = er._pad_dist_pt(p, v.x, v.y) - v.size / 2
                worst = gap if worst is None else min(worst, gap)
        for w in vias:
            if w is not v and w.net_id != v.net_id:
                gap = math.hypot(w.x - v.x, w.y - v.y) - v.size / 2 - w.size / 2
                worst = gap if worst is None else min(worst, gap)
    for s in segs:
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        for p in pads:
            if p.net_id != s.net_id and s.layer in p.layers:
                gap = er._pad_dist_seg(p, a, b) - s.width / 2
                worst = gap if worst is None else min(worst, gap)
        for v in vias:
            if v.net_id != s.net_id:
                gap = er._pt_seg(v.x, v.y, *a, *b) - v.size / 2 - s.width / 2
                worst = gap if worst is None else min(worst, gap)
    print(f"  {len(vias)} via(s), {len(segs)} segment(s), smallest gap between nets "
          f"{'-' if worst is None else format(worst, '.3f')} mm")
    if worst is None or worst < cfg.clearance - 1e-6:
        errs.append(f"copper of two nets is closer than the clearance ({worst})")
    if again['vias'] or again['stubs']:
        errs.append(f"a second pass over the laid vias adds copper ({again})")
    if 'Mirror pads: 2 front/back pad pair(s) within reach (2.20 mm), 2 shared via(s), 4 stub(s) on 2 net(s)' not in log:
        errs.append("log: the count of pairs, vias and stubs is missing")
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
