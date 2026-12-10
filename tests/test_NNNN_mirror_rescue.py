#!/usr/bin/env python3
"""Mirror pads: one shared via for a front pad and a back pad of one net.

A pad on the front and a pad on the back that carry the same net and sit
close to each other need one via between them, whatever their parts are.
Routed pin by pin, each pad takes its own via.

KICAD_MIRROR_PADS is a rescue after the whole route: a net that is still
open gets one through via for each of its front/back pad pairs in reach and
a stub from each pad on its own layer, and is routed again. The round is
kept only when fewer nets are open; otherwise board and routing state go
back exactly. A run with no open net is not touched: its output is byte
for byte the output without the knob. The reach is
2 * (via size + clearance) + the pads' pitch, centre to centre. Two parts
mirrored at the same place are a group of pairs: their vias stand in row
order in two staggered columns on the package centre line, and one straight
inner track per net joins the groups.

Identity: a board the route closes completely, routed with the knob on and
off, gives the same file. Rescue: open nets with pairs in reach are joined
and kept; a round that closes no net leaves no trace; open nets without a
pair are not touched.

Fixture 1, single pairs: one two-column part on the front.
  * PA: a pin of the part and a pad of a two-pad part on the back, one pin
    pitch to the side;
  * PB: a pin of the part and a capacitor pad on the back right under it;
  * PC: a pin of the part and a back pad 6 mm away, which must NOT share;
  * PE: two small parts back to back beside the board edge; the nearest via
    site is towards the edge and inside the board's edge clearance.
Fixture 2, groups: two mirrored part pairs side by side. Five rows carry
ten bus nets that run through all four parts; two more rows carry nets whose
front and back pins face each other at the same place (single pairs).

Hostile rules: both fixtures again under board rules far from the router's
defaults (clearance 0.25, tracks 0.3, vias 0.9/0.45, copper to edge 1.0 mm),
declared in the board's project file. Every limit the stage holds must be the
board's: KiCad's own DRC, under those rules, finds nothing on the laid copper
(skipped without kicad-cli).

Via in pad: when the run allows a via in a pad (route.py
--same-net-pad-clearance -1, or the knob at 'vip') and the front and back
pads of a pair both hold the whole via ring, the shared via sits in the pads
with no stub. Off by default, never under a same-net pad clearance, and the
stub path when the pads overlap too little.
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
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

KNOB = 'KICAD_MIRROR_PADS'
CX, CY = 110.0, 110.0
PITCH, PAD = 0.8, (1.5, 0.458)
SMALL = (0.6, 0.6)
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
VIA, CLR, EDGE = 0.6, 0.1016, 0.5
RULES = {'track': 0.18, 'clearance': CLR, 'via': VIA, 'drill': 0.3, 'edge': EDGE}
HOSTILE = {'track': 0.3, 'clearance': 0.25, 'via': 0.9, 'drill': 0.45, 'edge': 1.0}
# Fixture 1
COL, ROWS = 3.0, 8
BOX1 = (CX - 14, CY - 8, CX + 10, CY + 8)
EX, EY = BOX1[0] + 1.2, CY - 6.0
# Fixture 2
GCOL, GROWS, DATA, PAIR_DX = 5.0, 5, 2, 15.0
BOX2 = (CX - 12, CY - 8, CX + PAIR_DX + 12, CY + 8)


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


def _board(names, body, box):
    nets = ['(net 0 "")'] + [f'(net {1 + i} "{n}")' for i, n in enumerate(names)]
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_mirror_rescue")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)\n\t'
            + '\n\t'.join(nets) + '\n' + body +
            f'\t(gr_rect\n\t\t(start {box[0]:.4f} {box[1]:.4f})\n'
            f'\t\t(end {box[2]:.4f} {box[3]:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _row(k):
    return (k - (ROWS - 1) / 2) * PITCH


def pairs_board(beside=False):
    names = ([f'N{k}' for k in range(2 * ROWS)]
             + ['PA', 'PB', 'PC', 'PE', 'XA', 'XB', 'XC', 'XE', 'XF'])
    ids = {n: 1 + i for i, n in enumerate(names)}
    special = {(0, 2): 'PA', (1, 5): 'PB', (0, 6): 'PC'}     # (column, row) of U1
    if beside:
        # The pin after PA carries J1's other net: a second pair beside PA's.
        special[(0, 3)] = 'XA'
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
    # E1 / E2 back to back, 1.2 mm from the board edge.
    body += _fp('E1', EX, EY, [
        _smd('1', 0.0, 0.0, ids['PE'], 'PE', 'F.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XE'], 'XE', 'F.Cu', SMALL)], 'F.Cu')
    body += _fp('E2', EX, EY, [
        _smd('1', 0.0, 0.0, ids['PE'], 'PE', 'B.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XF'], 'XF', 'B.Cu', SMALL)], 'B.Cu')
    return _board(names, body, BOX1)


def groups_board():
    names = ([f'A{k}' for k in range(GROWS)] + [f'B{k}' for k in range(GROWS)]
             + [f'D{i}_{c}{k}' for i in range(2) for c in 'LR' for k in range(DATA)])
    ids = {n: 1 + i for i, n in enumerate(names)}
    body = ''
    n = GROWS + DATA
    for i in range(2):
        front, back = [], []
        for k in range(n):
            y = (k - (n - 1) / 2) * PITCH
            if k < GROWS:
                # The back part is the same part seen from below: a bus net
                # is on the same row in the other column.
                left, right = f'A{k}', f'B{k}'
                bleft, bright = right, left
            else:
                # Data: the facing pins carry the same net.
                left, right = f'D{i}_L{k - GROWS}', f'D{i}_R{k - GROWS}'
                bleft, bright = left, right
            front.append(_smd(str(1 + k), -GCOL, y, ids[left], left, 'F.Cu'))
            front.append(_smd(str(1 + k + n), GCOL, y, ids[right], right, 'F.Cu'))
            back.append(_smd(str(1 + k), GCOL, y, ids[bright], bright, 'B.Cu'))
            back.append(_smd(str(1 + k + n), -GCOL, y, ids[bleft], bleft, 'B.Cu'))
        x = CX + i * PAIR_DX
        body += _fp(f'U{1 + 2 * i}', x, CY, front, 'F.Cu') + _fp(f'U{2 + 2 * i}', x, CY, back, 'B.Cu')
    return _board(names, body, BOX2)


def _project(q):
    """A project file that declares the rules `q` as the board's own."""
    ring = (q['via'] - q['drill']) / 2
    return {'board': {'design_settings': {'rules': {
        'min_clearance': q['clearance'], 'min_track_width': q['track'],
        'min_via_diameter': q['via'], 'min_through_hole_diameter': q['drill'],
        'min_via_annular_width': ring, 'min_copper_edge_clearance': q['edge'],
        'min_hole_clearance': q['clearance'], 'min_hole_to_hole': q['clearance']}}},
        'net_settings': {'classes': [{
            'name': 'Default', 'clearance': q['clearance'], 'track_width': q['track'],
            'via_diameter': q['via'], 'via_drill': q['drill']}]}}


def _run(d, name, text, value='1', q=RULES, extra=None):
    """The shared vias laid as the rescue lays them, twice, with the knob
    at `value` and the route given the board's rules `q`."""
    import env_knobs
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    os.environ[KNOB] = value
    env_knobs.refresh()
    try:
        mode = env_knobs.MIRROR_PADS
        p = os.path.join(d, name + '.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(text)
        # The board's own copper-to-edge rule, in its project file.
        with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
            json.dump(_project(q), f)
        pcb = parse_kicad_pcb(evidence(p))
        cfg = GridRouteConfig(track_width=q['track'], clearance=q['clearance'],
                              via_size=q['via'], via_drill=q['drill'], grid_step=0.1,
                              # A plane layer follows the back layer in a real run's list.
                              layers=list(LAYERS) + ['In2.Cu'], **(extra or {}))
        vias, segs, log = [], [], io.StringIO()
        from mirror_pads import lay_mirror_vias
        nets = [n for n in pcb.nets if n]
        with contextlib.redirect_stdout(log):
            first = lay_mirror_vias(pcb, cfg, nets, vias, segs)
            again = lay_mirror_vias(pcb, cfg, nets, [], [])
    finally:
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    return {'pcb': pcb, 'cfg': cfg, 'vias': vias, 'segs': segs, 'log': log.getvalue(),
            'mode': mode, 'first': first, 'again': again, 'path': p, 'text': text, 'q': q}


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


def _net_gap(r):
    """Smallest gap between the laid copper and copper of another net."""
    import mirror_pads as er
    vias, segs = r['vias'], r['segs']
    pads = [p for plist in r['pcb'].pads_by_net.values() for p in plist]
    gaps = []
    for v in vias:
        gaps += [er._pad_dist_pt(p, v.x, v.y) - v.size / 2 for p in pads if p.net_id != v.net_id]
        gaps += [math.hypot(w.x - v.x, w.y - v.y) - v.size / 2 - w.size / 2
                 for w in vias if w.net_id != v.net_id]
    for i, s in enumerate(segs):
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        gaps += [er._pad_dist_seg(p, a, b) - s.width / 2 for p in pads
                 if p.net_id != s.net_id and s.layer in p.layers]
        gaps += [er._pt_seg(v.x, v.y, *a, *b) - v.size / 2 - s.width / 2
                 for v in vias if v.net_id != s.net_id]
        gaps += [er._seg_seg(a, b, (t.start_x, t.start_y), (t.end_x, t.end_y))
                 - s.width / 2 - t.width / 2
                 for t in segs[i + 1:] if t.net_id != s.net_id and t.layer == s.layer]
    return min(gaps) if gaps else None


def _edge_gap(r, box):
    """Smallest distance from the laid copper to the board outline."""
    def inside(x, y, half):
        return min(x - box[0], box[2] - x, y - box[1], box[3] - y) - half
    gaps = [inside(v.x, v.y, v.size / 2) for v in r['vias']]
    for s in r['segs']:
        gaps += [inside(x, y, s.width / 2) for x, y in
                 ((s.start_x, s.start_y), (s.end_x, s.end_y))]
    return min(gaps) if gaps else None


def _common(r, box, what, errs):
    print(f"  {r['log'].splitlines()[0]}")
    gap, edge, rule = _net_gap(r), _edge_gap(r, box), r['q']['edge']
    print(f"  {what}: {len(r['vias'])} via(s), {len(r['segs'])} segment(s), smallest gap "
          f"between nets {'-' if gap is None else format(gap, '.3f')} mm, to the edge "
          f"{'-' if edge is None else format(edge, '.3f')} mm")
    if gap is None or gap < r['cfg'].clearance - 1e-6:
        errs.append(f"{what}: copper of two nets is closer than the clearance ({gap})")
    # The outline is drawn 0.1 mm wide: its copper side is 0.05 mm inside.
    if edge is None or edge < rule - 1e-6:
        errs.append(f"{what}: copper is {edge} mm from the board edge, the rule is {rule}")
    if any(s.layer not in LAYERS for s in r['segs']):
        errs.append(f"{what}: a segment is on a layer outside the run")
    a = r['again']
    if a['vias'] or a['stubs'] or a['trunks']:
        errs.append(f"{what}: a second pass over the laid copper adds copper ({a})")


def check_pairs(r, errs):
    import mirror_pads as er
    import mirror_pads as mp
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    _common(r, BOX1, 'pairs', errs)
    name = {nid: n.name for nid, n in pcb.nets.items()}
    ids = {n: nid for nid, n in name.items()}
    got = sorted(name[v.net_id] for v in vias)
    if got != ['PA', 'PB', 'PE']:
        errs.append(f"shared vias on {got}, want one each on PA, PB and PE")
    if any(name[c.net_id] not in ('PA', 'PB', 'PE') for c in vias + segs):
        errs.append("copper on a net without a pair in reach (PC is 6 mm apart)")
    for n in ('PA', 'PB', 'PE'):
        if _groups(pcb, ids[n]) != 1:
            errs.append(f"{n}: the front and the back pad are not joined by the shared via alone")
    if _groups(pcb, ids['PC']) != 2:
        errs.append("PC: the far pair is joined")
    reach = 2 * (VIA + CLR) + PITCH
    for v in vias:
        own = pcb.pads_by_net[v.net_id]
        if any(er._pad_dist_pt(p, v.x, v.y) < v.size / 2 - 1e-6 for p in own):
            errs.append(f"{name[v.net_id]}: the via overlaps a pad of its pair")
        far = max(math.hypot(p.global_x - v.x, p.global_y - v.y) for p in own)
        if far > reach + 1e-6:
            errs.append(f"{name[v.net_id]}: the via is {far:.2f} mm from a pad, reach is {reach:.2f}")
        # Inward: not beyond the outer end of its part's pad row.
        if name[v.net_id] in ('PA', 'PB') and abs(v.x - CX) > COL + PAD[0] / 2 - 1e-6:
            errs.append(f"{name[v.net_id]}: the via is outside its part's pad row (x={v.x})")
    if any(s.layer not in ('F.Cu', 'B.Cu') for s in segs):
        errs.append("a stub is on an inner layer")
    f = r['first']
    if (f['groups'], f['pairs'], f['vias'], f['stubs'], f['nets']) != (0, 3, 3, 6, 3):
        errs.append(f"counts: {f}")
    # The shared vias alone close the three two-pad nets.
    nets = [ids[n] for n in ('PA', 'PB', 'PE')]
    if mp.open_nets(pcb, nets):
        errs.append(f"open after laying the shared vias: {mp.open_nets(pcb, nets)}")


def check_groups(r, errs):
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    _common(r, BOX2, 'groups', errs)
    name = {nid: n.name for nid, n in pcb.nets.items()}
    bus = sorted(nid for nid in name if name[nid][:1] in ('A', 'B'))
    by_net = {nid: sorted((v.x, v.y) for v in vias if v.net_id == nid) for nid in bus}
    if any(len(by_net[nid]) != 2 for nid in bus):
        errs.append(f"vias per bus net: {[len(by_net[n]) for n in bus]}, want one per group (2)")
    else:
        # Staggered columns at the package centre, row order kept.
        for i in range(2):
            c = CX + i * PAIR_DX
            col = [by_net[nid][i] for nid in sorted(bus, key=lambda n: (name[n][1:], name[n][0]))]
            if any(abs(x - c) > 1.0 for x, _ in col):
                errs.append(f"group {i}: a via is off the package centre line ({col})")
            if len({round(x, 3) for x, _ in col}) != 2:
                errs.append(f"group {i}: the vias are not in two columns ({col})")
            if any(b[1] <= a[1] for a, b in zip(col, col[1:])):
                errs.append(f"group {i}: the vias are not in row order ({col})")
        if any(abs(by_net[nid][0][1] - by_net[nid][1][1]) > 1e-6 for nid in bus):
            errs.append("a net's vias are not at the same height in both groups")
    trunks = [s for s in segs if s.layer == 'In1.Cu']
    if len(trunks) != len(bus) or any(abs(s.start_y - s.end_y) > 1e-6 for s in trunks):
        errs.append(f"trunks: {len(trunks)} on In1.Cu, want {len(bus)} straight ones")
    not_joined = [name[nid] for nid in bus if _groups(pcb, nid) != 1]
    if not_joined:
        errs.append(f"bus nets not joined by the shared vias and trunks alone: {not_joined}")
    # The facing pins are single pairs: one via each, never two.
    data = sorted(nid for nid in name if name[nid][:1] == 'D')
    if any(sum(1 for v in vias if v.net_id == nid) > 1 for nid in data):
        errs.append("a pair of facing pins has more than one via")
    if any(_groups(pcb, nid) != 1 for nid in data
           if any(v.net_id == nid for v in vias)):
        errs.append("a pair of facing pins has a via that does not join it")
    f = r['first']
    if (f['groups'], f['trunks']) != (2, 10) or f['pairs'] != len(data):
        errs.append(f"counts: {f}")


def _kicad_drc(r):
    """KiCad's own violations that name a laid track or via, under the rules
    of the board's project file; None without kicad-cli."""
    from kicad_oracle import find_kicad_cli
    from kicad_writer import generate_segment_sexpr, generate_via_sexpr
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    name = {nid: n.name for nid, n in r['pcb'].nets.items()}
    laid = [generate_via_sexpr(v.x, v.y, v.size, v.drill, ['F.Cu', 'B.Cu'], v.net_id,
                               net_name=name[v.net_id]) for v in r['vias']]
    laid += [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width,
                                    s.layer, s.net_id, net_name=name[s.net_id])
             for s in r['segs']]
    text = r['text'].rstrip()
    assert text.endswith(')')
    with open(r['path'], 'w', encoding='utf-8', newline='\n') as f:
        f.write(text[:-1] + '\n'.join(laid) + '\n)\n')
    rep = os.path.splitext(r['path'])[0] + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all',
                    '--output', rep, r['path']], capture_output=True, timeout=300,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(evidence(rep, 'kicad-cli DRC report'), encoding='utf-8') as f:
        data = json.load(f)
    # The fixture's own pads (a pad beside the edge) are not this test's subject,
    # and the stage leaves the rest of each net to the route: a via that waits
    # for its pad is unfinished, not against a rule.
    return [f"{v.get('type')}: {v.get('description')} "
            f"{[i.get('description') for i in v.get('items', [])]}"
            for v in data.get('violations', [])
            if v.get('type') not in ('via_dangling', 'track_dangling')
            and any(i.get('description', '').startswith(('Track', 'Via'))
                   for i in v.get('items', []))]


def check_hostile(d, errs):
    """Both fixtures under board rules far from the router's defaults."""
    laid = 0
    for what, text, box in (('hostile pairs', pairs_board(), BOX1),
                            ('hostile groups', groups_board(), BOX2)):
        r = _run(d, what.replace(' ', '_'), text, q=HOSTILE)
        _common(r, box, what, errs)
        laid += len(r['vias'])
        if any(abs(v.size - HOSTILE['via']) > 1e-6 or abs(v.drill - HOSTILE['drill']) > 1e-6
               for v in r['vias']):
            errs.append(f"{what}: a via is not the board's size "
                        f"({sorted({(v.size, v.drill) for v in r['vias']})})")
        if any(abs(s.width - HOSTILE['track']) > 1e-6 for s in r['segs']):
            errs.append(f"{what}: a track is not the board's width "
                        f"({sorted({s.width for s in r['segs']})})")
        bad = _kicad_drc(r)
        if bad is None:
            print(f"  [skip] kicad-cli not installed: KiCad's DRC on {what}")
        else:
            print(f"  {what}: KiCad DRC under the board's rules, "
                  f"{len(bad)} violation(s) on the laid copper")
            errs.extend(f"{what}: KiCad DRC: {b}" for b in bad[:6])
    if not laid:
        errs.append("hostile rules: no shared via was laid, the check is vacuous")


def check_rules(d, r, errs):
    """Which pads are paired: the reach, and nets that have a zone."""
    import env_knobs
    import mirror_pads as mp
    from kicad_parser import parse_kicad_pcb, Zone
    p = os.path.join(d, 'beside.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(pairs_board(beside=True))
    pcb = parse_kicad_pcb(p)
    ids = {n.name: nid for nid, n in pcb.nets.items()}
    nets = [n for n in pcb.nets if n]

    def paired(*zoned):
        pcb.zones = [Zone(ids[n], n, 'In2.Cu', []) for n in zoned]
        return sorted(pcb.nets[pf.net_id].name
                      for _, pf, _, _ in mp.find_pad_pairs(pcb, r['cfg'], nets))
    for zoned, want, why in (
            ((), ['PA', 'PB', 'PE', 'XA'], "no zones"),
            (('PB',), ['PA', 'PE', 'XA'], "a zone net away from any pair joins through its fill"),
            (('XA',), ['PA', 'PB', 'PE', 'XA'], "a zone net beside another net's pair is paired"),
            (('XA', 'PA'), ['PB', 'PE'], "two zone nets side by side hem nobody in")):
        got = paired(*zoned)
        if got != want:
            errs.append(f"zones on {list(zoned)}: pairs on {got}, want {want} ({why})")
    pcb.zones = []
    top = 2 * (VIA + CLR) + PITCH
    far = [round(x, 3) for _, _, _, x in mp.find_pad_pairs(pcb, r['cfg'], nets) if x > top + 1e-9]
    if far:
        errs.append(f"reach {far} is over two vias at clearance plus the pin pitch ({top:.3f})")
    env_knobs.MIRROR_PADS_REACH = 7.0
    try:
        got = paired()
    finally:
        env_knobs.refresh()
    if 'PC' not in got:
        errs.append(f"a given reach of 7 mm pairs {got}, without PC (6 mm apart)")


def check_restore(r, errs):
    """A rescue round that gains nothing leaves no trace."""
    import types
    import mirror_pads as mp
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    result = {'new_segments': [1], 'path': 'p'}
    state = types.SimpleNamespace(
        pcb_data=pcb, config=r['cfg'], working_obstacles=None, net_obstacles_cache=None,
        routed_results={7: result}, results=[result], routed_net_ids=[7],
        queued_net_ids={3}, reroute_queue=[], successful=4, failed=1)
    held = (pcb.segments, pcb.vias, vias, segs, state.routed_results, state.routed_net_ids)
    was = [list(pcb.segments), list(pcb.vias), list(vias), list(segs)]
    bones = list(getattr(pcb, mp._STATE))
    snap = mp.snapshot(pcb, state, (vias, segs))
    mp.remove_bones(pcb, bones, vias, segs)
    if len(pcb.vias) == len(was[1]):
        errs.append("restore: removing the shared vias changed nothing, the check is vacuous")
    pcb.segments.append(was[0][0])
    state.routed_results.pop(7)
    state.results.append({'x': 1})
    state.routed_net_ids.clear()
    state.queued_net_ids.add(9)
    state.reroute_queue.append(('single', 'n', 9))
    state.successful, state.failed = 1, 5
    result['path'] = 'q'
    mp.restore(pcb, state, snap)
    now = [pcb.segments, pcb.vias, vias, segs]
    if any(a is not b for a, b in zip(held, now + [state.routed_results, state.routed_net_ids])):
        errs.append("restore: a container was replaced, its holders keep the old one")
    if any(len(a) != len(b) or any(x is not y for x, y in zip(a, b)) for a, b in zip(now, was)):
        errs.append("restore: the board's copper or the lists to write differ from the snapshot")
    if getattr(pcb, mp._STATE) != bones:
        errs.append("restore: the shared vias are not on the stage's books again")
    if (state.routed_results != {7: result} or state.results != [result] or result['path'] != 'p'
            or state.routed_net_ids != [7] or state.queued_net_ids != {3} or state.reroute_queue
            or (state.successful, state.failed) != (4, 1)):
        errs.append("restore: the routing state differs from the snapshot")


def check_stub_legs(errs):
    """A stub never ends in a leg shorter than the via's radius: such a leg
    lies inside the via, is dropped as covered copper and leaves the stub's
    end beside the via's centre (a thin web to KiCad)."""
    import math
    import mirror_pads
    keep = 0.225
    for v in ((0.02, 0.805), (0.07, 0.755), (0.8, 0.79), (0.6, 0.0), (0.5, 0.5), (0.9, 0.4)):
        paths = list(mirror_pads._paths((0.0, 0.0), v, keep))
        if not paths or paths[-1] != [(0.0, 0.0), v]:
            errs.append(f"stub legs: no direct line to {v}")
        for pts in paths:
            legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])]
            if len(pts) > 2 and min(legs) < keep - 1e-9:
                errs.append(f"stub legs: a {min(legs):.3f} mm leg to {v}")
    if len(list(mirror_pads._paths((0.0, 0.0), (0.9, 0.4), keep))) != 3:
        errs.append("stub legs: the 45 degree bends are gone where both legs are long")


def _small_board(d, name, declared):
    """One front pad of net A at the centre, one of net B 2 mm to its right;
    the project declares the track floor only when `declared`."""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    body = _fp('U1', CX, CY, [_smd('1', 0.0, 0.0, 1, 'A', 'F.Cu', SMALL),
                              _smd('2', 2.0, 0.0, 2, 'B', 'F.Cu', SMALL)], 'F.Cu')
    p = os.path.join(d, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(_board(['A', 'B'], body, (CX - 6, CY - 6, CX + 6, CY + 6)))
    pro = _project(RULES)
    if not declared:
        pro['board']['design_settings']['rules'].pop('min_track_width')
    with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump(pro, f)
    pcb = parse_kicad_pcb(evidence(p))
    cfg = GridRouteConfig(track_width=RULES['track'], clearance=CLR, via_size=VIA,
                          via_drill=RULES['drill'], grid_step=0.1, layers=['F.Cu', 'B.Cu'])
    return pcb, cfg


def check_graze(d, errs):
    """A shared via never grazes a same-net pad: its ring stays off the pad
    or overlaps it by at least the board's graded web floor. A board that
    declares no track floor is graded at the run's track width, so a ring
    that only touches the pad edge is refused there too."""
    import mirror_pads
    vr, half, w = VIA / 2, SMALL[1] / 2, RULES['track']
    for declared in (True, False):
        pcb, cfg = _small_board(d, f'graze{int(declared)}', declared)
        b = mirror_pads._Board(pcb, cfg)
        if abs(b.web - w) > 1e-9:
            errs.append(f"graze (declared={declared}): web floor {b.web}, want {w}")
        nid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'A')
        # Ring to pad edge overlap -> via allowed?
        for overlap, want in ((0.0, False), (w / 2, False), (-0.1, True), (w + 0.02, True)):
            y = CY - half - vr + overlap
            if b.via_ok(nid, CX, y, CLR) != want:
                errs.append(f"graze (declared={declared}): overlap {overlap:+.3f} mm "
                            f"{'refused' if want else 'allowed'}")


def check_join_centres(d, errs):
    """A track of a shared via's net that ends inside the via but off its
    centre is moved onto the centre; an end whose copper reaches past the
    ring, or a move that brings the track nearer another net, stays."""
    import mirror_pads
    from kicad_parser import Segment
    pcb, cfg = _small_board(d, 'join', True)
    nid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'A')
    vx, vy, r = CX, CY - 2.0, VIA / 2
    setattr(pcb, mirror_pads._STATE, [{'net': nid, 'kind': 'pair', 'via': (vx, vy, VIA, 0.3),
                                       'segs': [], 'pads': []}])
    w = RULES['track']
    inside = Segment(start_x=vx - 3.0, start_y=vy, end_x=vx - 0.1, end_y=vy,
                     width=w, layer='B.Cu', net_id=nid)
    past = Segment(start_x=vx, start_y=vy - 3.0, end_x=vx, end_y=vy - r + 0.05,
                   width=w, layer='B.Cu', net_id=nid)
    # Net B's back track 1.5 mm right of the via and 1 mm down: the move
    # brings `inside` 0.08 mm nearer to it, but no nearer than the via pad
    # already stands, so it moves (the sofle_pico case: far copper used to
    # refuse every move).
    bid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'B')
    far = Segment(start_x=vx + 1.5, start_y=vy + 1.0, end_x=vx + 2.5, end_y=vy + 1.0,
                  width=w, layer='B.Cu', net_id=bid)
    # Net B's front track 0.55 mm left of the via, starting 0.6 mm below its
    # centre; this front track ends 0.1 mm right of the centre and runs down
    # past it, so the move brings its edge nearer than the via's or its own.
    foreign = Segment(start_x=vx - 0.55, start_y=vy + 0.6, end_x=vx - 0.55, end_y=vy + 2.0,
                      width=w, layer='F.Cu', net_id=bid)
    nearer = Segment(start_x=vx + 0.1, start_y=vy + 1.5, end_x=vx + 0.1, end_y=vy,
                     width=w, layer='F.Cu', net_id=nid)
    pcb.segments.extend([far, foreign])
    pcb.segments.extend([inside, past, nearer])
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        mirror_pads.join_centres(pcb)
    if (inside.end_x, inside.end_y) != (vx, vy):
        errs.append("join centres: an end inside the via was not moved onto its centre")
    if (past.end_x, past.end_y) != (vx, vy - r + 0.05):
        errs.append("join centres: an end reaching past the ring was moved")
    if (nearer.end_x, nearer.end_y) != (vx + 0.1, vy):
        errs.append("join centres: a move nearer another net than the via or the track was kept")


def _rescue_board(d, name):
    """The single-pairs fixture, parsed, with no copper on it yet."""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    p = os.path.join(d, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(pairs_board())
    with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump(_project(RULES), f)
    pcb = parse_kicad_pcb(evidence(p))
    cfg = GridRouteConfig(track_width=RULES['track'], clearance=RULES['clearance'],
                          via_size=RULES['via'], via_drill=RULES['drill'], grid_step=0.1,
                          layers=list(LAYERS) + ['In2.Cu'])
    return pcb, cfg, {n.name: nid for nid, n in pcb.nets.items()}


def _rescue(pcb, cfg, nets, vias, segs, state):
    """mirror_rescue with the re-route and the obstacle map stubbed out:
    the re-route records what it was handed and routes nothing."""
    import types
    import env_knobs
    import mirror_pads as mp
    import obstacle_cache
    import reroute_loop
    seen = []
    old = (reroute_loop.run_reroute_loop, obstacle_cache.refresh_net_obstacles,
           os.environ.get(KNOB))
    reroute_loop.run_reroute_loop = lambda st, **kw: seen.append(list(st.reroute_queue))
    obstacle_cache.refresh_net_obstacles = lambda *a, **kw: None
    os.environ[KNOB] = '1'
    env_knobs.refresh()
    log = io.StringIO()
    try:
        with contextlib.redirect_stdout(log):
            kept = mp.mirror_rescue(pcb, cfg, state, nets, vias, segs)
    finally:
        reroute_loop.run_reroute_loop, obstacle_cache.refresh_net_obstacles = old[:2]
        if old[2] is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old[2]
        env_knobs.refresh()
    return kept, seen, log.getvalue()


def _state(pcb, cfg):
    import types
    return types.SimpleNamespace(
        pcb_data=pcb, config=cfg,
        diff_pair_by_net_id={}, routed_results={}, results=[], routed_net_ids=[],
        queued_net_ids=set(), reroute_queue=[], successful=3, failed=2,
        working_obstacles=None, net_obstacles_cache=None)


def check_rescue(d, errs):
    """Open nets with a pair in reach are joined and kept; a round that
    closes no net is undone; open nets without a pair are not touched."""
    import copy
    import mirror_pads as mp
    # Kept: PA and PB are two-pad nets; their shared vias close them.
    pcb, cfg, ids = _rescue_board(d, 'rescue_keep')
    vias, segs, st = [], [], _state(pcb, cfg)
    nets = [ids['PA'], ids['PB'], ids['PC']]
    kept, seen, log = _rescue(pcb, cfg, nets, vias, segs, st)
    left = mp.open_nets(pcb, nets)
    print(f"  rescue, pairs in reach: {kept} shared via(s) kept, open nets 3 -> {len(left)}")
    if 'Mirror rescue: ' not in log or not kept:
        errs.append(f"rescue: nothing laid for open nets with pairs in reach ({log!r})")
    if left != [ids['PC']]:
        errs.append(f"rescue: open after the round {left}, want only PC (out of reach)")
    if not seen or sorted(n for _, _, n in seen[0]) != sorted(nets):
        errs.append(f"rescue: the open nets were not handed to the re-route ({seen})")
    if any(v.net_id not in (ids['PA'], ids['PB']) for v in vias):
        errs.append("rescue: a shared via on a net without a pair in reach")
    # Undone: PA has a third pad far off, so its pair alone closes nothing.
    pcb, cfg, ids = _rescue_board(d, 'rescue_undo')
    far = copy.copy(pcb.pads_by_net[ids['PC']][0])
    far.net_id, far.net_name = ids['PA'], 'PA'
    far.global_x, far.global_y = far.global_x - 2.0, far.global_y + 3.0
    pcb.pads_by_net[ids['PA']].append(far)
    vias, segs, st = [], [], _state(pcb, cfg)
    held = (pcb.segments, pcb.vias, vias, segs, st.reroute_queue, st.queued_net_ids)
    was = (list(pcb.segments), list(pcb.vias), list(getattr(pcb, mp._STATE, [])))
    kept, seen, log = _rescue(pcb, cfg, [ids['PA']], vias, segs, st)
    print(f"  rescue, round closes nothing: {kept} kept, re-routed {len(seen)} time(s)")
    if not seen:
        errs.append("rescue: the no-gain round never ran, the check is vacuous")
    if kept or 'no gain' not in log:
        errs.append(f"rescue: a round that closed no net was kept ({log!r})")
    now = (pcb.segments, pcb.vias, vias, segs, st.reroute_queue, st.queued_net_ids)
    if any(a is not b for a, b in zip(held, now)):
        errs.append("rescue undo: a container was replaced")
    if (list(pcb.segments), list(pcb.vias), list(getattr(pcb, mp._STATE, []))) != was \
            or vias or segs or st.reroute_queue or st.queued_net_ids \
            or (st.successful, st.failed) != (3, 2):
        errs.append("rescue undo: the board or the routing state differs from before")
    # Not touched: PC is open with no pair in reach.
    pcb, cfg, ids = _rescue_board(d, 'rescue_none')
    vias, segs, st = [], [], _state(pcb, cfg)
    kept, seen, log = _rescue(pcb, cfg, [ids['PC']], vias, segs, st)
    if kept or seen or pcb.vias or pcb.segments or getattr(pcb, mp._STATE, None):
        errs.append("rescue: an open net without a pair in reach changed the board")


def identity_board():
    """Two short nets the route closes on its own, each with a front pad
    and a back pad in reach of each other."""
    names = ['NA', 'NB', 'XA', 'XB']
    ids = {n: 1 + i for i, n in enumerate(names)}
    body = _fp('U1', CX, CY, [
        _smd('1', 0.0, 0.0, ids['NA'], 'NA', 'F.Cu', SMALL),
        _smd('2', 2.0, 0.0, ids['NB'], 'NB', 'F.Cu', SMALL)], 'F.Cu')
    body += _fp('U2', CX, CY + 0.8, [
        _smd('1', 0.0, 0.0, ids['NA'], 'NA', 'B.Cu', SMALL),
        _smd('2', 2.0, 0.0, ids['NB'], 'NB', 'B.Cu', SMALL)], 'B.Cu')
    body += _fp('U3', CX + 6.0, CY, [
        _smd('1', 0.0, 0.0, ids['XA'], 'XA', 'F.Cu', SMALL),
        _smd('2', 0.0, 3.0, ids['XA'], 'XA', 'F.Cu', SMALL)], 'F.Cu')
    return _board(names, body, (CX - 6, CY - 6, CX + 12, CY + 6))


def check_identity(d, errs):
    """A board the route closes completely: knob on and off, same file."""
    import env_knobs
    from route import batch_route
    src = os.path.join(d, 'identity.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(identity_board())
    with open(os.path.join(d, 'identity.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump(_project(RULES), f)
    import itertools
    import uuid
    out, logs, old, uuid4 = {}, {}, os.environ.get(KNOB), uuid.uuid4
    try:
        for value in ('', '1'):
            # The writer mints a fresh uuid4 per item: the same sequence for
            # both runs, so the files compare byte for byte.
            seq = itertools.count(1)
            uuid.uuid4 = lambda: uuid.UUID(int=next(seq))
            if value:
                os.environ[KNOB] = value
            else:
                os.environ.pop(KNOB, None)
            env_knobs.refresh()
            dst = os.path.join(d, f'identity_out{value or 0}.kicad_pcb')
            log = io.StringIO()
            with contextlib.redirect_stdout(log):
                ok, fail, _t = batch_route(src, dst, ['NA', 'NB', 'XA'],
                                           layers=list(LAYERS), track_width=RULES['track'],
                                           clearance=RULES['clearance'],
                                           via_size=RULES['via'], via_drill=RULES['drill'])[:3]
            with open(dst, 'rb') as f:
                out[value] = f.read()
            logs[value] = (ok, fail, log.getvalue())
    finally:
        uuid.uuid4 = uuid4
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    ok, fail, log = logs['1']
    print(f"  identity: {ok} routed, {fail} failed; outputs "
          f"{'identical' if out[''] == out['1'] else 'DIFFER'} ({len(out['1'])} bytes)")
    if fail or ok != 3:
        errs.append(f"identity: the route left nets open ({ok} routed, {fail} failed), "
                    f"the check is vacuous")
    if 'Mirror rescue' in log:
        errs.append("identity: the rescue ran on a board with no open net")
    if out[''] != out['1']:
        errs.append("identity: knob on and off give different files on a closed board")


def vip_board(offset):
    """A 1.2 mm square front pad of net V and a back pad of the same size
    `offset` mm to its right, each beside a pad of another net."""
    big = (1.2, 1.2)
    body = _fp('U1', CX, CY, [_smd('1', 0.0, 0.0, 1, 'V', 'F.Cu', big),
                              _smd('2', 0.0, 2.0, 2, 'W', 'F.Cu', big)], 'F.Cu')
    body += _fp('U2', CX + offset, CY, [_smd('1', 0.0, 0.0, 1, 'V', 'B.Cu', big),
                                        _smd('2', 0.0, -2.0, 3, 'X', 'B.Cu', big)], 'B.Cu')
    return _board(['V', 'W', 'X'], body, (CX - 6, CY - 6, CX + 6, CY + 6))


def check_via_in_pad(d, errs):
    """Via in pad: with via-in-pad allowed and a pair whose pads both hold
    the whole ring, the shared via sits in the pads and no stub is laid.
    Off (the default), under a same-net pad clearance (#581), or with pads
    that overlap too little, the stub path as before. Under the hostile
    rules too, with KiCad's DRC clean on the laid copper."""
    import mirror_pads
    cases = (('vip on', 0.3, '1', {'mirror_via_in_pad': True}, RULES, True),
             ('vip knob', 0.3, 'vip', None, RULES, True),
             ('vip off', 0.3, '1', None, RULES, False),
             ('vip snpc', 0.3, 'vip', {'mirror_via_in_pad': True,
                                       'same_net_pad_clearance': 0.2}, RULES, False),
             ('vip small overlap', 1.0, '1', {'mirror_via_in_pad': True}, RULES, False),
             ('vip hostile', 0.2, '1', {'mirror_via_in_pad': True}, HOSTILE, True))
    for what, off, value, extra, q, want in cases:
        r = _run(d, what.replace(' ', '_'), vip_board(off), value=value, q=q, extra=extra)
        st, vias, segs = r['first'], r['vias'], r['segs']
        if len(vias) != 1:
            errs.append(f"{what}: {len(vias)} via(s), want 1 ({r['log'].strip()[-200:]})")
            continue
        v = vias[0]
        pads = r['pcb'].pads_by_net[v.net_id]
        inside = all(mirror_pads._holds_ring(p, v.x, v.y, v.size / 2) for p in pads)
        if want and (not inside or segs or st['in_pad'] != 1 or st['stubs']):
            errs.append(f"{what}: via in pad {inside}, {len(segs)} stub seg(s), stats {st}")
        if not want and (st['in_pad'] or len(segs) < 2 or inside):
            errs.append(f"{what}: stub path expected, via in pad {inside}, "
                        f"{len(segs)} stub seg(s), stats {st}")
        if what == 'vip small overlap' and st['in_pad_fit']:
            errs.append(f"{what}: pads 1.0 mm apart counted as holding a ring")
        if want and 'via in pad: 1 of 1' not in r['log']:
            errs.append(f"{what}: log has no via-in-pad count: {r['log'].strip()[-200:]}")
        if what == 'vip hostile':
            bad = _kicad_drc(r)
            if bad is None:
                print(f"  [skip] kicad-cli not installed: KiCad's DRC on {what}")
            else:
                print(f"  {what}: KiCad DRC under the board's rules, "
                      f"{len(bad)} violation(s) on the laid copper")
                errs.extend(f"{what}: KiCad DRC: {b}" for b in bad[:6])


def main():
    d = tempfile.mkdtemp(prefix='t_mirror_rescue_')
    errs = []
    try:
        r1 = _run(d, 'pairs', pairs_board())
        r2 = _run(d, 'groups', groups_board())
        import env_knobs
        os.environ.pop(KNOB, None)
        env_knobs.refresh()
        if r1['mode'] != '1' or env_knobs.MIRROR_PADS:
            errs.append(f"knob: '1' reads as {r1['mode']!r}, unset as {env_knobs.MIRROR_PADS!r}")
        check_pairs(r1, errs)
        check_groups(r2, errs)
        check_hostile(d, errs)
        check_rules(d, r1, errs)
        check_restore(r1, errs)
        check_stub_legs(errs)
        check_graze(d, errs)
        check_join_centres(d, errs)
        check_rescue(d, errs)
        check_identity(d, errs)
        check_via_in_pad(d, errs)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
