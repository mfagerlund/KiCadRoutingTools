"""KICAD_MIRROR_PADS: one shared via for a front pad and a back pad of a net.

A pad on the front and a pad on the back that carry the same net and sit
close to each other are a mirrored pad pair, whatever their parts are: two
mirrored chips, a capacitor or resistor under a chip pin, a connector with
pins on both sides. Routed pin by pin, each pad takes its own via and the
two vias compete for the same room.

The pre-pass gives every pair one through via beside the pads and a short
stub from each pad to it on the pad's own layer, before the main route. The
router then sees the pair as one joined piece of its net.

Reach X (centre to centre): 2 * (via size + clearance) + the pads' pitch,
per pair. Each pad's own dog-bone via lands within about one via size plus
clearance of its pad, so the vias of two pads up to that far apart want the
same site; one pad pitch more covers a pair offset by one pin. Further
apart, the two escapes do not meet and the pads are left to the router.
`KICAD_MIRROR_PADS_REACH=<mm>` sets X for every pair instead.

The via is the legal site with the shortest total stub length on the run
grid around the pair, outside both pads (a dog-bone, no via in a pad). Via
and stubs are tested against the board's own rules (escape_reserve._Board);
a pair without a legal site is left to the router. A pad that already has
copper of its net is not paired.

`KICAD_MIRROR_PADS=plan` lays the shared vias and routes nothing.
"""
import math

import fine_escape as fe
import escape_reserve as er
from mirror_bus import _layers

DEBUG = False
_COUNT = {'pairs': 0, 'vias': 0, 'stubs': 0, 'no_site': 0, 'nets': 0}


def _smd_on(pad, layer, other):
    return (layer in pad.layers and other not in pad.layers
            and '*.Cu' not in pad.layers and not (getattr(pad, 'drill', 0) or 0) > 0)


def _pitch(pad, by_fp):
    """Centre distance to the nearest pad of the same part on a shared layer."""
    best = None
    for q in by_fp.get(pad.component_ref, []):
        if q is pad or not set(q.layers) & set(pad.layers):
            continue
        d = math.hypot(q.global_x - pad.global_x, q.global_y - pad.global_y)
        if d > 1e-6 and (best is None or d < best):
            best = d
    return best or 0.0


def reach(config, pf, pb, by_fp, clr=None):
    """X for one pair: 2 * (via size + clearance) + the smaller pad pitch."""
    import env_knobs
    if env_knobs.MIRROR_PADS_REACH > 0:
        return env_knobs.MIRROR_PADS_REACH
    clr = config.clearance if clr is None else clr
    pitches = [t for t in (_pitch(pf, by_fp), _pitch(pb, by_fp)) if t > 0]
    return 2 * (config.via_size + clr) + (min(pitches) if pitches else 0.0)


RAIL_PADS = 16


def find_pad_pairs(pcb_data, config, net_ids, by_fp=None):
    """[(distance, front pad, back pad, X)]: per net of the run, front-only
    and back-only SMD pads without copper of their own, matched one to one,
    closest first, when their centres are within X."""
    by_fp = by_fp if by_fp is not None else fe._footprints(pcb_data)
    front, back, _ = _layers(config)
    out = []
    for nid in sorted(set(net_ids)):
        pads = pcb_data.pads_by_net.get(nid, [])
        fs = [p for p in pads if _smd_on(p, front, back)]
        bs = [p for p in pads if _smd_on(p, back, front)]
        if not fs or not bs:
            continue
        clr = config.get_net_clearance(nid)
        cand = []
        for pf in fs:
            for pb in bs:
                d = math.hypot(pf.global_x - pb.global_x, pf.global_y - pb.global_y)
                x = reach(config, pf, pb, by_fp, clr)
                if d <= x + 1e-9:
                    cand.append((round(d, 4), pf.component_ref, str(pf.pad_number),
                                 pb.component_ref, str(pb.pad_number), pf, pb, x))
        cand.sort(key=lambda t: t[:5])
        used = set()
        for d, _, _, _, _, pf, pb, x in cand:
            if id(pf) in used or id(pb) in used:
                continue
            if fe._has_own_copper(pcb_data, pf) or fe._has_own_copper(pcb_data, pb):
                continue
            used.update((id(pf), id(pb)))
            out.append((d, pf, pb, x))
    out.sort(key=lambda t: (t[0], t[1].component_ref, str(t[1].pad_number),
                            t[2].component_ref, str(t[2].pad_number)))
    return out


def _paths(p, v):
    """Pad centre to via: straight then 45 degrees, 45 degrees then straight,
    then the direct line."""
    dx, dy = v[0] - p[0], v[1] - p[1]
    ax, ay = abs(dx), abs(dy)
    if ax < 1e-6 or ay < 1e-6 or abs(ax - ay) < 1e-6:
        yield [p, v]
        return
    sx, sy = math.copysign(1, dx), math.copysign(1, dy)
    m = min(ax, ay)
    if ax > ay:
        yield [p, (p[0] + sx * (ax - m), p[1]), v]
    else:
        yield [p, (p[0], p[1] + sy * (ay - m)), v]
    yield [p, (p[0] + sx * m, p[1] + sy * m), v]
    yield [p, v]


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _stub(board, nid, pad, v, w, layer, clr, limit, gate=None):
    for pts in _paths((pad.global_x, pad.global_y), v):
        if _length(pts) > limit + 1e-9:
            continue
        if gate and any(gate.segment_refused(*a, *b, w) for a, b in zip(pts, pts[1:])):
            continue
        if all(board.stub_ok(nid, a, b, w, layer, clr, pad) for a, b in zip(pts, pts[1:])):
            return pts
    return None


def _sites(pf, pb, vr, g, limit):
    """Run-grid points around the pair outside both pads, shortest total
    distance to the two pad centres first."""
    hf, hb = fe._half_extents(pf), fe._half_extents(pb)
    m = max(hf + hb) + vr + 3 * g
    x0 = min(pf.global_x, pb.global_x) - m
    x1 = max(pf.global_x, pb.global_x) + m
    y0 = min(pf.global_y, pb.global_y) - m
    y1 = max(pf.global_y, pb.global_y) + m
    out = []
    for i in range(int(math.ceil(x0 / g - 1e-9)), int(math.floor(x1 / g + 1e-9)) + 1):
        for j in range(int(math.ceil(y0 / g - 1e-9)), int(math.floor(y1 / g + 1e-9)) + 1):
            x, y = round(i * g, 6), round(j * g, 6)
            df = math.hypot(x - pf.global_x, y - pf.global_y)
            db = math.hypot(x - pb.global_x, y - pb.global_y)
            if df > limit or db > limit:
                continue
            if er._pad_dist_pt(pf, x, y) < vr - 1e-9 or er._pad_dist_pt(pb, x, y) < vr - 1e-9:
                continue
            out.append((round(df + db, 6), round(abs(df - db), 6), x, y))
    out.sort()
    return [(x, y) for _, _, x, y in out]


def plan(pcb_data, config, net_ids, by_fp=None):
    """Returns (vias, segs, stats): vias as (x, y, size, drill, net_id), segs
    as (a, b, width, layer, net_id)."""
    import env_knobs
    by_fp = by_fp if by_fp is not None else fe._footprints(pcb_data)
    stats = dict.fromkeys(_COUNT, 0)
    stats['reach'] = (0.0, 0.0)
    vias, segs = [], []
    pairs = find_pad_pairs(pcb_data, config, net_ids, by_fp)
    stats['pairs'] = len(pairs)
    if not pairs:
        return vias, segs, stats
    stats['reach'] = (min(t[3] for t in pairs), max(t[3] for t in pairs))
    front, back, _ = _layers(config)
    board = er._Board(pcb_data, config)
    # The real outline (arcs, notches, cut-outs) at the board's own edge rule.
    from check_drc import BoardEdgeGate, laid_copper_edge_clearance
    gate = BoardEdgeGate(pcb_data, max(board.edge, laid_copper_edge_clearance(
        pcb_data, config.clearance)))
    g = config.grid_step
    sizes = [(config.via_size, config.via_drill)]
    if env_knobs.RELAX_VIA:
        import relax_via
        small = relax_via.board_min_via(config, pcb_data)
        if small:
            sizes.append(small)
    nets = set()
    for d, pf, pb, x in pairs:
        nid = pf.net_id
        clr = config.get_net_clearance(nid)
        wf = config.get_net_track_width(nid, front)
        wb = config.get_net_track_width(nid, back)
        hit = None
        for size in sizes:
            for vx, vy in _sites(pf, pb, size[0] / 2, g, x):
                if not board.via_ok(nid, vx, vy, clr, size=size):
                    continue
                if gate and gate.via_refused(vx, vy, size[0]):
                    continue
                sf = _stub(board, nid, pf, (vx, vy), wf, front, clr, x, gate)
                if sf is None:
                    continue
                sb = _stub(board, nid, pb, (vx, vy), wb, back, clr, x, gate)
                if sb is None:
                    continue
                hit = (vx, vy, size, sf, sb)
                break
            if hit:
                break
        if hit is None:
            stats['no_site'] += 1
            if DEBUG:
                print('  no site', pf.component_ref, pf.pad_number, pb.component_ref,
                      pb.pad_number, pf.net_name)
            continue
        vx, vy, size, sf, sb = hit
        board.planned.append(('via', vx, vy, size[0], size[1], nid))
        vias.append((vx, vy, size[0], size[1], nid))
        for pts, w, layer in ((sf, wf, front), (sb, wb, back)):
            for a, b in zip(pts, pts[1:]):
                board.planned.append(('seg', a, b, w, layer, nid))
                segs.append((a, b, w, layer, nid))
        stats['vias'] += 1
        stats['stubs'] += 2
        nets.add(nid)
    stats['nets'] = len(nets)
    return vias, segs, stats


def mirror_pads_prepass(pcb_data, config, net_ids, all_vias=None, all_segments=None,
                        verbose=False):
    """Plan the shared vias and lay them as copper of their nets, before the
    obstacle maps are built. Returns the stats."""
    from kicad_parser import Segment, Via
    import env_knobs
    if env_knobs.MIRROR_PADS == 'signal':
        # Rails are left to the main route: a net on more than RAIL_PADS pads.
        net_ids = [n for n in net_ids if len(pcb_data.pads_by_net.get(n, [])) <= RAIL_PADS]
    vias, segs, stats = plan(pcb_data, config, net_ids)
    front, back, _ = _layers(config)
    for x, y, size, drill, nid in vias:
        v = Via(x=x, y=y, size=size, drill=drill, layers=[front, back], net_id=nid)
        pcb_data.vias.append(v)
        if all_vias is not None:
            all_vias.append(v)
    for a, b, w, layer, nid in segs:
        s = Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                    width=w, layer=layer, net_id=nid)
        pcb_data.segments.append(s)
        if all_segments is not None:
            all_segments.append(s)
    if vias or segs:
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb_data)
    for k in _COUNT:
        _COUNT[k] += stats[k]
    lo, hi = stats['reach']
    span = f"{lo:.2f}" if abs(hi - lo) < 5e-3 else f"{lo:.2f} to {hi:.2f}"
    print(f"Mirror pads: {stats['pairs']} front/back pad pair(s) within reach"
          f"{' (' + span + ' mm)' if stats['pairs'] else ''}, {stats['vias']} shared via(s), "
          f"{stats['stubs']} stub(s) on {stats['nets']} net(s); without a legal site: "
          f"{stats['no_site']} pair(s)")
    return stats
