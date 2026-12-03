"""KICAD_MIRROR_BUS: one shared via per bus net under a mirrored part pair.

Two parts with two pad columns each, one on the front and one on the back at
the same place, share a bus: every bus net has a pin on the front part and
one on the back part. Mirroring swaps the columns, so the two pins of a net
sit on the same row in opposite columns. Routed net by net, each pin gets
its own dog-bone and the rows fill up.

The template serves both pins with one via:

  * the bus nets of a pair take one slot each along the package centre line,
    in row order, alternating between two staggered via columns. The slot
    pitch lets one track at the widest bus width pass between two vias of a
    column;
  * every pin escapes inward on its own layer (pad, straight, one 45 degree
    run, straight into the via). Row order equals slot order on every layer
    and side, so no two stubs cross;
  * pairs lined up along the cross axis share the slot list, so a net's vias
    sit at the same height in every pair. One straight track per net on the
    first inner routing layer joins them (the trunk).

Every via, stub and trunk span is tested against the board's own rules
(escape_reserve._Board) and dropped when it does not hold; what is dropped
and every other pin of the net is left to the router, which sees the
template as the net's existing copper.

A bus net is a net of the run with a pin on both parts of a pair at
different places, or with pins in two pairs or more. A net whose two pins
face each other at the same place (a data net) is not part of the template.

`KICAD_MIRROR_BUS=plan` lays the template and routes nothing.
"""
import math

import fine_escape as fe
import escape_reserve as er

MIN_PADS = 8
DEBUG = False
_COUNT = {'pairs': 0, 'vias': 0, 'stubs': 0, 'trunks': 0, 'no_via': 0,
          'no_stub': 0, 'no_trunk': 0, 'nets': 0, 'jogged': 0}


def _key(x, y):
    return (round(x, 2), round(y, 2))


def _columns(pads):
    """(axis, [column coordinate low, high]) of a two-column part, or None.
    axis 0: the columns are apart in x and the rows run along y."""
    for axis in (0, 1):
        cs = sorted({round(p.global_x if axis == 0 else p.global_y, 2) for p in pads})
        if len(cs) == 2:
            other = {round(p.global_y if axis == 0 else p.global_x, 2) for p in pads}
            if len(other) * 2 >= len(pads):
                return axis, cs
    return None


def _layers(config):
    """(front, back, trunk layer or None). The run's layer list is not in
    stack order: a plane layer may follow the back layer."""
    names = list(config.layers)
    front = 'F.Cu' if 'F.Cu' in names else names[0]
    back = 'B.Cu' if 'B.Cu' in names else names[-1]
    inner = [l for l in names if l not in (front, back)]
    return front, back, (inner[0] if inner else None)


def find_pairs(pcb_data, config, by_fp=None):
    """[(front ref, back ref, axis, (c_low, c_high))]: two-column parts on
    the two outer layers whose pads sit at the same places."""
    by_fp = by_fp if by_fp is not None else fe._footprints(pcb_data)
    front, back, _ = _layers(config)
    sides = {front: {}, back: {}}
    for ref, pads in by_fp.items():
        if len(pads) < MIN_PADS:
            continue
        layers = {l for p in pads for l in p.layers}
        if any(getattr(p, 'drill', 0) for p in pads):
            continue
        for side in (front, back):
            if side in layers and not ({front, back} - {side}) & layers:
                sides[side][frozenset(_key(p.global_x, p.global_y) for p in pads)] = ref
    out = []
    for sig, fref in sides[front].items():
        bref = sides[back].get(sig)
        if bref is None:
            continue
        cols = _columns(by_fp[fref])
        if cols:
            out.append((fref, bref, cols[0], tuple(cols[1])))
    return sorted(out)


def _uv(p, axis):
    return (p.global_x, p.global_y) if axis == 0 else (p.global_y, p.global_x)


def _xy(u, v, axis):
    return (u, v) if axis == 0 else (v, u)


def _snap_up(v, g):
    return math.ceil(v / g - 1e-6) * g


def _groups(pairs, by_fp):
    """Pairs lined up along the cross axis: same axis, same row extent."""
    groups = {}
    for fref, bref, axis, cols in pairs:
        vs = [_uv(p, axis)[1] for p in by_fp[fref]]
        groups.setdefault((axis, round(min(vs), 2), round(max(vs), 2)), []).append(
            (fref, bref, axis, cols))
    return [sorted(g, key=lambda t: t[3][0]) for _, g in sorted(groups.items())]


def _bus_nets(group, by_fp, net_ids, zones):
    """{net_id: [(pair index, pad, is_front)]} for the bus nets of a group."""
    wanted = set(net_ids) - set(zones)
    seen = {}
    for i, (fref, bref, axis, _cols) in enumerate(group):
        for ref, is_front in ((fref, True), (bref, False)):
            for p in by_fp[ref]:
                if p.net_id in wanted and p.net_id:
                    seen.setdefault(p.net_id, []).append((i, p, is_front))
    bus = {}
    for nid, hits in seen.items():
        per_part = {}
        for i, _p, f in hits:
            per_part[(i, f)] = per_part.get((i, f), 0) + 1
        if max(per_part.values()) > 1:
            continue                      # several pins on one part: a supply
        if len({i for i, _, _ in hits}) >= 2:
            bus[nid] = hits
            continue
        fronts = {_key(p.global_x, p.global_y) for _, p, f in hits if f}
        backs = {_key(p.global_x, p.global_y) for _, p, f in hits if not f}
        if fronts and backs and not fronts & backs:
            bus[nid] = hits
    return bus


def _slots(group, bus):
    """Bus nets in slot order: by row, then by the column of the front pin
    (a back pin counts as the column it mirrors to), then by name."""
    axis = group[0][2]
    keys = {}
    for nid, hits in bus.items():
        best = None
        for i, p, is_front in hits:
            u, v = _uv(p, axis)
            cols = group[i][3]
            low = abs(u - cols[0]) < abs(u - cols[1])
            side = 0 if low == is_front else 1
            k = (round(v, 2), side, p.net_name or '')
            if best is None or k < best:
                best = k
        keys[nid] = best
    return sorted(bus, key=lambda n: keys[n])


def _stub_points(pu, pv, hu, cu, vv, g, lead):
    """Pad centre, straight inward, one 45 degree run, straight into the via."""
    s = 1.0 if cu > pu else -1.0
    bu = pu + s * (hu + lead)
    bu = (math.ceil(bu / g - 1e-6) if s > 0 else math.floor(bu / g + 1e-6)) * g
    dv = vv - pv
    eu = bu + s * abs(dv)
    if (cu - eu) * s < -1e-9:
        return None                       # no room for the 45 degree run
    pts = [(pu, pv), (bu, pv)]
    if abs(dv) > 1e-6:
        pts.append((eu, vv))
    if abs(cu - eu) > 1e-6:
        pts.append((cu, vv))
    return pts


def plan(pcb_data, config, net_ids, by_fp=None):
    """Plan the template. Returns (vias, segs, stats): vias as
    (x, y, size, drill, net_id), segs as (a, b, width, layer, net_id)."""
    import env_knobs
    by_fp = by_fp if by_fp is not None else fe._footprints(pcb_data)
    stats = dict.fromkeys(_COUNT, 0)
    pairs = find_pairs(pcb_data, config, by_fp)
    vias, segs = [], []
    front, back, trunk_layer = _layers(config)
    if not pairs or trunk_layer is None:
        return vias, segs, stats
    board = er._Board(pcb_data, config)
    zones = er._zone_nets(pcb_data)
    g = config.grid_step
    size = (config.via_size, config.via_drill)
    small = None
    if env_knobs.RELAX_VIA:
        import relax_via
        small = relax_via.board_min_via(config, pcb_data)
    nets_done = set()
    for group in _groups(pairs, by_fp):
        bus = _bus_nets(group, by_fp, net_ids, zones)
        if not bus:
            continue
        axis = group[0][2]
        order = _slots(group, bus)
        clr = max(config.get_net_clearance(n) for n in order)
        wmax = max(config.get_net_track_width(n, l) for n in order
                   for l in (front, back, trunk_layer))
        # One track passes between two vias of a column: ring at clearance
        # or drill at the hole floor, whichever is more, plus half a track.
        pitch = _snap_up(max(size[0] / 2 + clr, size[1] / 2 + board.hole) + wmax / 2, g)
        # The next slot is in the other column: ring to ring and hole to hole.
        need = max(size[0] + clr, size[1] + config.hole_to_hole_clearance,
                   size[0] / 2 + size[1] / 2 + board.hole)
        du = _snap_up(math.sqrt(max(need * need - pitch * pitch, 0.0)), g) if need > pitch else 0.0
        du = max(du, g)
        rows = [_uv(p, axis)[1] for hits in bus.values() for _, p, _ in hits]
        allv = [_uv(p, axis)[1] for p in by_fp[group[0][0]]]
        span = (len(order) - 1) * pitch
        v0 = (min(rows) + max(rows)) / 2 - span / 2
        v0 = min(max(v0, min(allv)), max(max(allv) - span, min(allv)))
        v0 = _snap_up(v0, g)
        slot_v = {n: v0 + k * pitch for k, n in enumerate(order)}
        slot_c = {n: k % 2 for k, n in enumerate(order)}
        placed = {}                               # (pair index, net) -> (x, y)
        todo = []
        for i, (fref, bref, _axis, cols) in enumerate(group):
            c0 = round(((cols[0] + cols[1]) / 2 - du / 2) / g) * g
            fired = False
            for nid in order:
                hits = [(p, f) for j, p, f in bus[nid] if j == i]
                if not hits:
                    continue
                cu, vv = c0 + slot_c[nid] * du, slot_v[nid]
                x, y = _xy(cu, vv, axis)
                free = [(p, f) for p, f in hits if not fe._has_own_copper(pcb_data, p)]
                held = [v for v in pcb_data.vias if v.net_id == nid
                        and abs(v.x - x) < 1e-3 and abs(v.y - y) < 1e-3]
                if held:
                    placed[(i, nid)] = (x, y)
                elif free:
                    nclr = config.get_net_clearance(nid)
                    use = next((s for s in (size, small)
                                if s and board.via_ok(nid, x, y, nclr, size=s)), None)
                    if use is None:
                        stats['no_via'] += 1
                        stats['no_stub'] += len(free)
                        continue
                    board.planned.append(('via', x, y, use[0], use[1], nid))
                    vias.append((x, y, use[0], use[1], nid))
                    placed[(i, nid)] = (x, y)
                    stats['vias'] += 1
                    fired = True
                else:
                    continue
                todo.extend((i, nid, p, f, cu, vv) for p, f in free)
            stats['pairs'] += bool(fired)
        # Stubs after every via of the group is known.
        for i, nid, p, is_front, cu, vv in todo:
            layer = front if is_front else back
            w = config.get_net_track_width(nid, layer)
            nclr = config.get_net_clearance(nid)
            pu, pv = _uv(p, axis)
            hx, hy = fe._half_extents(p)
            pts = _stub_points(pu, pv, hx if axis == 0 else hy, cu, vv, g, nclr + w)
            pts = pts and [_xy(u, v, axis) for u, v in pts]
            if not pts or not all(board.stub_ok(nid, a, b, w, layer, nclr, p)
                                  for a, b in zip(pts, pts[1:])):
                stats['no_stub'] += 1
                if DEBUG:
                    print('  no stub', p.component_ref, p.pad_number, p.net_name,
                          'no room' if not pts else
                          [k for k, (a, b) in enumerate(zip(pts, pts[1:]))
                           if not board.stub_ok(nid, a, b, w, layer, nclr, p)], pts)
                continue
            for a, b in zip(pts, pts[1:]):
                board.planned.append(('seg', a, b, w, layer, nid))
                segs.append((a, b, w, layer, nid))
            stats['stubs'] += 1
            nets_done.add(nid)
        # Trunks: one straight inner track per net between consecutive pairs.
        for nid in order:
            at = [placed[(i, nid)] for i in range(len(group)) if (i, nid) in placed]
            w = config.get_net_track_width(nid, trunk_layer)
            nclr = config.get_net_clearance(nid)
            for a, b in zip(at, at[1:]):
                if _joined(pcb_data, nid, a, b, trunk_layer):
                    continue
                path = None
                for pts in _trunk_paths(a, b, axis, du + pitch, pitch, g):
                    if all(board.stub_ok(nid, c, d, w, trunk_layer, nclr, None)
                           for c, d in zip(pts, pts[1:])):
                        path = pts
                        break
                if path is None:
                    stats['no_trunk'] += 1
                    if DEBUG:
                        print('  no trunk', nid, a, b)
                    continue
                for c, d in zip(path, path[1:]):
                    board.planned.append(('seg', c, d, w, trunk_layer, nid))
                    segs.append((c, d, w, trunk_layer, nid))
                stats['trunks'] += 1
                stats['jogged'] += len(path) > 2
                nets_done.add(nid)
    stats['nets'] = len(nets_done)
    return vias, segs, stats


def _trunk_paths(a, b, axis, lead, pitch, g):
    """The straight span first, then the span moved sideways by up to one
    grid step short of the slot pitch, with a 45 degree run at each end
    past the via columns."""
    yield [a, b]
    (au, av), (bu, bv) = _xy(*a, axis), _xy(*b, axis)
    if abs(av - bv) > 1e-6:
        return
    s = 1.0 if bu > au else -1.0
    k = 1
    while k * g < pitch - 1e-9:
        for off in (k * g, -k * g):
            u1, u2 = au + s * lead, bu - s * lead
            if (u2 - u1) * s <= 2 * abs(off):
                continue
            yield [_xy(u, v, axis) for u, v in (
                (au, av), (u1, av), (u1 + s * abs(off), av + off),
                (u2 - s * abs(off), av + off), (u2, av), (bu, bv))]
        k += 1


def _joined(pcb_data, nid, a, b, layer):
    for s in pcb_data.segments:
        if s.net_id != nid or s.layer != layer:
            continue
        e = ((s.start_x, s.start_y), (s.end_x, s.end_y))
        if all(min(math.hypot(q[0] - x, q[1] - y) for x, y in e) < 1e-3 for q in (a, b)):
            return True
    return False


def mirror_bus_prepass(pcb_data, config, net_ids, all_vias=None, all_segments=None,
                       verbose=False):
    """Plan the template and lay it as copper of its nets, before the
    obstacle maps are built. `all_vias` / `all_segments` are the run's lists
    of copper to write out. Returns the stats."""
    from kicad_parser import Segment, Via
    vias, segs, stats = plan(pcb_data, config, net_ids)
    for x, y, size, drill, nid in vias:
        v = Via(x=x, y=y, size=size, drill=drill,
                layers=list(_layers(config)[:2]), net_id=nid)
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
    trunk = _layers(config)[2] or '-'
    print(f"Mirror bus: {stats['pairs']} mirrored pair(s), {stats['vias']} shared via(s), "
          f"{stats['stubs']} inward stub(s), {stats['trunks']} trunk span(s) on {trunk} ({stats['jogged']} moved sideways) "
          f"on {stats['nets']} net(s); without a legal site: {stats['no_via']} via(s), "
          f"{stats['no_stub']} stub(s), {stats['no_trunk']} trunk span(s)")
    return stats
