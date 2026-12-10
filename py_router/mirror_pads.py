"""KICAD_MIRROR_PADS: one shared via for a front pad and a back pad of a net.

A pad on the front and a pad on the back that carry the same net and sit
close to each other are a mirrored pad pair, whatever their parts are: two
mirrored chips, a capacitor or resistor under a chip pin, a connector with
pins on both sides. Routed pin by pin, each pad takes its own via and the
two vias compete for the same room.

The rescue (`mirror_rescue`) runs after the whole route, the requeue and
the terminal rescue included, and only when a net is still open. The open
nets are ripped, every pair of theirs gets one through via and a stub from
each pad to it on the pad's own layer, and the open nets are routed again;
the router sees each pair as one joined piece of its net. The round is kept
only when fewer nets are open after it; otherwise the board and the routing
state go back exactly. A run with no open net is not touched. Two plans,
one set of rules:

  1. Groups. Two two-column parts at the same place, one per side, are a
     whole group of pairs (mirroring swaps the columns, so the two pins of a
     net sit on one row in opposite columns). Their bus nets take one slot
     each along the package centre line, in row order, alternating between
     two staggered via columns; the slot pitch lets one track pass between
     two vias of a column. Every pin escapes inward (pad, straight, one 45
     degree run, straight into the via), so row order equals slot order and
     no two stubs cross. Groups lined up along the cross axis share the slot
     list, and one straight track per net on the first inner layer joins
     their vias (the trunk).
  2. Pairs. Every other front pad and back pad of a net within reach X of
     each other, part by part in row order. The via is the legal site on the
     run grid around the pair that is inward of both pads' rows where there
     is one, then the one with the shortest stubs, outside both pads (a
     dog-bone, no via in a pad).

Reach X (centre to centre): 2 * (via size + clearance) + the pads' pitch,
per pair. Each pad's own dog-bone via lands within about one via size plus
clearance of its pad, so the vias of two pads up to that far apart want the
same site; one pad pitch more covers a pair offset by one pin.
`KICAD_MIRROR_PADS_REACH=<mm>` sets X for every pair instead.

Every via, stub and trunk span is tested against the board's own rules,
the board edge included, and dropped when it does not hold; what is dropped
is left to the router. A pad that already has copper of its net is not
paired.
"""
import math


# ---- geometry -------------------------------------------------------------

def _half_extents(pad):
    hx, hy = pad.size_x / 2, pad.size_y / 2
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rr:
        r = math.radians(rr)
        c, s = abs(math.cos(r)), abs(math.sin(r))
        hx, hy = hx * c + hy * s, hx * s + hy * c
    return hx, hy


def _on_layer(q, layer):
    return layer in q.layers or '*.Cu' in q.layers


def _all_pads(pcb_data):
    return [p for plist in pcb_data.pads_by_net.values() for p in plist]


def _footprints(pcb_data):
    by_fp = {}
    for p in _all_pads(pcb_data):
        by_fp.setdefault(p.component_ref, []).append(p)
    return by_fp


def _has_own_copper(pcb_data, pad):
    hx, hy = _half_extents(pad)
    for s in pcb_data.segments:
        if s.net_id != pad.net_id:
            continue
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            if abs(x - pad.global_x) <= hx + 1e-6 and abs(y - pad.global_y) <= hy + 1e-6:
                return True
    return False


def _pt_box(px, py, cx, cy, hx, hy):
    dx = max(abs(px - cx) - hx, 0.0)
    dy = max(abs(py - cy) - hy, 0.0)
    return math.hypot(dx, dy)


def _pt_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segs_cross(a, b, c, d):
    d1, d2 = _cross(c, d, a), _cross(c, d, b)
    d3, d4 = _cross(a, b, c), _cross(a, b, d)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def _seg_seg(a, b, c, d):
    if _segs_cross(a, b, c, d):
        return 0.0
    return min(_pt_seg(*a, *c, *d), _pt_seg(*b, *c, *d),
               _pt_seg(*c, *a, *b), _pt_seg(*d, *a, *b))


def _seg_box(a, b, cx, cy, hx, hy):
    if _pt_box(*a, cx, cy, hx, hy) == 0.0 or _pt_box(*b, cx, cy, hx, hy) == 0.0:
        return 0.0
    cs = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    return min(_seg_seg(a, b, cs[i], cs[(i + 1) % 4]) for i in range(4))


def _pad_geom(q):
    """(cx, cy, hx, hy, r): a box (r = 0) or a circle (hx = hy = r)."""
    hx, hy = _half_extents(q)
    if q.shape == 'circle':
        r = min(hx, hy)
        return q.global_x, q.global_y, 0.0, 0.0, r
    return q.global_x, q.global_y, hx, hy, 0.0


def _pad_dist_pt(q, x, y):
    cx, cy, hx, hy, r = _pad_geom(q)
    return max(_pt_box(x, y, cx, cy, hx, hy) - r, 0.0)


def _pad_dist_seg(q, a, b):
    cx, cy, hx, hy, r = _pad_geom(q)
    return max(_seg_box(a, b, cx, cy, hx, hy) - r, 0.0)


def _zone_nets(pcb_data):
    from kicad_parser import pour_zones
    return {z.net_id for z in pour_zones(getattr(pcb_data, 'zones', []) or [])}


# ---- obstacles ------------------------------------------------------------

class _Board:
    """The copper a candidate must clear, gathered once per plan."""

    def __init__(self, pcb_data, config):
        self.pcb = pcb_data
        self.cfg = config
        self.pads = _all_pads(pcb_data)
        self.vias = list(pcb_data.vias)        # (other nets filtered per test)
        self.segs = list(pcb_data.segments)
        self.planned = []                       # copper planned in this run
        self.behind = 0
        bb = pcb_data.board_info.board_bounds if pcb_data.board_info else None
        self.bounds = bb
        self.edge = config.board_edge_clearance or config.clearance
        # The board's copper-to-HOLE floor (min_hole_clearance): a new via's
        # drill is held that far off every other net's copper, which binds
        # over ring + clearance when the drill is large against the ring.
        try:
            from obstacle_map import resolve_hole_clearance
            self.hole = float(resolve_hole_clearance(pcb_data, config) or 0.0)
        except Exception:
            self.hole = float(getattr(config, 'hole_clearance', 0.0) or 0.0)
        # The board's copper-web floor (#406/#1187): a via that touches a
        # same-net pad overlaps it by at least this much or stays off it,
        # never a sliver between. The floor the board is GRADED at: the
        # declared min_connection / min_track_width, which the writeback
        # lowers to the run's track width and thinnest track (shipped=True).
        # A board that declares neither still gets the writeback's floor, so
        # a ring that only touches the pad (overlap 0) is refused there too.
        try:
            from fix_kicad_drc_settings import connection_width_floor
            self.web = float(connection_width_floor(
                pcb_data, getattr(config, 'track_width', None), shipped=True) or 0.0)
        except Exception:
            self.web = 0.0

    def _hole_need(self, ring_need, extra=0.0, drill=None):
        """Centre distance a new via keeps from other-net copper: the ring
        at `ring_need`, or the drill at the hole floor, whichever is more."""
        dr = (drill or self.cfg.via_drill) / 2
        return max(ring_need + extra, dr + self.hole)

    def _near(self, items, x, y, span, key):
        return [o for o in items if abs(key(o)[0] - x) <= span and abs(key(o)[1] - y) <= span]

    def via_ok(self, net_id, x, y, clr, size=None):
        """`size` (diameter, drill) tests a via other than the run's."""
        cfg = self.cfg
        vr, dr = cfg.via_size / 2, cfg.via_drill / 2
        if size:
            vr, dr = size[0] / 2, size[1] / 2
        if self.bounds:
            x0, y0, x1, y1 = self.bounds
            m = vr + self.edge
            if x < x0 + m or x > x1 - m or y < y0 + m or y > y1 - m:
                return False
        span = 3.0
        h2h = cfg.hole_to_hole_clearance
        for q in self.pads:
            hx, hy = _half_extents(q)
            if abs(q.global_x - x) > span + hx or abs(q.global_y - y) > span + hy:
                continue
            qd = getattr(q, 'drill', 0) or 0
            if qd > 0 and math.hypot(q.global_x - x, q.global_y - y) < dr + qd / 2 + h2h - 1e-9:
                return False
            if q.net_id == net_id:
                # Same net: no clearance, but a ring that only grazes the pad
                # joins it through a web narrower than the board's floor.
                if any(l in cfg.layers or l == '*.Cu' for l in q.layers):
                    d = _pad_dist_pt(q, x, y)
                    if vr - self.web + 1e-9 < d < vr + WEB_GAP:
                        return False
                continue
            if not any(l in cfg.layers or l == '*.Cu' for l in q.layers):
                continue
            need = self._hole_need(vr + clr, self.cfg.via_hole_extra(clr, pad=q), 2 * dr)
            if _pad_dist_pt(q, x, y) < need - 1e-9:
                return False
        for v in self.vias + [o for o in self.planned if o[0] == 'via']:
            vx, vy, vsize, vdrill, vnet = (v.x, v.y, v.size, v.drill, v.net_id) \
                if not isinstance(v, tuple) else v[1:]
            if abs(vx - x) > span or abs(vy - y) > span:
                continue
            d = math.hypot(vx - x, vy - y)
            if d < dr + vdrill / 2 + h2h - 1e-9:
                return False
            # Another net's via: ring to ring at clearance, and each drill
            # off the other's ring at the hole floor.
            if vnet != net_id and d < max(vr + vsize / 2 + clr,
                                          dr + vsize / 2 + self.hole,
                                          vr + vdrill / 2 + self.hole) - 1e-9:
                return False
        for s in self.segs + [o for o in self.planned if o[0] == 'seg']:
            if isinstance(s, tuple):
                _, a, b, w, layer, snet = s
            else:
                a, b, w, layer, snet = ((s.start_x, s.start_y), (s.end_x, s.end_y),
                                        s.width, s.layer, s.net_id)
            if snet == net_id or layer not in cfg.layers:
                continue
            if (min(a[0], b[0]) > x + span or max(a[0], b[0]) < x - span
                    or min(a[1], b[1]) > y + span or max(a[1], b[1]) < y - span):
                continue
            need = self._hole_need(vr + clr, self.cfg.via_hole_extra(clr), 2 * dr)
            if _pt_seg(x, y, *a, *b) < need + w / 2 - 1e-9:
                return False
        return True

    def stub_ok(self, net_id, a, b, w, layer, clr, own_pad):
        hw = w / 2
        span = 3.0 + math.hypot(b[0] - a[0], b[1] - a[1])
        for q in self.pads:
            if q is own_pad or q.net_id == net_id or not _on_layer(q, layer):
                continue
            hx, hy = _half_extents(q)
            if abs(q.global_x - a[0]) > span + hx or abs(q.global_y - a[1]) > span + hy:
                continue
            if _pad_dist_seg(q, a, b) < hw + clr - 1e-9:
                return False
        for v in self.vias + [o for o in self.planned if o[0] == 'via']:
            vx, vy, vsize, vdrill, vnet = (v.x, v.y, v.size, v.drill, v.net_id) \
                if not isinstance(v, tuple) else v[1:]
            if vnet == net_id or abs(vx - a[0]) > span or abs(vy - a[1]) > span:
                continue
            # Ring at clearance, and the drill at the board's hole floor.
            if _pt_seg(vx, vy, *a, *b) < max(vsize / 2 + clr, vdrill / 2 + self.hole) + hw - 1e-9:
                return False
        for s in self.segs + [o for o in self.planned if o[0] == 'seg']:
            if isinstance(s, tuple):
                _, c, d, sw, sl, snet = s
            else:
                c, d, sw, sl, snet = ((s.start_x, s.start_y), (s.end_x, s.end_y),
                                      s.width, s.layer, s.net_id)
            if snet == net_id or sl != layer:
                continue
            if (min(c[0], d[0]) > a[0] + span or max(c[0], d[0]) < a[0] - span
                    or min(c[1], d[1]) > a[1] + span or max(c[1], d[1]) < a[1] - span):
                continue
            if _seg_seg(a, b, c, d) < hw + sw / 2 + clr - 1e-9:
                return False
        return True


WEB_GAP = 0.005       # mm of air that keeps a via ring off a same-net pad (no contact, no web)
MIN_PADS = 8          # pads of a part that can be half of a group
DEBUG = False
_STATE = '_mirror_pads'
_COUNT = {'groups': 0, 'pairs': 0, 'vias': 0, 'stubs': 0, 'trunks': 0,
          'no_site': 0, 'nets': 0, 'in_pad': 0, 'in_pad_fit': 0}


# ---------------------------------------------------------------- geometry

def _key(x, y):
    return (round(x, 2), round(y, 2))


def _layers(config):
    """(front, back, trunk layer or None). The run's layer list is not in
    stack order: a plane layer may follow the back layer."""
    names = list(config.layers)
    front = 'F.Cu' if 'F.Cu' in names else names[0]
    back = 'B.Cu' if 'B.Cu' in names else names[-1]
    inner = [l for l in names if l not in (front, back)]
    return front, back, (inner[0] if inner else None)


def _uv(p, axis):
    return (p.global_x, p.global_y) if axis == 0 else (p.global_y, p.global_x)


def _xy(u, v, axis):
    return (u, v) if axis == 0 else (v, u)


def _snap_up(v, g):
    return math.ceil(v / g - 1e-6) * g


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class _Plan:
    """The rules, the edge and what is laid so far, for all three steps."""

    def __init__(self, pcb_data, config):
        from check_drc import BoardEdgeGate, laid_copper_edge_clearance
        self.board = _Board(pcb_data, config)
        # The real outline (arcs, notches, cut-outs) at the board's own rule.
        self.gate = BoardEdgeGate(pcb_data, max(self.board.edge, laid_copper_edge_clearance(
            pcb_data, config.clearance)))
        self.bones = []
        self.taken = set()                # id(pad) with a stub
        self.stats = dict.fromkeys(_COUNT, 0)
        self.stats['reach'] = (0.0, 0.0)

    def via_ok(self, nid, x, y, clr, size):
        return (self.board.via_ok(nid, x, y, clr, size=size)
                and not self.gate.via_refused(x, y, size[0]))

    def path_ok(self, nid, pts, w, layer, clr, pad):
        return all(not self.gate.segment_refused(*a, *b, w)
                   and self.board.stub_ok(nid, a, b, w, layer, clr, pad)
                   for a, b in zip(pts, pts[1:]))

    def bone(self, nid, kind):
        b = {'net': nid, 'kind': kind, 'via': None, 'segs': [], 'pads': []}
        self.bones.append(b)
        return b

    def lay_via(self, bone, x, y, size):
        self.board.planned.append(('via', x, y, size[0], size[1], bone['net']))
        bone['via'] = (x, y, size[0], size[1])

    def lay_path(self, bone, pts, w, layer, pad=None):
        for a, b in zip(pts, pts[1:]):
            self.board.planned.append(('seg', a, b, w, layer, bone['net']))
            bone['segs'].append((a, b, w, layer))
        if pad is not None:
            bone['pads'].append(pad)
            self.taken.add(id(pad))

    def drop(self, bone):
        """A via nothing came to use."""
        x, y, s, d = bone['via']
        self.board.planned.remove(('via', x, y, s, d, bone['net']))
        self.bones.remove(bone)


def _via_sizes(config, pcb_data):
    return [(config.via_size, config.via_drill)]




# ------------------------------------------------------------------ groups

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


def find_groups(pcb_data, config, by_fp=None):
    """[(front ref, back ref, axis, (c_low, c_high))]: two-column parts on
    the two outer layers whose pads sit at the same places."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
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


def _lined_up(groups, by_fp):
    """Groups lined up along the cross axis: same axis, same row extent."""
    out = {}
    for fref, bref, axis, cols in groups:
        vs = [_uv(p, axis)[1] for p in by_fp[fref]]
        out.setdefault((axis, round(min(vs), 2), round(max(vs), 2)), []).append(
            (fref, bref, axis, cols))
    return [sorted(g, key=lambda t: t[3][0]) for _, g in sorted(out.items())]


def _bus_nets(line, by_fp, net_ids, zones):
    """{net_id: [(group index, pad, is_front)]}: nets with one pin per part,
    on both parts of a group at different places or in two groups or more.
    A net whose two pins face each other at the same place is a plain pair."""
    wanted = set(net_ids) - set(zones)
    seen = {}
    for i, (fref, bref, _axis, _cols) in enumerate(line):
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


def _slots(line, bus):
    """Bus nets in slot order: by row, then by the column of the front pin
    (a back pin counts as the column it mirrors to), then by name."""
    axis = line[0][2]
    keys = {}
    for nid, hits in bus.items():
        best = None
        for i, p, is_front in hits:
            u, v = _uv(p, axis)
            cols = line[i][3]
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


def _plan_groups(pl, pcb_data, config, net_ids, by_fp):
    groups = find_groups(pcb_data, config, by_fp)
    front, back, trunk_layer = _layers(config)
    if not groups or trunk_layer is None:
        return
    board, stats = pl.board, pl.stats
    zones = _zone_nets(pcb_data)
    g = config.grid_step
    sizes = _via_sizes(config, pcb_data)
    size = sizes[0]
    for line in _lined_up(groups, by_fp):
        bus = _bus_nets(line, by_fp, net_ids, zones)
        if not bus:
            continue
        axis = line[0][2]
        order = _slots(line, bus)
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
        allv = [_uv(p, axis)[1] for p in by_fp[line[0][0]]]
        span = (len(order) - 1) * pitch
        v0 = (min(rows) + max(rows)) / 2 - span / 2
        v0 = min(max(v0, min(allv)), max(max(allv) - span, min(allv)))
        v0 = _snap_up(v0, g)
        slot_v = {n: v0 + k * pitch for k, n in enumerate(order)}
        slot_c = {n: k % 2 for k, n in enumerate(order)}
        placed = {}                               # (group index, net) -> (x, y)
        bone_at = {}
        todo = []
        for i, (_fref, _bref, _axis, cols) in enumerate(line):
            c0 = round(((cols[0] + cols[1]) / 2 - du / 2) / g) * g
            fired = False
            for nid in order:
                hits = [(p, f) for j, p, f in bus[nid] if j == i]
                if not hits:
                    continue
                cu, vv = c0 + slot_c[nid] * du, slot_v[nid]
                x, y = _xy(cu, vv, axis)
                free = [(p, f) for p, f in hits if not _has_own_copper(pcb_data, p)]
                held = [v for v in pcb_data.vias if v.net_id == nid
                        and abs(v.x - x) < 1e-3 and abs(v.y - y) < 1e-3]
                if held:
                    placed[(i, nid)] = (x, y)
                    bone_at[(i, nid)] = pl.bone(nid, 'group')
                elif free:
                    nclr = config.get_net_clearance(nid)
                    use = next((s for s in sizes if pl.via_ok(nid, x, y, nclr, s)), None)
                    if use is None:
                        stats['no_site'] += 1
                        continue
                    bone_at[(i, nid)] = pl.bone(nid, 'group')
                    pl.lay_via(bone_at[(i, nid)], x, y, use)
                    placed[(i, nid)] = (x, y)
                    fired = True
                else:
                    continue
                todo.extend((i, nid, p, f, cu, vv) for p, f in free)
            stats['groups'] += bool(fired)
        # Stubs after every via of the line is known.
        for i, nid, p, is_front, cu, vv in todo:
            layer = front if is_front else back
            w = config.get_net_track_width(nid, layer)
            nclr = config.get_net_clearance(nid)
            pu, pv = _uv(p, axis)
            hx, hy = _half_extents(p)
            pts = _stub_points(pu, pv, hx if axis == 0 else hy, cu, vv, g, nclr + w)
            pts = pts and [_xy(u, v, axis) for u, v in pts]
            if not pts or not pl.path_ok(nid, pts, w, layer, nclr, p):
                if DEBUG:
                    print('  no stub', p.component_ref, p.pad_number, p.net_name, pts)
                continue
            pl.lay_path(bone_at[(i, nid)], pts, w, layer, p)
            stats['stubs'] += 1
        # Trunks: one straight inner track per net between consecutive groups.
        trunked = set()
        for nid in order:
            at = [placed[(i, nid)] for i in range(len(line)) if (i, nid) in placed]
            w = config.get_net_track_width(nid, trunk_layer)
            nclr = config.get_net_clearance(nid)
            for a, b in zip(at, at[1:]):
                if _joined(pcb_data, nid, a, b, trunk_layer):
                    continue
                path = next((pts for pts in _trunk_paths(a, b, axis, du + pitch, pitch, g)
                             if pl.path_ok(nid, pts, w, trunk_layer, nclr, None)), None)
                if path is None:
                    if DEBUG:
                        print('  no trunk', nid, a, b)
                    continue
                t = pl.bone(nid, 'trunk')
                t['ends'] = (a, b)
                pl.lay_path(t, path, w, trunk_layer)
                trunked.update(((nid, _key(*a)), (nid, _key(*b))))
                stats['trunks'] += 1
        # A via without a stub or a trunk span serves nobody.
        for k, bone in bone_at.items():
            if bone['segs']:
                continue
            if bone['via'] is None:
                pl.bones.remove(bone)
            elif (bone['net'], _key(*placed[k])) not in trunked:
                pl.drop(bone)
        stats['vias'] += sum(1 for b in bone_at.values() if b in pl.bones and b['via'])


# ------------------------------------------------------------------- pairs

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
    """X for one pair: the room of two vias at clearance, 2 * (via size +
    clearance), plus the step the via takes to stand clear of the pads: the
    smaller pad pitch, at most the two pads' long half sides. Further apart
    a track on one layer is the shorter join and the pads are left alone."""
    import env_knobs
    if getattr(env_knobs, 'MIRROR_PADS_REACH', 0) > 0:
        return env_knobs.MIRROR_PADS_REACH
    clr = config.clearance if clr is None else clr
    step = max(_half_extents(pf)) + max(_half_extents(pb))
    pitches = [t for t in (_pitch(pf, by_fp), _pitch(pb, by_fp)) if t > 0]
    if pitches:
        step = min(step, min(pitches))
    return 2 * (config.via_size + clr) + step


def find_pad_pairs(pcb_data, config, net_ids, by_fp=None, taken=(), own_copper=True):
    """[(distance, front pad, back pad, X)]: per net of the run, front-only
    and back-only SMD pads without copper of their own, matched one to one,
    closest first, when their centres are within X. In row order: by the
    part with more pads, then along it. `own_copper=False` also takes pads
    that have copper of their net (the rescue's test before it rips)."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
    front, back, _ = _layers(config)
    # A net with a zone joins its pads through the fill: its pads are paired
    # only beside a pair of another net, where the neighbours' shared vias
    # would close the pad's way to the fill.
    zoned = {z.net_id for z in getattr(pcb_data, 'zones', []) or []}
    paired = set(taken)

    def hemmed(pad):
        near = 1.5 * _pitch(pad, by_fp)
        return any(id(q) in paired and q is not pad
                   and math.hypot(q.global_x - pad.global_x,
                                  q.global_y - pad.global_y) <= near + 1e-9
                   for q in by_fp.get(pad.component_ref, []))
    out = []
    order = sorted(set(net_ids), key=lambda n: (n in zoned, n))
    for nid in order:
        pads = pcb_data.pads_by_net.get(nid, [])
        fs = [p for p in pads if _smd_on(p, front, back) and id(p) not in taken]
        bs = [p for p in pads if _smd_on(p, back, front) and id(p) not in taken]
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
            if own_copper and (_has_own_copper(pcb_data, pf) or _has_own_copper(pcb_data, pb)):
                continue
            if nid in zoned and not (hemmed(pf) or hemmed(pb)):
                continue
            used.update((id(pf), id(pb)))
            if nid not in zoned:
                paired.update((id(pf), id(pb)))
            out.append((d, pf, pb, x))

    def row(t):
        _, pf, pb, _ = t
        lead = pf if (len(by_fp.get(pf.component_ref, []))
                      >= len(by_fp.get(pb.component_ref, []))) else pb
        return (lead.component_ref, round(lead.global_y, 3), round(lead.global_x, 3),
                str(pf.pad_number), str(pb.pad_number))
    out.sort(key=row)
    return out


def _outward(pad, by_fp):
    """(axis, sign, half extent) of the way out of the pad's part across its
    row, or None: the pad's long side on a part with rows, else the larger
    offset from the part's middle."""
    pads = by_fp.get(pad.component_ref, [])
    if len(pads) < 4:
        return None
    cx = sum(p.global_x for p in pads) / len(pads)
    cy = sum(p.global_y for p in pads) / len(pads)
    hx, hy = _half_extents(pad)
    off = (pad.global_x - cx, pad.global_y - cy)
    if abs(hx - hy) > 1e-6:
        axis = 0 if hx > hy else 1
    else:
        axis = 0 if abs(off[0]) >= abs(off[1]) else 1
    if abs(off[axis]) < 1e-6:
        return None
    return axis, math.copysign(1.0, off[axis]), (hx, hy)[axis]


def _sites(pf, pb, vr, g, limit, by_fp):
    """Run-grid points around the pair outside both pads: inward of both
    pads' rows first, then the shortest total distance to the pad centres."""
    hf, hb = _half_extents(pf), _half_extents(pb)
    m = max(hf + hb) + vr + 3 * g
    x0 = min(pf.global_x, pb.global_x) - m
    x1 = max(pf.global_x, pb.global_x) + m
    y0 = min(pf.global_y, pb.global_y) - m
    y1 = max(pf.global_y, pb.global_y) + m
    ways = [(p, _outward(p, by_fp)) for p in (pf, pb)]
    out = []
    for i in range(int(math.ceil(x0 / g - 1e-9)), int(math.floor(x1 / g + 1e-9)) + 1):
        for j in range(int(math.ceil(y0 / g - 1e-9)), int(math.floor(y1 / g + 1e-9)) + 1):
            x, y = round(i * g, 6), round(j * g, 6)
            df = math.hypot(x - pf.global_x, y - pf.global_y)
            db = math.hypot(x - pb.global_x, y - pb.global_y)
            if df > limit or db > limit:
                continue
            if _pad_dist_pt(pf, x, y) < vr - 1e-9 or _pad_dist_pt(pb, x, y) < vr - 1e-9:
                continue
            outward = 0
            for p, way in ways:
                if way:
                    axis, sign, half = way
                    d = ((x - p.global_x) if axis == 0 else (y - p.global_y)) * sign
                    outward += d > half - 1e-9
            out.append((outward, round(df + db, 6), round(abs(df - db), 6), x, y))
    out.sort()
    return [(x, y) for _, _, _, x, y in out]


def _paths(p, v, keep=0.0):
    """Pad centre to via: straight then 45 degrees, 45 degrees then straight,
    then the direct line. A bend that leaves a leg shorter than `keep` is not
    offered: a leg that lies inside the via or the pad is dropped as covered
    copper further on, and the stub then ends beside the via's centre."""
    dx, dy = v[0] - p[0], v[1] - p[1]
    ax, ay = abs(dx), abs(dy)
    if ax < 1e-6 or ay < 1e-6 or abs(ax - ay) < 1e-6:
        yield [p, v]
        return
    sx, sy = math.copysign(1, dx), math.copysign(1, dy)
    m = min(ax, ay)
    if m * math.sqrt(2) >= keep - 1e-9 and abs(ax - ay) >= keep - 1e-9:
        if ax > ay:
            yield [p, (p[0] + sx * (ax - m), p[1]), v]
        else:
            yield [p, (p[0], p[1] + sy * (ay - m)), v]
        yield [p, (p[0] + sx * m, p[1] + sy * m), v]
    yield [p, v]


def _stub(pl, nid, pad, v, w, layer, clr, limit, keep=0.0):
    for pts in _paths((pad.global_x, pad.global_y), v, keep):
        if _length(pts) <= limit + 1e-9 and pl.path_ok(nid, pts, w, layer, clr, pad):
            return pts
    return None


_CONVEX = ('rect', 'roundrect', 'circle', 'oval')
_RING_N = 32


def _holds_ring(pad, x, y, vr):
    """Does the pad's copper hold a whole via ring of radius `vr` centred at
    (x, y)? Exact-conservative for the convex pad shapes: the ring's
    circumscribed polygon must lie in the copper, and a convex pad holding
    the polygon holds the circle. Custom and polygon pads never hold one."""
    if pad.shape not in _CONVEX or getattr(pad, 'polygons', None):
        return False
    from check_drc import point_to_pad_distance
    rc = vr / math.cos(math.pi / _RING_N)
    if point_to_pad_distance(x, y, pad) > 0.0:
        return False
    for k in range(_RING_N):
        a = 2 * math.pi * k / _RING_N
        if point_to_pad_distance(x + rc * math.cos(a), y + rc * math.sin(a), pad) > 0.0:
            return False
    return True


def _in_pad_sites(pf, pb, vr):
    """Via centres whose ring lies inside both pads: on the line between the
    pad centres, nearest the midpoint first."""
    ax, ay, bx, by = pf.global_x, pf.global_y, pb.global_x, pb.global_y
    ts = sorted((i / 8 for i in range(9)), key=lambda t: (abs(t - 0.5), t))
    out = []
    for t in ts:
        x, y = round(ax + t * (bx - ax), 6), round(ay + t * (by - ay), 6)
        if _holds_ring(pf, x, y, vr) and _holds_ring(pb, x, y, vr):
            out.append((x, y))
    return out


def via_in_pad_allowed(config):
    """The run allows a via in a pad only by an explicit opt-in
    (route.py --same-net-pad-clearance -1, or KICAD_MIRROR_PADS=vip), and
    never while a same-net pad via clearance is active (#581)."""
    import env_knobs
    if (getattr(config, 'same_net_pad_clearance', -1.0) or 0.0) > 0:
        return False
    return bool(getattr(config, 'mirror_via_in_pad', False)
                or getattr(env_knobs, 'MIRROR_PADS', '') == 'vip')


def _plan_pairs(pl, pcb_data, config, net_ids, by_fp):
    stats = pl.stats
    pairs = find_pad_pairs(pcb_data, config, net_ids, by_fp, pl.taken)
    stats['pairs'] = len(pairs)
    if not pairs:
        return
    stats['reach'] = (min(t[3] for t in pairs), max(t[3] for t in pairs))
    front, back, _ = _layers(config)
    g = config.grid_step
    sizes = _via_sizes(config, pcb_data)
    vip = via_in_pad_allowed(config)
    for _d, pf, pb, x in pairs:
        nid = pf.net_id
        clr = config.get_net_clearance(nid)
        wf = config.get_net_track_width(nid, front)
        wb = config.get_net_track_width(nid, back)
        hit = None
        # Via in pad: the pads overlap enough to hold the whole ring, and
        # the run allows it; the via joins both pads with no stub.
        fits = [(size, site) for size in sizes
                for site in _in_pad_sites(pf, pb, size[0] / 2)]
        if fits:
            stats['in_pad_fit'] += 1
        if vip:
            for size, (vx, vy) in fits:
                if pl.via_ok(nid, vx, vy, clr, size):
                    hit = (vx, vy, size, None, None)
                    break
        for size in ([] if hit else sizes):
            for vx, vy in _sites(pf, pb, size[0] / 2, g, x, by_fp):
                if not pl.via_ok(nid, vx, vy, clr, size):
                    continue
                sf = _stub(pl, nid, pf, (vx, vy), wf, front, clr, x, size[0] / 2)
                if sf is None:
                    continue
                sb = _stub(pl, nid, pb, (vx, vy), wb, back, clr, x, size[0] / 2)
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
        bone = pl.bone(nid, 'pair')
        pl.lay_via(bone, vx, vy, size)
        stats['vias'] += 1
        if sf is None:
            for q in (pf, pb):
                bone['pads'].append(q)
                pl.taken.add(id(q))
            stats['in_pad'] += 1
            continue
        pl.lay_path(bone, sf, wf, front, pf)
        pl.lay_path(bone, sb, wb, back, pb)
        stats['stubs'] += 2


def plan(pcb_data, config, net_ids, by_fp=None):
    """Returns (bones, stats). A bone: {'net', 'kind' ('group', 'pair' or
    'trunk'), 'via': (x, y, size, drill) or None, 'segs': [(a, b, width,
    layer)], 'pads': [pad]}."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
    pl = _Plan(pcb_data, config)
    _plan_groups(pl, pcb_data, config, net_ids, by_fp)
    _plan_pairs(pl, pcb_data, config, net_ids, by_fp)
    pl.stats['nets'] = len({b['net'] for b in pl.bones})
    return pl.bones, pl.stats


def lay_mirror_vias(pcb_data, config, net_ids, all_vias=None, all_segments=None,
                    verbose=False):
    """Plan the shared vias of `net_ids` and lay them as copper of their
    nets. `all_vias` / `all_segments` are the run's lists
    of copper to write out. Returns the stats."""
    from kicad_parser import Segment, Via
    bones, stats = plan(pcb_data, config, net_ids)
    front, back, trunk = _layers(config)
    laid = False
    for bone in bones:
        nid = bone['net']
        if bone['via']:
            x, y, size, drill = bone['via']
            v = Via(x=x, y=y, size=size, drill=drill, layers=[front, back], net_id=nid)
            pcb_data.vias.append(v)
            if all_vias is not None:
                all_vias.append(v)
            laid = True
        for a, b, w, layer in bone['segs']:
            s = Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                        width=w, layer=layer, net_id=nid)
            pcb_data.segments.append(s)
            if all_segments is not None:
                all_segments.append(s)
            laid = True
    if laid:
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb_data)
    setattr(pcb_data, _STATE, getattr(pcb_data, _STATE, []) + bones)
    for k in _COUNT:
        _COUNT[k] += stats[k]
    lo, hi = stats['reach']
    span = f"{lo:.2f}" if abs(hi - lo) < 5e-3 else f"{lo:.2f} to {hi:.2f}"
    print(f"Mirror pads: {stats['groups']} mirrored part pair(s) with {stats['trunks']} "
          f"trunk span(s) on {trunk or '-'}, {stats['pairs']} more front/back pad pair(s) "
          f"within reach{' (' + span + ' mm)' if stats['pairs'] else ''}: "
          f"{stats['vias']} shared via(s), {stats['stubs']} stub(s) on {stats['nets']} "
          f"net(s); without a legal site: {stats['no_site']}"
          + (f"; via in pad: {stats['in_pad']} of {stats['in_pad_fit']} pair(s) that hold one"
             if stats['in_pad_fit'] else ""))
    return stats


# --------------------------------------------------------- join the centre

def join_centres(pcb_data, all_segments=None):
    """After the route: a track of the via's net that ends inside a shared via
    but off its centre is moved to end on the centre.

    The main route stops at the first grid point on the net's own copper, so a
    track can end a grid step short of a shared via's centre. Its end then
    sits at the edge of the drill (and often grazes the pad beside it), and the
    copper joining it is a sliver KiCad grades as connection_width. A short leg
    to the centre does not survive the cleanup (cycle prune drops it: the via
    already joins the track), so the end itself moves. Only ends whose copper
    lies inside the via pad (offset + half width <= via radius) move, and a
    move is kept only when the track's edge stays at least as far from every
    other net's pads, tracks, vias and holes as the old track's edge or the
    via pad's edge already was; no rule value is read.
    Returns the number of ends moved."""
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                      _seg_foreign_via_dist, _seg_foreign_hole_dist)
    eps = 1e-6

    def gap(nid, x1, y1, x2, y2, layer):
        return min(_seg_foreign_pad_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_seg_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_via_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_hole_dist(pcb_data, nid, x1, y1, x2, y2))

    by_net = {}
    for seg in pcb_data.segments:
        by_net.setdefault(seg.net_id, []).append(seg)
    moved = 0
    for bone in getattr(pcb_data, _STATE, None) or []:
        if not bone['via']:
            continue
        x, y, size, _drill = bone['via']
        r = size / 2
        for seg in by_net.get(bone['net'], []):
            for end in (0, 1):
                px, py = (seg.start_x, seg.start_y) if end == 0 else (seg.end_x, seg.end_y)
                d = math.hypot(px - x, py - y)
                if d <= eps or d + seg.width / 2 > r + eps:
                    continue
                qx, qy = (seg.end_x, seg.end_y) if end == 0 else (seg.start_x, seg.start_y)
                if math.hypot(qx - x, qy - y) <= eps:
                    continue            # would collapse to a point
                before = gap(seg.net_id, px, py, qx, qy, seg.layer)
                after = gap(seg.net_id, x, y, qx, qy, seg.layer)
                # The via's own copper already stands at its centre: the
                # moved track may come as close to other nets as the old
                # track or the via pad already does, never closer.
                via_edge = gap(seg.net_id, x, y, x, y, seg.layer) - r + seg.width / 2
                if after < min(before, via_edge) - eps:
                    continue
                if end == 0:
                    seg.start_x, seg.start_y = x, y
                else:
                    seg.end_x, seg.end_y = x, y
                moved += 1
    if moved:
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb_data)
        print(f"Mirror pads: {moved} track end(s) inside a shared via moved to its centre")
    return moved


# --------------------------------------------------------------- back down

def _vkey(nid, x, y):
    return (nid, round(x, 3), round(y, 3))


def _skey(nid, a, b, layer):
    e = sorted(((round(a[0], 3), round(a[1], 3)), (round(b[0], 3), round(b[1], 3))))
    return (nid, layer, e[0], e[1])


def open_nets(pcb_data, net_ids):
    """The nets of `net_ids` whose pads are not all joined."""
    from check_connected import check_net_connectivity
    segs, vias, zones = {}, {}, {}
    for s in pcb_data.segments:
        segs.setdefault(s.net_id, []).append(s)
    for v in pcb_data.vias:
        vias.setdefault(v.net_id, []).append(v)
    for z in getattr(pcb_data, 'zones', []) or []:
        zones.setdefault(z.net_id, []).append(z)
    out = []
    for nid in sorted(set(net_ids)):
        pads = pcb_data.pads_by_net.get(nid, [])
        if len(pads) < 2:
            continue
        r = check_net_connectivity(nid, segs.get(nid, []), vias.get(nid, []), pads,
                                   zones.get(nid, []))
        if not r.get('connected'):
            out.append(nid)
    return out


def remove_bones(pcb_data, bones, all_vias=None, all_segments=None):
    """Take the bones' copper off the board and off the lists to write."""
    vk = {_vkey(b['net'], b['via'][0], b['via'][1]) for b in bones if b['via']}
    sk = {_skey(b['net'], a, c, layer) for b in bones for a, c, _w, layer in b['segs']}
    for lst in (pcb_data.vias, all_vias):
        if lst is not None:
            lst[:] = [v for v in lst if _vkey(v.net_id, v.x, v.y) not in vk]
    for lst in (pcb_data.segments, all_segments):
        if lst is not None:
            lst[:] = [s for s in lst if _skey(s.net_id, (s.start_x, s.start_y),
                                               (s.end_x, s.end_y), s.layer) not in sk]
    left = getattr(pcb_data, _STATE, None)
    if left is not None:
        setattr(pcb_data, _STATE, [b for b in left if not any(b is x for x in bones)])
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)


_KEEP = ('pcb_data', 'config', 'working_obstacles', 'net_obstacles_cache',
         'base_obstacles', 'diff_pair_base_obstacles')


def _ledgers():
    from rip_up_reroute import RUN_LEDGERS
    return RUN_LEDGERS


def _copper_ids(pcb_data):
    out = {}
    for item in list(pcb_data.segments) + list(pcb_data.vias):
        out.setdefault(item.net_id, set()).add(id(item))
    return out


def snapshot(pcb_data, state, lists=()):
    """The board's copper, the run's lists to write and the routing state's
    containers, to put back with `restore`."""
    snap = {'lists': [(lst, list(lst)) for lst in lists if lst is not None],
            'segments': list(pcb_data.segments), 'vias': list(pcb_data.vias),
            'bones': list(getattr(pcb_data, _STATE, [])),
            'ledgers': {k: (getattr(pcb_data, k), getattr(pcb_data, k).copy())
                        for k in _ledgers() if isinstance(getattr(pcb_data, k, None),
                                                          (list, dict, set))},
            'copper': _copper_ids(pcb_data), 'fields': {}, 'values': {}, 'results': {}}
    for name, val in vars(state).items():
        if name in _KEEP or callable(val):
            continue
        if isinstance(val, (list, dict, set)):
            snap['fields'][name] = (val, val.copy())
        elif val is None or isinstance(val, (bool, int, float, str)):
            snap['values'][name] = val
    for r in list(state.routed_results.values()) + list(state.results):
        if isinstance(r, dict):
            snap['results'][id(r)] = (r, dict(r))
    return snap


def restore(pcb_data, state, snap):
    """Back to the snapshot, in place: the containers keep their identity
    for everyone who holds them. The obstacle map follows for every net
    whose copper differed."""
    now = _copper_ids(pcb_data)
    touched = sorted(n for n in set(now) | set(snap['copper'])
                     if now.get(n) != snap['copper'].get(n))
    pcb_data.segments[:] = snap['segments']
    pcb_data.vias[:] = snap['vias']
    for lst, was in snap['lists']:
        lst[:] = was
    setattr(pcb_data, _STATE, list(snap['bones']))
    for k in _ledgers():
        if k not in snap['ledgers'] and hasattr(pcb_data, k):
            delattr(pcb_data, k)
    for holder, held in ((pcb_data, snap['ledgers']), (state, snap['fields'])):
        for name, (obj, was) in held.items():
            if isinstance(obj, list):
                obj[:] = was
            else:
                obj.clear()
                obj.update(was)
            setattr(holder, name, obj)
    for name, val in snap['values'].items():
        setattr(state, name, val)
    for r, was in snap['results'].values():
        r.clear()
        r.update(was)
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)
    from obstacle_cache import refresh_net_obstacles
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, state.config, [n for n in touched if n])


# ------------------------------------------------------------------ rescue

def mirror_rescue(pcb_data, config, state, net_ids, all_vias=None, all_segments=None,
                  route_index=0, cancel_check=None, progress_callback=None):
    """After the whole route: a net that is still open and has a front pad
    and a back pad within reach gets a shared via for them. The open nets are
    ripped, the shared vias of their copper-free pad pairs laid, and the open
    nets routed again. One round, kept only when fewer nets are open after
    it; otherwise the board, the lists to write and the routing state go
    back to what they were. A run with no open net, or none with a pair in
    reach, is not touched. Returns the number of shared vias kept."""
    net_ids = [n for n in net_ids if n not in state.diff_pair_by_net_id]
    still_open = open_nets(pcb_data, net_ids)
    if not still_open:
        return 0
    if not find_pad_pairs(pcb_data, config, still_open, own_copper=False):
        print(f"Mirror rescue: {len(still_open)} net(s) open, none with a front/back "
              f"pad pair in reach")
        return 0
    from rip_up_reroute import rip_up_net
    from obstacle_cache import refresh_net_obstacles
    from reroute_loop import run_reroute_loop
    snap = snapshot(pcb_data, state, (all_vias, all_segments))
    for nid in still_open:
        if nid in state.routed_results:
            saved, _ids, was_in = rip_up_net(
                nid, pcb_data, state.routed_net_ids, state.routed_net_paths,
                state.routed_results, state.diff_pair_by_net_id,
                state.remaining_net_ids, state.results, config,
                state.track_proximity_cache, state.working_obstacles,
                state.net_obstacles_cache, state.ripped_route_layer_costs,
                state.ripped_route_via_positions, state.layer_map)
            if saved is not None and was_in:
                state.successful -= 1
    before = len(pcb_data.vias) + len(pcb_data.segments)
    stats = lay_mirror_vias(pcb_data, config, still_open, all_vias, all_segments)
    if len(pcb_data.vias) + len(pcb_data.segments) == before:
        restore(pcb_data, state, snap)
        print(f"Mirror rescue: {len(still_open)} net(s) open, no legal shared via site")
        return 0
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, config, still_open)
    names = []
    for nid in still_open:
        if nid in state.queued_net_ids or nid not in pcb_data.nets:
            continue
        state.reroute_queue.append(('single', pcb_data.nets[nid].name, nid))
        state.queued_net_ids.add(nid)
        names.append(pcb_data.nets[nid].name)
    print(f"Mirror rescue: {stats['vias']} vias for {len(still_open)} open net(s), "
          f"re-routing {len(names)} net(s): {', '.join(names)}")
    if names:
        run_reroute_loop(state, route_index_start=route_index,
                         cancel_check=cancel_check, progress_callback=progress_callback)
    left = open_nets(pcb_data, net_ids)
    if len(left) >= len(still_open):
        restore(pcb_data, state, snap)
        print(f"Mirror rescue: open nets {len(still_open)} -> {len(left)}: no gain, "
              f"the board is as it was")
        return 0
    join_centres(pcb_data, all_segments)
    print(f"Mirror rescue: open nets {len(still_open)} -> {len(left)}, "
          f"{stats['vias']} shared via(s) kept")
    return stats['vias']
