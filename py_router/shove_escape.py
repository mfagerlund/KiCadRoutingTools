"""Shove escape: close a net whose pad is walled in by its neighbours' tracks.

At a fine-pitch connector a pad can be left without a path although the board
has room for one: a neighbour's track lies a tenth of a millimetre too close,
or straight across the only exit. The rescue ladder adds copper round existing
copper and the rip laps strip whole nets; neither moves one piece of one track.

This module searches the missing connection on a fine raster where the board's
fixed copper (pads, holes, locked tracks, edge, keep-outs) is a wall and other
nets' tracks and vias are only expensive: cheap to graze, dear to cross. The
new copper is then laid down, the pieces of other nets it conflicts with are
cut out, and each cut net is joined again by the same search with everything
laid so far a wall. When a net cannot be joined again, the whole attempt is
undone, that net is made a wall at that spot, and the search runs again.

Everything is a transaction on a copper list (`Board`); nothing is written
here. Distances are exact (`conflicts`), the raster only proposes. Used by
route.py under `--escalation board` only (#2244).
"""

import copy
import hashlib
import math
import os
import random
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                '..', 'rust_router')))
import rust_alloc  # noqa: F401  (before grid_router loads, #419)
from grid_router import (ShovePolys, shove_groups, shove_search, shove_stamp,
                         shove_pt_seg as _pt_seg, shove_seg_seg as _seg_seg)
import par
import routing_defaults as defaults
from mask_artwork import routing_keepouts
from net_keepouts import derive_mating_keepouts

EPS = 1e-4                 # mm, slack of every exact comparison (KiCad: 1 nm)
NEAR = 1.0                 # mm of clearance the exact check looks for, at least
STEP = 0.05                # mm, raster
STEP_FINE = 0.025          # mm, raster of a small window
FINE_WINDOW = 7.0          # mm, largest side of a window searched at STEP_FINE
VIA_COST = 1.5             # mm of track one via is worth
RING_COST = 6.0            # extra cost per mm at full shortfall of a clearance
CORE_COST = 25.0           # extra cost per mm on top of a foreign centreline
CORE_HALF = 0.06           # mm, half width of that centreline strip
VIA_MOVE_COST = 40.0       # extra cost per mm over a foreign via
VIA_HIT_COST = 2.0         # mm per track a new via would push away
CUT_REACH = 1.2            # mm of a cut net removed each side of a conflict
KEEP_PIECE = 3.0           # mm, a cut-off middle piece at least this long stays
LANE_COST = 25.0           # extra cost per mm across a shut-in pad's way out
MAX_JOINS = 14             # joins in one attempt (the target and its victims)
MAX_TRIES = 8              # attempts for one open connection
MARGIN = 4.0               # mm round the two ends that is searched
MAX_NODES = 3_000_000      # raster nodes of one search
FIXED_MAPS = 32            # windows whose fixed walls are kept
MAX_REFUSED = 12           # searches again round steps the exact check refuses


@dataclass
class Rules:
    """The board's own limits, in mm. Every one is asked of the board."""
    clearance: float
    track_min: float
    via_size: float
    via_drill: float
    hole_clearance: float
    hole_to_hole: float
    edge_clearance: float
    track_of: Dict[int, float] = field(default_factory=dict)     # net -> width
    via_of: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    pair: Optional[object] = None      # f(net_a, net_b, layer) -> clearance
    # a net's own minimum where the board's rules give it one
    track_min_of: Dict[int, float] = field(default_factory=dict)
    # the part of it a rule of the board sets (0 = none, only the class width)
    floor_of: Dict[int, float] = field(default_factory=dict)
    via_min_of: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    route_layers: Optional[frozenset] = None   # layer indexes, None = all
    # (net, layer index) -> (floor, minimum, width, maximum): the four above on
    # a layer whose widths differ from the net's others, or have a maximum
    width_on: Dict[Tuple[int, int], Tuple[float, float, float, float]] = \
        field(default_factory=dict)

    def track(self, net, layer=None):
        """The narrowest track the board lets `net` have on `layer` (None: on
        the layer that asks the widest)."""
        on = self.width_on.get((net, layer))
        return on[1] if on else self.track_min_of.get(net, self.track_min)

    def floor(self, net, layer):
        """The part of `track` a rule of the board sets, 0 = none."""
        on = self.width_on.get((net, layer))
        return on[0] if on else self.floor_of.get(net)

    def width(self, net, layer, like=None):
        """The width a track of `net` should have on `layer`: that of the
        copper it replaces (`like`, by layer; None = the widest of it), else
        the net's own, never over what the board allows there."""
        like = like or {}
        on = self.width_on.get((net, layer))
        if on:
            return min(like.get(layer) or on[2], on[3])
        return like.get(None) or self.track_of.get(net) or self.track(net)

    def via(self, net):
        """(diameter, drill) of the smallest via the board lets `net` have."""
        return self.via_min_of.get(net, (self.via_size, self.via_drill))

    def clear(self, a, b, layer):
        if self.pair is None:
            return self.clearance
        return max(self.clearance, self.pair(a, b, layer))


class Seg:
    __slots__ = ('net', 'x1', 'y1', 'x2', 'y2', 'w', 'layer', 'locked', 'orig',
                 'new')

    def __init__(self, net, x1, y1, x2, y2, w, layer, locked=False, orig=None,
                 new=False):
        self.net, self.x1, self.y1, self.x2, self.y2 = net, x1, y1, x2, y2
        self.w, self.layer, self.locked = w, layer, locked
        self.orig, self.new = orig, new

    def length(self):
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


class Via:
    __slots__ = ('net', 'x', 'y', 'size', 'drill', 'locked', 'orig', 'new')

    def __init__(self, net, x, y, size, drill, locked=False, orig=None,
                 new=False):
        self.net, self.x, self.y, self.size, self.drill = net, x, y, size, drill
        self.locked, self.orig, self.new = locked, orig, new


class _Items(list):
    """The tracks or the vias of a board, with where each lies and its net as
    arrays, for the questions that go over all of them. The arrays follow what
    is added and taken out; anything else has them worked out anew. (Where an
    item lies and its net never change; its width does, so that is not in.)"""
    _a = None                 # rows of x low, y low, x high, y high, net
    _most = None              # the greatest width any of them has had

    @staticmethod
    def _widest(items):
        return max((max(o.size, o.drill) if isinstance(o, Via) else o.w
                    for o in items), default=0.0)

    def most(self):
        if self._most is None:
            self._most = self._widest(self)
        return self._most

    def grown(self, item):
        """`item` was made wider."""
        if self._most is not None:
            self._most = max(self._most, self._widest((item,)))

    @staticmethod
    def _rows(items):
        return np.array([(o.x, o.y, o.x, o.y, o.net) if isinstance(o, Via) else
                         (o.x1 if o.x1 < o.x2 else o.x2,
                          o.y1 if o.y1 < o.y2 else o.y2,
                          o.x2 if o.x1 < o.x2 else o.x1,
                          o.y2 if o.y1 < o.y2 else o.y1, o.net)
                         for o in items], float).reshape(-1, 5)

    def at(self):
        n = len(self)
        if self._a is None:
            self._a = self._rows(self)
        return self._a[:n]

    def copy(self):
        out = _Items(self)
        if self._a is not None:
            out._a = self._a[:len(self)].copy()
        out._most = self._most
        return out

    def extend(self, items):
        items = list(items)
        n = len(self)
        super().extend(items)
        if self._most is not None:
            self._most = max(self._most, self._widest(items))
        if self._a is not None:
            if len(self) > len(self._a):
                more = np.empty((len(self) + 256, 5))
                more[:n] = self._a[:n]
                self._a = more
            self._a[n:len(self)] = self._rows(items)

    def append(self, item):
        self.extend((item,))

    def __iadd__(self, items):
        self.extend(items)
        return self

    def remove(self, item):
        i = self.index(item)
        super().__delitem__(i)
        if self._a is not None:
            n = len(self)
            self._a[i:n] = self._a[i + 1:n + 1].copy()

    def _anew(name):                                      # noqa: N805
        def f(self, *a, **k):
            self._a = self._most = None
            return getattr(list, name)(self, *a, **k)
        return f
    for _n in ('__setitem__', '__delitem__', 'insert', 'pop', 'clear',
               'reverse', 'sort', '__imul__'):
        locals()[_n] = _anew(_n)
    del _anew, _n

    def within(self, x0, y0, x1, y1):
        """Those that reach into the box by their axis, in their order."""
        if not self:
            return []
        a = self.at()
        return [self[i] for i in np.nonzero(
            (a[:, 2] >= x0) & (a[:, 0] <= x1)
            & (a[:, 3] >= y0) & (a[:, 1] <= y1))[0].tolist()]

    def of(self, net):
        """Those of `net`, in their order."""
        if not self:
            return []
        return [self[i] for i in np.nonzero(self.at()[:, 4] == net)[0].tolist()]


class PadCu:
    """A pad's copper as polygons grown by a radius, and its hole."""
    __slots__ = ('net', 'polys', 'r', 'layers', 'hole', 'plated', 'clear',
                 'x', 'y', 'ref', 'box', 'slack', 'hole_t', 'hole_v', 'near',
                 '_cu')

    @property
    def cu(self):
        """Its polygons in the crate, for the distances from them."""
        try:
            return self._cu
        except AttributeError:
            self._cu = _polys(self.polys)
            return self._cu


def _polys(polys):
    return ShovePolys([[(float(x), float(y)) for x, y in p] for p in polys])


def _unholed(ring, holes):
    """The area `ring` less its `holes`, as rings without holes: cut through a
    hole's middle until none is left. The parts meet, so none lets copper by
    between them."""
    holes = [h for h in holes or () if len(h) >= 3]
    if not holes:
        return [ring]
    from shapely.geometry import Polygon, box
    todo, out = [Polygon(ring, holes).buffer(0)], []
    while todo:
        g = todo.pop()
        if g.geom_type != 'Polygon':
            todo += list(getattr(g, 'geoms', ()))
        elif g.interiors:
            x0, y0, x1, y1 = g.bounds
            a, _, b, _ = g.interiors[0].bounds
            m = (a + b) / 2
            todo += [g.intersection(box(x0 - 1, y0 - 1, m, y1 + 1)),
                     g.intersection(box(m, y0 - 1, x1 + 1, y1 + 1))]
        elif not g.is_empty:
            out.append(list(g.exterior.coords)[:-1])
    return out


class Board:
    """The routed copper as a list that can be cut, added to and rolled back,
    with the fixed items of the board it lies on."""

    def __init__(self, pcb, rules: Rules, pour_islands=None, hold=None):
        """`pour_islands`: {net id: [(layer, polygon), ...]} -- the part of
        each pour net's fill its pads count as connected to. `hold`: net ids
        whose copper must not move."""
        from check_drc import (_pad_copper_core, npth_track_clearance,
                               npth_via_clearance)
        self.pcb, self.rules = pcb, rules
        self.layers = list(pcb.board_info.copper_layers)
        self.avoid = []           # Seg/Via a net may not be laid on again
        self.lanes = []           # ways out of pads others pay to cross (_lane)
        self.stuck = []           # the pads of the last join without a way
        self.joins = 0            # joins of an attempt whose moved nets may cut
        #                           what it laid (0: they may not, MAX_JOINS)
        self.tries = 0            # tries of a join (0: MAX_TRIES)
        self.cuts = None          # net -> times cut, where they may
        self.base = None          # what the first cut of a net costs (`walk`;
        #                           None: 1), a function of the net
        self.parts = 6            # parts of a net joined again in one join
        self.li = {n: i for i, n in enumerate(self.layers)}
        self.pours = pour_islands or {}
        hold = hold or set()
        # An arc track is parsed into chords that share its uuid; the file
        # holds no (segment ...) for them, so they cannot be taken out.
        uses = Counter(s.uuid for s in pcb.segments if getattr(s, 'uuid', ''))
        self.segs = [Seg(s.net_id, s.start_x, s.start_y, s.end_x, s.end_y,
                         s.width, self.li[s.layer],
                         bool(getattr(s, 'locked', False)
                              or getattr(s, 'graphic', False)
                              or uses.get(getattr(s, 'uuid', ''), 0) > 1
                              or s.net_id in hold), s)
                     for s in pcb.segments if s.layer in self.li]
        self.vias = [Via(v.net_id, v.x, v.y, v.size, v.drill,
                         bool(getattr(v, 'locked', False) or v.net_id in hold),
                         v) for v in pcb.vias]
        self.pads = []
        for ref, fp in pcb.footprints.items():
            for p in fp.pads:
                q = PadCu()
                q.net = p.net_id
                q.polys, q.r = _pad_copper_core(p)
                th = bool(p.drill)
                q.plated = p.pad_type != 'np_thru_hole'
                if not q.plated:
                    q.layers = set()
                elif th or any(l.startswith('*') for l in p.layers):
                    q.layers = set(range(len(self.layers)))
                else:
                    q.layers = {self.li[l] for l in p.layers if l in self.li}
                q.hole = None
                if th:
                    dr = p.drill if not isinstance(p.drill, (tuple, list)) \
                        else max(p.drill)
                    q.hole = (getattr(p, 'hole_x', None) or p.global_x,
                              getattr(p, 'hole_y', None) or p.global_y,
                              dr / 2)
                q.clear = getattr(p, 'local_clearance', None) or 0.0
                # What the hole asks of a track and of a via's copper: a pad's
                # clearance override binds at its hole too, as the DRC grades.
                if q.plated:
                    q.hole_t = q.hole_v = max(rules.hole_clearance, q.clear)
                else:
                    q.hole_t, q.hole_v = (
                        f(q.clear, rules.clearance, rules.hole_clearance)
                        for f in (npth_track_clearance, npth_via_clearance))
                q.x, q.y, q.ref = p.global_x, p.global_y, \
                    f'{ref}.{p.pad_number}'
                xs = [x for poly in q.polys for x, _ in poly] or [q.x]
                ys = [y for poly in q.polys for _, y in poly] or [q.y]
                q.box = (min(xs) - q.r, min(ys) - q.r,
                         max(xs) + q.r, max(ys) + q.r)
                # The box a conflict can lie in: its hole may be wider than
                # its copper, its own clearance wider than NEAR.
                g = max(q.clear, q.hole_t, q.hole_v)
                hx, hy, hr = q.hole or (q.x, q.y, 0.0)
                q.near = (min(q.box[0], hx - hr) - g, min(q.box[1], hy - hr) - g,
                          max(q.box[2], hx + hr) + g, max(q.box[3], hy + hr) + g)
                # A drawn outline comes as a polygon; round ones have their
                # chords inside the true curve, by at most this much.
                n = max((len(poly) for poly in q.polys), default=0)
                q.slack = 0.0 if n < 12 else (1 - math.cos(math.pi / n)) \
                    * max(max(xs) - min(xs), max(ys) - min(ys)) / 2
                if q.layers or q.hole:
                    self.pads.append(q)
        info = pcb.board_info
        rings = list(info.board_outlines or []) or (
            [info.board_outline] if info.board_outline else [])
        if not rings and info.board_bounds:
            a, b, c, d = info.board_bounds
            rings = [[(a, b), (c, b), (c, d), (a, d)]]
        self.outer = rings
        self.cutouts = list(info.board_cutouts or [])
        self.edges = [(*r[i], *r[(i + 1) % len(r)])
                      for r in rings + self.cutouts
                      + list(info.board_edge_contours or [])
                      for i in range(len(r))]
        # Rule areas and mask artwork, as every other step keeps off them. A
        # logo's opening bares the copper under it, and with two nets there
        # KiCad names one of them, now this one and now that.
        self.keepouts = [dict(k, polygon=part, holes=[])
                         for k in routing_keepouts(pcb)
                         if not (k.get('tracks_allowed', True)
                                 and k.get('vias_allowed', True))
                         for part in _unholed(k['polygon'], k.get('holes'))]
        # The contact fingers and finger strips of an edge connector: no rule
        # area of the file, but the router's DRC grades them (#1116, #2022).
        # A finger's exit and via place are preferences, graded by nothing.
        self.keepouts += [k for k in derive_mating_keepouts(pcb)
                          if k.get('finger_band') not in ('exit', 'place')]
        self.owner = {}           # id(new piece) -> (piece, join) (note)
        self._boxes()
        self.fixed_maps = {}      # what _fixed_map worked out, by window
        self.reach = {}           # net -> how far a search looks (_reach)
        self.nears = {}           # net -> how far a conflict's axis lies (near)
        # half of the widest copper there is or a search can lay
        self.half = max([s.w for s in self.segs]
                        + [max(v.size, v.drill) for v in self.vias]
                        + [rules.track_min, rules.via_size, rules.via_drill]
                        + list(rules.track_min_of.values())
                        + [max(v) for v in rules.via_min_of.values()]) / 2
        self.paths = {}           # what _search found, by all it read
        self.stage = None         # the stage run, where its searches are kept
        self.nets = {o.net for os in (self.segs, self.vias, self.pads)
                     for o in os}
        self.asked = {}           # net -> what most_asked said
        self.grouped = {}         # net -> what groups last said, and of what
        self.rings = {}           # id(polygon) -> (it, its box, in the crate)

    @property
    def wide(self):
        """No item reaches further than this from its axis."""
        return max(self._segs.most(), self._vias.most()) / 2 + 1e-6

    @property
    def segs(self):
        return self._segs

    @segs.setter
    def segs(self, items):
        self._segs = items if isinstance(items, _Items) else _Items(items)

    @property
    def vias(self):
        return self._vias

    @vias.setter
    def vias(self, items):
        self._vias = items if isinstance(items, _Items) else _Items(items)

    def _boxes(self):
        """The boxes of the items no search moves, as arrays."""
        self.pad_box = np.array([p.near for p in self.pads],
                                float).reshape(-1, 4)
        self.edge_box = np.array(
            [(min(e[0], e[2]), min(e[1], e[3]), max(e[0], e[2]),
              max(e[1], e[3])) for e in self.edges], float).reshape(-1, 4)
        self.slack = max((p.slack for p in self.pads), default=0.0)

    def ring(self, poly):
        """(polygon, its box, in the crate) of a pour or keep-out, remembered."""
        got = self.rings.get(id(poly))
        if got is None:
            P = np.asarray(poly, float)
            got = self.rings[id(poly)] = (
                poly, (*P.min(0).tolist(), *P.max(0).tolist()), _polys([poly]))
        return got

    # -- transactions -----------------------------------------------------
    def price(self, o):
        """How dear the piece `o` is to push away, as a factor, or None where
        it may not move. Copper this attempt laid may not, unless its nets
        negotiate: then each time a net is cut, the next cut of it costs more."""
        if o.locked or o.new and self.cuts is None:
            return None
        return 1 if self.cuts is None else \
            (1 if self.base is None else self.base(o.net)) \
            + self.cuts.get(o.net, 0) + bool(o.new)

    def snapshot(self):
        return self.segs.copy(), self.vias.copy()

    def restore(self, snap):
        self.segs, self.vias = (s.copy() if isinstance(s, _Items) else list(s)
                                for s in snap)

    def binds(self, k, net):
        """Whether keep-out `k` binds copper of `net`: a finger's column every
        net but the finger's own, its tail only that one, any other all."""
        if k.get('finger_band') not in ('column', 'tail'):
            return True
        n = self.pcb.nets.get(net)
        return n is not None and n.name in k['nets']

    def asks(self, net):
        """The most any rule asks between copper of `net` and other copper."""
        R = self.rules
        return max([NEAR, R.hole_clearance, R.hole_to_hole]
                   + [R.clear(net, *k)
                      for k in {(o.net, l) for o in self.segs + self.vias
                                for l in range(len(self.layers))}])

    def most_asked(self, net):
        """No item of the board, now or later, is kept further from `net`."""
        if net not in self.asked:
            R = self.rules
            self.asked[net] = R.hole_clearance + R.hole_to_hole + max(
                R.clear(net, n, l) for n in self.nets | {net}
                for l in range(len(self.layers)))
        return self.asked[net]

    def near(self, net):
        """How far from copper of `net` the axis of a track or the centre of a
        via that conflicts with it can lie. A wide track reaches further."""
        if net not in self.nears:
            self.nears[net] = self.asks(net) + self.half
        return self.nears[net]

    def part(self, net, x0, y0, x1, y1):
        """This board with only what can conflict with an item of `net` inside
        the box, for many exact checks in one place."""
        m = self.near(net) + 2 * EPS

        def near(a, b, c, d):
            return c >= x0 - m and a <= x1 + m and d >= y0 - m and b <= y1 + m
        b = copy.copy(self)
        b.grouped = {}
        b.segs = self.segs.within(x0 - m, y0 - m, x1 + m, y1 + m)
        b.vias = self.vias.within(x0 - m, y0 - m, x1 + m, y1 + m)
        b.pads = [p for p in self.pads if near(*p.near)]
        b.edges = [e for e in self.edges
                   if near(min(e[0], e[2]), min(e[1], e[3]),
                           max(e[0], e[2]), max(e[1], e[3]))]
        b._boxes()
        return b

    # -- exact checks -----------------------------------------------------
    def conflicts(self, item, movable_only=False):
        """What the new `item` (Seg or Via) is too close to: a list of the
        Seg / Via objects in the way, and None for each fixed thing."""
        R, out = self.rules, []
        is_via = isinstance(item, Via)
        if is_via:
            s, hw = (item.x, item.y, item.x, item.y), item.size / 2
            layers = range(len(self.layers))
        else:
            s, hw = (item.x1, item.y1, item.x2, item.y2), item.w / 2
            layers = (item.layer,)
        x0, x1 = min(s[0], s[2]) - hw, max(s[0], s[2]) + hw
        y0, y1 = min(s[1], s[3]) - hw, max(s[1], s[3]) + hw
        pad = self.near(item.net)
        net, layer = item.net, None if is_via else item.layer
        xa, xb, ya, yb = x0 - pad, x1 + pad, y0 - pad, y1 + pad
        for o in self.segs.within(xa, ya, xb, yb):
            if o.net == net or not (is_via or o.layer == layer):
                continue
            d = _seg_seg(s, (o.x1, o.y1, o.x2, o.y2)) - o.w / 2
            bad = d < hw + R.clear(item.net, o.net, o.layer) - EPS
            if is_via and d < item.drill / 2 + R.hole_clearance - EPS:
                bad = True
            if bad:
                out.append(o)
        for v in self.vias.within(xa, ya, xb, yb):
            if v is item:
                continue
            d = _pt_seg(v.x, v.y, *s)
            bad = False
            if is_via and d - v.drill / 2 - item.drill / 2 \
                    < R.hole_to_hole - EPS:
                bad = True
            if v.net != item.net:
                c = max(R.clear(item.net, v.net, l) for l in layers)
                if d - v.size / 2 - hw < c - EPS \
                        or d - v.drill / 2 - hw < R.hole_clearance - EPS:
                    bad = True
                if is_via and d - v.size / 2 - item.drill / 2 \
                        < R.hole_clearance - EPS:
                    bad = True
            if bad:
                out.append(v)
        if movable_only:
            return out
        for p in _in_box(self.pads, self.pad_box, xa, ya, xb, yb):
            on = [l for l in layers if l in p.layers]
            if p.net != item.net or p.net == 0:
                if on:
                    d = p.cu.seg(s) - p.r - p.slack
                    c = max(p.clear, max(R.clear(item.net, p.net, l)
                                         for l in on))
                    if d - hw < c - EPS or (is_via and d - item.drill / 2
                                            < R.hole_clearance - EPS):
                        out.append(None)
                if p.hole and _pt_seg(p.hole[0], p.hole[1], *s) - p.hole[2] \
                        - hw < (p.hole_v if is_via else p.hole_t) - EPS:
                    out.append(None)
            elif is_via and on and not p.hole and \
                    p.cu.seg(s) - p.r < hw - EPS:
                out.append(None)             # no via in a pad
            if is_via and p.hole and math.hypot(
                    p.hole[0] - item.x, p.hole[1] - item.y) - p.hole[2] \
                    - item.drill / 2 < R.hole_to_hole - EPS:
                out.append(None)
        for e in _in_box(self.edges, self.edge_box, xa, ya, xb, yb):
            if _seg_seg(s, e) - hw < R.edge_clearance - EPS:
                out.append(None)
        for k in self.keepouts:
            if k.get('vias_allowed' if is_via else 'tracks_allowed', True):
                continue
            if not any(self.layers[l] in k['layers'] for l in layers) \
                    or not self.binds(k, item.net):
                continue
            if self.ring(k['polygon'])[2].seg(s) - hw \
                    < k.get('clearance', 0.0) - EPS:
                out.append(None)
        return out

    # -- connectivity of one net -------------------------------------------
    def groups(self, net):
        """The net's items in connected groups: [{'segs', 'vias', 'pads',
        'pour'}]. 'pour' is True for a group on the net's pour."""
        segs, vias, isl = self.segs.of(net), self.vias.of(net), \
            self.pours.get(net) or []
        # (asked again and again for a net whose copper stood still)
        key = [(id(s), s.w) for s in segs], [(id(v), v.size) for v in vias]
        was = self.grouped.get(net)
        if was is None or was[0] != key or was[1] is not self.pads or \
                was[2] is not isl and (was[2] or isl):
            was = self.grouped[net] = (key, self.pads, isl, self._grouped(
                net, segs, vias, isl))       # (it keeps the items: ids hold)
        return [{k: v if k == 'pour' else list(v) for k, v in g.items()}
                for g in was[3]]

    def _grouped(self, net, segs, vias, isl):
        pads = [p for p in self.pads if p.net == net and p.layers]
        of = shove_groups(
            [(s.x1, s.y1, s.x2, s.y2, s.w, s.layer) for s in segs],
            [(v.x, v.y, v.size) for v in vias],
            [(p.cu, p.r, sum(1 << l for l in p.layers), p.box) for p in pads],
            EPS)
        out = {}
        for r, k, o in zip(of, ['segs'] * len(segs) + ['vias'] * len(vias)
                           + ['pads'] * len(pads), segs + vias + pads):
            g = out.setdefault(r, {'segs': [], 'vias': [], 'pads': [],
                                   'pour': False})
            g[k].append(o)
        if isl:
            for g in out.values():
                g['pour'] = self._on_pour(isl, g)
        return list(out.values())

    def _on_pour(self, isl, g):
        for layer, poly in isl:
            _, bx, cu = self.ring(poly)
            pts = [(v.x, v.y) for v in g['vias']]
            pts += [(p.x, p.y) for p in g['pads'] if layer in p.layers]
            pts += [q for s in g['segs'] if s.layer == layer
                    for q in ((s.x1, s.y1), (s.x2, s.y2))]
            if cu.holds([(x, y) for x, y in pts if bx[0] <= x <= bx[2]
                         and bx[1] <= y <= bx[3]]):
                return True
        return False


def _in_box(items, boxes, x0, y0, x1, y1):
    """Those of `items` whose box meets the given one, in their order."""
    k = np.nonzero((boxes[:, 2] >= x0) & (boxes[:, 0] <= x1)
                   & (boxes[:, 3] >= y0) & (boxes[:, 1] <= y1))[0]
    return [items[i] for i in k.tolist()]


def _inside_np(x, y, poly):
    xi, yi = poly[:, 0], poly[:, 1]
    xj, yj = np.roll(xi, 1), np.roll(yi, 1)
    m = (yi > y) != (yj > y)
    if not m.any():
        return False
    return bool(np.count_nonzero(
        x < (xj[m] - xi[m]) * (y - yi[m]) / (yj[m] - yi[m]) + xi[m]) % 2)


# ---------------------------------------------------------------------------
# the raster search
# ---------------------------------------------------------------------------
class _Win:
    def __init__(self, box, step, ax, ay):
        self.step = step
        self.x0 = ax + math.floor((box[0] - ax) / step) * step
        self.y0 = ay + math.floor((box[1] - ay) / step) * step
        self.nx = int(math.ceil((box[2] - self.x0) / step)) + 1
        self.ny = int(math.ceil((box[3] - self.y0) / step)) + 1
        self.xs = self.x0 + step * np.arange(self.nx)
        self.ys = self.y0 + step * np.arange(self.ny)

    def slab(self, x0, y0, x1, y1):
        """Index slices of the cells inside the box, or None."""
        s = self.step
        i0 = max(0, int(math.ceil((x0 - self.x0) / s - 1e-9)))
        i1 = min(self.nx, int(math.floor((x1 - self.x0) / s + 1e-9)) + 1)
        j0 = max(0, int(math.ceil((y0 - self.y0) / s - 1e-9)))
        j1 = min(self.ny, int(math.floor((y1 - self.y0) / s + 1e-9)) + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        return slice(j0, j1), slice(i0, i1)

    def inside(self, sl, poly):
        """Even-odd inside test of the slab's cells, by scanline."""
        P = np.asarray(poly, float)
        X, Y = self.xs[sl[1]], self.ys[sl[0]]
        x1, y1 = P[:, 0], P[:, 1]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        # Every crossing of an edge with a row flips the cells from it on.
        r, k = np.nonzero((y1 > Y[:, None]) != (y2 > Y[:, None]))
        xc = (x2[k] - x1[k]) * (Y[r] - y1[k]) / (y2[k] - y1[k]) + x1[k]
        nx = len(X) + 1
        flip = np.bincount(r * nx + np.searchsorted(X, xc, side='left'),
                           minlength=len(Y) * nx).reshape(len(Y), nx)
        return np.cumsum(flip, axis=1)[:, :-1] % 2 == 1

    def dist_polys(self, sl, cu):
        return cu.raster(self.x0, self.y0, self.step, sl[0].start, sl[0].stop,
                         sl[1].start, sl[1].stop)

    def stamp(self, T, V, items):
        """Lay `items` on the rasters, in order: ((x1, y1, x2, y2), reach, less,
        slack, copper or None, [(layer, under, kind, amount), ...]). A cell
        whose distance to the segment (or copper, the segment then being its
        box), less `less` and `slack`, is under `under` is shut (SHUT), costs
        `amount` more (ADD) or `amount` times what is missing (RAMP); the
        cells looked at reach `reach` past the box. Layer len(T) is V."""
        if items:
            shove_stamp(
                T, V, self.x0, self.y0, self.step,
                np.array([(*s, m, less, slack)
                          for s, m, less, slack, _, _ in items], float),
                np.array([(i, *op) for i, it in enumerate(items)
                          for op in it[5]], float).reshape(-1, 5),
                [it[4] for it in items]
                if any(it[4] is not None for it in items) else None,
                par.threads())


SHUT, ADD, RAMP = 0, 1, 2         # what an item does to a cell (_Win.stamp)


def _maps(bd: Board, net, win: _Win, walls):
    """(T, V): the cost factor of a track cell per layer and the cost of a via
    per cell, inf where the board forbids it."""
    R, nl = bd.rules, len(bd.layers)
    hws = [R.track(net, l) / 2 for l in range(nl)]      # per layer
    vr, dr = R.via(net)[0] / 2, R.via(net)[1] / 2
    T = np.ones((nl, win.ny, win.nx), np.float32)
    if R.route_layers is not None:       # a layer this run may not route on
        for l in range(nl):
            if l not in R.route_layers:
                T[l] = np.inf
    V = np.full((win.ny, win.nx), VIA_COST, np.float32)
    X0, Y0, X1, Y1 = win.xs[0], win.ys[0], win.xs[-1], win.ys[-1]
    S = 2e-4             # the raster must not be stricter than the exact test
    for o in bd.avoid:   # where KiCad refused this net's copper before
        if o.net != net:
            continue
        gx, gy = np.meshgrid(win.xs, win.ys)
        if isinstance(o, Via):
            V[np.hypot(gx - o.x, gy - o.y) < o.size / 2] = np.inf
            continue
        dx, dy = o.x2 - o.x1, o.y2 - o.y1
        t = np.clip(((gx - o.x1) * dx + (gy - o.y1) * dy)
                    / max(dx * dx + dy * dy, 1e-12), 0, 1)
        T[o.layer][np.hypot(gx - o.x1 - t * dx, gy - o.y1 - t * dy)
                   < o.w / 2] = np.inf

    def walled(o, x, y):
        return any(o.net == n and math.hypot(x - wx, y - wy) < wr
                   for n, wx, wy, wr in walls)

    def seg_walled(o):
        return any(o.net == n and _pt_seg(wx, wy, o.x1, o.y1, o.x2, o.y2) < wr
                   for n, wx, wy, wr in walls)
    # (every item of the board is asked for its reach here: remembered)
    clear, clear_all = {}, {}
    laid = []
    far = bd.wide + bd.most_asked(net) + max(vr, dr, *hws)
    far = X0 - far, Y0 - far, X1 + far, Y1 + far
    for o in bd.segs.within(*far):
        if o.net == net:
            continue
        ohw = o.w / 2
        c = clear.get((o.net, o.layer))
        if c is None:
            c = clear[o.net, o.layer] = R.clear(net, o.net, o.layer)
        nt = ohw + c + hws[o.layer] - S
        nv = ohw + max(c + vr, R.hole_clearance + dr) - S
        m = max(nt, nv)
        if max(o.x1, o.x2) + m < X0 or min(o.x1, o.x2) - m > X1 or \
                max(o.y1, o.y2) + m < Y0 or min(o.y1, o.y2) - m > Y1:
            continue
        l, k = o.layer, bd.price(o)
        if k is None or seg_walled(o):
            ops = [(l, nt, SHUT, 0), (nl, nv, SHUT, 0)]
        else:
            ops = [(l, nt, RAMP, k * RING_COST), (l, CORE_HALF, ADD, k * CORE_COST),
                   (nl, nv, ADD, k * VIA_HIT_COST),
                   (nl, ohw + vr, ADD, k * VIA_HIT_COST)]
        laid.append(((o.x1, o.y1, o.x2, o.y2), m, 0, 0, None, ops))
    for o in bd.vias.within(*far):
        same = o.net == net
        c = clear_all.get(o.net)
        if c is None:
            c = clear_all[o.net] = max(R.clear(net, o.net, l)
                                       for l in range(nl))
        nts = [max(o.size / 2 + c, o.drill / 2 + R.hole_clearance) + hw - S
               for hw in hws]
        nv = max(o.size / 2 + c + vr, o.drill / 2 + R.hole_clearance + vr,
                 o.size / 2 + R.hole_clearance + dr) - S
        nh = o.drill / 2 + dr + R.hole_to_hole - S
        m = max(*nts, nv, nh)
        if same:
            ops = [(nl, nh, SHUT, 0)]
        elif (k := bd.price(o)) is None or walled(o, o.x, o.y):
            ops = [(l, nt, SHUT, 0) for l, nt in enumerate(nts)]
            ops.append((nl, max(nv, nh), SHUT, 0))
        else:
            ops = [op for l, nt in enumerate(nts) for op in (
                (l, nt, RAMP, k * RING_COST),
                (l, o.size / 2, ADD, k * VIA_MOVE_COST))]
            ops += [(nl, max(nv, nh), ADD, 2 * k * VIA_HIT_COST),
                    (nl, o.size / 2 + vr, ADD, 3 * k * VIA_HIT_COST)]
        laid.append(((o.x, o.y, o.x, o.y), m, 0, 0, None, ops))
    for n, x1, y1, x2, y2, on in bd.lanes:   # the way out of a shut-in pad
        if n == net:
            continue
        for l in on:
            nt = R.track(n, l) / 2 + R.clear(net, n, l)
            laid.append(((x1, y1, x2, y2), nt + vr, 0, 0, None, [
                (l, nt + hws[l] - S, ADD, LANE_COST),
                (nl, nt + vr - S, ADD, LANE_COST * vr)]))
    win.stamp(T, V, laid)
    shut_t, shut_v = _fixed_map(bd, net, win, hws, vr, dr, S)
    T[shut_t] = np.inf
    V[shut_v] = np.inf
    return T, V


def _fixed_map(bd, net, win, hws, vr, dr, S):
    """(T, V) as masks: the cells pads, holes, the board edge and keep-outs
    forbid a track of `net` per layer and a via. Nothing a search does moves
    them and the tries of one pad ask for the same window again, so the last
    ones are kept."""
    key = (net, win.step, win.x0, win.y0, win.nx, win.ny)
    if key in bd.fixed_maps:
        return bd.fixed_maps[key]
    R, nl = bd.rules, len(bd.layers)
    hw = max(hws)        # how far to look
    X0, Y0, X1, Y1 = win.xs[0], win.ys[0], win.xs[-1], win.ys[-1]
    far = bd.most_asked(net) + max(vr, dr, hw) + bd.slack + 1e-6
    laid = []
    for p in _in_box(bd.pads, bd.pad_box, X0 - far, Y0 - far, X1 + far,
                     Y1 + far):
        same = p.net == net and p.net != 0
        c = max(p.clear, max((R.clear(net, p.net, l) for l in p.layers),
                             default=0.0))
        m = max(c, R.hole_clearance) + max(vr, hw) + p.slack
        if p.layers and same and not p.hole:
            laid.append((p.box, m, p.r, 0, p.cu, [(nl, vr - S, SHUT, 0)]))
        elif p.layers and not same:
            laid.append((p.box, m, p.r, p.slack, p.cu, [
                (l, c + hws[l] - S, SHUT, 0) for l in p.layers] + [
                (nl, max(c + vr, R.hole_clearance + dr) - S, SHUT, 0)]))
        if p.hole:
            hx, hy, hr = p.hole
            m = hr + max(p.hole_t + hw, p.hole_v + vr, R.hole_to_hole + dr)
            ops = [(nl, dr + R.hole_to_hole - S, SHUT, 0)]
            if not same:
                ops += [(l, p.hole_t + hws[l] - S, SHUT, 0) for l in range(nl)]
                ops.append((nl, p.hole_v + vr - S, SHUT, 0))
            laid.append(((hx, hy, hx, hy), m, hr, 0, None, ops))
    m = R.edge_clearance + max(vr, hw)
    far = m + 1e-6
    ops = [(l, R.edge_clearance + hws[l] - S, SHUT, 0) for l in range(nl)] \
        + [(nl, R.edge_clearance + vr - S, SHUT, 0)]
    laid += [(e, m, 0, 0, None, ops) for e in _in_box(
        bd.edges, bd.edge_box, X0 - far, Y0 - far, X1 + far, Y1 + far)]
    T, V = _shut(win, nl, laid)
    full = (slice(0, win.ny), slice(0, win.nx))
    if bd.outer:
        ok = np.zeros((win.ny, win.nx), bool)
        for r in bd.outer:
            ok |= win.inside(full, r)
        for r in bd.cutouts:
            ok &= ~win.inside(full, r)
        T[:, ~ok] = True
        V[~ok] = True
    for k in bd.keepouts:
        if not bd.binds(k, net):
            continue
        _, b, cu = bd.ring(k['polygon'])
        c = k.get('clearance', 0.0)
        m = c + max(vr, hw)
        sl = win.slab(b[0] - m, b[1] - m, b[2] + m, b[3] + m)
        if sl is None:
            continue
        d = win.dist_polys(sl, cu)
        on = [l for l in range(nl) if bd.layers[l] in k['layers']]
        if not k.get('tracks_allowed', True):
            for l in on:
                T[l][sl][d < c + hws[l]] = True
        if on and not k.get('vias_allowed', True):
            V[sl][d < c + vr] = True
    while len(bd.fixed_maps) >= FIXED_MAPS:
        del bd.fixed_maps[next(iter(bd.fixed_maps))]
    bd.fixed_maps[key] = T, V
    return T, V


def _shut(win, nl, laid):
    """(T, V) as masks: the cells the items `laid` (_Win.stamp) shut."""
    T = np.zeros((nl, win.ny, win.nx), np.float32)
    V = np.zeros((win.ny, win.nx), np.float32)
    win.stamp(T, V, laid)
    return T != 0, V != 0


def _copper_cells(bd, win, groups, T):
    """Mask of the cells that lie in the groups' own copper."""
    nl, laid = len(bd.layers), []
    for s in (s for g in groups for s in g['segs']):
        h = s.w / 2 - 0.005
        laid.append(((s.x1, s.y1, s.x2, s.y2), h, 0, 0, None,
                     [(s.layer, h, SHUT, 0)]))
    for v in (v for g in groups for v in g['vias']):
        h = v.size / 2 * 0.6
        laid.append(((v.x, v.y, v.x, v.y), h, 0, 0, None,
                     [(l, h, SHUT, 0) for l in range(nl)]))
    for p in (p for g in groups for p in g['pads']):
        # (a pad drawn as an outline: the cells on it or inside, at 0)
        under = -0.005 if p.r else math.ulp(0.0)
        laid.append((p.box, 0, p.r, 0, p.cu,
                     [(l, under, SHUT, 0) for l in p.layers]))
    return _shut(win, nl, laid)[0] & np.isfinite(T)


def _reach(bd, net):
    """How far outside its window a search of `net` can meet an item, from
    the item's copper."""
    if net not in bd.reach:
        R = bd.rules
        bd.reach[net] = 2 * EPS + max(R.track(net), *R.via(net)) \
            + bd.asks(net)
    return bd.reach[net]


def _search_key(bd, net, src, dst, box, walls, pour, at):
    """All a search reads that is not fixed for the board, as a digest: the
    window and its raster, the copper within reach of it in the order the
    costs are added up, what of it a wall holds, the groups' own copper, and
    where the net's copper was refused before."""
    m = _reach(bd, net)
    x0, y0, x1, y1 = box[0] - m, box[1] - m, box[2] + m, box[3] + m
    a = at or (src['pads'][0] if src['pads'] else None)
    side = {id(o): k for k, gs in ((1, dst), (2, [src])) for g in gs
            for o in g['segs'] + g['vias']}
    held = defaultdict(list)
    for n, wx, wy, wr in walls:
        held[n].append((wx, wy, wr))
    segs, vias = [], []
    far = x0 - bd.wide, y0 - bd.wide, x1 + bd.wide, y1 + bd.wide
    for o in bd.segs.within(*far):
        h = o.w / 2
        if (o.x1 + h < x0 and o.x2 + h < x0) or \
                (o.x1 - h > x1 and o.x2 - h > x1) or \
                (o.y1 + h < y0 and o.y2 + h < y0) or \
                (o.y1 - h > y1 and o.y2 - h > y1):
            continue
        segs.append((o.net, o.x1, o.y1, o.x2, o.y2, o.w, o.layer,
                     bd.price(o) or 0, o.net in held and any(
                         _pt_seg(wx, wy, o.x1, o.y1, o.x2, o.y2) < wr
                         for wx, wy, wr in held[o.net]),
                     side.get(id(o), 0)))
    for o in bd.vias.within(*far):
        h = max(o.size, o.drill) / 2
        if x0 <= o.x + h and o.x - h <= x1 and y0 <= o.y + h \
                and o.y - h <= y1:
            vias.append((o.net, o.x, o.y, o.size, o.drill,
                         bd.price(o) or 0, any(
                             math.hypot(o.x - wx, o.y - wy) < wr
                             for wx, wy, wr in held.get(o.net, ())),
                         side.get(id(o), 0)))
    pads = [sorted((p.x, p.y, *p.box, *p.layers) for g in gs
                   for p in g['pads']) for gs in ([src], dst)]
    shy = [(o.x, o.y, o.size) if isinstance(o, Via)
           else (o.x1, o.y1, o.x2, o.y2, o.w, o.layer)
           for o in bd.avoid if o.net == net]
    lanes = [k for k in bd.lanes if k[0] != net]
    h = hashlib.sha1(repr((net, *map(float, box), pour, a and (a.x, a.y),
                           len(segs), len(vias), pads, shy, lanes)).encode())
    h.update(np.array(segs, float).tobytes())
    h.update(np.array(vias, float).tobytes())
    return h.digest()


def _search(bd, net, src, dst, box, walls, pour=False, at=None):
    """_find_path, remembered: the tries of a pad, and the passes and orders
    of the stage, ask for the same search on the same copper many times."""
    key = _search_key(bd, net, src, dst, box, walls, pour, at)
    if key not in bd.paths:
        # (`stage` stands for what no search of one stage run sees change; the
        # pour's islands do, and `key` does not say them)
        bd.paths[key] = par.leaf(
            None if bd.stage is None else par.key_of(
                'shove path', bd.stage, key,
                [(l, len(p), np.asarray(p, float).tobytes())
                 for l, p in bd.pours.get(net) or ()] if pour else ''),
            lambda: _find_path(bd, net, src, dst, box, walls, pour, at),
            'a shove path')
    return bd.paths[key]


def _find_path(bd, net, src, dst, box, walls, pour=False, at=None):
    """The cheapest path from group `src` to any of the groups `dst` (or,
    `pour`, to a new via on the net's pour) as [('t', layer, [(x, y), ...]),
    ('v', x, y), ...], or None. The raster runs through the centre of the pad
    `at` (default: the first of `src`)."""
    nl = len(bd.layers)
    side = max(box[2] - box[0], box[3] - box[1])
    step = STEP_FINE if side <= FINE_WINDOW else STEP
    while (box[2] - box[0]) * (box[3] - box[1]) / step ** 2 * (nl + 1) \
            > MAX_NODES:
        step *= 2
    a = at or (src['pads'][0] if src['pads'] else None)
    win = _Win(box, step, a.x if a else 0.0, a.y if a else 0.0)
    T, V = _maps(bd, net, win, walls)
    A = _copper_cells(bd, win, [src], T)
    Bm = _copper_cells(bd, win, dst, T) & ~A
    land = np.zeros((win.ny, win.nx), bool)
    if pour:
        for layer, poly in bd.pours.get(net) or ():
            sl = win.slab(poly[:, 0].min(), poly[:, 1].min(),
                          poly[:, 0].max(), poly[:, 1].max())
            if sl is not None:
                land[sl] |= win.inside(sl, poly)
        land &= np.isfinite(V)
    if not A.any() or not (Bm.any() or land.any()):
        return None
    n = win.ny * win.nx
    asked = {}                    # steps the exact check was asked about
    refused = set()
    for turn in range(MAX_REFUSED + 1):
        nodes = shove_search(T, V, A, Bm, land, step, list(refused))
        if nodes is None:
            return None
        bad = _refused(bd, net, win, nodes, asked)
        if not bad:
            break
        if turn == MAX_REFUSED:
            return None
        refused |= bad
    out, run, layer = [], [], None
    for k in nodes:
        l, rest = divmod(k, n)
        x, y = win.xs[rest % win.nx], win.ys[rest // win.nx]
        if l == nl:
            if len(run) > 1:
                out.append(('t', layer, _corners(run)))
            out.append(('v', float(x), float(y)))
            run, layer = [], None
        elif l != layer:
            if len(run) > 1:
                out.append(('t', layer, _corners(run)))
            run, layer = [(float(x), float(y))], l
        else:
            run.append((float(x), float(y)))
    if len(run) > 1:
        out.append(('t', layer, _corners(run)))
    return out


def _refused(bd, net, win, nodes, asked):
    """The steps of the path `nodes` the exact check refuses for a fixed
    thing, and those beside them it refuses too, as (lower node, higher node).
    The raster tests the cells; the step between two free cells still cuts the
    corner of a round clearance. `asked` caches the answers."""
    R, nl = bd.rules, len(bd.layers)
    n = win.nx * win.ny

    def at(k):
        l, rest = divmod(k, n)
        return l, float(win.xs[rest % win.nx]), float(win.ys[rest // win.nx])

    def solid(u, v, bd=bd):
        key = (min(u, v), max(u, v))
        if key not in asked:
            (lu, xu, yu), (lv, xv, yv) = at(u), at(v)
            it = Via(net, xu, yu, *R.via(net)) if nl in (lu, lv) else \
                Seg(net, xu, yu, xv, yv, R.track(net, lu), lu)
            asked[key] = any(o is None or bd.price(o) is None
                             for o in bd.conflicts(it))
        return asked[key]

    # Whole straight runs first: most paths pass, and pass in a few tests.
    runs, i = [], 0
    while i + 1 < len(nodes):
        j, d = i + 1, nodes[i + 1] - nodes[i]
        if nodes[i] // n < nl and nodes[i + 1] // n < nl:
            while j + 1 < len(nodes) and nodes[j + 1] - nodes[j] == d:
                j += 1
        runs.append((i, j))
        i = j
    bad = set()
    for i, j in runs:
        if not solid(nodes[i], nodes[j]):
            continue
        (_, xi, yi), (_, xj, yj) = at(nodes[i]), at(nodes[j])
        m = max(R.track(net), *R.via(net)) + 3 * win.step
        here = bd.part(net, min(xi, xj) - m, min(yi, yj) - m,
                       max(xi, xj) + m, max(yi, yj) + m)
        for u, v in zip(nodes[i:j], nodes[i + 1:j + 1]):
            if not solid(u, v, here):
                continue
            bad.add((min(u, v), max(u, v)))
            if nl in (u // n, v // n):
                continue
            for dy in range(-2, 3):          # the same step, moved aside
                for dx in range(-2, 3):
                    a, b = u + dy * win.nx + dx, v + dy * win.nx + dx
                    if all(0 <= k < nl * n
                           and k // n == u // n
                           and abs(k % n % win.nx - o % n % win.nx) == abs(dx)
                           for k, o in ((a, u), (b, v))) and \
                            solid(a, b, here):
                        bad.add((min(a, b), max(a, b)))
    return bad


def _corners(pts):
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        if abs((b[0] - a[0]) * (c[1] - b[1])
               - (b[1] - a[1]) * (c[0] - b[0])) > 1e-9:
            out.append(b)
    out.append(pts[-1])
    return out


# ---------------------------------------------------------------------------
# laying, cutting, joining again
# ---------------------------------------------------------------------------
def _box_of(groups):
    xs, ys = [], []
    for g in groups:
        for s in g['segs']:
            xs += [s.x1, s.x2]
            ys += [s.y1, s.y2]
        for o in g['vias'] + g['pads']:
            xs.append(o.x)
            ys.append(o.y)
    return min(xs), min(ys), max(xs), max(ys)


def _points(g):
    pts = [(o.x, o.y) for o in g['vias'] + g['pads']]
    for s in g['segs']:
        pts += [(s.x1, s.y1), (s.x2, s.y2)]
    return pts


def _gap_box(a, others, margin):
    """The window round the closest approach of `a` to the other groups and
    round all of `a`'s open neighbourhood."""
    A = np.array(_points(a))
    best = None
    for g in others:
        B = np.array(_points(g))
        d = np.hypot(A[:, None, 0] - B[None, :, 0],
                     A[:, None, 1] - B[None, :, 1])
        k = np.unravel_index(np.argmin(d), d.shape)
        if best is None or d[k] < best[0]:
            best = (d[k], A[k[0]], B[k[1]])
    _d, p, q = best
    return (min(p[0], q[0]) - margin, min(p[1], q[1]) - margin,
            max(p[0], q[0]) + margin, max(p[1], q[1]) + margin)


def _lay(bd, net, path):
    """Add the path to the board as frozen copper; the new items."""
    R, new = bd.rules, []
    for op in path:
        if op[0] == 'v':
            new.append(Via(net, op[1], op[2], *R.via(net), new=True))
        else:
            for a, b in zip(op[2], op[2][1:]):
                new.append(Seg(net, *a, *b, R.track(net, op[1]), op[1],
                               new=True))
    bd.segs += [o for o in new if isinstance(o, Seg)]
    bd.vias += [o for o in new if isinstance(o, Via)]
    return new


def _tie(bd, net, path, groups):
    """A path may end anywhere in the copper of the group it meets. Where that
    is a track or a via, run the end on to its centre line, and in a pad to the
    pad's centre: copper that only overlaps is a joint the connectivity checks
    do not count."""
    new = []
    for op, k in ((path[0], 0), (path[-1], -1)):
        lay = None if op[0] == 'v' else op[1]
        x, y = op[1:3] if op[0] == 'v' else op[2][k]
        w = bd.rules.track(net, lay)
        best = None
        for g in groups:
            pad = next((p for p in g['pads'] if lay in p.layers
                        and _in_pad(p, x, y, w / 2)), None)
            if pad is not None:
                # To the pad's centre: a lookup that takes one piece of
                # copper per pad misses a second track ending at its edge.
                best = (math.hypot(x - pad.x, y - pad.y), pad.x, pad.y, lay) \
                    if _in_pad(pad, pad.x, pad.y) else None
                break
            for v in g['vias']:
                d = math.hypot(x - v.x, y - v.y)
                if d < v.size / 2 and (best is None or d < best[0]):
                    best = (d, v.x, v.y, lay)
            for s in g['segs']:
                if lay is not None and s.layer != lay:
                    continue
                d = _pt_seg(x, y, s.x1, s.y1, s.x2, s.y2)
                if d < s.w / 2 and (best is None or d < best[0]):
                    best = (d, *_foot(x, y, s), s.layer, s)
        if best and best[0] > 1e-4 and best[3] is not None:
            ends, w = [best[1:3]], bd.rules.track(net, best[3])
            if len(best) > 4:
                ends.insert(0, _joint(x, y, best[4], w))
            for to in ends:
                t = Seg(net, x, y, *to, w, best[3], new=True)
                if not bd.conflicts(t):
                    new.append(t)
                    break
    bd.segs += new
    return new


def _in_pad(p, x, y, reach=0.0):
    """Whether (x, y) is in the pad's copper, or within `reach` of it."""
    if any(len(q) > 2 and _inside_np(x, y, np.asarray(q, float))
           for q in p.polys):
        return True
    return any(_pt_seg(x, y, *q[i], *q[(i + 1) % len(q)]) < p.r + reach
               for q in p.polys for i in range(len(q)))


def _foot(x, y, s):
    """The point of the centre line of `s` nearest (x, y)."""
    dx, dy = s.x2 - s.x1, s.y2 - s.y1
    d2 = dx * dx + dy * dy
    t = 0.0 if d2 == 0 else max(0.0, min(1.0, (
        (x - s.x1) * dx + (y - s.y1) * dy) / d2))
    return s.x1 + t * dx, s.y1 + t * dy


def _joint(x, y, s, w):
    """Where a track of width `w` ending at (x, y) joins `s`: its foot on the
    centre line, or the end of `s` where that is within `w` of the foot --
    beside an end it would leave two ends that overlap and do not meet."""
    fx, fy = _foot(x, y, s)
    d, ex, ey = min((math.hypot(fx - a, fy - b), a, b)
                    for a, b in ((s.x1, s.y1), (s.x2, s.y2)))
    return (ex, ey) if d < w else (fx, fy)


def _cut(bd, item, hits):
    """Take out of the board the parts of `hits` within CUT_REACH of `item`;
    the nets that lost copper. A track keeps what lies further away."""
    nets = set()
    if isinstance(item, Via):
        s = (item.x, item.y, item.x, item.y)
    else:
        s = (item.x1, item.y1, item.x2, item.y2)
    for o in hits:
        nets.add(o.net)
        if isinstance(o, Via):
            bd.vias.remove(o)
            continue
        # The parts of the track further than CUT_REACH from the item stay.
        L = o.length()
        n = max(1, int(L / 0.05))
        far = [_pt_seg(o.x1 + (o.x2 - o.x1) * i / n,
                       o.y1 + (o.y2 - o.y1) * i / n, *s) > CUT_REACH
               for i in range(n + 1)]
        bd.segs.remove(o)
        i = 0
        while i <= n:
            if not far[i]:
                i += 1
                continue
            j = i
            while j < n and far[j + 1]:
                j += 1
            if (j - i) * L / n > 0.1:
                p = [o.x1 + (o.x2 - o.x1) * i / n,
                     o.y1 + (o.y2 - o.y1) * i / n]
                q = [o.x1 + (o.x2 - o.x1) * j / n,
                     o.y1 + (o.y2 - o.y1) * j / n]
                bd.segs.append(Seg(o.net, *p, *q, o.w, o.layer, o.locked,
                                   None))
            i = j + 1
    return nets


def _lane(p):
    """The way straight out of the pad `p`, both ways along its long side, as
    (net, x1, y1, x2, y2, layers), or None for a pad about as wide as long."""
    q = np.array([v for poly in p.polys for v in poly], float)
    c = q - (p.x, p.y)
    if len(q) < 3:
        ax = q[-1] - q[0]
    else:
        ax = max((np.subtract(poly[(i + 1) % len(poly)], poly[i])
                  for poly in p.polys for i in range(len(poly))),
                 key=lambda e: math.hypot(*e))
    n = math.hypot(*ax)
    if n < EPS:
        return None
    ax = ax / n
    along = float(np.abs(c @ ax).max()) + p.r
    across = float(np.abs(c @ (-ax[1], ax[0])).max()) + p.r
    if along < 1.5 * across:
        return None
    k = along + CUT_REACH
    return (p.net, *(round(float(v), 6) for v in (
        p.x - k * ax[0], p.y - k * ax[1], p.x + k * ax[0], p.y + k * ax[1])),
        tuple(sorted(p.layers)))


def _useful(g):
    """A group worth joining: it holds a pad, or enough track to keep."""
    return bool(g['pads']) or sum(s.length() for s in g['segs']) >= KEEP_PIECE


def _pour_near(bd, net, pts):
    """The point of the net's pour outline nearest to any of `pts`."""
    best = None
    for _layer, poly in bd.pours.get(net) or ():
        a, d = poly, np.roll(poly, -1, 0) - poly
        for p in pts:
            t = np.clip(((p - a) * d).sum(1)
                        / np.maximum((d * d).sum(1), 1e-12), 0, 1)
            q = a + d * t[:, None]
            r = np.hypot(*(q - p).T)
            k = int(np.argmin(r))
            if best is None or r[k] < best[0]:
                best = r[k], q[k]
    return best and (float(best[1][0]), float(best[1][1]))


def _join(bd, net, walls, before=None, pads=None, log=None):
    """Join the net's groups. `pads`: the pads of the open connection to
    close (a target); None = every group that `before` (a map pad id -> group
    number) held together. New items, or None when a join has no path."""
    laid = []
    for _ in range(bd.parts):
        gs = bd.groups(net)
        live = [g for g in gs if _useful(g) or g['pour']]
        for g in gs:                 # copper that leads nowhere any more
            if not any(g is h for h in live) and before is not None and \
                    not any(o.locked for o in g['segs'] + g['vias']):
                for s in g['segs']:
                    bd.segs.remove(s)
                for v in g['vias']:
                    bd.vias.remove(v)
        a = None
        if pads is not None:
            for g in live:
                if any(p in pads for p in g['pads']):
                    rest = [h for h in live if h is not g]
                    if g['pour'] or not rest:
                        continue
                    a = g
                    break
            if a is not None and bd.pours.get(net):
                rest = [h for h in rest if h['pour']]
        else:
            # Groups that were one before the cut and are not any more.
            fam = defaultdict(list)
            for g in live:
                ks = {before.get(id(p)) for p in g['pads']} - {None}
                if g['pour']:
                    ks.add('pour')
                for k in ks or {'loose'}:
                    fam[k].append(g)
            if bd.pours.get(net):
                loose = [g for g in live if not g['pour'] and any(
                    before.get(id(p)) == 'pour' for p in g['pads'])]
                if loose:
                    a, rest = loose[0], [h for h in live if h['pour']]
            if a is None:
                for k, v in fam.items():
                    v = [g for i, g in enumerate(v)
                         if not any(g is h for h in v[:i])]
                    if len(v) > 1 and k != 'pour':
                        a = min(v, key=lambda g: len(_points(g)))
                        rest = [h for h in live if h is not a]
                        break
                    if k == 'loose' and len(live) > 1:
                        a = v[0]
                        rest = [h for h in live if h is not a]
                        break
        if a is None:
            return laid
        pour = bool(bd.pours.get(net))
        path = None
        for m in (MARGIN / 2, MARGIN) if before is not None else (MARGIN,):
            box = _gap_box(a, rest, m) if rest else _box_of([a])
            if pour:
                ax = [(p.x, p.y) for p in a['pads']] or _points(a)
                box = (min(x for x, _ in ax) - m, min(y for _, y in ax) - m,
                       max(x for x, _ in ax) + m, max(y for _, y in ax) + m)
            path = _search(bd, net, a, rest, box, walls, pour)
            if path:
                break
            # The pour may begin beyond that window: up to its nearest edge.
            q = _pour_near(bd, net, ax) if pour and pads else None
            if q and not (box[0] <= q[0] <= box[2]
                          and box[1] <= q[1] <= box[3]):
                path = _search(bd, net, a, rest, (
                    min(box[0], q[0] - m), min(box[1], q[1] - m),
                    max(box[2], q[0] + m), max(box[3], q[1] + m)), walls, pour)
                if path:
                    break
            # A pad of a fine row is left along its centre line or not at
            # all, and the raster need not run through one at the far end.
            far = [] if pour or not pads else [
                p for g in rest for p in g['pads']
                if box[0] <= p.x <= box[2] and box[1] <= p.y <= box[3]]
            if far:
                n = a['pads'][0]
                path = _search(bd, net, a, rest, box, walls, at=min(
                    far, key=lambda p: math.hypot(p.x - n.x, p.y - n.y)))
                if path:
                    break
        if not path:
            bd.stuck = list(a['pads'])
            return None
        laid += _lay(bd, net, path) + _tie(bd, net, path, [a] + rest)
        if pads is not None and not pour and len(live) <= 2:
            return laid
    return laid


def close(bd: Board, net, pads, name=str, log=print, max_tries=MAX_TRIES):
    """Close the open connection of `net` at `pads` (PadCu objects). True =
    the board list holds the change; False = it is as it was.

    The nets moved out of the way are joined again in the order they were cut,
    a wall keeping the next try's copper off the place where one found no way.
    When that ends without a way, the tries start over with the net that found
    none joined ahead of the others and the way straight out of its pad dear
    to them (`_lane`): in a fine row the first net back may lie straight across
    its neighbour's only exit."""
    for lead in (None, []):
        try:
            ok, order = _close(bd, net, pads, name, log, max_tries, lead)
        finally:
            bd.lanes, bd.cuts = [], None
        if ok:
            return True
        if not order:
            break
    log(f"  Shove escape: {name(net)} at {', '.join(p.ref for p in pads)}: "
        f"no way found; board unchanged")
    return False


def _close(bd: Board, net, pads, name, log, max_tries, lead):
    """One round of tries of `close`. `lead`: None = the moved nets are joined
    in the order they were cut; a list = the nets in it go first, and one that
    finds no way is put at its head, and the way out of its pad marked, before
    a wall is tried. (closed, True when
    a moved net found no way behind another one: the order may matter)."""
    order = False
    tried = set()
    start = bd.snapshot()
    if bd.joins:                     # (kept from try to try: what was fought
        bd.cuts = Counter()          #  over in one is dear in the next)
    walls: List[Tuple[int, float, float, float]] = []
    for attempt in range(bd.tries or max_tries):
        moved: List[int] = []
        widths = {}
        queue = [(net, None)]
        joins, fail = 0, None
        cut_at: Dict[int, Tuple[float, float]] = {}
        first: Dict[int, dict] = {}      # what held together before any cut
        while queue and fail is None:
            m, before = queue.pop(min(
                range(len(queue)), key=lambda i: lead.index(queue[i][0])
                if queue[i][0] in lead else len(lead)) if lead else 0)
            joins += 1
            if joins > (bd.joins or MAX_JOINS):
                fail = (m, 'too many nets to move')
                break
            laid = _join(bd, m, walls, before, pads if before is None else None)
            if laid is None:
                fail = (m, 'no path')
                break
            if before is None and not laid:
                fail = (m, 'nothing to join')
                break
            hit_by = defaultdict(list)
            for it in laid:
                for o in bd.conflicts(it):
                    if o is None:
                        fail = (m, 'raster path fails the exact check')
                        break
                    if bd.price(o) is None:
                        fail = (m, f'meets fixed copper of {name(o.net)}')
                        break
                    hit_by[o.net].append((it, o))
                if fail:
                    break
            if fail:
                break
            for v, hits in hit_by.items():
                bf = _family(bd, v)
                if bd.cuts is not None:
                    bd.cuts[v] += 1
                if v not in widths and v != net:       # as wide as what is cut away
                    widths[v] = _cut_widths(bd, v, hits)
                for it, _o in hits:
                    x, y = (it.x, it.y) if isinstance(it, Via) else (
                        (it.x1 + it.x2) / 2, (it.y1 + it.y2) / 2)
                    cut_at.setdefault(v, (x, y))
                    now = [o for o in bd.conflicts(it, True) if o.net == v]
                    _cut(bd, it, now)
                if v not in moved and v != net:
                    moved.append(v)
                    first[v] = bf
                for i, (q, b) in enumerate(queue):
                    if q == v:        # cut twice before it was joined again
                        bf = b
                        queue.pop(i)
                        break
                queue.append((v, bf))
        if fail is None:
            for m in [net] + moved:
                _prune(bd, m)
                _weld(bd, m)
            split = [m for m in moved if not _whole(bd, m, first[m])]
            if split or not _joined(bd, net, pads):
                fail = (split[0] if split else net, 'came apart on clean-up')
        if fail is None:
            _widen(bd, widths)
            bd.moved = list(moved)
            log(f"  Shove escape: {name(net)} closed at "
                f"{', '.join(p.ref for p in pads)}, moving "
                f"{', '.join(name(v) for v in moved) or 'nothing'} "
                f"(attempt {attempt + 1}"
                f"{', order changed' if lead else ''})")
            return True, order
        bd.restore(start)
        who = fail[0]
        log(f"    shove try {attempt + 1}: {name(who)} {fail[1]}"
            + (f" after cuts of {', '.join(name(v) for v in moved)}"
               if moved else ''))
        if bd.cuts is not None and fail[1] == 'too many nets to move':
            continue
        if who == net or who not in cut_at:
            break
        if fail[1] == 'no path' and len(moved) > 1:
            order = True
            if lead is not None:
                lead = [who] + [v for v in lead if v != who]
                for k in map(_lane, bd.stuck):
                    if k and k not in bd.lanes:
                        bd.lanes.append(k)
                state = tuple(lead), len(bd.lanes)
                if state not in tried:
                    tried.add(state)
                    continue
        walls.append((who, *cut_at[who], 0.4 + 0.2 * attempt))
    return False, order


def _walk_try(bd, state, seed, pen):
    """One try of `walk` from `state` on the board bd, which it changes:
    (score, why it ended, joins, (state, board) to go on from). Score -1: all
    is joined. Else the score of the best moment only one net was waiting, by
    how often the walk has stood on that net (`pen`) and by lot; None: there
    was no such moment. (Joined: the widths for _widen come last. It changes
    tracks where they lie, which other tries of the step share.) All it draws comes from `seed`."""
    rnd = random.Random(f'{seed}')
    most = defaults.SHOVE_WALK_NOISE
    base = {}

    def _base(net):
        # (by the net's own name in the lot: a search answered from memory
        # asks for no price, and must not shift the prices of the others)
        if net not in base:
            base[net] = random.Random(f'{seed}/{net}').uniform(1 / most, most)
        return base[net]
    bd.base, bd.cuts, bd.lanes = _base, Counter(), []
    net, pads = state['target']
    queue, moved = [state['open']], list(state['moved'])
    first, widths = dict(state['first']), dict(state['widths'])
    best = score = None
    n = 0
    while queue:
        if len(queue) > defaults.SHOVE_WALK_WAITING:
            return score, 'too many nets wait', n, best
        m, before = queue.pop(rnd.randrange(len(queue)) if rnd.random()
                              < defaults.SHOVE_WALK_DRAW else 0)
        n += 1
        if n > min(defaults.SHOVE_WALK_JOINS,
                   defaults.SHOVE_WALK_JOINS_PER_NET * (1 + len(moved))):
            return score, 'too many nets to move', n, best
        laid = _join(bd, m, [], before, pads if before is None else None)
        if not laid and (laid is None or before is None):
            return score, 'no path', n, best
        hit_by = defaultdict(list)
        for it in laid:
            for o in bd.conflicts(it):
                if o is None or bd.price(o) is None:
                    return score, 'meets what may not move', n, best
                hit_by[o.net].append((it, o))
        for v, hits in hit_by.items():
            bf = _family(bd, v)
            bd.cuts[v] += 1
            if v not in widths and v != net:
                widths[v] = _cut_widths(bd, v, hits)
            for it, _o in hits:
                _cut(bd, it, [o for o in bd.conflicts(it, True)
                              if o.net == v])
            if v not in moved and v != net:
                moved.append(v)
                first[v] = bf
            for i, (q, b) in enumerate(queue):
                if q == v:            # cut twice before it was joined again
                    bf = b
                    queue.pop(i)
                    break
            queue.append((v, bf))
        if len(queue) == 1:
            s = pen[queue[0][0]] + rnd.random()
            if score is None or s < score:
                score, best = s, (dict(
                    target=state['target'], open=queue[0], moved=list(moved),
                    first=dict(first), widths=dict(widths)), bd.snapshot())
    for m in [net] + moved:
        _prune(bd, m)
        _weld(bd, m)
    if not all(_whole(bd, m, first[m]) for m in moved) \
            or not _joined(bd, net, pads):
        return score, 'came apart on clean-up', n, best
    bd.moved = moved
    return -1, 'closed', n, widths


def walk(bd: Board, net, pads, steps, tag=0, name=str, log=print):
    """Close the open connection of `net` at `pads` where `close` finds no
    way. Each step makes a batch of tries from the same board, each with other
    prices and another order of the nets that wait. A try ends as `close`'s
    do; but where none joins everything, the walk goes on from the board of
    the one that came down to a single net waiting, with that net to join: the
    open connection moves over the board until it stands where there is room.
    Which net it moves to: the one it stood on least so far. Closed = the
    board holds the change; else it is as it was.

    The lots are drawn from `tag`, the step and the try, so that the same
    board gives the same copper; the tries of a step do not see each other, so
    they run side by side. A step after the first makes no more tries than
    there are nets its tries have cut. The walk ends early when it has stood
    SHOVE_WALK_VISITS times on each net its tries have cut: it only goes round,
    as on a board of few nets.
    Returns (closed, steps taken, True when it ended so)."""
    start = bd.snapshot()
    paths, stage, parts = bd.paths, bd.stage, bd.parts
    state = dict(target=(net, pads), open=(net, None), moved=[], first={},
                 widths={})
    pen, done, ends, met = Counter(), False, Counter(), {net}

    def _one(seed):
        """(score, why, joins, searches, nets cut) of a try; the board as it
        was."""
        snap = bd.snapshot()
        # (the searches of a try are its own: no other asks for them again)
        bd.paths, bd.stage = {}, None
        try:
            score, why, n, _best = _walk_try(bd, state, seed, pen)
            return (score, why, n, None if score is None else bd.paths,
                    sorted(bd.cuts))
        finally:
            bd.restore(snap)
            bd.paths, bd.stage = paths, stage

    def _round():
        return min(pen[v] for v in met) >= defaults.SHOVE_WALK_VISITS
    try:
        bd.parts = defaults.SHOVE_WALK_PARTS
        for step in range(steps):
            here = None if stage is None else par.key_of(
                'shove walk', stage, net, tag, step, _copper(bd))
            got = []
            # (few nets to move: few tries that differ)
            many = min(defaults.SHOVE_WALK_BATCH,
                       len(met) if step else defaults.SHOVE_WALK_BATCH)
            for k in par.spread(range(many)):
                seed = f'{net}/{tag}/{step}/{k}'
                got.append((par.leaf(
                    here and par.key_of(here, k), lambda: _one(seed),
                    'a shove walk'), seed))
            ends.update(g[1] for g, _s in got)
            met.update(v for g, _s in got for v in g[4])
            some = [(g[0], k) for k, (g, _s) in enumerate(got)
                    if g[0] is not None]
            stood = state['open'][0]
            if not some:
                pen[stood] += 1
                if _round():
                    break
                continue
            (_score, _why, n, bd.paths, _cut_nets), seed = got[min(some)[1]]
            bd.stage = None
            score, _why, n, best = _walk_try(bd, state, seed, pen)
            pen[stood] += 1
            bd.paths, bd.stage = paths, stage
            if score == -1:
                done = True
                _widen(bd, best)
                log(f"  Shove escape: {name(net)} closed at "
                    f"{', '.join(p.ref for p in pads)}, moving "
                    f"{', '.join(name(v) for v in bd.moved) or 'nothing'} "
                    f"(walk, step {step + 1})")
                return True, step + 1, False
            state, snap = best
            bd.restore(snap)
            log(f"    shove walk {step + 1}: {name(stood)} -> "
                f"{name(state['open'][0])}, {len(state['moved'])} moved")
            if _round():
                break
        log(f"  Shove escape: {name(net)} at "
            f"{', '.join(p.ref for p in pads)}: the walk ends open after "
            f"{step + 1} steps ("
            + ', '.join(f'{v} {k}' for k, v in sorted(ends.items())) + ')')
        return False, step + 1, _round()
    finally:
        bd.base, bd.cuts, bd.lanes, bd.parts = None, None, [], parts
        bd.paths, bd.stage = paths, stage
        if not done:
            bd.restore(start)


def _copper(bd):
    """A digest of the copper on the board bd."""
    return hashlib.sha1(repr((
        [(s.net, s.x1, s.y1, s.x2, s.y2, s.w, s.layer, s.new)
         for s in bd.segs],
        [(v.net, v.x, v.y, v.size, v.drill, v.new) for v in bd.vias],
    )).encode()).digest()


def _cut_widths(bd, net, hits):
    """{layer: widest track of `net` in `hits`, None: the widest of all}: as
    wide as this its new tracks are to be."""
    cut = [(o.layer, o.w) for _i, o in hits if isinstance(o, Seg)]
    out = {l: max(w for k, w in cut if k == l) for l, _w in cut}
    out[None] = max((w for _l, w in cut), default=bd.rules.track(net))
    return out


def _family(bd, net):
    """{id(pad): group} of the net now -- what a join must bring back."""
    out = {}
    for i, g in enumerate(bd.groups(net)):
        for p in g['pads']:
            out[id(p)] = 'pour' if g['pour'] else i
    return out


def _whole(bd, net, before):
    """True when all pads that were one group in `before` still are."""
    now, seen = _family(bd, net), {}
    return all(seen.setdefault(g, now.get(p)) == now.get(p)
               for p, g in before.items()) and all(
        now.get(p) == 'pour' for p, g in before.items() if g == 'pour')


def _joined(bd, net, pads):
    """True when the target pads are on the pour, or on a net that has none,
    not left in a group of their own."""
    gs = [g for g in bd.groups(net) if g['pads']]
    mine = [g for g in gs if any(p in pads for p in g['pads'])]
    if bd.pours.get(net):
        return all(g['pour'] for g in mine)
    return len(gs) == 1


def _prune(bd, net):
    """Take away the loose ends the cuts left on pieces of the net: a track
    end that touches nothing goes back to the last thing it touches."""
    for _ in range(40):
        mine = bd.segs.of(net)
        vias = bd.vias.of(net)
        pads = [p for p in bd.pads if p.net == net]
        isl = bd.pours.get(net) or []
        done = True
        for s in mine:
            if s.orig is not None or s.locked:
                continue
            for x, y, ox, oy in ((s.x1, s.y1, s.x2, s.y2),
                                 (s.x2, s.y2, s.x1, s.y1)):
                pt = (x, y, x, y)
                if any(o is not s and o.layer == s.layer and _pt_seg(
                        x, y, o.x1, o.y1, o.x2, o.y2) < (o.w + s.w) / 2 - EPS
                        for o in mine):
                    continue
                if any(math.hypot(v.x - x, v.y - y) < (v.size + s.w) / 2 - EPS
                       for v in vias) or \
                        any(s.layer in p.layers and p.cu.seg(pt)
                            - p.r < s.w / 2 - EPS for p in pads) or \
                        any(l == s.layer and _inside_np(x, y, poly)
                            for l, poly in isl):
                    continue
                # loose: back to the nearest join along the track
                L = s.length()
                ts = []
                for o in mine:
                    if o is s or o.layer != s.layer:
                        continue
                    for px, py in ((o.x1, o.y1), (o.x2, o.y2)):
                        if L and _pt_seg(px, py, s.x1, s.y1, s.x2, s.y2) \
                                < (s.w + o.w) / 2 - EPS:
                            ts.append(max(0.0, ((px - x) * (ox - x)
                                                + (py - y) * (oy - y)) / L))
                for o in vias:
                    if L and _pt_seg(o.x, o.y, s.x1, s.y1, s.x2, s.y2) \
                            < (o.size + s.w) / 2 - EPS:
                        ts.append(max(0.0, ((o.x - x) * (ox - x)
                                            + (o.y - y) * (oy - y)) / L))
                t = min(ts, default=None)
                if t is not None and t <= 1e-6:
                    continue             # met on the round cap of this end
                bd.segs.remove(s)
                if t is not None and t < L - 1e-6:
                    bd.segs.append(Seg(net, x + (ox - x) * t / L,
                                       y + (oy - y) * t / L, ox, oy, s.w,
                                       s.layer, new=s.new))
                done = False
                break
            if not done:
                break
        if done:
            return


def drop_loose(bd, nets):
    """Take out the copper of `nets` that is on no pad and on no part of the
    pour any more: what a cut left of a stitching via and its track. True when
    there was any."""
    n = 0
    for net in nets:
        for g in bd.groups(net):
            if g['pour'] or g['pads'] or any(
                    o.locked for o in g['segs'] + g['vias']):
                continue
            for s in g['segs']:
                bd.segs.remove(s)
            for v in g['vias']:
                bd.vias.remove(v)
            n += 1
    return n > 0


def _same_run(s, o):
    """True when track `o` already covers `s`: the same two ends and layer,
    at least as wide."""
    return o.layer == s.layer and o.w >= s.w - 1e-6 and any(
        max(abs(s.x1 - a), abs(s.y1 - b), abs(s.x2 - c), abs(s.y2 - d)) < 1e-4
        for a, b, c, d in ((o.x1, o.y1, o.x2, o.y2),
                           (o.x2, o.y2, o.x1, o.y1)))


def _weld(bd, net):
    """Run each loose end of the net's new track on to the track end it only
    overlaps: round caps that touch carry current but are no joint to the
    connectivity checks."""
    mine = bd.segs.of(net)
    ends = {}       # track end -> what it hangs together with, end on end

    def at(x, y, layer):
        k = round(x, 4), round(y, 4), layer
        while ends.setdefault(k, k) != k:
            k = ends[k]
        return k
    for s in mine:
        ends[at(s.x1, s.y1, s.layer)] = at(s.x2, s.y2, s.layer)
    for v in bd.vias.of(net):
        for l in range(1, len(bd.layers)):
            ends[at(v.x, v.y, l)] = at(v.x, v.y, 0)
    # (which tracks come near enough to an end at all, asked of all at once)
    M = np.array([(s.x1, s.y1, s.x2 - s.x1, s.y2 - s.y1, s.w, s.layer)
                  for s in mine], float).reshape(-1, 6).T
    d2 = M[2] ** 2 + M[3] ** 2
    d2[d2 == 0] = 1.0
    for s in mine:
        for x, y in ((s.x1, s.y1), (s.x2, s.y2)):
            best = None
            t = np.clip(((x - M[0]) * M[2] + (y - M[1]) * M[3]) / d2, 0, 1)
            close_by = np.nonzero(
                (M[5] == s.layer)
                & (np.hypot(M[0] + t * M[2] - x, M[1] + t * M[3] - y)
                   < (s.w + M[4]) / 2 + 1e-6))[0].tolist()
            for o in map(mine.__getitem__, close_by):
                # (never its own next piece, which may well be the nearest)
                if o is s or o.layer != s.layer or \
                        at(o.x1, o.y1, o.layer) == at(x, y, s.layer):
                    continue
                d = math.dist((x, y), _foot(x, y, o))
                # (at the same distance the one it meets end to end)
                e = min(math.dist((x, y), (o.x1, o.y1)),
                        math.dist((x, y), (o.x2, o.y2)))
                if d < (s.w + o.w) / 2 and (best is None
                                            or (d, e) < best[:2]):
                    best = (d, e, o)
            # Two tracks the board came with: only end on end, where the via
            # that held both was cut away.
            if best and s.orig is not None and \
                    best[1] >= (s.w + best[2].w) / 2:
                continue
            if best and best[1] > EPS:
                o = best[2]
                # New copper keeps the net's minimum beside a thinner track.
                # Where that does not fit and no rule of the board sets the
                # net a minimum, as thin as the thinner of the two it ties.
                wide = max(min(s.w, o.w), bd.rules.track(net, s.layer))
                thin = wide if bd.rules.floor(net, s.layer) \
                    else min(s.w, o.w)
                end = min(((o.x1, o.y1), (o.x2, o.y2)),
                          key=lambda p: math.dist((x, y), p))
                for w, to in ((w, to) for w in sorted({wide, thin})[::-1]
                              for to in (_joint(x, y, o, w), _foot(x, y, o))):
                    if math.dist((x, y), to) <= EPS:
                        # on the axis of o, short of its end: on to that end
                        if best[1] >= (s.w + o.w) / 2:
                            break
                        to = end
                    t = Seg(net, x, y, *to, w, s.layer, new=True)
                    if not bd.conflicts(t):
                        # (an earlier weld's piece still reads as a loose end
                        # where it meets o part way: laid once, never again)
                        if not any(_same_run(t, m)
                                   for m in bd.segs.of(net)):
                            bd.segs.append(t)
                        if to == end:
                            ends[at(x, y, s.layer)] = at(*to, s.layer)
                        break


def _widen(bd, widths):
    """Grow each new track towards its net's own width, and each new via
    towards its net's own size, as far as the exact check allows."""
    R = bd.rules
    for s in [s for s in bd.segs if s.new]:
        want = R.width(s.net, s.layer, widths.get(s.net))
        for w in (want, (want + R.track(s.net, s.layer)) / 2):
            if w <= s.w + 1e-9:
                break
            was, s.w = s.w, round(w, 4)
            bd.segs.grown(s)
            if not bd.conflicts(s):
                break
            s.w = was
    for v in [v for v in bd.vias if v.new]:
        big = R.via_of.get(v.net)
        if big and big[0] > v.size:
            was = v.size, v.drill
            v.size, v.drill = big
            bd.vias.grown(v)
            if bd.conflicts(v):
                v.size, v.drill = was
    for o in bd.segs + bd.vias:
        o.new = False


def note(bd, join):
    """Enter every new piece on the board that no join is entered for as laid
    by `join`. (The piece is kept with it, so that its id stays its own.)"""
    for o in bd.segs + bd.vias:
        if o.orig is None:
            bd.owner.setdefault(id(o), (o, join))


def nearest(items, net, points):
    """Those `items` (Seg / Via, not of `net`) that lie nearest to each of
    `points`."""
    def gap(o, x, y):
        if isinstance(o, Via):
            return math.hypot(o.x - x, o.y - y) - o.size / 2
        return _pt_seg(x, y, o.x1, o.y1, o.x2, o.y2) - o.w / 2
    other = [o for o in items if o.net != net]
    return [min(other, key=lambda o: gap(o, x, y))
            for x, y in points] if other else []


def pieces_at(items, row):
    """Those of `items` ((Seg / Via, net name)) the finding `row` of check_drc names: a
    track by its two ends, a via by its centre."""
    nets = {row.get('net1'), row.get('net2')}
    at = [v for v in row.values() if isinstance(v, (tuple, list))
          and len(v) in (2, 4) and all(isinstance(c, (int, float)) for c in v)]

    def same(a, b):
        return len(a) == len(b) and max(
            abs(p - q) for p, q in zip(a, b)) < 1e-3
    return [o for o, name in items if name in nets and any(
        same(v, e) for v in at for e in (
            [(o.x, o.y)] if isinstance(o, Via) else
            [(o.x1, o.y1, o.x2, o.y2), (o.x2, o.y2, o.x1, o.y1)]))]


def changes(bd: Board):
    """(removed Segments, removed Vias, new Seg, new Via) against the parsed
    board."""
    keep_s = {id(s.orig) for s in bd.segs if s.orig is not None}
    keep_v = {id(v.orig) for v in bd.vias if v.orig is not None}
    return ([s for s in bd.pcb.segments
             if s.layer in bd.li and id(s) not in keep_s],
            [v for v in bd.pcb.vias if id(v) not in keep_v],
            [s for s in bd.segs if s.orig is None],
            [v for v in bd.vias if v.orig is None])
