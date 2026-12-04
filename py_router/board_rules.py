"""The board's rules as one object: where a stage asks for a geometric limit.

A stage that places or checks copper needs limits: copper to copper, copper to
the board edge, hole to hole, copper to a hole, via size and drill, track width
on a layer. Each of them is a rule of the BOARD (Board Setup minimums, net
classes, `.kicad_dru`), and KiCad's DRC grades the result under those rules and
no others. A stage that reads a config scalar, a `routing_defaults` constant or
a `x or y` fallback ships copper at some other value: 0.1016 from the edge of a
board whose rule is 0.5, a 0.25 track on a layer whose rule says 0.3.

`BoardRules.of(pcb_data, config)` is the one object a stage asks. It stands on
the answers the engine already has (`check_drc.laid_copper_edge_clearance`,
`obstacle_map.resolve_hole_clearance`, `GridRouteConfig`'s per-net and
per-layer resolvers, `list_nets.board_constraint`), so there is one answer per
quantity and it is the board's.

Every answer handed out is recorded. `report()` is the `rules_used` key of
`JSON_SUMMARY`: per quantity the largest and smallest value any stage was
given, and `held`, the limits a stage keeps on purpose away from the rule,
each with its reason (`hold`). `tests/test_NNNN_hostile_rules.py` compares
`rules_used` with the board's rules in both directions.
"""
import os
from typing import Optional

# quantity -> [min handed out, max handed out], over the run.
_USED = {}
# Limits held away from the board's rule on purpose.
_HELD = []


def _note(quantity, value):
    if value is None:
        return value
    lo_hi = _USED.get(quantity)
    if lo_hi is None:
        _USED[quantity] = [value, value]
    else:
        if value < lo_hi[0]:
            lo_hi[0] = value
        if value > lo_hi[1]:
            lo_hi[1] = value
    return value


def hold(quantity: str, value: float, rule: Optional[float], stage: str, reason: str) -> float:
    """Record that `stage` uses `value` for `quantity` where the board's rule
    is `rule`, and why. Returns `value`. A limit that differs from the rule and
    is not recorded here is a defect."""
    entry = {'quantity': quantity, 'value': value, 'rule': rule,
             'stage': stage, 'reason': reason}
    if entry not in _HELD:
        _HELD.append(entry)
    return value


def reset():
    _USED.clear()
    del _HELD[:]


class BoardRules:
    """The limits of one board for one run. Build with `BoardRules.of`."""

    def __init__(self, pcb_data, config):
        self.pcb = pcb_data
        self.cfg = config
        self._edge = None
        self._hole = None
        self._h2h = None
        self._gate = None

    @classmethod
    def of(cls, pcb_data, config) -> 'BoardRules':
        """The rules object of this board and config (one per pair)."""
        got = getattr(config, '_board_rules', None)
        if got is None or got.pcb is not pcb_data:
            got = cls(pcb_data, config)
            try:
                config._board_rules = got
            except Exception:
                pass
        return got

    def _declared(self, key):
        src = getattr(self.pcb, 'source_path', '') or ''
        if not src or os.path.isdir(src):
            return None
        from list_nets import board_constraint
        v = board_constraint(src, key)
        return float(v) if v else None

    # -- copper to board edge -------------------------------------------------
    @property
    def edge(self) -> float:
        """Copper to Edge.Cuts: the board's `min_copper_edge_clearance`, else
        the copper clearance, never below the run's own edge setting."""
        if self._edge is None:
            from check_drc import laid_copper_edge_clearance
            cfg_edge = float(getattr(self.cfg, 'board_edge_clearance', 0.0) or 0.0)
            self._edge = max(cfg_edge,
                             laid_copper_edge_clearance(self.pcb, self.cfg.clearance))
        return _note('board_edge_clearance', self._edge)

    def edge_gate(self):
        """The real outline (arcs, notches, cut-outs) at `edge`: a stage that
        does not read the obstacle map tests its vias and segments here."""
        if self._gate is None:
            from check_drc import BoardEdgeGate
            self._gate = BoardEdgeGate(self.pcb, self.edge)
        return self._gate

    # -- holes ----------------------------------------------------------------
    @property
    def hole_clearance(self) -> float:
        """Copper of another net to a drilled hole (`min_hole_clearance`);
        0.0 when the board declares none."""
        if self._hole is None:
            from obstacle_map import resolve_hole_clearance
            self._hole = float(resolve_hole_clearance(self.pcb, self.cfg) or 0.0)
        return _note('hole_clearance', self._hole)

    @property
    def hole_to_hole(self) -> float:
        """Drill edge to drill edge (`min_hole_to_hole`): the board's own
        value; the run's setting on a board with no project."""
        if self._h2h is None:
            declared = self._declared('min_hole_to_hole')
            run = float(getattr(self.cfg, 'hole_to_hole_clearance', 0.0) or 0.0)
            # A run started with a larger floor (a CLI argument, a fab tier)
            # keeps it: the engine's maps were built with it. The report then
            # shows a value above the rule, which a harness must be told about
            # (it is not excused here).
            self._h2h = max(declared, run) if declared is not None else run
        return _note('hole_to_hole_clearance', self._h2h)

    # -- copper to copper -----------------------------------------------------
    def clearance(self, net_id: Optional[int] = None) -> float:
        """Copper clearance of `net_id`'s class; the Default class without a
        net."""
        if net_id is None:
            return _note('clearance', self.cfg.clearance)
        return _note('net_clearance', self.cfg.get_net_clearance(net_id))

    # -- sizes ----------------------------------------------------------------
    def via(self, net_id: Optional[int] = None):
        """(diameter, drill) of `net_id`'s vias; the run's without a net."""
        size = (self.cfg.net_via(net_id) if net_id is not None
                else (self.cfg.via_size, self.cfg.via_drill))
        _note('via_size', size[0])
        _note('via_drill', size[1])
        return size

    def width(self, net_id: int, layer: Optional[str], w: Optional[float] = None) -> float:
        """Track width of `net_id` on `layer`: `w` (the net's width there when
        None) inside the layer's track_width rule window."""
        return track_width(self.cfg, net_id, layer, w)


def track_width(config, net_id: int, layer: Optional[str], w: Optional[float] = None) -> float:
    """The width a stage lays for `net_id` on `layer`: `w` (the net's width
    there when None) inside that layer's track_width rule window.
    `config.get_net_track_width` alone is the class width: a 0.2 class on an
    outer layer whose custom rule says 0.3 comes back 0.2."""
    if w is None:
        w = config.get_net_track_width(net_id, layer) if layer else config.track_width
    return _note('track_width', config.rule_width_bounds(net_id, layer, w))


def report(pcb_data=None, config=None) -> dict:
    """`rules_used` for JSON_SUMMARY: the run's own limits (what the engine's
    maps were built with) and every limit a stage was handed, as
    {quantity: {'min': .., 'max': ..}}, plus `held`."""
    out = {}
    if config is not None:
        for key in ('clearance', 'via_size', 'via_drill', 'track_width'):
            v = getattr(config, key, None)
            if v:
                _note(key, float(v))
        if pcb_data is not None:
            r = BoardRules.of(pcb_data, config)
            for prop in ('edge', 'hole_clearance', 'hole_to_hole'):
                try:
                    getattr(r, prop)
                except Exception as e:      # a board the resolvers cannot read
                    out.setdefault('errors', []).append(f'{prop}: {e}')
            # The run's own carriers, where they differ from the board's.
            for key in ('board_edge_clearance', 'hole_to_hole_clearance'):
                v = float(getattr(config, key, 0.0) or 0.0)
                if v > 0:
                    _note(key, v)
    for q, (lo, hi) in sorted(_USED.items()):
        out[q] = {'min': round(lo, 6), 'max': round(hi, 6)}
    out['held'] = list(_HELD)
    return out
