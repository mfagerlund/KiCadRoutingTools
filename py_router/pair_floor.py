"""Price a routing call's obstacles at what each pair of nets needs.

A call has one working map, and every foreign obstacle on it is stamped at
`config.obstacle_clearance` = max(the call's floor, the obstacle's class). The
floor was the WIDEST class among the routed nets, so one net pair of a wide
class fenced every other net of the call out of gaps that are legal for it.

Under `--escalation board` the floor is the narrowest class routed instead
(`install`), and a net of a wider class gets the rest of its own requirement
from an overlay (`add` / `remove`): the board's map priced for that net alone,
merged into the working map for as long as the net is routed. Both come to the
pair's own max(class A, class B), which is what KiCad grades.
"""
import copy

import numpy as np


def armed() -> bool:
    from fab_tiers import get_escalation_policy
    return get_escalation_policy()[0] == 'board'


def install(config, pcb_data, routed_net_ids, net_clearances) -> None:
    """Lower `config.net_clearance_floor` to the narrowest class routed.

    Never under the class of a net that pours: the plane builders price
    foreign copper at the floor alone. Left as it is where class- or
    type-scoped rules split the routed nets (their stamps are one shared
    value over the groups, not a floor)."""
    nc = net_clearances or {}
    if not nc or not routed_net_ids or not armed():
        return
    sc = config.scoped_clearance
    if sc is not None and len(sc.reps) > 1:
        return
    from kicad_parser import pour_zones
    base = config.clearance
    narrowest = min(nc.get(n, base) for n in routed_net_ids)
    poured = [nc.get(z.net_id, base) for z in pour_zones(pcb_data.zones) if z.net_id]
    floor = max([base, narrowest] + poured)
    if config.net_clearance_floor is None or floor >= config.net_clearance_floor - 1e-9:
        return
    print(f"  Clearance floor {floor:g} mm, the narrowest class routed (the widest is "
          f"{config.net_clearance_floor:g}); a wider net is held to its own")
    config.net_clearance_floor = floor
    config.per_net_floor = True


def own_floor(config, net_id):
    """`net_id`'s own requirement where it is above the call's floor, else None."""
    if not config.per_net_floor:
        return None
    own = config.net_clearances.get(net_id, config.clearance)
    return own if own > config.net_clearance_floor + 1e-9 else None


def overlay(pcb_data, config, net_id):
    """The board's map priced for `net_id` alone, or None where the call's
    floor already covers it."""
    if own_floor(config, net_id) is None:
        return None
    from dataclasses import replace
    from net_rescue import _pristine_rescue_map
    nc = config.net_clearances
    via, drill = config.net_via(net_id)
    cfg = replace(config, per_net_floor=False, via_size=via, via_drill=drill)
    cfg.set_net_clearances(nc, [net_id])
    # A shallow copy: the build writes its lift records onto the board it is
    # given, and the working map's own must stay as they are.
    for attr in ('_rescue_map_cache', '_rescue_base_cache'):
        if getattr(pcb_data, attr, None) is None:
            from collections import OrderedDict
            setattr(pcb_data, attr, OrderedDict())
    board = copy.copy(pcb_data)
    inflight = getattr(pcb_data, '_inflight_copper', None) or ()
    tied = bool((getattr(pcb_data, '_net_tie_lift', None) or {}).get(net_id))
    if inflight or tied:
        # not the board the caches answer for
        board.__dict__.pop('_rescue_map_cache')
        board.__dict__.pop('_rescue_base_cache')
        board.segments = list(pcb_data.segments) + [s for segs, _ in inflight for s in segs]
        board.vias = list(pcb_data.vias) + [v for _, vias in inflight for v in vias]
    got = _pristine_rescue_map(board, board, cfg, net_id, nc, ('own-class',))
    if tied:
        for cells in (getattr(board, '_net_tie_lift', None) or {}).get(net_id, ()):
            if len(cells):
                got.remove_blocked_cells_batch(cells)
    return got


def add(obstacles, pcb_data, config, net_id):
    """Merge `net_id`'s overlay into `obstacles`. Returns what `remove` takes
    to undo it, or None where nothing was added."""
    over = overlay(pcb_data, config, net_id)
    if over is None:
        return None
    from obstacle_map import populated_via_rungs
    # merge_blocked_from leaves the via rungs, subtract_counts takes them out:
    # strip the overlay's, so that the two undo each other exactly.
    for r in populated_via_rungs(over):
        while over.rung_len(r):
            over.remove_blocked_vias_rung_batch(r, over.blocked_via_cells_at_rung_array(r))
    # The overlay is built at the net's own via, so its one via map is the
    # keep-out for whichever rung the net is searched at.
    vias = np.asarray(over.blocked_via_cells_at_rung_array(0), dtype=np.int32).reshape(-1, 2)
    rungs = populated_via_rungs(obstacles) if len(vias) else []
    obstacles.merge_blocked_from(over)
    for r in rungs:
        obstacles.add_blocked_vias_rung_batch(r, vias)
    return over, rungs, vias


def remove(obstacles, added) -> None:
    over, rungs, vias = added
    for r in rungs:
        obstacles.remove_blocked_vias_rung_batch(r, vias)
    obstacles.subtract_counts(over)
