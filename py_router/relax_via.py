"""KICAD_RELAX_VIA: a net keeps its class via where it fits and takes the
board's minimum via where it does not, in the main pass.

A run routes at the via it was given (the Default class via, say 0.6/0.3)
while the board's own rules allow a smaller one (min_via_diameter,
min_through_hole_diameter, min_via_annular_width; say 0.5/0.2). Without the
knob the smaller via reaches a connection only when an endpoint pad is boxed
in (the probe frontier dies below the probe limit) or in the late rescue.
With the knob:

  * the small-via legality rung of the obstacle map (rung 1) is stamped at
    the board minimum (`board_min_via`), not at the first fab-ladder entry
    under the run's via;
  * that rung gets the base copper stamped at its own via as a second static
    bitmap (obstacle_map.build_base_obstacle_map, GridObstacleMap
    add_small_static_vias_batch). Without it a rung-1 query reads the static
    bitmap of the class via, so the small via gains room only against
    routed copper and never against pads, existing tracks or keep-outs;
  * with KICAD_VIA_CLASS_FIRST as well (off by default; without it such a
    run routes every via at the size it asked for), the next two points:
  * a run asked for a via under the Default class via (--via-size at the
    board minimum, as a floors or rip retry passes it) routes at the class
    via and keeps the asked size as that rung (`class_first`). Without this
    every net such a run routes or rips takes the minimum everywhere;
  * a via of a rung-1 search costs twice at a cell the class via is blocked
    at (rust_router router.rs), so the path prefers a site the class via
    fits;
  * a connection that fails at the class via is searched once more on that
    rung, whether or not an endpoint was boxed
    (single_ended_routing._route_with_via_unblock). A via of that path ships
    at the minimum only at a site the class via is blocked at
    (_register_rung_path_vias); every other via keeps the class size.

The board minimum is never below a board rule: the Board Setup minimums, the
.kicad_dru via rules, the ring that holds the board's hole clearance off a
foreign track, and the smallest via the escalation ladder offers (under
``--escalation board`` that ladder is the fab tier raised to the board).
Under ``--escalation off`` nothing may shrink and the knob does nothing.
"""

_COUNT = {'retries': 0, 'routed': 0, 'vias': 0}
_ASKED = [None]     # the via a run asked for under its class via (class_first)


def class_first(via_size, via_drill, class_size, class_drill):
    """A run given a via under the board's Default class via routes at the
    class via and keeps the asked size as the floor of the small rung.
    Returns the class via to route at, or None when the asked via is not
    smaller (or either size is missing)."""
    if None in (via_size, via_drill, class_size, class_drill):
        return None
    if via_size >= class_size - 1e-9 or via_drill > class_drill + 1e-9:
        return None
    _ASKED[0] = (float(via_size), float(via_drill))
    return float(class_size), float(class_drill)


def board_min_via(config, pcb_data):
    """(diameter, drill) of the smallest via the board's own rules allow, or
    None when the board declares no via minimum, the policy forbids
    shrinking, or that via is not smaller than the run's."""
    from fab_tiers import (escalation_rungs, get_rule_via_floors, may_narrow,
                           via_hole_ring, _via_holding_ring)
    from design_rules import board_setup_via_floors
    if not may_narrow():
        return None
    setup, rule = board_setup_via_floors(), get_rule_via_floors()

    def floor(key):
        return max(float(setup.get(key) or 0.0), float(rule.get(key) or 0.0))

    drill, dia, ring = floor('via_drill'), floor('via_diameter'), floor('annular')
    if drill <= 0.0 or (dia <= 0.0 and ring <= 0.0):
        return None
    ncu = len([l for l in (pcb_data.board_info.copper_layers or [])
               if l.endswith('.Cu')]) or 2
    rungs = escalation_rungs(ncu)
    if rungs:
        # never under the smallest via the ladder itself would descend to
        drill = max(drill, min(float(r['via_drill']) for r in rungs))
        dia = max(dia, min(float(r['via_diameter']) for r in rungs))
    if ring > 0.0:
        dia = _via_holding_ring(dia, drill, ring)
    hole_ring = via_hole_ring()
    if hole_ring > 0.0:
        dia = _via_holding_ring(dia, drill, hole_ring)
    if _ASKED[0]:
        # never under the via the run itself asked for
        dia, drill = max(dia, _ASKED[0][0]), max(drill, _ASKED[0][1])
    pair = (round(dia, 3), round(drill, 3))
    if pair[0] >= config.via_size - 1e-9 or pair[1] > config.via_drill + 1e-9:
        return None
    return pair


def announce(config, pcb_data):
    """The preflight line of the knob."""
    pair = board_min_via(config, pcb_data)
    if pair is None:
        print("Relax via: armed (KICAD_RELAX_VIA), no board-minimum via under "
              f"the run's {config.via_size:g}/{config.via_drill:g}")
    else:
        print(f"Relax via: armed (KICAD_RELAX_VIA): class via "
              f"{config.via_size:g}/{config.via_drill:g} where it fits, board "
              f"minimum {pair[0]:g}/{pair[1]:g} where it does not")
    return pair


def note(retried=0, routed=0, vias=0):
    _COUNT['retries'] += retried
    _COUNT['routed'] += routed
    _COUNT['vias'] += vias


def counts():
    return dict(_COUNT)
