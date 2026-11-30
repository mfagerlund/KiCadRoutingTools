"""oracle_reconnect's base obstacle map is EXTENDED with the copper each landed
link adds instead of rebuilt (IncrementalBaseMap / extend_base_obstacles). The
extended map must equal a fresh build_base_obstacles on the grown board, cell
for cell and refcount for refcount; anything it cannot extend exactly (a
foreign via, a removed item, another net, the knob off) must rebuild.
"""
import os
import sys
import tempfile
from collections import Counter

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(os.path.join(os.path.dirname(__file__), '..'), 'py_router'))  # #522
sys.path.insert(0, os.path.join(os.path.join(os.path.dirname(__file__), '..'), 'py_tools'))  # #522

import env_knobs  # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment, Via  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from plane_region_connector import (build_base_obstacles, extend_base_obstacles,  # noqa: E402
                                    IncrementalBaseMap)

BOARD = """(kicad_pcb (version 20240108) (generator test)
  (layers
    (0 "F.Cu" signal)
    (1 "In1.Cu" signal)
    (2 "In2.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "SIG")
  (gr_line (start 0 0) (end 30 0) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 30 0) (end 30 20) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 30 20) (end 0 20) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 0 20) (end 0 0) (layer "Edge.Cuts") (width 0.1))
  (segment (start 8 10) (end 14 10) (width 0.2) (layer "In1.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000001"))
  (segment (start 8 15) (end 14 15) (width 0.2) (layer "In1.Cu") (net 1) (uuid "00000000-0000-0000-0000-000000000002"))
  (via (at 5 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000003"))
  (footprint "test:SMD" (at 20 10) (layer "F.Cu")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "SIG"))
  )
)
"""

LAYERS = ['In1.Cu', 'In2.Cu']


class Recorder:
    """Stands in for GridObstacleMap: every add as per-row effects, order-free."""

    def __init__(self):
        self.c = Counter()

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)

        def rec(*a, **k):
            if len(a) == 1 and not k and isinstance(a[0], np.ndarray) and a[0].ndim == 2:
                for row in a[0].tolist():
                    self.c[(name, tuple(row))] += 1
            else:
                self.c[(name, repr(a), repr(sorted(k.items())))] += 1
        return rec


def _seg(x1, y1, x2, y2, layer, net):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=0.2, layer=layer, net_id=net)


def _via(x, y, net, drill=0.3):
    return Via(x=x, y=y, size=0.6, drill=drill, layers=['F.Cu', 'B.Cu'], net_id=net)


def main():
    with tempfile.NamedTemporaryFile(suffix='.kicad_pcb', mode='w', delete=False) as f:
        f.write(BOARD)
        path = f.name
    try:
        pcb = parse_kicad_pcb(path)
    finally:
        os.unlink(path)
    config = GridRouteConfig(track_width=0.2, clearance=0.2, grid_step=0.1,
                             via_size=0.6, via_drill=0.3, layers=LAYERS)

    def fresh():
        return build_base_obstacles(
            exclude_net_ids={1}, routing_layers=LAYERS, pcb_data=pcb, config=config,
            track_width=0.2, track_via_clearance=0.3, hole_to_hole_clearance=0.25,
            _into=Recorder())[0]

    def extend(obs, segs, vias):
        return extend_base_obstacles(obs, segs, vias, {1}, LAYERS, config, 0.2, 0.25)

    memo = IncrementalBaseMap()

    def step(label, builds, extends):
        got = memo.get(1, pcb, fresh, extend)
        assert got.c == fresh().c, f"{label}: extended map differs from a fresh build"
        assert (memo.builds, memo.extends) == (builds, extends), \
            f"{label}: builds/extends {memo.builds}/{memo.extends}, want {builds}/{extends}"

    step('first build', 1, 0)
    step('unchanged board reuses the map', 1, 0)
    pcb.segments.append(_seg(16, 5, 16, 12, 'In1.Cu', 2))      # foreign, routing layer
    pcb.segments.append(_seg(3, 12, 6, 17, 'B.Cu', 2))         # foreign, off-layer
    pcb.segments.append(_seg(16, 15, 22, 15, 'In2.Cu', 1))     # the net's own
    step('grown by segments', 1, 1)
    pcb.vias.append(_via(25, 5, 1, drill=0.2))                 # the net's own via
    pcb.segments.append(_seg(25, 5, 25, 9, 'In1.Cu', 1))
    step('grown by an own via', 1, 2)
    pcb.vias.append(_via(25, 15, 2))                           # foreign via: rebuild
    step('foreign via rebuilds', 2, 2)
    pcb.segments.pop(0)                                        # removal: rebuild
    step('removed segment rebuilds', 3, 2)
    pcb.segments[0] = _seg(8, 15, 13, 15, 'In1.Cu', 1)         # edited in place: rebuild
    step('edited segment rebuilds', 4, 2)
    other = IncrementalBaseMap()
    other.get(1, pcb, fresh, extend)
    other.get(2, pcb, fresh, extend)
    assert (other.builds, other.extends) == (2, 0), "another net must rebuild"
    old = env_knobs.ORACLE_BASE_INCREMENTAL
    try:
        env_knobs.ORACLE_BASE_INCREMENTAL = False
        pcb.segments.append(_seg(16, 2, 20, 2, 'In1.Cu', 2))
        step('knob off rebuilds', 5, 2)
    finally:
        env_knobs.ORACLE_BASE_INCREMENTAL = old
    print("PASS: incremental oracle base map equals a fresh build")


def test_oracle_base_incremental():
    main()


if __name__ == '__main__':
    main()
