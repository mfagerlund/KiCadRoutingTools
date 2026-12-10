#!/usr/bin/env python3
"""Escape reservation vs the bare-pour tap (#2020): a dog-bone the reserve
laid ahead of the route is not the net's copper yet, so it must not make a
pour look joined.

With KICAD_ESCAPE_RESERVE the pre-pass puts each reserved stub and via into
pcb_data as copper of its (unrouted) net, and the route's bracket holds them
there while that net routes. A plane-net dog-bone via standing in the net's
zone then marked the zone's only fill region touched, `_bare_pour_regions`
returned nothing, no pad was tapped into the pour, and the net's pads were
joined by surface track instead (a dense board: ~40 taps lost, ten times the
plane-net track, new dangling stubs and clearance errors).

Fixture: the #2020 board (`tests/fixtures/2020`), GNDA's In1.Cu split under
two F.Cu caps, with one GNDA via added in the zone.

  1. the via held as a pending reservation: the region is still bare, with
     C3.2 and C4.2 over it;
  2. the via held in the open route bracket (`st.live`): still bare;
  3. the via handed to the route (no longer reserved): the region is
     touched, nothing returned (the #2020 rule for real copper).

    python3 tests/test_NNNN_escape_reserve_bare_pour.py
"""
import contextlib
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from kicad_parser import parse_kicad_pcb, Via                  # noqa: E402
from single_ended_routing import _bare_pour_regions            # noqa: E402
import fine_escape as fe                                       # noqa: E402

BOARD = os.path.join(TESTS_DIR, 'fixtures', '2020', 'split.kicad_pcb')
LAYERS = ['F.Cu', 'In1.Cu']
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def regions(pcb, nid):
    with contextlib.redirect_stdout(io.StringIO()):
        got = _bare_pour_regions(pcb, nid, LAYERS)
    return [[f"{p.component_ref}.{p.pad_number}" for p in r[3]] for r in got]


def main():
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
    gnda = next(nid for nid, n in pcb.nets.items() if n.name == 'GNDA')
    via = Via(x=40.0, y=20.0, size=0.6, drill=0.3,
              layers=['F.Cu', 'B.Cu'], net_id=gnda)
    pcb.vias.append(via)
    st = fe._State(set(), fe._footprints(pcb), fe._all_pads(pcb), None, False)
    setattr(pcb, fe._STATE, st)
    want = [['C3.2', 'C4.2']]

    st.pending[gnda] = [via]
    got = regions(pcb, gnda)
    check("1. pending dog-bone via in the zone: region still bare", got == want, str(got))

    st.live = (gnda, st.pending.pop(gnda), True)
    got = regions(pcb, gnda)
    check("2. in-bracket dog-bone via: region still bare", got == want, str(got))

    st.live = None
    got = regions(pcb, gnda)
    check("3. via handed to the route: region touched, none", got == [], str(got))

    if failures:
        print(f"FAILED: {len(failures)}")
        sys.exit(1)
    print("all passed")


if __name__ == '__main__':
    main()
