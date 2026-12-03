#!/usr/bin/env python3
"""A dead tail that crosses a pad is the track's joint with that pad: the
end-of-run tail sweep (#1372) keeps the piece that makes the joint.

A track arrives at a pad from the side and stops a little outside the pad's
edge; a second segment carries on from that vertex straight through the pad
and ends in nothing beyond it. That second segment is a dead tail by
`prune_dead_end_segments`'s test, and the sweep removed it whole. The track
was then left ending at the pad's rim, its round cap touching the pad through
a web thinner than the connection-width floor: connected by every model, and
a `connection_width` warning in KiCad (check_weird's narrow-pad-joint, #416).

Rows, on `sweep_dangling_via_branches`:

  * the tail beyond the pad is gone (no dangling end is left)
  * the track still reaches the pad's centre line, no narrow pad joint
  * the pads stay joined
  * a tail that does not touch a pad is still removed whole

    python3 tests/test_NNNN_dead_tail_pad_joint.py
"""
import os
import sys
from types import SimpleNamespace

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

from kicad_parser import Pad, Segment, Net, PCBData, BoardInfo         # noqa: E402
from pcb_modification import sweep_dangling_via_branches              # noqa: E402
from check_connected import check_net_connectivity                    # noqa: E402
from check_weird import _check_terminal_web                           # noqa: E402

FAILS = []
W = 0.12


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def pad(ref, x, y, sx, sy):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0, local_y=0, size_x=sx, size_y=sy, shape='rect',
               layers=['F.Cu'], net_id=1, net_name='SIG', rotation=0.0)


def seg(x1, y1, x2, y2):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=W,
                   layer='F.Cu', net_id=1)


def board(segs, pads):
    b = PCBData(footprints={}, nets={1: Net(1, 'SIG')}, segments=list(segs), vias=[],
                board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu']),
                pads_by_net={1: list(pads)})
    b.zones = []
    return b


def narrow(b):
    f = []
    segs = [s for s in b.segments if s.net_id == 1]
    _check_terminal_web(SimpleNamespace(segments=segs, pads_by_net=b.pads_by_net),
                        1, 'SIG', segs, b.pads_by_net[1], W, f)
    return f


def ends(b):
    return sorted({(round(x, 3), round(y, 3)) for s in b.segments
                   for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))})


def main():
    # pad A is 1.5 x 0.46 at (10, 10): its right edge is x = 10.75. The track
    # from pad B stops at x = 10.8, 0.05 mm outside it; the tail runs on
    # through the pad to x = 8.5, 0.75 mm past the left edge.
    pads = [pad('A', 10, 10, 1.5, 0.46), pad('B', 30, 10, 1.0, 1.0)]
    print('1. a dead tail through a pad')
    b = board([seg(30, 9.98, 10.8, 9.98), seg(10.8, 9.98, 8.5, 9.98)], pads)
    check('fixture: no narrow pad joint before the sweep', not narrow(b))
    stats = {}
    sweep_dangling_via_branches(b, {1}, stats=stats)
    e = ends(b)
    check('the tail beyond the pad is gone', min(x for x, _ in e) > 9.25, str(e))
    check('the track reaches the pad centre line', (10.0, 9.98) in e, str(e))
    check('no narrow pad joint after the sweep', not narrow(b), str(narrow(b)))
    r = check_net_connectivity(1, b.segments, [], pads, [])
    check('the pads stay joined', not r.get('disconnected_pads'))
    check('the stub is counted apart from welds',
          stats.get('pad_stubs') == 1 and stats.get('welds') == 0, str(stats))

    print('2. a dead tail clear of any pad')
    b = board([seg(30, 10, 20, 10), seg(20, 10, 10, 10), seg(20, 10, 20, 14)], pads)
    sweep_dangling_via_branches(b, {1}, stats=stats)
    check('removed whole', (20.0, 14.0) not in ends(b) and len(b.segments) == 2,
          str(ends(b)))
    check('no stub', stats.get('pad_stubs') == 0, str(stats))

    print()
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s): {FAILS}')
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
