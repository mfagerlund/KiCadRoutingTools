#!/usr/bin/env python3
"""Join the nets a finished board has left open by moving other nets' tracks out of their way.

Each open net is asked for the cheapest way over ground that other nets' tracks hold, and every net it takes ground from is
laid again round it (pour_cut_exchange). A net joined so is kept only where KiCad finds fewer of its links missing and none more
of any other net; else every track is back where it was. Moved are tracks and vias the run has laid itself: none of the board
given to it, none locked, and none of a pair, a matched net or one of a declared impedance (pull_straight.left_alone).
"""
import argparse
import json
import math
import os
import sys
from collections import Counter

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}


def movable(pcb, board, given=None):
    """{net name: (the keys of its tracks, those of its vias)}: what may move"""
    from pour_cut_exchange import _seg_key, _via_key
    from pull_straight import left_alone, runs_own
    stay = left_alone(pcb, board)
    drawn = {(given.nets[v.net_id].name, _via_key(v)) for v in given.vias if v.net_id in given.nets} if given else ()
    out = {}
    for o in runs_own(pcb, given) + [v for v in pcb.vias if not v.locked]:
        name = pcb.nets[o.net_id].name if o.net_id in pcb.nets else ''
        via = hasattr(o, 'drill')
        if name and o.net_id not in stay and not (via and (name, _via_key(o)) in drawn):
            out.setdefault(name, (set(), set()))[via].add(_via_key(o) if via else _seg_key(o))
    return out


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    from copy_board import copy_board
    from fab_notes import ship_via_protection_file, via_snapshot
    from kicad_parser import parse_kicad_pcb
    from pour_cut_exchange import repair_cut_pieces
    from pull_straight import CLEARANCE_HELP, rules_of
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--nets', nargs='+', required=True, help='the open nets, by their exact names')
    p.add_argument('--given', metavar='BOARD', help='the board the run was given: a track it has as well stays as it is')
    p.add_argument('--clearance', type=float, metavar='MM', help=CLEARANCE_HELP)
    for size in ('track-width', 'via-size', 'via-drill', 'grid-step'):
        p.add_argument('--' + size, type=float, metavar='MM', required=True)
    args = p.parse_args()
    copy_board(args.input, args.output)
    pcb = parse_kicad_pcb(args.output)
    was = via_snapshot(pcb.vias, pcb)
    config = rules_of(pcb, args.output, args.clearance)
    config.track_width, config.via_size, config.via_drill, config.grid_step = args.track_width, args.via_size, args.via_drill, args.grid_step
    may = movable(pcb, args.output, parse_kicad_pcb(args.given) if args.given else None)
    # (laid again as wide as most of it lies: the board names no width for what the run was told of its power nets)
    runs = {}
    for s in pcb.segments:
        if s.net_id in pcb.nets and pcb.nets[s.net_id].name in may:
            runs.setdefault(pcb.nets[s.net_id].name, Counter())[s.width] += math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
    got = repair_cut_pieces(args.output, [(n, None, None) for n in args.nets], may, config, every_net=True,
                            net_widths_by_name={'net_track_widths': {n: max(mm, key=mm.get) for n, mm in runs.items()}})
    if got['new_vias']:
        ship_via_protection_file(args.output, was, 'make_way')       # (a via laid in a pad is declared filled and capped)
    said = {'nets': len(args.nets), 'joined': sorted(set(got['whole'])), 'tried': got['tried'], 'seconds': got['time']}
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
