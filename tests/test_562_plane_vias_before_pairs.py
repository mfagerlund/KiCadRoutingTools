#!/usr/bin/env python3
"""autoroute.plane_via_step: the pads of an inner plane take their vias before the pairs are laid (#562).

route_planes pours and lays no via, and the route step came after the pair step: a ground pad between two coupled
tracks had no via site left by then and shipped open. Checks:

1. the chain gives the plane nets alone to route.py, after the planes and before route_diff, which starts on its board;
   with shove escape off for that step alone (under --escalation board it goes on to every other open net);
2. no such step without a pair, without a plane on an inner layer, or where the bus step handed every pair on;
3. a step that fails, or leaves a net in a DRC violation it was not in, hands the pairs the board before it;
4. on a board written here, whose rules are far from the router's defaults: every ground pad gets a via, the ground
   is one net on the plane, and no other net is laid.

    python3 tests/test_562_plane_vias_before_pairs.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                            # noqa: E402
from test_1522_autoroute_fab_floor import RecordingChain                            # noqa: E402

FAILS = []
FOUR = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class Told(RecordingChain):
    """...with the environment and the input of each step, a tag that fails, and the DRC nets of a step's board"""

    def __init__(self, fail=(), drc=None):
        super().__init__()
        self.fail, self.drc, self.envs, self.inputs, self.of = fail, drc or {}, {}, {}, {}

    def run(self, kind, args, tag, **kw):
        self.envs[tag], self.inputs[tag] = dict(getattr(self, 'env', None) or {}), self.cur
        out, s, m = super().run(kind, args, tag, **kw)
        self.of[out] = tag
        return (None if tag in self.fail else out), s, m

    def drc_nets(self, board):
        return set(self.drc.get(self.of.get(board), ()))


PLAN = dict(layers=FOUR, clearance=0.1, track=0.1, via=0.45, drill=0.2, fine_via=0.45, fine_drill=0.2, grounds=['GND'],
            planes=[('GND', 'In1.Cu')], plane_nets=['GND'], power_nets=['GND'],
            size_rungs=[dict(name='floor', clearance=0.1, track=0.1)], layer_costs=[1.0, -1.0, 1.0, 1.0], grid=0.1,
            congested=False, n_nets=10, pair_nets=['D_P', 'D_N'], globs={n: n for n in ('GND', 'D_P', 'D_N')}, parts=[])


def chain(told, handoff=None, **kw):
    saved = AP.Chain, AP.bus_step, AP.pair_step_followups
    AP.Chain, AP.bus_step = (lambda *_a, **_k: told), (lambda *_a, **_k: handoff)
    AP.pair_step_followups = lambda *_a, **_k: ([], [])
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            AP.run_plan('in', 'out', dict(PLAN, **kw), '.', effort_factor=2.0)
    finally:
        AP.Chain, AP.bus_step, AP.pair_step_followups = saved
    return [tag for _kind, tag, _args in told.runs], told


def pad(i, x, y, net):
    return f'\t\t(pad "{i}" smd rect (at {x} {y}) (size 1.4 0.45) (layers "F.Cu") (net "{net}"))\n'


def part(ref, x, pads):
    return (f'\t(footprint "t:{ref}"\n\t\t(layer "F.Cu")\n\t\t(at {x} 10)\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n' + pads + '\t)\n')


def board(path):
    row = ['GND', 'D_P', 'GND', 'D_N', 'GND', 'S1']
    pads = ''.join(pad(i + 1, 0, i * 0.9 - 2.25, n) for i, n in enumerate(row))
    nets = ['', 'GND', 'D_P', 'D_N', 'S1']
    text = ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(nets))
            + '\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 40 20)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t)\n\t\t(layer "Edge.Cuts")\n\t)\n'
            + part('J1', 8, pads) + part('J2', 32, pads)
            + '\t(zone\n\t\t(net 1)\n\t\t(net_name "GND")\n\t\t(layer "In1.Cu")\n\t\t(hatch edge 0.5)\n'
              '\t\t(connect_pads\n\t\t\t(clearance 0.23)\n\t\t)\n\t\t(min_thickness 0.25)\n'
              '\t\t(fill yes\n\t\t\t(thermal_gap 0.3)\n\t\t\t(thermal_bridge_width 0.3)\n\t\t)\n'
              '\t\t(polygon\n\t\t\t(pts\n\t\t\t\t(xy 1 1) (xy 39 1) (xy 39 19) (xy 1 19)\n\t\t\t)\n\t\t)\n\t)\n)\n')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    rules = dict(min_clearance=0.23, min_track_width=0.27, min_via_diameter=0.8, min_through_hole_diameter=0.4,
                 min_via_annular_width=0.2, min_hole_to_hole=0.5, min_copper_edge_clearance=0.6, min_hole_clearance=0.3)
    cls = dict(name='Default', clearance=0.23, track_width=0.27, via_diameter=0.8, via_drill=0.4,
               diff_pair_width=0.27, diff_pair_gap=0.3)
    with open(os.path.splitext(path)[0] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': rules}}, 'net_settings': {'classes': [cls]}}, fh)


def main():
    print('1. where the step runs')
    tags, t = chain(Told())
    first = [x for x in tags if x in ('planes', 'plane_vias', 'diffpairs', 'route')]
    expect(first == ['planes', 'plane_vias', 'diffpairs', 'route'], f'after the planes, before the pairs ({tags})')
    args = next(a for _k, tag, a in t.runs if tag == 'plane_vias')
    expect(args[2:4] == ['--nets', 'GND'] and args[4].startswith('--'), f'the plane nets alone ({args[2:6]})')
    expect(t.of.get(t.inputs['diffpairs']) == 'plane_vias', 'the pairs start on its board')
    expect(t.envs['plane_vias'].get('KICAD_SHOVE_ESCAPE') == '0'
           and not any('KICAD_SHOVE_ESCAPE' in e for tag, e in t.envs.items() if tag != 'plane_vias'),
           'shove escape is off for that step alone')

    print('2. where it does not')
    for why, kw in (('no pair', dict(pair_nets=[])), ('a plane on an outer layer', dict(planes=[('GND', 'B.Cu')])),
                    ('no plane', dict(planes=[])),
                    ('every pair handed on', dict(handoff=dict(nets=['D_P', 'D_N'], names=[], served=[])))):
        tags, t = chain(Told(), **kw)
        expect('plane_vias' not in tags and 'route' in tags, f'{why}: {tags}')

    print('3. a step that made it worse')
    for why, told in (('no board', Told(fail=('plane_vias',))), ('a new violation', Told(drc={'plane_vias': ['GND']}))):
        tags, t = chain(told)
        expect(t.of.get(t.inputs['diffpairs']) == 'planes', f'{why}: the pairs start on the board before it')

    print('4. on a board')
    with tempfile.TemporaryDirectory() as work:
        src = os.path.join(work, 'in.kicad_pcb')
        board(src)
        a = dict(PLAN, board_rules=True, clearance=0.23, track=0.27, via=0.8, drill=0.4)
        ch = AP.Chain(src, work, clearance=0.23, baseline=src)
        with contextlib.redirect_stdout(io.StringIO()):
            AP.plane_via_step(ch, a, FOUR, [str(c) for c in a['layer_costs']])
        expect(ch.cur != src, f"the step's board is kept ({ch.decisions})")
        pcb = parse_kicad_pcb(ch.cur)
        name = {i: n.name for i, n in pcb.nets.items()}
        laid = {name[s.net_id] for s in pcb.segments} | {name[v.net_id] for v in pcb.vias}
        expect(laid == {'GND'}, f'no other net is laid ({sorted(laid)})')
        pads = [p for f in pcb.footprints.values() for p in f.pads if p.net_name == 'GND']
        near = [min((abs(v.x - p.global_x) + abs(v.y - p.global_y) for v in pcb.vias), default=99) for p in pads]
        expect(len(pads) == 6 and max(near) < 3, f'every ground pad has a via by it ({[round(n, 2) for n in near]} mm)')
        d = ch.check_drc(ch.cur)
        expect(d and not d.get('items'), f"no violation under the board's rules ({(d or {}).get('items')})")
    print(f"\n{'FAILED: ' + str(len(FAILS)) if FAILS else 'all passed'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
