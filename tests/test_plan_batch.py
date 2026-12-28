#!/usr/bin/env python3
"""KICAD_PLAN_BATCH, KICAD_PLACE_BATCH: the routes of a round of the plan, and of its placing, found several at once
(plan_together.found_at_once, par.Team).

  python3 tests/test_plan_batch.py

Under fine rules and under hostile (coarse) ones, on nets that cross one another on two layers, each of the two alone:
1. batches of one: the plan the loop without batches gives;
2. batches of four: one plan at 1, 2 and 4 cores, the work shared out where there is more than one, and no child left;
3. a child that dies: the same plan;
4. off without --escalation board;
5. route.py --escalation board with batches: kicad-cli finds no clearance fault, no short and nothing open.
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, d))

import env_knobs                                                # noqa: E402
import pair_exchange                                            # noqa: E402
import par                                                      # noqa: E402
import plan_together as pt                                      # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from obstacle_map import build_base_obstacle_map                # noqa: E402
from routing_config import GridRouteConfig                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FORKS = hasattr(os, 'fork') and hasattr(os, 'memfd_create')
N = 14
BAD = []
PLACED = []
RULES = dict(fine=dict(track=0.15, clearance=0.1, via=0.5, drill=0.3, grid=0.05, step=1.2),
             hostile=dict(track=0.5, clearance=0.4, via=1.0, drill=0.5, grid=0.1, step=2.6))


def check(ok, what):
    print(('   ok   ' if ok else '   FAIL ') + what)
    if not ok:
        BAD.append(what)


def board(path, r):
    """N nets from a row at the left to a row at the right in another order: most cross, no two can keep to one layer"""
    b = RoutingBoard(w=60, h=12 + N * r['step'])
    for i in range(N):
        b.pad(f'U{i}', 6, 6 + i * r['step'], f'N{i}', sx=0.6, sy=0.6)
        b.pad(f'V{i}', 54, 6 + (i * 5 + 3) % N * r['step'], f'N{i}', sx=0.6, sy=0.6)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-len('pcb')] + 'pro', 'w', encoding='utf-8') as f:
        json.dump(dict(
            board=dict(design_settings=dict(rules=dict(
                min_clearance=r['clearance'], min_track_width=r['track'], min_via_diameter=r['via'],
                min_through_hole_diameter=r['drill'], min_hole_clearance=0.2, min_hole_to_hole=0.25,
                min_copper_edge_clearance=0.3))),
            meta=dict(filename=os.path.basename(path[:-len('pcb')] + 'pro'), version=1),
            net_settings=dict(classes=[dict(name='Default', clearance=r['clearance'], track_width=r['track'],
                                            via_diameter=r['via'], via_drill=r['drill'])], meta=dict(version=3))), f)


def plan(path, r, most, cores, opt='board', knob='PLAN_BATCH'):
    """(after two rounds, for the placing: what they leave on one another's ground then waits to be placed)"""
    env_knobs.PLAN_BATCH = env_knobs.PLACE_BATCH = 0
    setattr(env_knobs, knob, most)
    env_knobs.CORES = cores
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        pair_exchange.opt_in_reset(opt)
        pcb = parse_kicad_pcb(path)
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=r['clearance'], track_width=r['track'],
                              via_size=r['via'], via_drill=r['drill'], grid_step=r['grid'])
        nets = sorted(i for i, n in pcb.nets.items() if n.name.startswith('N'))
        par._SAID.pop('teams', None), par._SAID.pop('shared', None)
        dbg = {}
        routes, rep = pt.plan_routes(pcb, cfg, nets, build_base_obstacle_map(pcb, cfg, nets), dbg=dbg, log=print,
                                     **(dict(rounds=2) if knob == 'PLACE_BATCH' else {}))
    PLACED[:] = re.findall(r'plan placed: (\d+) waited, (\d+) placings', said.getvalue())
    return repr((sorted(routes.items()), sorted(pt._ways_found(dbg).items()), rep['rounds'], rep['boxed'], rep['shared'])), \
        len(routes), rep['rounds'], par._SAID.get('teams', 0), par._SAID.get('shared', 0)


def no_child():
    try:
        os.waitpid(-1, os.WNOHANG)
        return False
    except (ChildProcessError, AttributeError):
        return True


def dying(real, rank):
    def do(self, i, work):
        if self.rank == rank:
            os._exit(3)
        real(self, i, work)
    return do


def drc(path, r, td, tag):
    cli = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli')
    if not cli:
        print('   skip 5: no kicad-cli')
        return
    out = os.path.join(td, f'{tag}-out.kicad_pcb')
    env = dict(os.environ, KICAD_PLAN_BATCH='4', KICAD_PLACE_BATCH='4', KRT_CORES='4')
    run = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), path, out, '--nets', '*',
                          '--escalation', 'board'], env=env, capture_output=True, text=True)
    rep = os.path.join(td, f'{tag}.json')
    if os.path.exists(out):
        shutil.copy(path[:-len('pcb')] + 'pro', out[:-len('pcb')] + 'pro')
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '-o', rep, out], capture_output=True)
    if not os.path.exists(rep):
        check(False, f'{tag}: route.py gave no board to check: {run.stdout[-300:]} {run.stderr[-300:]}')
        return
    with open(rep, encoding='utf-8') as f:
        d = json.load(f)
    faults = sorted({v['type'] for v in d['violations']} & {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance',
                                                           'hole_to_hole', 'track_width', 'via_diameter', 'drill_out_of_range',
                                                           'annular_width', 'copper_edge_clearance'})
    teams = [s for s in run.stdout.splitlines() if s.startswith('Teams:')]
    check(not faults and not d['unconnected_items'], f"5. {tag}: DRC of the routed board: {faults or 'no fault'}, "
          f"{len(d['unconnected_items'])} open")
    check(bool(teams) == FORKS, f'5. {tag}: {teams or "no team"}')


with tempfile.TemporaryDirectory() as td:
    for tag, r in RULES.items():
        path = os.path.join(td, f'{tag}.kicad_pcb')
        board(path, r)
        off = plan(path, r, 0, 1)
        print(f'{tag}: {off[1]} of {N} net(s) planned in {off[2]} round(s)')
        check(off[1] > N // 2 and off[2] > 1, 'the nets want one another\'s ground')
        for knob in ('PLAN_BATCH', 'PLACE_BATCH'):
            print(f'   {knob}')
            if knob == 'PLACE_BATCH':
                off = plan(path, r, 0, 1, knob=knob)
                check(any(int(n) > 2 for n, _p in PLACED), f'several wait to be placed (waited, placings): {PLACED}')
            check(plan(path, r, 1, 1, knob=knob)[0] == off[0], '1. batches of one: the plan without batches')
            one = plan(path, r, 4, 1, knob=knob)
            print(f'   batches of four: {one[1]} net(s) planned in {one[2]} round(s)')
            for cores in (2, 4):
                got = plan(path, r, 4, cores, knob=knob)
                check(got[0] == one[0] and no_child(), f'2. {cores} cores: the same plan, no child left')
                check((got[3] > 0 and got[4] > 0) == FORKS, f'2. {cores} cores: {got[3]} team(s), {got[4]} shared out by the parent')
            real = par.Team._do
            for rank in (1, 3):
                par.Team._do = dying(real, rank)
                got = plan(path, r, 4, 4, knob=knob)
                par.Team._do = real
                check(got[0] == one[0] and no_child(), f'3. child {rank} dies: the same plan, no child left')
            got = plan(path, r, 4, 4, opt='off', knob=knob)
            check(got[0] == off[0] and not got[3], '4. without --escalation board: off')
        drc(path, r, td, tag)

print('FAILED: ' + '; '.join(BAD) if BAD else 'all passed')
sys.exit(1 if BAD else 0)
