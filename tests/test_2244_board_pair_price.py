#!/usr/bin/env python3
"""--escalation board holds copper to what each pair of nets needs, no more.

A routing call priced every foreign obstacle, and every saved route it checked,
at the widest class it routes: one pair of a wide class refused every other
net's copper laid at the board's own spacing. Track centres were rounded up to
a grid that cost some boards a third of their spacing. And a recovery lap's
sub-run, which switches the policy to 'off' so that nothing shrinks, lost Board
Setup's hole clearance with it.

  1. routed board (test_1618's class arm, a 0.5 mm class beside a 0.2 mm one):
     under board SIG takes its legal gap at full width in the first search, the
     wide net still clears by 0.5 mm, and what its class forbids stays open.
     Under fab the call prices as before;
  2. the saved-copper check (rip_restore._copper_conflicts) takes the pair's
     own value both ways: under board and in its laps, not under fab or off;
  3. the hole minimum is held in a lap's sub-run, once and not also as the via
     clamp; a smaller .kicad_dru value and an ignored check win there too; a
     run at 'off' of its own is as before;
  4. the grid: halved only where the spacing rounds up by more than a quarter
     and half the grid is better; a multiple, a small loss, a spacing the half
     grid does not help and a map over the cell cap keep the default.

    python3 tests/test_2244_board_pair_price.py
"""
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)
import fab_tiers  # noqa: E402
import pair_exchange  # noqa: E402
import test_1618_own_requirement_retry as own  # noqa: E402
import test_1853_route_hole_clearance as holes  # noqa: E402
import test_board_hole_rule as hole_rule  # noqa: E402

failures = []
FLOOR = 'the narrowest class routed'
MODES = {'board': ('board', False), 'lap': ('off', True), 'fab': ('fab', False),
         'off': ('off', False)}


def ok(cond, label):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}")
    if not cond:
        failures.append(label)


class mode:
    """The policy as a run, or a lap's sub-run inside a board run, has it."""

    def __init__(self, name):
        self.policy, self.opted = MODES[name]

    def __enter__(self):
        self.was = fab_tiers.get_escalation_policy()[0], pair_exchange._OPT_IN[0]
        fab_tiers.set_escalation_policy(self.policy)
        pair_exchange._OPT_IN[0] = self.opted

    def __exit__(self, *_):
        fab_tiers.set_escalation_policy(self.was[0])
        pair_exchange._OPT_IN[0] = self.was[1]


def in_gap(path, name, x=10.0):
    """This net's F.Cu tracks across `x`, where the walls leave the gap; under it is legal."""
    from kicad_parser import parse_kicad_pcb
    p = parse_kicad_pcb(path)
    nid = next(i for i, n in p.nets.items() if n.name == name)
    return [s for s in p.segments if s.net_id == nid and s.layer == 'F.Cu'
            and min(s.start_x, s.end_x) - s.width / 2 < x < max(s.start_x, s.end_x) + s.width / 2]


def routed_board(td):
    print("1. a wide class beside a narrow one, routed in one call")

    def go(policy):
        d = os.path.join(td, policy)
        os.makedirs(d)
        src, out = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
        own.build(src, hv_clearance=0.5, rule=False)
        r = subprocess.run([sys.executable, own.ROUTE, src, out, '--nets', 'SIG', 'HV', 'HV2',
                            '--layers', 'F.Cu', '--escalation', policy],
                           capture_output=True, text=True, cwd=ROOT, timeout=900)
        if r.returncode:
            print(f"  [BROKEN TEST] route.py exited {r.returncode}:\n{r.stdout[-1500:]}{r.stderr[-1500:]}")
            sys.exit(1)
        return out, r.stdout
    with ThreadPoolExecutor(2) as ex:
        (out, log), (_fab, fab_log) = ex.map(go, ('board', 'fab'))
    ok(FLOOR in log, "board: the call's floor is the narrowest class")
    ok(own.net_widths(out, 'SIG') == [own.WIDTH], f"board: SIG at full width: {own.net_widths(out, 'SIG')}")
    ok(own.RETRY not in log, "board: found by the first search, not by the retry")
    ok(own.net_widths(out, 'HV') != [], "board: HV routes")
    ok(not in_gap(out, 'HV2'), "board: HV2 lays no F.Cu in the gap its class forbids")
    ok(own.drc_clean(out), "board: check_drc passes it at the classes")
    ok(FLOOR not in fab_log, "fab: priced as before")


def saved_copper(td):
    print("2. the saved-copper check, by the pair")
    from kicad_parser import Segment, parse_kicad_pcb
    from rip_restore import _copper_conflicts
    from routing_config import GridRouteConfig
    path = os.path.join(td, 'pair.kicad_pcb')
    own.build(path, hv_clearance=0.5, rule=False)
    pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig()
    cfg.clearance = 0.2
    cfg.set_net_clearances({ids['SIG']: 0.2, ids['GND']: 0.2, ids['HV']: 0.5},
                           [ids['SIG'], ids['HV']])
    pcb.footprints, pcb.pads_by_net, pcb.vias = {}, {}, []

    def refused(net, gap):
        y = 10 + gap + 0.2                          # two 0.2 mm tracks
        pcb.segments = [Segment(5, 10, 15, 10, 0.2, 'F.Cu', ids['GND'])]
        return bool(_copper_conflicts(pcb, cfg, {ids[net]},
                                      [Segment(5, y, 15, y, 0.2, 'F.Cu', ids[net])], []))
    for name in MODES:
        exact = name in ('board', 'lap')
        with mode(name):
            got = (refused('SIG', 0.19), refused('SIG', 0.21), refused('SIG', 0.51),
                   refused('HV', 0.49), refused('HV', 0.51))
        ok(got == (True, not exact, False, True, False), f"{name}: {got}")


def lap_holes(td):
    print("3. the hole minimum in a lap's sub-run")
    from design_rules import hold_board_hole_rule
    from obstacle_map import graded_via_hole_clearance
    rule = hole_rule.RULE
    low = '(version 1)\n(rule "low"\n  (constraint hole_clearance (min 0.12mm)))\n'
    for tag, name, kw, want in (
            ('board', 'board', {}, (1, rule, 0.0)),
            ('lap', 'lap', {}, (1, rule, 0.0)),
            ('lap, a smaller .kicad_dru rule', 'lap', {'dru': low}, (1, 0.12, 0.0)),
            ('lap, the check ignored', 'lap', {'severity': 'ignore'}, (0, None, 0.0)),
            ('off', 'off', {}, (0, None, rule))):
        with mode(name):
            board = hole_rule.stage(os.path.join(td, 'h_' + tag.replace(' ', '_')), 'track_fits', **kw)
            pcb = holes.load(board)
            cfg = holes.rules_of(board, pcb)
            hold_board_hole_rule(cfg.rules, pcb, board)
            hr = cfg.hole_rules
            got = (sum(r.board_setup for r in cfg.rules.rules), hr and hr.via_value(pcb.vias[0], 'F.Cu'),
                   graded_via_hole_clearance(pcb, board))
        ok(got == want, f"{tag}: {got}")
    with mode('board'), pair_exchange.run_scope():
        ok(pair_exchange.board_run(), "a run under board is one")
    with mode('off'), pair_exchange.run_scope():
        ok(not pair_exchange.board_run(), "a run at 'off' of its own is not")


def grid():
    print("4. the grid a run starts on")
    import routing_defaults as defaults
    from finer_grid_rung import run_grid
    g = defaults.GRID_STEP
    small = (0, 0, 30, 60)
    for tag, spacing, box, want in (
            ('a third lost', 3.05 * g, small, g / 2),
            ('a multiple of the grid', 3 * g, small, g),
            ('a small loss', 3.6 * g, small, g),
            ('the half grid no better', 1.55 * g, small, g),
            ('over the cell cap', 3.05 * g, (0, 0, 2000, 2000), g)):
        got, why = run_grid(spacing / 2, spacing / 2, box, 4)
        ok(abs(got - want) < 1e-9 and bool(why) == (want != g), f"{tag}: {got:g}")


def main():
    with tempfile.TemporaryDirectory(prefix='t2244p_') as td:
        routed_board(td)
        saved_copper(td)
        lap_holes(td)
    grid()
    print('FAILED: ' + ', '.join(failures) if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
