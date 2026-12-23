#!/usr/bin/env python3
"""--escalation board routes to Board Setup's hole clearance at plated holes.

The board's own minimum is the floor of that policy, but the route held it at
unplated holes only: at a via or a plated pad it kept the copper clearance to
the ring, and copper came nearer the HOLE than the board allows (a 0.7/0.4 mm
via at clearance 0.127 leaves 0.277 mm to its hole; the board asked 0.3048).

The boards are those of test_1853_route_hole_clearance with the rule moved
from the .kicad_dru to the project's min_hole_clearance (0.254 mm).

  1. each *_tight board: at the nominal sizes SIG does not fit the rule. Under
     board it descends to a track or drill that does, and KiCad's DRC under
     the input's project is clean; under fab it routes as before, which that
     DRC fails;
  2. each *_fits board: SIG routes under board, KiCad's DRC under the input's
     project is clean, and the report names Board Setup, not the .kicad_dru;
  3. a .kicad_dru rule replaces the minimum, a smaller value included;
  4. nothing is added under another policy, for an ignored check, or twice.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

TESTS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(TESTS), 'py_router'))
sys.path.insert(0, TESTS)
import test_1853_route_hole_clearance as t  # noqa: E402
from test_1853_route_hole_clearance import NO_RULES, ok, route  # noqa: E402

RULE = 0.254


def stage(td, name, dru=NO_RULES, severity=None):
    board = t.stage(td, name, dru=dru)
    pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro, encoding='utf-8') as fh:
        doc = json.load(fh)
    ds = doc['board']['design_settings']
    ds['rules']['min_hole_clearance'] = RULE
    if severity:
        ds.setdefault('rule_severities', {})['hole_clearance'] = severity
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump(doc, fh)
    shutil.copy(pro, os.path.join(td, 'input_pro.json'))
    return board


def kicad(td, out, cli):
    """The DRC rows of ``out`` under the INPUT's project, opens left out."""
    shutil.copy(os.path.join(td, 'input_pro.json'), out[:-len('.kicad_pcb')] + '.kicad_pro')
    rep = out + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', rep, out],
                   capture_output=True, check=True, timeout=300)
    with open(rep, encoding='utf-8') as fh:
        return [v['type'] for v in json.load(fh)['violations']]


def run(td, name, policy):
    sub = os.path.join(td, f'{name}_{policy}')
    out, routed, _failed, log = route(sub, stage(sub, name), 'out', not name.startswith('newvia'),
                                      escalation=policy)
    return sub, out, routed == ['SIG'], log


def routes(td, cli):
    print("1-2. routed boards")
    kinds = ('track', 'pth', 'newvia')
    jobs = [(k + '_tight', p) for k in kinds for p in ('board', 'fab')]
    jobs += [(k + '_fits', 'board') for k in kinds]
    with ThreadPoolExecutor(4) as ex:
        got = dict(zip(jobs, ex.map(lambda j: run(td, *j), jobs)))
    for k in kinds:
        sub, out, routed, log = got[k + '_tight', 'board']
        ok(routed, f"{k}_tight: routed under board")
        if cli:
            rows = kicad(sub, out, cli)
            ok(rows == [], f"{k}_tight: KiCad's DRC is clean under the input's project: {rows}")
        sub, out, routed, log = got[k + '_tight', 'fab']
        ok(routed and 'Board Setup minimum' not in log, f"{k}_tight: routed under fab, as before")
        if cli:
            rows = kicad(sub, out, cli)
            ok('hole_clearance' in rows, f"{k}_tight: and KiCad fails that board: {rows}")
        sub, out, routed, log = got[k + '_fits', 'board']
        ok(routed, f"{k}_fits: routed under board")
        ok('Board Setup minimum (--escalation board): hole_clearance' in log
           and ".kicad_dru rule 'Board Setup" not in log, f"{k}_fits: the report names Board Setup")
        if cli:
            rows = kicad(sub, out, cli)
            ok(rows == [], f"{k}_fits: KiCad's DRC is clean under the input's project: {rows}")
    if not cli:
        print("  (no kicad-cli: KiCad's own verdict not asked)")


def table(td):
    print("3-4. the rule table")
    import fab_tiers
    from design_rules import hold_board_hole_rule
    before = fab_tiers.get_escalation_policy()[0]

    def value(tag, policy, **kw):
        fab_tiers.set_escalation_policy(policy)
        board = stage(os.path.join(td, 'table_' + tag), 'track_fits', **kw)
        pcb = t.load(board)
        cfg = t.rules_of(board, pcb)
        hold_board_hole_rule(cfg.rules, pcb, board)
        n = sum(r.board_setup for r in cfg.rules.rules)
        return n, cfg.hole_rules and cfg.hole_rules.via_value(pcb.vias[0], 'F.Cu')
    low = '(version 1)\n(rule "low"\n  (constraint hole_clearance (min 0.12mm)))\n'
    try:
        for tag, policy, kw, want in (
                ('board', 'board', {}, (1, RULE)),
                ('fab', 'fab', {}, (0, None)),
                ('off', 'off', {}, (0, None)),
                ('ignored', 'board', {'severity': 'ignore'}, (0, None)),
                ('dru', 'board', {'dru': low}, (1, 0.12))):
            got = value(tag, policy, **kw)
            ok(got == want, f"{tag}: {got}")
    finally:
        fab_tiers.set_escalation_policy(before)


def main():
    from kicad_oracle import find_kicad_cli
    with tempfile.TemporaryDirectory() as td:
        table(td)
        routes(td, find_kicad_cli(warn=False))
    print(f"\nFAILED ({len(t.FAILS)}): {t.FAILS}" if t.FAILS else "\nALL PASSED")
    return 1 if t.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
