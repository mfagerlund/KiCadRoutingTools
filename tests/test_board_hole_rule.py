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
  4. nothing is added under another policy, for an ignored check, or twice;
  5. a declared zero holds nothing, a missing rule is KiCad's factory 0.25;
  6. no via clamp beside the table, so a smaller .kicad_dru rule or an
     ignored check routes; a pad's clearance override stays at the minimum;
  7. the checks that put saved or rescue copper on the board without the map
     (rip_restore._conflict_sweep, net_rescue._leg_clear / _via_site_clear)
     hold the minimum from a hole both ways, and are as before under fab;
  8. a net class below the board's own clearance minimum routes at the minimum
     under board, KiCad's DRC under the input's project clean; under fab it
     routes at the class. A lower --clearance-ceiling is the user's word.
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


def stage(td, name, dru=NO_RULES, severity=None, rule=RULE):
    board = t.stage(td, name, dru=dru)
    pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro, encoding='utf-8') as fh:
        doc = json.load(fh)
    ds = doc['board']['design_settings']
    if rule is None:
        ds['rules'].pop('min_hole_clearance', None)
    else:
        ds['rules']['min_hole_clearance'] = rule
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
    from dataclasses import replace
    from design_rules import hold_board_hole_rule
    from obstacle_map import graded_via_hole_clearance
    before = fab_tiers.get_escalation_policy()[0]

    def value(tag, policy, **kw):
        fab_tiers.set_escalation_policy(policy)
        board = stage(os.path.join(td, 'table_' + tag), 'track_fits', **kw)
        pcb = t.load(board)
        cfg = t.rules_of(board, pcb)
        hold_board_hole_rule(cfg.rules, pcb, board)
        n = sum(r.board_setup for r in cfg.rules.rules)
        hr = cfg.hole_rules
        ok(graded_via_hole_clearance(pcb, board) == (RULE if policy == 'off' else 0.0),
           f"{tag}: the via clamp is --escalation off's alone")
        pad = next(p for ps in pcb.pads_by_net.values() for p in ps)
        plain = hr and hr.pad_copper_value(pad)
        want_floor = 0.25 if kw.get('rule', RULE) is None else RULE
        over = replace(pad, local_clearance=0.05)
        ok((hr and hr.pad_copper_value(over)) == (want_floor if n else plain),
           f"{tag}: a pad's clearance override is held at the minimum")
        return n, hr and hr.via_value(pcb.vias[0], 'F.Cu')
    low = '(version 1)\n(rule "low"\n  (constraint hole_clearance (min 0.12mm)))\n'
    try:
        for tag, policy, kw, want in (
                ('board', 'board', {}, (1, RULE)),
                ('fab', 'fab', {}, (0, None)),
                ('off', 'off', {}, (0, None)),
                ('ignored', 'board', {'severity': 'ignore'}, (0, None)),
                ('zero', 'board', {'rule': 0.0}, (0, None)),
                ('missing', 'board', {'rule': None}, (1, 0.25)),
                ('dru', 'board', {'dru': low}, (1, 0.12))):
            got = value(tag, policy, **kw)
            ok(got == want, f"{tag}: {got}")
    finally:
        fab_tiers.set_escalation_policy(before)


def off_map(td):
    print("7. copper laid without the map")
    import contextlib
    import io
    import fab_tiers
    from kicad_parser import Segment, Via
    from net_rescue import _leg_clear, _via_site_clear
    from rip_restore import _copper_conflicts
    before = fab_tiers.get_escalation_policy()[0]
    try:
        for policy in ('board', 'fab'):
            fab_tiers.set_escalation_policy(policy)
            board = stage(os.path.join(td, 'offmap_' + policy), 'track_fits')
            pcb = t.load(board)
            cfg = t.rules_of(board, pcb)
            sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
            old = pcb.vias[0]
            # the one other net's via, alone on the board: ring 0.6, hole 0.4
            v = Via(old.x, old.y, 0.6, 0.4, list(old.layers), old.net_id)
            pcb.footprints, pcb.pads_by_net, pcb.segments, pcb.vias = {}, {}, [], [v]
            held = policy == 'board'
            ring = 0.3 + cfg.clearance               # from its centre
            hole = 0.2 + RULE
            assert hole > ring + 0.02, (hole, ring)
            for tag, gap, clear in (('between the two', (ring + hole) / 2, not held),
                                    ('past both', hole + 0.005, True)):
                y = v.y + gap + 0.05                 # a 0.1 mm track
                pts = [(v.x - 2, y), (v.x + 2, y)]
                s = Segment(*pts[0], *pts[1], 0.1, 'F.Cu', sig)
                got = (not _copper_conflicts(pcb, cfg, {sig}, [s], []),
                       _leg_clear(pcb, pts, 'F.Cu', 0.1, cfg.clearance, sig, cfg))
                ok(got == (clear, clear), f"{policy}: a track {tag}: {got}")
                r = cfg.via_size / 2                 # the new via's ring
                x = v.x + gap + r
                n = Via(x, v.y, cfg.via_size, cfg.via_drill, list(old.layers), sig)
                with contextlib.redirect_stdout(io.StringIO()):
                    got = (not _copper_conflicts(pcb, cfg, {sig}, [], [n]),
                           _via_site_clear(pcb, x, v.y, cfg, sig))
                ok(got == (clear, clear), f"{policy}: a via {tag}: {got}")
            # and the other way: a new via's hole from a track there before
            half = max(cfg.via_size / 2 + cfg.clearance, cfg.via_drill / 2 + RULE)
            wide = cfg.via_size / 2 + cfg.clearance
            if half > wide + 0.002:
                x, y = v.x + 10, v.y + 10
                pcb.vias = []
                pcb.segments = [Segment(x - 2, y + (half + wide) / 2 + 0.05, x + 2,
                                        y + (half + wide) / 2 + 0.05, 0.1, 'F.Cu', old.net_id)]
                n = Via(x, y, cfg.via_size, cfg.via_drill, list(old.layers), sig)
                got = (not _copper_conflicts(pcb, cfg, {sig}, [], [n]),
                       _via_site_clear(pcb, x, y, cfg, sig))
                ok(got == (not held, not held), f"{policy}: a via's own hole by a track: {got}")
            else:
                ok(False, f"{policy}: the via's own hole is not the tighter ({half}, {wide})")
    finally:
        fab_tiers.set_escalation_policy(before)


def low_class(td, cli):
    print("8. a net class below the board's clearance minimum")
    from argparse import Namespace
    from fab_tiers import hold_board_min_clearance

    def board_of(sub, least):
        board = stage(sub, 'track_fits', rule=0.0)
        pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
        with open(pro, encoding='utf-8') as fh:
            doc = json.load(fh)
        doc['board']['design_settings']['rules']['min_clearance'] = least
        have = min(c['clearance'] for c in doc['net_settings']['classes'])
        with open(pro, 'w', encoding='utf-8') as fh:
            json.dump(doc, fh)
        shutil.copy(pro, os.path.join(sub, 'input_pro.json'))
        return board, have
    probe, have = board_of(os.path.join(td, 'low_probe'), 0.5)
    least = round(have + 0.02, 4)
    for policy, ceiling, least_, want in (
            ('board', None, 0.5, 0.5), ('fab', None, 0.5, have), ('off', None, 0.5, have),
            ('board', 0.3, 0.5, have), ('board', None, have / 2, have)):
        b, _ = board_of(os.path.join(td, 'low_probe'), least_)
        a = Namespace(clearance=have, escalation=policy, clearance_ceiling=ceiling)
        hold_board_min_clearance(a, b)
        ok(abs(a.clearance - want) < 1e-9,
           f"{policy}, ceiling {ceiling}, minimum {least_:g}: {a.clearance:g} mm")

    def one(policy):
        sub = os.path.join(td, 'low_' + policy)
        board, _ = board_of(sub, least)
        return (sub,) + route(sub, board, 'out', True, escalation=policy)
    with ThreadPoolExecutor(2) as ex:
        got = dict(zip(('board', 'fab'), ex.map(one, ('board', 'fab'))))
    for policy, (sub, out, routed, _failed, log) in got.items():
        ok(routed == ['SIG'], f"{policy}: routed")
        ok(("raised to the board's own minimum" in log) == (policy == 'board'),
           f"{policy}: the step says so only under board")
        if cli and policy == 'board':
            rows = kicad(sub, out, cli)
            ok(rows == [], f"{policy}: KiCad's DRC is clean under the input's project: {rows}")


def main():
    from kicad_oracle import find_kicad_cli
    with tempfile.TemporaryDirectory() as td:
        table(td)
        off_map(td)
        low_class(td, find_kicad_cli(warn=False))
        routes(td, find_kicad_cli(warn=False))
    print(f"\nFAILED ({len(t.FAILS)}): {t.FAILS}" if t.FAILS else "\nALL PASSED")
    return 1 if t.FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
