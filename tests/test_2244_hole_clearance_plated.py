#!/usr/bin/env python3
"""#2244 item 1: Board Setup's min_hole_clearance binds every hole.

KiCad holds copper of one net off the hole of another net's via or plated
pad at Board Setup's `min_hole_clearance`, as it does at an unplated hole.
The route step read that value but held it only at NPTH walls: plated holes
and vias stood at copper clearance from their ring. A board whose minimum
reaches past ring + clearance came back with hole_clearance errors under its
own rules.

The value now joins the #1853 hole-rule walk as a floor: every pair the walk
answers is answered at least at the board's minimum, through the same
machinery that routes a `.kicad_dru` hole_clearance rule.

The fixtures are #1853's (tests/fixtures/1853), staged with the rule file
emptied and the project's min_hole_clearance raised to 0.254 mm, the value
the `.kicad_dru` rule carried there. The same tight/fits outcomes must hold.

Checks:
  1. the walk: a floor alone installs it, the floor answers every hole, a
     binding rule replaces it (larger, smaller, or ignored, as KiCad and
     check_drc read it), nothing is installed at a minimum the ring and
     clearance already cover, and that gate counts per-layer and scoped
     clearance rules and an offset drill's thinner ring;
  2. a new via's keep-out grows by the floor's excess, and the hole-rule
     gate every other generator asks (plane taps, fan-outs, the rip-up
     restore) refuses copper inside the floor;
  3. *_tight boards: SIG is not routed at 0.254 and is routed at 0.1;
  4. *_fits boards: SIG routes, its track stands the minimum off the hole,
     check_drc is clean.
"""
import json
import os
import shutil
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import check, evidence  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
FIX = os.path.join(TESTS, 'fixtures', '1853')
FAILS = []
NO_RULES = '(version 1)\n'
FLOOR = 0.254


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def stage(td, name, min_hole=FLOOR, dru=NO_RULES):
    """The fixture with its rule file replaced and min_hole_clearance set."""
    os.makedirs(td, exist_ok=True)
    for ext in ('.kicad_pcb', '.kicad_dru'):
        shutil.copy(evidence(os.path.join(FIX, name + ext), 'the fixture'),
                    os.path.join(td, name + ext))
    with open(os.path.join(td, name + '.kicad_dru'), 'w', encoding='utf-8') as fh:
        fh.write(dru)
    with open(evidence(os.path.join(FIX, name + '.kicad_pro'), 'the project'),
              encoding='utf-8') as fh:
        pro = json.load(fh)
    pro['board']['design_settings']['rules']['min_hole_clearance'] = min_hole
    with open(os.path.join(td, name + '.kicad_pro'), 'w', encoding='utf-8') as fh:
        json.dump(pro, fh, indent=2)
    return os.path.join(td, name + '.kicad_pcb')


def route(td, board, tag):
    out = os.path.join(td, tag + '.kicad_pcb')
    summary = os.path.join(td, tag + '.json')
    args = ['--nets', 'SIG', '--grid-step', '0.01', '--escalation', 'off',
            '--json-out', summary, '--layers', 'F.Cu']
    r = check(PY + [os.path.join(REPO, 'py_router', 'route.py'), board, out] + args,
              accept=True, timeout=900)
    with open(evidence(summary, 'the summary'), encoding='utf-8') as fh:
        doc = json.load(fh)
    return (out, sorted(doc.get('routed_single') or []),
            sorted(doc.get('failed_single') or []), (r.stdout or '') + (r.stderr or ''))


def load(board):
    from kicad_parser import parse_kicad_pcb
    return parse_kicad_pcb(board)


def rules_of(board, pcb):
    import contextlib
    import io
    from routing_config import GridRouteConfig
    from design_rules import install_design_rules
    cfg = GridRouteConfig(grid_step=0.01, clearance=0.0889, track_width=0.1,
                          via_size=0.6, via_drill=0.3,
                          layers=list(pcb.board_info.copper_layers))
    with contextlib.redirect_stdout(io.StringIO()):
        install_design_rules(cfg, board, pcb)
    return cfg


def sig_reach(pcb, x, y):
    from geometry_utils import point_to_segment_distance
    sig = next(n for n in pcb.nets.values() if n.name == 'SIG').net_id
    return min(point_to_segment_distance(x, y, s.start_x, s.start_y, s.end_x, s.end_y)
               for s in pcb.segments if s.net_id == sig)


def rule(value):
    return ('(version 1)\n(rule "holes"\n'
            f'  (constraint hole_clearance (min {value}mm)))\n')


IGNORE = ('(version 1)\n(rule "holes"\n'
          '  (severity ignore)\n  (constraint hole_clearance (min 0.1mm)))\n')


def clr(value, clause):
    return ('(version 1)\n(rule "thin"\n'
            f'  {clause}\n  (constraint clearance (min {value}mm)))\n')


def gate(td):
    print("1b. the gate counts every clearance the board may hold copper at")
    from hole_rule_routing import _thinnest_ring
    b = stage(os.path.join(td, 'g_probe'), 'track_fits', min_hole=0.0)
    p = load(b)
    c = rules_of(b, p)
    ring = _thinnest_ring(c, p)
    # above ring + 0.01, at or under ring + the run's clearance
    mh = round(ring + 0.05, 4)
    b0 = stage(os.path.join(td, 'g_none'), 'track_fits', min_hole=mh)
    ok(rules_of(b0, load(b0)).hole_rules is None,
       f"min {mh} under ring {ring:g} + clearance installs nothing")
    for tag, clause in (('a per-layer rule', '(layer "F.Cu")'),
                        ('a scoped rule', '(condition "A.NetName == \'SIG\'")')):
        b1 = stage(os.path.join(td, 'g_' + tag.split()[1]), 'track_fits',
                   min_hole=mh, dru=clr(0.01, clause))
        h = rules_of(b1, load(b1)).hole_rules
        ok(h is not None and abs(h.floor - mh) < 1e-9,
           f"{tag} at 0.01 brings the floor in: {getattr(h, 'floor', None)}")
    from types import SimpleNamespace as NS
    cfg = NS(via_size=0.8, via_drill=0.4, net_via_sizes={})
    pad = NS(drill=1.0, drill_w=0.0, drill_h=0.0, pad_type='thru_hole',
             size_x=1.7, size_y=1.7, global_x=10.0, global_y=10.0,
             hole_x=10.3, hole_y=10.0)
    pcbx = NS(vias=[], footprints={'U': NS(pads=[pad])})
    got = _thinnest_ring(cfg, pcbx)
    ok(abs(got - 0.05) < 1e-9, f"an offset drill's near-side ring counts: {got}")
    rot = NS(**dict(vars(pad), hole_x=10.0 + 0.3 * 0.6, hole_y=10.0 + 0.3 * 0.8))
    got = _thinnest_ring(cfg, NS(vias=[], footprints={'U': NS(pads=[rot])}))
    ok(abs(got - 0.05) < 1e-9, f"a rotated offset counts its full length: {got}")
    custom = NS(**dict(vars(pad), size_x=4.0, size_y=4.0, anchor_size=(1.2, 1.2),
                       hole_x=10.0))
    got = _thinnest_ring(cfg, NS(vias=[], footprints={'U': NS(pads=[custom])}))
    ok(abs(got - 0.1) < 1e-9, f"a custom pad's ring is its anchor's: {got}")


def walk(td):
    print("1. the walk")
    from hole_rule_routing import RoutedHoleRules
    b0 = stage(os.path.join(td, 'w_zero'), 'track_fits', min_hole=0.0)
    c0 = rules_of(b0, load(b0))
    ok(c0.hole_rules is None, "a zero minimum and no rule install nothing")
    b1 = stage(os.path.join(td, 'w_low'), 'track_fits', min_hole=0.1)
    c1 = rules_of(b1, load(b1))
    ok(c1.hole_rules is None,
       "a minimum no larger than the thinnest ring plus clearance installs nothing")
    dr = c0.rules
    ok(dr is not None and bool(RoutedHoleRules(dr, None, floor=FLOOR)),
       "a floor with no rule is something to route to")
    ok(dr is not None and not RoutedHoleRules(dr, None), "no rule and no floor is nothing")
    board = stage(os.path.join(td, 'w_floor'), 'track_fits')
    pcb = load(board)
    hr = rules_of(board, pcb).hole_rules
    via = pcb.vias[0]
    ok(hr is not None and all(abs((hr.via_value(via, l) or 0) - FLOOR) < 1e-9
                              for l in pcb.board_info.copper_layers),
       f"the board's minimum answers a via's hole on every layer: "
       f"{hr.via_value(via, 'F.Cu') if hr else None}")
    for tag, dru, want in (('a larger rule', rule(0.35), 0.35),
                           ('a smaller rule', rule(0.15), 0.15),
                           ('an ignored rule', IGNORE, None)):
        b = stage(os.path.join(td, 'w_' + tag.replace(' ', '_')), 'track_fits',
                  dru=dru)
        p = load(b)
        h = rules_of(b, p).hole_rules
        got = h.via_value(p.vias[0], 'F.Cu') if h is not None else None
        ok((got is None) if want is None else
           (got is not None and abs(got - want) < 1e-9),
           f"{tag} replaces the floor: {got}")


def growth(td):
    print("2. a new via's keep-out")
    board = stage(os.path.join(td, 'grow'), 'newvia_fits')
    cfg = rules_of(board, load(board))
    want = 0.15 + FLOOR - 0.3 - 0.0889
    ok(abs(cfg.via_hole_extra(0.0889) - want) < 1e-9,
       f"grows by drill/2 + minimum - size/2 - clearance = {want:.4f} mm: "
       f"{cfg.via_hole_extra(0.0889):.4f}")


def refusal(td):
    print("2b. the hole-rule gate holds the floor with no rule")
    from check_drc import hole_rule_refusal
    from kicad_parser import Segment
    for tag, mh, refused in (('w_gate', FLOOR, True), ('w_gate0', 0.0, False)):
        b = stage(os.path.join(td, tag), 'track_fits', min_hole=mh)
        p = load(b)
        dr = rules_of(b, p).rules
        v = p.vias[0]
        other = next(n.net_id for n in p.nets.values()
                     if n.net_id not in (0, v.net_id))
        w = 0.1
        # clear of the via's ring by clearance + 0.01, inside the floor of its hole
        x = v.x + v.size / 2.0 + w / 2.0 + 0.0889 + 0.01
        seg = Segment(x, v.y - 1.0, x, v.y + 1.0, w, 'F.Cu', other)
        why = hole_rule_refusal(p, dr, [seg], [])
        ok(bool(why) == refused,
           f"min_hole_clearance {mh}: a track {x - v.x - w / 2.0 - v.drill / 2.0:.3f} mm "
           f"off another net's via hole is {'refused' if refused else 'free'}: {why!r}")


def tight(td, name):
    print(f"3. {name}")
    sub = os.path.join(td, name)
    _o, routed, failed, _l = route(sub, stage(sub, name), 'with')
    ok(routed == [] and failed == ['SIG'],
       f"at min_hole_clearance {FLOOR} SIG is not routed: {routed} / {failed}")
    sub2 = os.path.join(td, name + '_low')
    _o, routed, failed, _l = route(sub2, stage(sub2, name, min_hole=0.1), 'low')
    ok(routed == ['SIG'], f"at 0.1 it is routed: {routed} / {failed}")


def fits(td, name):
    print(f"4. {name}")
    sub = os.path.join(td, name)
    out, routed, failed, _l = route(sub, stage(sub, name), 'out')
    ok(routed == ['SIG'] and failed == [], f"SIG routes: {routed} / {failed}")
    d = sig_reach(load(out), 15.0, 6.0)
    need = 0.15 + FLOOR + 0.05
    ok(d >= need - 1e-6, f"its track stays {d:.3f} mm from the hole's centre (needs {need:.3f})")
    r = check(PY + [os.path.join(REPO, 'py_router', 'check_drc.py'),
                    evidence(out, 'the routed board'), '--clearance-margin-mm', '0.0005'],
              accept=True)
    ok('NO DRC VIOLATIONS FOUND' in (r.stdout or ''), "check_drc is clean")


def main():
    with tempfile.TemporaryDirectory() as td:
        walk(td)
        gate(td)
        growth(td)
        refusal(td)
        tight(td, 'track_tight')
        tight(td, 'pth_tight')
        fits(td, 'track_fits')
        fits(td, 'pth_fits')
    if FAILS:
        print(f"\nFAILED ({len(FAILS)}):")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("\nALL PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
