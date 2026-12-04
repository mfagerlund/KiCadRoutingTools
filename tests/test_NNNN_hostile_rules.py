#!/usr/bin/env python3
"""Hostile rules: every routing path against a board whose rules are far from
the router's defaults, graded by KiCad under the board's own rules.

A stage that looks a limit up for itself (a config scalar, a router default, a
constant) instead of asking the board's rules passes every board whose rules
equal the defaults. This board's rules equal none of them:

    copper to edge      0.5    (router: 0 = "use the track clearance")
    clearance           0.2    (default 0.25, fork fixtures 0.1016)
    hole to hole        0.5    (default 0.2)
    hole clearance      0.4    (default: the track clearance)
    via                 0.8 / 0.4, annular ring 0.15
    track width         0.25 in the class, 0.3 minimum on the outer layers
                        (.kicad_dru, per layer)
    net HV              clearance 0.5 (.kicad_dru, per net)

The board tempts each of them: a part 0.7 mm from the edge, two parts back to
back 0.8 mm from the edge, an NPTH hole on the straight line between the two
ends of most nets, a through-hole header and a net with its own clearance.

`route.py` routes it once per row of KNOBS, as a user would call it (no size
or clearance argument: the board decides). Each result is graded twice:

  1. kicad-cli DRC with the INPUT board's .kicad_pro and .kicad_dru beside the
     routed board (route.py's own project file is replaced: it may have been
     adjusted to the routed sizes). No copper error may be added.
  2. The limits the run reports it used (`rules_used` in JSON_SUMMARY) against
     the board's rules, both ways: none stricter except the entries of
     STRICTER and the run's own `held` list, none looser except MAY_SHRINK,
     each with its reason. A run that reports no limit for a rule fails.

Rows run with `--escalation board`: the default (`fab`) may retry below the
board's floors and says so, which is not what this test grades.

KNOBS must name every opt-in knob the fork adds to `env_knobs` (FORK_KNOBS
below is the list; a new `_opt_in` knob that is in neither KNOBS nor
NOT_ROUTING fails the test).

    python tests/test_NNNN_hostile_rules.py              # all rows
    python tests/test_NNNN_hostile_rules.py --only mirror_pads --keep DIR
"""
import argparse
import concurrent.futures
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool, tool_env  # noqa: E402

# The board's rules.
EDGE, CLR, H2H, HOLE = 0.5, 0.2, 0.5, 0.4
VIA, DRILL, ANNULAR = 0.8, 0.4, 0.15
WIDTH, OUTER_WIDTH, HV_CLR = 0.25, 0.3, 0.5
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']

BOX = (100.0, 100.0, 130.0, 120.0)
UX, UY, COL, ROWS, PITCH = 101.9, 110.0, 1.5, 8, 0.8
PAD, SMALL = (1.2, 0.45), (0.6, 0.6)
JX, JPITCH, JN = 126.5, 2.2, 7
HX, HY, HDRILL = 114.0, 110.0, 3.0
# A cut-out inside the outline, beside the back-to-back pair E1 / E2: the via
# site nearest that pair is 0.3 mm from it, legal against the outline's
# bounding box and against a router clearance, not against the edge rule.
SLOT = (105.6, 118.2, 106.6, 119.6)

# One row per routed run: name -> environment. The first is the default path.
KNOBS = {
    'default': {},
    'escape_reserve': {'KICAD_ESCAPE_RESERVE': '1'},
    'escape_lane': {'KICAD_ESCAPE_RESERVE': '1', 'KICAD_ESCAPE_LANE': '1'},
    'escape_each_part': {'KICAD_ESCAPE_RESERVE': '1', 'KICAD_ESCAPE_EACH_PART': '1'},
    'escape_pins': {'KICAD_ESCAPE_RESERVE': '1', 'KICAD_ESCAPE_PINS': '1'},
    'escape_neck': {'KICAD_ESCAPE_RESERVE': '1', 'KICAD_ESCAPE_NECK': '1'},
    'escape_yield': {'KICAD_ESCAPE_RESERVE': '1', 'KICAD_ESCAPE_YIELD': '1'},
    'fine_escape': {'KICAD_FINE_ESCAPE': '1'},
    'fine_net_floor': {'KICAD_FINE_ESCAPE': '1', 'KICAD_FINE_NET_FLOOR': '1'},
    'hole_floor': {'KICAD_HOLE_FLOOR': '1'},
    'relax_via': {'KICAD_RELAX_VIA': '1'},
    'relax_via_grid': {'KICAD_RELAX_VIA': '1', 'KICAD_RELAX_VIA_GRID': '1'},
    'relax_corner': {'KICAD_RELAX_CORNER': '1'},
    'relax_corner_fine': {'KICAD_RELAX_CORNER': '1', 'KICAD_RELAX_CORNER_FINE': '1'},
    'relax_width': {'KICAD_RELAX_WIDTH': '1'},
    'via_class_first': {'KICAD_VIA_CLASS_FIRST': '1'},
    'pair_rip': {'KICAD_PAIR_RIP': '1'},
    'mirror_pads': {'KICAD_MIRROR_PADS': '1'},
    'mirror_pads_reach': {'KICAD_MIRROR_PADS': '1', 'KICAD_MIRROR_PADS_REACH': '4'},
    'all': None,          # every knob above at once, filled in below
}
KNOBS['all'] = {k: v for env in KNOBS.values() if env for k, v in env.items()}

# Fork opt-in knobs that place or check no copper, with the reason.
NOT_ROUTING = {
    'KICAD_ORACLE_BASE_INCREMENTAL': 'how the KiCad recheck is run, no copper',
}

# Limits a run may hold stricter than the board's rules: key of `rules_used`
# -> reason. Anything else stricter fails.
STRICTER = {}

# Sizes a knob may take BELOW the run's value: the board's rule for them is a
# floor (min_via_diameter, min_through_hole_diameter), not the class value the
# fixture compares with, and kicad-cli grades the floor.
MAY_SHRINK = {
    'via_size': 'relax-via and the fine-escape vias draw a smaller via the '
                "board's minimums allow",
    'via_drill': 'same',
}

# KiCad DRC error types that say copper is where the rules forbid it.
COPPER_ERRORS = (
    'clearance', 'copper_edge_clearance', 'hole_clearance', 'hole_to_hole',
    'hole_near_hole', 'track_width', 'via_diameter', 'annular_width',
    'drill_out_of_range', 'shorting_items', 'tracks_crossing', 'items_not_allowed',
    'microvia_drill_out_of_range', 'via_hole_larger_than_pad', 'connection_width',
)


def _pad(num, kind, x, y, net, name, layers, size, drill=None):
    d = f'\n\t\t\t(drill {drill})' if drill else ''
    n = f'\n\t\t\t(net {net} "{name}")' if net else ''
    lay = ' '.join(f'"{la}"' for la in layers)
    shape = 'circle' if drill else 'rect'
    return (f'\t\t(pad "{num}" {kind} {shape}\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {size[0]} {size[1]}){d}\n\t\t\t(layers {lay}){n}\n\t\t)\n')


def _smd(num, x, y, net, name, layer, size=PAD):
    return _pad(num, 'smd', x, y, net, name, [layer], size)


def _fp(ref, x, y, pads, layer='F.Cu'):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -6 0)\n'
            f'\t\t\t(layer "F.Fab")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def board_text():
    """The board. Nets: L<k> / R<k> from U1's two columns to the header J1 and
    to small parts; HV with its own clearance; PE and PB mirrored pad pairs."""
    names = ([f'L{k}' for k in range(ROWS)] + [f'R{k}' for k in range(ROWS)]
             + ['HV', 'PE', 'XE', 'XF'])
    ids = {n: 1 + i for i, n in enumerate(names)}
    right = {3: 'XE', 4: 'XF'}
    u1 = []
    for k in range(ROWS):
        y = (k - (ROWS - 1) / 2) * PITCH
        ln, rn = f'L{k}', right.get(k, f'R{k}')
        u1.append(_smd(str(1 + k), -COL, y, ids[ln], ln, 'F.Cu'))
        u1.append(_smd(str(1 + k + ROWS), COL, y, ids[rn], rn, 'F.Cu'))
    body = _fp('U1', UX + COL, UY, u1)
    # J1: through-hole header on the far side; L0..L6 end here.
    j1 = [_pad(str(1 + i), 'thru_hole', 0.0, (i - (JN - 1) / 2) * JPITCH, ids[f'L{i}'], f'L{i}',
               ['*.Cu', '*.Mask'], (1.5, 1.5), 0.9) for i in range(JN)]
    body += _fp('J1', JX, UY, j1)
    # H1: an NPTH hole on the straight line from U1 to J1.
    body += _fp('H1', HX, HY, [_pad('', 'np_thru_hole', 0.0, 0.0, 0, '',
                                    ['*.Cu', '*.Mask'], (HDRILL, HDRILL), HDRILL)])
    # C1 on the back, R<k> pads right under U1's right column (mirror pairs),
    # and its other pads on to the far side.
    c = []
    for i, k in enumerate((1, 2, 5, 6, 7)):
        c.append(_fp(f'C{1 + i}', UX + 2 * COL, UY + (k - (ROWS - 1) / 2) * PITCH, [
            _smd('1', 0.0, 0.0, ids[f'R{k}'], f'R{k}', 'B.Cu', SMALL)], 'B.Cu'))
    body += ''.join(c)
    # R1..R5: the far ends of R<k>, on the front beyond the hole.
    for i, k in enumerate((1, 2, 5, 6, 7)):
        body += _fp(f'R{1 + i}', 120.0, 103.0 + 3.5 * i, [
            _smd('1', 0.0, 0.0, ids[f'R{k}'], f'R{k}', 'F.Cu', SMALL),
            _smd('2', 1.2, 0.0, ids['L7'] if i == 0 else 0, 'L7' if i == 0 else '',
                 'F.Cu', SMALL)])
    # HV: its far pad sits between two other nets' pads.
    body += _fp('D1', 109.0, 103.0, [
        _smd('1', 0.0, 0.0, ids['HV'], 'HV', 'F.Cu', SMALL),
        _smd('2', 1.4, 0.0, ids['R1'], 'R1', 'F.Cu', SMALL)])
    body += _fp('D2', 123.2, 118.2, [
        _smd('1', 0.0, 0.0, ids['HV'], 'HV', 'F.Cu', SMALL),
        _smd('2', 1.4, 0.0, ids['R0'], 'R0', 'F.Cu', SMALL)])
    # E1 / E2 back to back, 0.8 mm (pad edge) from the bottom edge and 1.1 mm
    # from the cut-out; nothing else near, so their shared via stays.
    ex, ey = 108.0, BOX[3] - 1.1
    body += _fp('E1', ex, ey, [_smd('1', 0.0, 0.0, ids['PE'], 'PE', 'F.Cu', SMALL)])
    body += _fp('E2', ex, ey, [_smd('1', 0.0, 0.0, ids['PE'], 'PE', 'B.Cu', SMALL)], 'B.Cu')
    # X1: the far ends of XE and XF.
    body += _fp('X1', 116.0, 117.5, [
        _smd('1', 0.0, 0.0, ids['XE'], 'XE', 'F.Cu', SMALL),
        _smd('2', 1.4, 0.0, ids['XF'], 'XF', 'F.Cu', SMALL)])
    nets = ['(net 0 "")'] + [f'(net {i} "{n}")' for n, i in ids.items()]
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_hostile_rules")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
            '\t\t(1 "F.Mask" user)\n\t\t(3 "B.Mask" user)\n'
            '\t\t(35 "F.Fab" user)\n\t\t(25 "Edge.Cuts" user)\n\t)\n\t'
            + '\n\t'.join(nets) + '\n' + body +
            f'\t(gr_rect\n\t\t(start {BOX[0]:.4f} {BOX[1]:.4f})\n'
            f'\t\t(end {BOX[2]:.4f} {BOX[3]:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n\t\t(fill none)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n'
            f'\t(gr_rect\n\t\t(start {SLOT[0]:.4f} {SLOT[1]:.4f})\n'
            f'\t\t(end {SLOT[2]:.4f} {SLOT[3]:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n\t\t(fill none)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def project():
    return {
        'board': {'design_settings': {'rules': {
            'min_clearance': CLR, 'min_copper_edge_clearance': EDGE,
            'min_hole_to_hole': H2H, 'min_hole_clearance': HOLE,
            'min_track_width': 0.2, 'min_via_diameter': VIA,
            'min_through_hole_diameter': DRILL, 'min_via_annular_width': ANNULAR,
        }}},
        'net_settings': {'classes': [{
            'name': 'Default', 'clearance': CLR, 'track_width': WIDTH,
            'via_diameter': VIA, 'via_drill': DRILL,
            'diff_pair_gap': 0.25, 'diff_pair_width': 0.25,
            'microvia_diameter': 0.3, 'microvia_drill': 0.1,
        }]},
    }


DRU = (
    '(version 1)\n'
    '(rule "outer width"\n\t(layer outer)\n'
    f'\t(constraint track_width (min {OUTER_WIDTH}mm)))\n'
    '(rule "hv"\n\t(condition "A.NetName == \'HV\'")\n'
    f'\t(constraint clearance (min {HV_CLR}mm)))\n'
)


def write_board(d, name='hostile'):
    p = os.path.join(d, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8', newline='\n') as f:
        f.write(board_text())
    with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump(project(), f, indent=1)
    with open(os.path.join(d, name + '.kicad_dru'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(DRU)
    return p


def kicad_drc(cli, board):
    """KiCad's DRC items of `board` under the project files beside it."""
    out = board[:-len('.kicad_pcb')] + '.drc.json'
    r = subprocess.run([cli, 'pcb', 'drc', board, '--format', 'json', '-o', out,
                        '--severity-all', '--all-track-errors'],
                       capture_output=True, text=True, timeout=300)
    if r.returncode not in (0, 5) or not os.path.isfile(out):
        raise RuntimeError(f'kicad-cli drc failed on {board}: {r.stdout}{r.stderr}')
    with open(out, encoding='utf-8') as f:
        doc = json.load(f)
    return doc.get('violations', []), doc.get('unconnected_items', [])


def copper_errors(violations):
    out = {}
    for v in violations:
        if v.get('type') in COPPER_ERRORS:
            out.setdefault(v['type'], []).append(v.get('description', ''))
    return out


def route(d, name, env_add, src):
    """One route.py run in its own folder; the graded board carries the INPUT
    board's project and rule files."""
    run = os.path.join(d, name)
    os.makedirs(run, exist_ok=True)
    board = os.path.join(run, 'in.kicad_pcb')
    for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
        shutil.copyfile(src[:-len('.kicad_pcb')] + ext, board[:-len('.kicad_pcb')] + ext)
    out = os.path.join(run, 'out.kicad_pcb')
    env = tool_env()
    for k in list(env):
        if k.startswith('KICAD_') and k in FORK_KNOBS:
            del env[k]
    env.update(env_add)
    r = subprocess.run([sys.executable, tool('route.py'), board, '--output', out,
                        '--escalation', 'board', '--layers'] + LAYERS,
                       capture_output=True, text=True, env=env, timeout=900,
                       encoding='utf-8', errors='replace')
    with open(os.path.join(run, 'route.log'), 'w', encoding='utf-8') as f:
        f.write(r.stdout + '\n--- stderr ---\n' + r.stderr)
    graded = os.path.join(run, 'graded.kicad_pcb')
    if os.path.isfile(out):
        shutil.copyfile(out, graded)
        for ext in ('.kicad_pro', '.kicad_dru'):
            shutil.copyfile(src[:-len('.kicad_pcb')] + ext, graded[:-len('.kicad_pcb')] + ext)
    summary = {}
    for line in r.stdout.splitlines():
        if line.startswith('JSON_SUMMARY:'):
            try:
                summary = json.loads(line[len('JSON_SUMMARY:'):])
            except ValueError:
                pass
    return {'name': name, 'code': r.returncode, 'out': graded if os.path.isfile(out) else None,
            'log': r.stdout, 'summary': summary}


def fork_knobs():
    """The opt-in knobs of `env_knobs` this test must cover: all of them whose
    module the fork adds (FORK_KNOBS is the list at the time of writing; a new
    `_opt_in` knob must be added to KNOBS or NOT_ROUTING, or to UPSTREAM)."""
    with open(os.path.join(ROOT, 'py_router', 'env_knobs.py'), encoding='utf-8') as f:
        return set(re.findall(r"_opt_in\(\s*'(KICAD_\w+)'", f.read()))


FORK_KNOBS = {k for env in KNOBS.values() if env for k in env} | set(NOT_ROUTING)


def off_rule(used, rules):
    """Limits of `rules_used` away from the board's rule, in both directions:
    [(key, 'stricter' | 'looser', used, rule)]. Every stage's value counts:
    `rules_used` carries the smallest and the largest handed out."""
    out = []
    for key, rule in rules.items():
        got = used.get(key)
        if not isinstance(got, dict):
            continue
        if got['max'] > rule + 1e-6:
            out.append((key, 'stricter', got['max'], rule))
        if got['min'] < rule - 1e-6 and key not in MAY_SHRINK:
            out.append((key, 'looser', got['min'], rule))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', action='append')
    ap.add_argument('--keep', help='run in this folder and leave the boards there')
    a = ap.parse_args()
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('SKIP: kicad-cli not found')
        return 0
    d = a.keep or tempfile.mkdtemp(prefix='t_hostile_rules_')
    os.makedirs(d, exist_ok=True)
    errs = []
    try:
        src = write_board(d)
        base, _open = kicad_drc(cli, src)
        base_err = copper_errors(base)
        if base_err:
            errs.append(f'the unrouted board already has copper errors: {base_err}')
        rows = {n: e for n, e in KNOBS.items() if not a.only or n in a.only}
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as ex:
            results = list(ex.map(lambda kv: route(d, kv[0], kv[1], src), rows.items()))
        rules = {'board_edge_clearance': EDGE, 'clearance': CLR, 'hole_to_hole_clearance': H2H,
                 'hole_clearance': HOLE, 'via_size': VIA, 'via_drill': DRILL}
        for r in results:
            if r['out'] is None:
                errs.append(f"{r['name']}: route.py wrote no board (exit {r['code']})")
                continue
            viol, unconnected = kicad_drc(cli, r['out'])
            ce = copper_errors(viol)
            n = sum(len(v) for v in ce.values())
            used = (r['summary'].get('rules_used') or {})
            print(f"  {r['name']:18} exit {r['code']}  open {len(unconnected):2}  "
                  f"copper errors {n}" + (f"  {{{', '.join(f'{k}: {len(v)}' for k, v in ce.items())}}}"
                                          if ce else ''))
            for t, items in ce.items():
                errs.append(f"{r['name']}: {len(items)} x {t} under the board's rules "
                            f"(first: {items[0]})")
            if not used:
                errs.append(f"{r['name']}: the run reports no rules_used")
            for key in rules:
                if used and key not in used:
                    errs.append(f"{r['name']}: rules_used does not report {key}")
            held = {h['quantity'] for h in used.get('held', [])}
            for key, way, got, rule in off_rule(used, rules):
                if way == 'stricter' and (key in STRICTER or key in held):
                    continue
                errs.append(f"{r['name']}: {key} used at {got}, the board's rule is {rule} "
                            f"({way}, no reason listed)")
        missing = fork_knobs() - FORK_KNOBS - UPSTREAM
        if missing:
            errs.append(f'opt-in knobs with no row in KNOBS or NOT_ROUTING: {sorted(missing)}')
    finally:
        if not a.keep:
            shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f'FAIL: {e}')
    print('PASS' if not errs else 'FAILED')
    return 1 if errs else 0


# Opt-in knobs upstream had when the fork's were added: not this test's to cover.
UPSTREAM = {
    'KICAD_COLLINEAR_VIAS', 'KICAD_FANOUT_DIRECT', 'KICAD_FANOUT_SKIP_UNDER',
    'KICAD_FANOUT_TOWARD_TARGETS', 'KICAD_GLOBAL_PLAN', 'KICAD_GLOBAL_PLAN_ATTRACT',
    'KICAD_GLOBAL_PLAN_ATTRACT_HOME', 'KICAD_GLOBAL_PLAN_C2', 'KICAD_GLOBAL_PLAN_DEBUG',
    'KICAD_GLOBAL_PLAN_DUMP_EXIT', 'KICAD_GLOBAL_PLAN_ESCAPE', 'KICAD_GLOBAL_PLAN_POWER_FIRST',
    'KICAD_GLOBAL_PLAN_RIVER', 'KICAD_GLOBAL_PLAN_RIVER_DEBUG', 'KICAD_GLOBAL_PLAN_SEQ',
    'KICAD_GLOBAL_PLAN_SWAPS', 'KICAD_MULTIPOINT_DENSE_FIRST', 'KICAD_ORACLE_SUMMARY',
    'KICAD_PACKAGE_PROXIMITY', 'KICAD_POCKET_RIP', 'KICAD_POUR_PROMISE_WELD',
    'KICAD_RASTER_ORACLE', 'KICAD_STOP_CLEANUP', 'KICAD_STUB_LAYER_AWARE',
    'KICAD_TAP_RELOCATION', 'KICAD_TRACK_PROX_PREEXISTING',
}


if __name__ == '__main__':
    sys.exit(main())
