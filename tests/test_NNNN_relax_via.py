#!/usr/bin/env python3
"""KICAD_RELAX_VIA: a net keeps its class via where it fits and takes the
board's minimum via where it does not, in the main pass.

A run routes at the class via (0.6/0.3 here) though the board's own rules
allow 0.5/0.2. Without the knob the smaller via reaches a connection only
when an endpoint is boxed in (its search frontier dies under the probe
limit) or in the late per-net rescue; a pad with open board around it whose
only via site is too tight for the class via fails the main pass.

Fixture (generated, F.Cu + B.Cu, clearance 0.2, track 0.25, grid 0.05): SIG
has a pad in open board and a pad inside a 12 x 12 mm closed F.Cu fence of
another net, so the inner pad's search is far from boxed. B.Cu inside the
fence is copper of two other nets with a 0.99 mm channel between them: a
0.5 mm via centred in it clears both sides by 0.245, a 0.6 mm via by 0.195
(under the 0.2 clearance). The channel is the only way in; B.Cu outside the
fence is open, so the via there fits at the class size. All of that copper
is static to the run. OPEN joins an F.Cu pad and a B.Cu pad in open board:
its via fits at the class size. The sibling
.kicad_pro declares min_via_diameter 0.5, min_through_hole_diameter 0.2,
min_via_annular_width 0.15; the run is --escalation board.

Checks:
  1. The knob is opt-in (off by default).
  2. Knob off: the main pass fails SIG (the rescue may reconnect it), no
     relax-via line.
  3. Knob on: the preflight line names 0.5/0.2, the main pass routes SIG,
     all pads connected, check_drc clean, the via inside the fence is
     0.5/0.2 and OPEN's via keeps 0.6/0.3, and KiCad's own DRC
     (kicad-cli, when installed) reports no error on the routed board.
  4. A run asked for the minimum itself (--via-size 0.5 --via-drill 0.2,
     as a floors or rip retry passes it): knob off every via is 0.5/0.2,
     and so it is with KICAD_RELAX_VIA alone or KICAD_VIA_CLASS_FIRST
     alone. With both knobs the run routes at the class via, OPEN's via
     is 0.6/0.3, the via inside the fence is 0.5/0.2 and the vias equal
     those of run 3.

    python3 tests/test_NNNN_relax_via.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import parse_kicad_pcb                     # noqa: E402
from run_utils import check as run_check, evidence, tool, tool_env  # noqa: E402

RUN_ALL_TIMEOUT = 300
NET_W, CLEARANCE = 0.25, 0.2
VIA, MIN_VIA = (0.6, 0.3), (0.5, 0.2)
FENCE = (9.0, 21.0)          # the F.Cu fence square, both axes
CHANNEL_X, CHANNEL_W = 15.0, 0.99
fails = []


def check(name, ok, detail=''):
    print(('PASS' if ok else 'FAIL') + f': {name}' + (f' -- {detail}' if detail else ''))
    if not ok:
        fails.append(name)


def make_board(path):
    nets = ['SIG', 'FENCE', 'BLK1', 'BLK2', 'OPEN']
    ids = {n: i + 1 for i, n in enumerate(nets)}

    def fp(ref, at, plist, layer='F'):
        body = ''.join(
            f'\t\t(pad "{num}" smd rect\n\t\t\t(at {x} {y})\n\t\t\t(size {sx} {sy})\n'
            f'\t\t\t(layers "{layer}.Cu")\n\t\t\t(net {ids[n]} "{n}")\n'
            f'\t\t\t(uuid "{ref}-{num}")\n\t\t)\n'
            for num, x, y, sx, sy, n in plist)
        return (f'\t(footprint "test:FP"\n\t\t(layer "F.Cu")\n\t\t(uuid "{ref}")\n'
                f'\t\t(at {at[0]} {at[1]})\n\t\t(property "Reference" "{ref}"\n'
                f'\t\t\t(at 0 0)\n\t\t\t(layer "F.Fab")\n\t\t)\n{body}\t)\n')

    lo, hi = FENCE
    mid, span, t = (lo + hi) / 2, hi - lo + 0.3, 0.3
    text = ['(kicad_pcb\n\t(version 20241229)\n\t(generator "synth")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
            '\t\t(25 "Edge.Cuts" user)\n\t\t(35 "F.Fab" user)\n\t)\n\t(net 0 "")\n']
    text += [f'\t(net {i} "{n}")\n' for n, i in ids.items()]
    text.append('\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 30 30)\n'
                '\t\t(stroke\n\t\t\t(width 0.1)\n\t\t\t(type default)\n\t\t)\n'
                '\t\t(fill no)\n\t\t(layer "Edge.Cuts")\n\t\t(uuid "edge")\n\t)\n')
    text.append(fp('J1', (15, 3), [('1', 0, 0, 1.0, 1.0, 'SIG')]))
    text.append(fp('J2', (12, 15), [('1', 0, 0, 1.0, 1.0, 'SIG')]))
    text.append(fp('X1', (0, 0), [('1', mid, lo, span, t, 'FENCE'),
                                  ('2', mid, hi, span, t, 'FENCE'),
                                  ('3', lo, mid, t, span, 'FENCE'),
                                  ('4', hi, mid, t, span, 'FENCE')]))
    # B.Cu: two slabs under and past the fence, a channel between them.
    x0, x1 = lo - 2.0, hi + 2.0
    c0, c1 = CHANNEL_X - CHANNEL_W / 2, CHANNEL_X + CHANNEL_W / 2
    h, ym = hi - lo + 2.0, (lo + hi + 2.0) / 2     # from the fence's near side on
    text.append(fp('X2', (0, 0), [('1', (x0 + c0) / 2, ym, c0 - x0, h, 'BLK1')], 'B'))
    text.append(fp('J3', (3, 3), [('1', 0, 0, 1.0, 1.0, 'OPEN')]))
    text.append(fp('J4', (3, 6), [('1', 0, 0, 1.0, 1.0, 'OPEN')], 'B'))
    text.append(fp('X3', (0, 0), [('1', (c1 + x1) / 2, ym, x1 - c1, h, 'BLK2')], 'B'))
    text.append(')\n')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(''.join(text))
    project = {
        'board': {'design_settings': {'rules': {
            'min_clearance': CLEARANCE, 'min_track_width': 0.2,
            'min_via_diameter': MIN_VIA[0], 'min_through_hole_diameter': MIN_VIA[1],
            'min_via_annular_width': 0.15, 'min_hole_to_hole': 0.25,
            'min_hole_clearance': 0.25, 'min_copper_edge_clearance': 0.3},
            'rule_severities': {}}},
        'meta': {'filename': os.path.basename(path)[:-4] + '_pro', 'version': 3},
        'net_settings': {'classes': [{'name': 'Default', 'clearance': CLEARANCE,
                                      'track_width': NET_W, 'via_diameter': VIA[0],
                                      'via_drill': VIA[1]}],
                         'meta': {'version': 4}}}
    with open(os.path.splitext(path)[0] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(project, fh, indent=2)


def route(tmp, board, knob, via=VIA, class_first=False):
    out = os.path.join(tmp, f'out_{int(knob)}{int(class_first)}_{via[0]:g}.kicad_pcb')
    env = dict(os.environ)
    env.pop('KICAD_RELAX_VIA', None)
    env.pop('KICAD_VIA_CLASS_FIRST', None)
    if knob:
        env['KICAD_RELAX_VIA'] = '1'
    if class_first:
        env['KICAD_VIA_CLASS_FIRST'] = '1'
    r = run_check([sys.executable, '-X', 'utf8', tool('route.py'), board, out,
                   '--nets', 'SIG', 'OPEN', '--layers', 'F.Cu', 'B.Cu',
                   '--track-width', str(NET_W), '--clearance', str(CLEARANCE),
                   '--via-size', str(via[0]), '--via-drill', str(via[1]),
                   '--grid-step', '0.05',
                   '--escalation', 'board', '--no-fix-drc-settings'],
                  accept=True, env=tool_env(env))
    log = r.stdout + r.stderr
    summary = {}
    for line in log.splitlines():
        if line.startswith('JSON_SUMMARY: '):
            summary = json.loads(line[len('JSON_SUMMARY: '):])
    shutil.copy(os.path.splitext(board)[0] + '.kicad_pro',
                os.path.splitext(out)[0] + '.kicad_pro')
    return evidence(out, 'routed board'), log, summary


def connected(out):
    r = run_check([sys.executable, '-X', 'utf8', tool('check_connected.py'), out,
                   '--nets', 'SIG', 'OPEN'], accept=True)
    return 'ALL NETS FULLY CONNECTED' in r.stdout, r.stdout[-300:]


def kicad_drc_errors(out):
    """KiCad's own DRC errors on `out`, or None without kicad-cli."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    rep = os.path.splitext(out)[0] + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error',
                    '--output', rep, out], capture_output=True, timeout=120,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(rep, encoding='utf-8') as fh:
        data = json.load(fh)
    # the fixture's own unrouted helper nets are not this test's subject
    return [f"{v.get('type')}: {v.get('description')}"
            for v in data.get('violations', [])]


print("1. opt-in")
saved = {k: os.environ.pop(k, None) for k in ('KICAD_RELAX_VIA', 'KICAD_VIA_CLASS_FIRST')}
try:
    import env_knobs
    check("RELAX_VIA is off by default", not getattr(env_knobs, 'RELAX_VIA', True))
    check("VIA_CLASS_FIRST is off by default", not getattr(env_knobs, 'VIA_CLASS_FIRST', True))
finally:
    for k, v in saved.items():
        if v is not None:
            os.environ[k] = v

tmp = tempfile.mkdtemp(prefix='trelaxv_')
try:
    board = os.path.join(tmp, 'fenced.kicad_pcb')
    make_board(board)

    print("2. knob off: the main pass fails the connection")
    out, log, summ = route(tmp, board, False)
    rescue = summ.get('rescue') or {}
    check("the main pass leaves SIG to the rescue (or open)",
          bool(rescue.get('attempted')) or not connected(out)[0],
          f"rescue={rescue.get('attempted')}")
    check("no relax-via line without the knob", 'Relax via' not in log)

    print("3. knob on")
    out, log, summ = route(tmp, board, True)
    check("preflight: the log names the board-minimum via",
          f'board minimum {MIN_VIA[0]:g}/{MIN_VIA[1]:g}' in log
          and 'Relax via: armed (KICAD_RELAX_VIA):' in log,
          next((l for l in log.splitlines() if 'Relax via: armed' in l), 'no line'))
    check("the main pass routes SIG on the board-minimum rung",
          'Relax via: routed on the board-minimum' in log)
    check("nothing left to the rescue", not (summ.get('rescue') or {}).get('attempted'),
          str(summ.get('rescue')))
    ok, txt = connected(out)
    check("all pads connected (check_connected)", ok, txt)
    r = run_check([sys.executable, '-X', 'utf8', tool('check_drc.py'), out,
                   '--clearance', str(CLEARANCE)], accept=True)
    check("DRC clean at the routed clearance", 'NO DRC VIOLATIONS' in r.stdout,
          r.stdout[-300:])
    pcb = parse_kicad_pcb(out)
    inside = [v for v in pcb.vias
              if FENCE[0] < v.x < FENCE[1] and FENCE[0] < v.y < FENCE[1]]
    opn = next(n for n, net in pcb.nets.items() if net.name == 'OPEN')
    outside = [v for v in pcb.vias if v.net_id == opn]
    sizes = lambda vs: sorted({(round(v.size, 3), round(v.drill, 3)) for v in vs})  # noqa: E731
    check("the via inside the fence is the board minimum",
          sizes(inside) == [MIN_VIA], str(sizes(inside)))
    check("the via in open board keeps the class size",
          bool(outside) and sizes(outside) == [VIA],
          str([(v.x, v.y, v.size) for v in outside]))
    class_run = sorted((v.x, v.y, round(v.size, 3)) for v in pcb.vias)
    errs = kicad_drc_errors(out)
    if errs is None:
        print("SKIP: KiCad DRC (kicad-cli not found)")
    else:
        check("KiCad DRC: no error on the routed board", not errs, '; '.join(errs[:6]))

    print("4. a run asked for the board minimum (--via-size 0.5 --via-drill 0.2)")
    out, log, summ = route(tmp, board, False, MIN_VIA)
    pcb = parse_kicad_pcb(out)
    check("knob off: the open-board via ships at the asked minimum",
          sizes([v for v in pcb.vias if v.net_id == opn]) == [MIN_VIA],
          str(sizes(pcb.vias)))
    for knob, first, what in ((True, False, "KICAD_RELAX_VIA alone"),
                              (False, True, "KICAD_VIA_CLASS_FIRST alone")):
        out, log, summ = route(tmp, board, knob, MIN_VIA, class_first=first)
        pcb = parse_kicad_pcb(out)
        check(f"{what}: the run keeps the via it asked for",
              'routing at the class via' not in log
              and bool(pcb.vias) and set(sizes(pcb.vias)) == {MIN_VIA},
              str(sizes(pcb.vias)))
        ok, txt = connected(out)
        check(f"{what}: all pads connected (check_connected)", ok, txt)
    out, log, summ = route(tmp, board, True, MIN_VIA, class_first=True)
    check("both knobs: the log says the run routes at the class via",
          'routing at the class via' in log,
          next((l for l in log.splitlines() if 'Relax via: --via-size' in l), 'no line'))
    ok, txt = connected(out)
    check("all pads connected (check_connected)", ok, txt)
    pcb = parse_kicad_pcb(out)
    inside = [v for v in pcb.vias
              if FENCE[0] < v.x < FENCE[1] and FENCE[0] < v.y < FENCE[1]]
    outside = [v for v in pcb.vias if v.net_id == opn]
    check("the via inside the fence is the board minimum",
          sizes(inside) == [MIN_VIA], str(sizes(inside)))
    check("the via in open board is the class size, not the asked minimum",
          bool(outside) and sizes(outside) == [VIA],
          str([(v.x, v.y, v.size) for v in outside]))
    asked_run = sorted((v.x, v.y, round(v.size, 3)) for v in pcb.vias)
    check("the same vias as the run asked for the class via",
          asked_run == class_run, f"{asked_run} vs {class_run}")
    errs = kicad_drc_errors(out)
    if errs is not None:
        check("KiCad DRC: no error on the routed board", not errs, '; '.join(errs[:6]))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print()
if fails:
    print(f"FAILED {len(fails)}: " + '; '.join(fails))
    sys.exit(1)
print("ALL PASS")
