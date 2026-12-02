#!/usr/bin/env python3
"""Supply first: the fine pins of a supply net with no pour get their via
sites under the part before any signal is planned.

Fixture: one column of seven pads, 0.5 mm pitch, 0.8 x 0.25 mm, on F.Cu:
S1 P S2 P S3 P S4. P is one net on three pins; nothing pours it. Behind the
row an exposed pad of another net leaves a strip one via deep. In front of
each P pin an F.Cu wall pad closes its outward exit; a signal still leaves
outward between two walls, on a lane a track fits and a via does not. The
strip is closed at both ends. Every net ends on a B.Cu-only pad behind the
part, so the shortest way out for a pin is a via in the strip, and the strip
holds a via on every second pin only.

Checks:
  1. KICAD_SUPPLY_FIRST is opt-in;
  2. the supply planner picks P from the board (three fine pins on one row
     part, no pour; no net name is read) and gives each of its pins an
     inward dog-bone, the vias legal against each other;
  3. signals routed first, knob off: signals take via sites in the strip,
     their tracks box a supply pin, and the supply net only closes with a
     via in the pad below the requested via size;
  4. same order, knob on: P's sites are reserved first, every net connects
     in the written board at the requested sizes and no signal has a via
     in the strip;
  5. a supply net that never routes ships no stub and no via.
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

PITCH = 0.5
ROW = ['S1', 'P', 'S2', 'P', 'S3', 'P', 'S4']
SIGNALS = ['S1', 'S2', 'S3', 'S4']
VIA, DRILL = 0.6, 0.3
ROW_X = 110.0
STRIP = 1.2      # pad row to exposed pad: one via column
WALL_GAP = 0.25  # pad end to wall
WALL_LEN = 4.0
WALL_H = 0.4     # leaves a 0.6 mm lane between two walls


def _pad(num, x, y, sx, sy, net, name, shape='roundrect', layer='F.Cu'):
    return (f'\t\t(pad "{num}" smd {shape}\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {sx} {sy})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, x, y, pads, layer='F.Cu'):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def board_text():
    ids = {'GND': 1, 'WALL': 2, 'P': 3}
    for k, s in enumerate(SIGNALS):
        ids[s] = 4 + k
    nets = ['(net 0 "")'] + [f'(net {i} "{n}")' for n, i in
                             sorted(ids.items(), key=lambda t: t[1])]
    span = (len(ROW) - 1) * PITCH
    ep_w = 2.0
    u1 = [_pad('EP', -(0.4 + STRIP + ep_w / 2), 0, ep_w, span + 0.6, 1, 'GND', 'rect')]
    # the strip is closed at both ends: no track leaves it sideways
    ends = [_pad(str(k + 1), -1.25, sgn * (span / 2 + 0.6), 1.5, 0.5, 1,
                 'GND', 'rect') for k, sgn in enumerate((-1, 1))]
    walls = []
    for k, name in enumerate(ROW):
        y = -span / 2 + k * PITCH
        u1.append(_pad(str(k + 1), 0, y, 0.8, 0.25, ids[name], name))
        if name == 'P':
            walls.append(_pad(str(len(walls) + 1), 0.4 + WALL_GAP + WALL_LEN / 2, y,
                              WALL_LEN, WALL_H, 2, 'WALL', 'rect'))
    dest = SIGNALS + ['P']
    j1 = [_pad(str(k + 1), 0, -(len(dest) - 1) * 0.8 + k * 1.6, 0.8, 0.8,
               ids[n], n, 'circle', 'B.Cu') for k, n in enumerate(dest)]
    half_h = 5.0
    body = (_fp('U1', ROW_X, 110, u1) + _fp('J1', ROW_X - 7.0, 110, j1, 'B.Cu')
            + _fp('W1', ROW_X, 110, walls) + _fp('W2', ROW_X, 110, ends))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_supply_first_inward")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n'
            '\t\t(44 "Edge.Cuts" user)\n\t)\n\t' + '\n\t'.join(nets) + '\n'
            + body +
            f'\t(gr_rect\n\t\t(start {ROW_X - 9:.4f} {110 - half_h:.4f})\n'
            f'\t\t(end {ROW_X + 8:.4f} {110 + half_h:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _write(d, name):
    p = os.path.join(d, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(board_text())
    return evidence(p)


def _config():
    from routing_config import GridRouteConfig
    return GridRouteConfig(track_width=0.2, clearance=0.15, via_size=VIA,
                           via_drill=DRILL, grid_step=0.05,
                           layers=['F.Cu', 'B.Cu'])


def _connected(path):
    from kicad_parser import parse_kicad_pcb
    from check_connected import check_net_connectivity
    pcb = parse_kicad_pcb(path)
    ok = {}
    for nid, net in pcb.nets.items():
        if net.name not in SIGNALS and net.name != 'P':
            continue
        r = check_net_connectivity(nid, [s for s in pcb.segments if s.net_id == nid],
                                   [v for v in pcb.vias if v.net_id == nid],
                                   pcb.pads_by_net.get(nid, []))
        ok[net.name] = bool(r.get('connected'))
    return ok, pcb


def _route(src, out, on):
    import env_knobs
    import fab_tiers
    import route
    fab_tiers.reset_ledger()  # the size ledger is per process
    saved = env_knobs.ESCAPE_RESERVE, env_knobs.SUPPLY_FIRST
    try:
        env_knobs.ESCAPE_RESERVE, env_knobs.SUPPLY_FIRST = True, on
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            route.batch_route(src, out, SIGNALS + ['P'], layers=['F.Cu', 'B.Cu'],
                              track_width=0.2, clearance=0.15, via_size=VIA,
                              via_drill=DRILL, grid_step=0.05,
                              ordering_strategy='original')
    finally:
        env_knobs.ESCAPE_RESERVE, env_knobs.SUPPLY_FIRST = saved
    return buf.getvalue()


def check_opt_in():
    import env_knobs
    saved = os.environ.pop('KICAD_SUPPLY_FIRST', None)
    try:
        env_knobs.refresh()
        off = env_knobs.SUPPLY_FIRST
        os.environ['KICAD_SUPPLY_FIRST'] = '1'
        env_knobs.refresh()
        on = env_knobs.SUPPLY_FIRST
    finally:
        os.environ.pop('KICAD_SUPPLY_FIRST', None)
        if saved is not None:
            os.environ['KICAD_SUPPLY_FIRST'] = saved
        env_knobs.refresh()
    errs = []
    if off:
        errs.append("KICAD_SUPPLY_FIRST unset arms the supply planner, want opt-in")
    if not on:
        errs.append("KICAD_SUPPLY_FIRST=1 does not arm the supply planner")
    return errs


def _ids(pcb):
    return [nid for nid, n in pcb.nets.items() if n.name in SIGNALS or n.name == 'P']


def check_plan(d):
    from kicad_parser import parse_kicad_pcb
    import escape_reserve as er
    pcb = parse_kicad_pcb(_write(d, 'plan.kicad_pcb'))
    cfg = _config()
    p_id = next(nid for nid, n in pcb.nets.items() if n.name == 'P')
    planned, unplaced = er.plan_supply(pcb, cfg, _ids(pcb))
    items = planned.get(p_id, [])
    vias = [it[1] for it in items]
    close = [(a, b) for i, a in enumerate(vias) for b in vias[i + 1:]
             if math.hypot(a[0] - b[0], a[1] - b[1]) < VIA + cfg.clearance - 1e-6]
    inward = [v for v in vias if ROW_X - 0.4 - STRIP < v[0] < ROW_X - 0.4]
    print(f"  plan: nets {sorted(pcb.nets[n].name for n in planned)}, "
          f"{len(vias)} dog-bone(s), {len(inward)} in the strip, "
          f"{len(unplaced)} without a site, {len(close)} pair(s) too close")
    errs = []
    if set(planned) != {p_id}:
        errs.append("plan: the supply planner did not pick exactly the "
                    "three-pin net")
    if len(vias) != 3 or len(inward) != 3 or unplaced or close:
        errs.append(f"plan: {len(vias)}/3 dog-bones, {len(inward)} inward, "
                    f"{len(unplaced)} unplaced, {len(close)} close pairs")
    return errs


def check_routing(d):
    src = _write(d, 'route.kicad_pcb')
    got = {}
    for on in (False, True):
        out = os.path.join(d, f'out{int(on)}.kicad_pcb')
        log = _route(src, out, on)
        ok, pcb = _connected(evidence(out))
        strip = {}
        for v in pcb.vias:
            if ROW_X - 0.4 - STRIP < v.x < ROW_X - 0.4:
                name = pcb.nets[v.net_id].name
                strip[name] = strip.get(name, 0) + 1
        got[on] = (ok, strip, log)
        print(f"  supply first {'on ' if on else 'off'}: connected "
              f"{sorted(n for n, c in ok.items() if c)}, strip vias {strip}")
    errs = []
    small = 'delivered below the requested size'
    if not [n for n in got[False][1] if n != 'P'] or small not in got[False][2]:
        errs.append("routing: with the knob off no signal sits in the strip "
                    "or the supply net ships at full size (fixture no longer "
                    "steals the supply net's via sites)")
    ok, strip, log = got[True]
    if small in log:
        errs.append("routing: a feature ships below the requested size with "
                    "the knob on")
    if not all(ok.values()) or len(ok) != 5:
        errs.append(f"routing: not every net connects with the knob on: {ok}")
    if not strip.get('P') or len(strip) != 1:
        errs.append(f"routing: strip vias with the knob on are {strip}, want "
                    "only the supply net's")
    if 'Supply first: 3 inward dog-bone(s) reserved' not in log:
        errs.append("routing: the log does not report the three reservations")
    if 'inward dog-bone(s) joined to their net' not in log:
        errs.append("routing: the log does not report the settled bones")
    return errs


def check_release(d):
    from kicad_parser import parse_kicad_pcb
    import env_knobs
    import escape_reserve as er
    import fine_escape as fe
    pcb = parse_kicad_pcb(_write(d, 'rel.kicad_pcb'))
    cfg = _config()
    p_id = next(nid for nid, n in pcb.nets.items() if n.name == 'P')
    saved = env_knobs.SUPPLY_FIRST
    try:
        env_knobs.SUPPLY_FIRST = True
        with contextlib.redirect_stdout(io.StringIO()):
            er.escape_reserve_prepass(pcb, cfg, _ids(pcb))
            st = getattr(pcb, fe._STATE)
            laid = len(st.supply.get(p_id, []))
            on_board = sum(1 for o in list(pcb.segments) + list(pcb.vias)
                           if o.net_id == p_id)
            fe.release(pcb)
    finally:
        env_knobs.SUPPLY_FIRST = saved
    left = [o for o in list(pcb.segments) + list(pcb.vias) if o.net_id == p_id]
    print(f"  release: {laid} object(s) reserved, {on_board} on the board, "
          f"{len(left)} left after a release without a route")
    errs = []
    if laid < 6 or on_board != laid:
        errs.append(f"release: {laid} reserved, {on_board} on the board")
    if left or st.supply:
        errs.append(f"release: {len(left)} supply item(s) of an unrouted net ship")
    return errs


def main():
    d = tempfile.mkdtemp(prefix='tNNNN_sf_')
    try:
        errs = check_opt_in() + check_plan(d) + check_release(d) + check_routing(d)
        if os.environ.get('T_SF_KEEP'):
            shutil.copytree(d, os.environ['T_SF_KEEP'], dirs_exist_ok=True)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else f"{len(errs)} failure(s)")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
