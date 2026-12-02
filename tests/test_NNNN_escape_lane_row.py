#!/usr/bin/env python3
"""Escape lane (KICAD_ESCAPE_LANE, with KICAD_ESCAPE_RESERVE): a row pin
whose gap to its neighbours passes one track but not two is not fine-pitch,
so no dog-bone is planned for it. Its only way out is the lane straight
ahead of the pad, and an earlier net that runs along the row at clearance
closes that lane for good.

Fixture: a single column of pads, 0.65 mm pitch, 1.0 x 0.3 mm, on F.Cu (the
row exits to +x). Every second pad is a signal that ends on its own
B.Cu-only pad of a far connector, so it needs one via; the pads between are
unconnected, and a via on a signal pad would be inside their clearance. A
pad of another part closes the row's back, and one on B.Cu lies under the
row, so no via fits on a pad. Net X has two F.Cu pads, one above and one below the row, on
the line one clearance in front of the pad ends: routed first, its shortest
path is the straight track along the row. Track 0.1, clearance 0.1: the gap
between two pads (0.35) is above w + 2 c = 0.30 (not fine) and below
2 w + 3 c = 0.50 (lane pin).

Checks:
  1. base behaviour: with the dog-bone planner on and the lane knob off no
     copper is reserved and the main pass fails signal nets (X boxed them);
  2. with KICAD_ESCAPE_LANE=1 every signal pin gets one outward lane, no
     lane carries a via, the lanes keep the board's clearance to every pad
     of another net, the main pass fails no net and every net connects;
  3. a net that never routes leaves no lane behind, and a net with two lane
     pins that leaves one through its lane and the other its own way keeps
     the first lane only (each lane is its own bone);
  4. a pad row at 1.27 mm pitch gets no lane, nor does an area-array part;
  5. the knob is opt-in.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

PITCH = 0.65
PAD_L, PAD_W = 1.0, 0.3
N = int(os.environ.get('T_EL_N', '6'))        # signal pins
W, CLR = 0.1, 0.1
VIA, DRILL = 0.9, 0.5
ROW_X = 110.0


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


def board_text(n=N, pitch=PITCH, twin=False, grid=False):
    """`twin`: the first two signal pins share one net. `grid`: the part is
    an n x n array of round pads instead of a row."""
    nets = ['(net 0 "")', '(net 1 "X")']
    ep, back = 2 + n, ''
    rows = 2 * n - 1
    span = (rows - 1) * pitch
    u1, j1 = [], []
    for k in range(n):
        nid = 2 + (0 if twin and k == 1 else k)
        name = f'S{nid - 1}'
        if not (twin and k == 1):
            nets.append(f'(net {nid} "{name}")')
        j1.append(_pad(str(k + 1), 0, -(n - 1) * 0.6 + k * 1.2, 0.8, 0.8, nid,
                       name, 'circle', 'B.Cu'))
        if grid:
            for c in range(n):
                u1.append(_pad(f'{k + 1}_{c + 1}', -c * pitch,
                               -(n - 1) * pitch / 2 + k * pitch, 0.3, 0.3,
                               nid if c == 0 else 0, name if c == 0 else '',
                               'circle'))
            continue
        y = -span / 2 + 2 * k * pitch
        u1.append(_pad(str(2 * k + 1), 0, y, PAD_L, PAD_W, nid, name))
        if k < n - 1:
            u1.append(_pad(str(2 * k + 2), 0, y + pitch, PAD_L, PAD_W, 0, ''))
    if not grid:
        nets.append(f'(net {ep} "EP")')
        back = _fp('H1', ROW_X - PAD_L / 2 - 0.15 - 1.0, 110,
                   [_pad('1', 0, 0, 2.0, span + 2.0, ep, 'EP', 'rect')])
        back += _fp('H2', ROW_X - 0.25, 110,
                    [_pad('1', 0, 0, PAD_L + 0.5, span + 2.0, ep, 'EP', 'rect',
                          'B.Cu')], 'B.Cu')
    half_h = max(span / 2 + 2.5, (n - 1) * 0.6 + 1.5)
    hug = PAD_L / 2 + CLR + W / 2
    x1 = [_pad('1', hug, -span / 2 - 1.2, 0.2, 0.2, 1, 'X', 'rect'),
          _pad('2', hug, span / 2 + 1.2, 0.2, 0.2, 1, 'X', 'rect')]
    body = (_fp('U1', ROW_X, 110, u1) + _fp('J1', ROW_X + 7.0, 110, j1, 'B.Cu')
            + _fp('X1', ROW_X, 110, x1) + back)
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_escape_lane_row")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(31 "B.Cu" signal)\n'
            '\t\t(44 "Edge.Cuts" user)\n\t)\n\t' + '\n\t'.join(nets) + '\n'
            + body +
            f'\t(gr_rect\n\t\t(start {ROW_X - 5:.4f} {110 - half_h:.4f})\n'
            f'\t\t(end {ROW_X + 9:.4f} {110 + half_h:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _write(d, name, **kw):
    p = os.path.join(d, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(board_text(**kw))
    return evidence(p)


def _config():
    from routing_config import GridRouteConfig
    return GridRouteConfig(track_width=W, clearance=CLR, via_size=VIA,
                           via_drill=DRILL, grid_step=0.05,
                           layers=['F.Cu', 'B.Cu'])


def _connected(path):
    from kicad_parser import parse_kicad_pcb
    from check_connected import check_net_connectivity
    pcb = parse_kicad_pcb(path)
    n = 0
    for nid, net in pcb.nets.items():
        if not (net.name == 'X' or net.name.startswith('S')):
            continue
        r = check_net_connectivity(nid, [s for s in pcb.segments if s.net_id == nid],
                                   [v for v in pcb.vias if v.net_id == nid],
                                   pcb.pads_by_net.get(nid, []))
        n += bool(r.get('connected'))
    return n


@contextlib.contextmanager
def _knobs(lane):
    import env_knobs
    saved = env_knobs.ESCAPE_RESERVE, getattr(env_knobs, 'ESCAPE_LANE', False)
    try:
        env_knobs.ESCAPE_RESERVE, env_knobs.ESCAPE_LANE = True, lane
        yield
    finally:
        env_knobs.ESCAPE_RESERVE, env_knobs.ESCAPE_LANE = saved


def _route(src, out, names, lane):
    import route
    buf = io.StringIO()
    with _knobs(lane), contextlib.redirect_stdout(buf):
        route.batch_route(src, out, names, layers=['F.Cu', 'B.Cu'],
                          track_width=W, clearance=CLR, via_size=VIA,
                          via_drill=DRILL, grid_step=0.05,
                          ordering_strategy='original')
    return buf.getvalue()


def _prepass(d, name, lane=True, **kw):
    from kicad_parser import parse_kicad_pcb
    import escape_reserve as er
    import fine_escape as fe
    pcb = parse_kicad_pcb(_write(d, name, **kw))
    ids = [nid for nid, n in pcb.nets.items() if n.name.startswith('S')]
    with _knobs(lane), contextlib.redirect_stdout(io.StringIO()):
        er.escape_reserve_prepass(pcb, _config(), ids)
    return pcb, ids, getattr(pcb, fe._STATE)


def check_reservation(d):
    import escape_reserve as er
    import fine_escape as fe
    errs = []
    pcb, ids, st = _prepass(d, 'base.kicad_pcb', lane=False)
    if st.pending or pcb.segments or pcb.vias:
        errs.append("reservation: copper reserved with the lane knob off "
                    "(fixture pins count as fine)")
    pcb, ids, st = _prepass(d, 'lane.kicad_pcb')
    segs = [s for s in pcb.segments if s.net_id in ids]
    ends = sum(bool(getattr(s, 'lane_end', False)) for s in segs)
    tight = 0
    for s in segs:
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        for q in fe._all_pads(pcb):
            if q.net_id != s.net_id and 'F.Cu' in q.layers and \
                    er._pad_dist_seg(q, a, b) < CLR + s.width / 2 - 1e-6:
                tight += 1
    short = [s for s in segs if abs(s.end_x - s.start_x) < CLR + VIA - 1e-6]
    print(f"  reservation: {ends} lane(s) for {N} pins, {len(pcb.vias)} via(s), "
          f"{tight} clearance violation(s), {len(short)} short of via depth")
    if ends != N or sorted(st.pending) != sorted(ids):
        errs.append(f"reservation: {ends}/{N} lanes on {len(st.pending)} net(s)")
    if pcb.vias:
        errs.append("reservation: a lane carries a via")
    if tight:
        errs.append(f"reservation: {tight} lane(s) inside another net's clearance")
    if short:
        errs.append(f"reservation: {len(short)} lane(s) leave no via depth "
                    "behind a passing track")
    if not set(ids) <= st.dogbone or st.plane & set(ids):
        errs.append("reservation: lane nets not held as dog-bone nets")
    return errs


def check_routing(d):
    src = _write(d, 'route.kicad_pcb')
    names = ['X'] + [f'S{i}' for i in range(1, N + 1)]
    got = {}
    for lane in (False, True):
        out = os.path.join(d, f'out{int(lane)}.kicad_pcb')
        log = _route(src, out, names, lane)
        got[lane] = (log.count('FAILED: Could not find route'),
                     _connected(evidence(out)))
        print(f"  lane {'on ' if lane else 'off'}: main pass failed "
              f"{got[lane][0]}, connected {got[lane][1]}/{N + 1}")
    errs = []
    if got[False][0] == 0:
        errs.append("routing: the main pass routes every net without lanes "
                    "(fixture no longer boxes the pins)")
    if got[True][0]:
        errs.append(f"routing: the main pass failed {got[True][0]} net(s) with lanes")
    if got[True][1] != N + 1:
        errs.append(f"routing: {got[True][1]}/{N + 1} connected with lanes")
    return errs


def check_release(d):
    import fine_escape as fe
    errs = []
    pcb, ids, st = _prepass(d, 'twin.kicad_pcb', twin=True)
    cfg = _config()
    twin = min(ids)
    objs = list(st.pending[twin])
    if len(objs) != 2:
        errs.append(f"release: twin net holds {len(objs)} lane segment(s), want 2")
    else:
        # the route leaves pin 1 through its lane and pin 2 its own way
        s0, s1 = objs
        seg = type(s0)(start_x=s0.end_x, start_y=s0.end_y, end_x=s0.end_x + 1.0,
                       end_y=s0.end_y, width=W, layer='F.Cu', net_id=twin)
        own = type(s0)(start_x=s1.start_x, start_y=s1.start_y,
                       end_x=s1.start_x - 2.0, end_y=s1.start_y, width=W,
                       layer='F.Cu', net_id=twin)
        tok = fe.begin(pcb, twin, cfg)
        res = fe.finish(pcb, tok, {'new_segments': [seg, own], 'new_vias': []})
        kept = [s for s in res.get('new_segments', []) if s is s0 or s is s1]
        if len(kept) != 1 or kept[0] is not s0:
            errs.append(f"release: kept {len(kept)} lane(s), want only the one "
                        "the route left through")
        if any(s is s1 for s in pcb.segments):
            errs.append("release: the unused lane of a routed net stays on the board")
    with contextlib.redirect_stdout(io.StringIO()):
        fe.release(pcb)
    left = [s for s in pcb.segments
            if s.net_id in ids and s.net_id != twin]
    if st.pending or left:
        errs.append(f"release: {len(left)} lane(s) of unrouted nets left")
    print(f"  release: used lane kept, unused dropped, unrouted cleared: "
          f"{'ok' if not errs else 'NO'}")
    return errs


def check_scope(d):
    errs = []
    for name, kw in (('wide', {'pitch': 1.27}), ('grid', {'grid': True})):
        pcb, ids, st = _prepass(d, f'{name}.kicad_pcb', **kw)
        lanes = [s for s in pcb.segments if getattr(s, 'lane_end', False)]
        print(f"  scope {name}: {len(lanes)} lane(s)")
        if lanes:
            errs.append(f"scope: {len(lanes)} lane(s) on the {name} part")
    return errs


def check_opt_in():
    import env_knobs
    saved = os.environ.pop('KICAD_ESCAPE_LANE', None)
    try:
        env_knobs.refresh()
        off = getattr(env_knobs, 'ESCAPE_LANE', None)
        os.environ['KICAD_ESCAPE_LANE'] = '1'
        env_knobs.refresh()
        on = getattr(env_knobs, 'ESCAPE_LANE', None)
    finally:
        os.environ.pop('KICAD_ESCAPE_LANE', None)
        if saved is not None:
            os.environ['KICAD_ESCAPE_LANE'] = saved
        env_knobs.refresh()
    errs = []
    if off:
        errs.append("KICAD_ESCAPE_LANE unset arms the lanes, want opt-in")
    if not on:
        errs.append("KICAD_ESCAPE_LANE=1 does not arm the lanes")
    return errs


def main():
    d = tempfile.mkdtemp(prefix='tNNNN_el_')
    errs = []
    try:
        for chk in (check_opt_in, lambda: check_reservation(d),
                    lambda: check_release(d), lambda: check_scope(d),
                    lambda: check_routing(d)):
            try:
                errs += chk()
            except Exception as e:  # a missing feature is a failure, not a crash
                errs.append(f"{type(e).__name__}: {e}")
        if os.environ.get('T_EL_KEEP'):
            shutil.copytree(d, os.environ['T_EL_KEEP'], dirs_exist_ok=True)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else f"{len(errs)} failure(s)")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
