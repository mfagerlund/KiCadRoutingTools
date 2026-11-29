#!/usr/bin/env python3
"""Escape yield (KICAD_ESCAPE_YIELD): a net that fails at a bare pad whose
exit corridor holds an unrouted neighbour's reserved dog-bone gets that
reservation released and routes once more; when it still fails the
reservation comes back.

A pending reservation is copper of a net that has not routed yet, so
rip-up cannot name it (it is no routed result) and the failing net sees it
as static. On a fine row with too little room for every pin's dog-bone, the
pins left without a site fail behind their neighbours' bones.

Fixture: the fine-pitch row of test_NNNN_escape_reserve_qfn.

Checks:
  1. corridor_blockers names the neighbours whose bone is too close to a
     bare pad for one track plus clearance, never the net itself, a far
     net or a plane net;
  2. yield_corridor takes those reservations off the board once per net;
     unyield puts the same objects back;
  3. routing a 12-pin row with a 1.0 mm strip: without the yield some pins
     stay open; with it every pin connects.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import test_NNNN_escape_reserve_qfn as qfn  # noqa: E402


def _armed(d, name, **kw):
    from kicad_parser import parse_kicad_pcb
    import escape_reserve as er
    import fine_escape as fe
    p = os.path.join(d, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(qfn.board_text(**kw))
    pcb = parse_kicad_pcb(p)
    cfg = qfn._config()
    ids = [nid for nid, n in pcb.nets.items() if n.name.startswith('S')]
    with contextlib.redirect_stdout(io.StringIO()):
        er.escape_reserve_prepass(pcb, cfg, ids)
    st = getattr(pcb, fe._STATE)
    fe.bind_maps(pcb, types.SimpleNamespace(working_obstacles=None,
                                            net_obstacles_cache=None), cfg)
    return pcb, cfg, ids, st


def _on_board(pcb, objs):
    have = {id(o) for o in list(pcb.segments) + list(pcb.vias)}
    return [o for o in objs if id(o) in have]


def _row_order(pcb, ids):
    """Net ids in row order (U1 pad y)."""
    def y(nid):
        return min(p.global_y for p in pcb.pads_by_net[nid]
                   if abs(p.global_x - qfn.ROW_X) < 1.0)
    return sorted(ids, key=y)


def check_blockers_and_yield(d):
    import fine_escape as fe
    errs = []
    pcb, cfg, ids, st = _armed(d, 'unit.kicad_pcb')
    row = _row_order(pcb, ids)
    mid = row[len(row) // 2]
    # make `mid` a site-less pin: its own reservation off the board
    fe._drop(pcb, st.pending.pop(mid))
    st.dogbone.discard(mid)
    with contextlib.redirect_stdout(io.StringIO()):
        blk = fe.corridor_blockers(pcb, mid, cfg)
    k = row.index(mid)
    near = {row[k - 1], row[k + 1]}
    far = set(row[:max(0, k - 3)] + row[k + 4:])
    if not blk:
        errs.append("blockers: no neighbour named for a bare pad between bones")
    if mid in blk:
        errs.append("blockers: the net itself named")
    if not near & set(blk):
        errs.append(f"blockers: neither row neighbour named ({blk})")
    if far & set(blk):
        errs.append(f"blockers: a far net named ({sorted(far & set(blk))})")
    # plane nets never yield
    st.plane.update(blk)
    if fe.corridor_blockers(pcb, mid, cfg):
        errs.append("blockers: a plane net's bone named")
    st.plane.difference_update(blk)
    saved = {n: list(st.pending[n]) for n in blk}
    with contextlib.redirect_stdout(io.StringIO()):
        tok = fe.yield_corridor(pcb, mid, cfg)
    if not tok or set(tok) != set(blk):
        errs.append("yield: token does not hold the blockers")
    if any(n in st.pending for n in blk) or any(_on_board(pcb, o) for o in saved.values()):
        errs.append("yield: a released reservation is still on the board")
    with contextlib.redirect_stdout(io.StringIO()):
        again = fe.yield_corridor(pcb, mid, cfg)
    if again is not None:
        errs.append("yield: a net yielded to twice")
    with contextlib.redirect_stdout(io.StringIO()):
        fe.unyield(pcb, tok, cfg)
    for n, objs in saved.items():
        if st.pending.get(n) != objs or len(_on_board(pcb, objs)) != len(objs):
            errs.append("unyield: a reservation did not come back whole")
            break
    print(f"  blockers {len(blk)} near the bare pad, yield once, unyield restores: "
          f"{'ok' if not errs else 'NO'}")
    return errs


N_ROW, STRIP_ROW = 12, 1.0


def _route(src, out, n, on):
    import env_knobs
    import route
    saved = env_knobs.ESCAPE_RESERVE, env_knobs.ESCAPE_YIELD
    try:
        env_knobs.ESCAPE_RESERVE = True
        env_knobs.ESCAPE_YIELD = on
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            route.batch_route(src, out, [f'S{i}' for i in range(1, n + 1)],
                              layers=['F.Cu', 'B.Cu'], track_width=0.2,
                              clearance=0.15, via_size=qfn.VIA,
                              via_drill=qfn.DRILL, grid_step=0.05)
    finally:
        env_knobs.ESCAPE_RESERVE, env_knobs.ESCAPE_YIELD = saved
    return buf.getvalue()


def check_routing(d):
    src = os.path.join(d, 'row.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(qfn.board_text(n=N_ROW, strip=STRIP_ROW))
    got = {}
    for on in (False, True):
        out = os.path.join(d, f'row{int(on)}.kicad_pcb')
        log = _route(src, out, N_ROW, on)
        got[on] = (qfn._connected(out), log.count('routed after the neighbour'))
        print(f"  yield {'on ' if on else 'off'}: connected {got[on][0]}/{N_ROW}, "
              f"routed after a yield {got[on][1]}")
    errs = []
    if got[False][0] == N_ROW:
        errs.append("routing: every pin connects without the yield (fixture no "
                    "longer boxes site-less pins behind their neighbours' bones)")
    if got[True][0] != N_ROW:
        errs.append(f"routing: {got[True][0]}/{N_ROW} connected with the yield")
    if not got[True][1]:
        errs.append("routing: no net routed after a yield")
    return errs


def check_opt_in():
    import env_knobs
    errs = []
    if 'KICAD_ESCAPE_YIELD' not in os.environ and env_knobs.ESCAPE_YIELD:
        errs.append("opt-in: ESCAPE_YIELD on without KICAD_ESCAPE_YIELD")
    return errs


def main():
    d = tempfile.mkdtemp(prefix='tNNNN_ey_')
    try:
        errs = check_opt_in() + check_blockers_and_yield(d) + check_routing(d)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else f"{len(errs)} failure(s)")
    return 1 if errs else 0


def test_escape_yield():
    assert main() == 0


if __name__ == '__main__':
    sys.exit(main())
