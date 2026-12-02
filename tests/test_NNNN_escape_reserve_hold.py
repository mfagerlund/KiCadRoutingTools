#!/usr/bin/env python3
"""Escape reservation, hold rule (KICAD_ESCAPE_HOLD): a BGA ball's reserved
dog-bone is its only exit, so a net that fails once keeps it.

Fixture: the 5x5 BGA of test_NNNN_escape_reserve_bga (B1, B2 on inner balls,
both planned a dog-bone by the pre-pass).

Checks:
  1. the pre-pass marks the BGA nets as held candidates;
  2. knob on: a failed BGA net's dog-bone stays on the board when the next
     net's bracket opens, and the same net adopts it when it routes again;
  3. the same for power-named nets with no pour (weak nets, filtered
     out of the fine-pin census but still BGA balls);
  4. knob off: the same failure releases it at the next bracket (the
     default rule of test_NNNN_escape_reserve_release is unchanged).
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
import test_NNNN_escape_reserve_bga as bga  # noqa: E402


def _armed(d, name, power=False):
    from kicad_parser import parse_kicad_pcb
    import escape_reserve as er
    import fine_escape as fe
    path = bga._write(d, name)
    names = list(bga.NETS)
    if power:  # power-named nets with no pour: weak, yet a ball's bone is its only exit
        text = open(path).read()
        for i, n in enumerate(bga.NETS):
            text = text.replace(f'"{n}"', f'"VCC{i + 1}"')
            names[i] = f'VCC{i + 1}'
        open(path, 'w').write(text)
    pcb = parse_kicad_pcb(path)
    cfg = bga._config()
    ids = [nid for nid, n in pcb.nets.items() if n.name in names]
    with contextlib.redirect_stdout(io.StringIO()):
        er.escape_reserve_prepass(pcb, cfg, ids)
    st = getattr(pcb, fe._STATE)
    fe.bind_maps(pcb, types.SimpleNamespace(working_obstacles=None,
                                            net_obstacles_cache=None), cfg)
    return pcb, cfg, ids, st


def _on_board(pcb, objs):
    have = {id(o) for o in list(pcb.segments) + list(pcb.vias)}
    return [o for o in objs if id(o) in have]


def _fail_then_next(d, name, on, power=False):
    import env_knobs
    import fine_escape as fe
    saved = env_knobs.ESCAPE_HOLD
    env_knobs.ESCAPE_HOLD = on
    try:
        pcb, cfg, ids, st = _armed(d, name, power)
        a, b = sorted(st.pending)[:2]
        objs_a = list(st.pending[a])
        marked = a in st.bga and b in st.bga
        fe.finish(pcb, fe.begin(pcb, a, cfg), {'failed': True})
        tok = fe.begin(pcb, b, cfg)
        kept = a in st.pending and len(_on_board(pcb, objs_a)) == len(objs_a)
        fe.finish(pcb, tok, {'failed': True})
        tok = fe.begin(pcb, a, cfg)
        adopted = tok is not None and tok[1] == objs_a
        if tok is not None:
            fe.finish(pcb, tok, {'failed': True})
        return marked, kept, adopted
    finally:
        env_knobs.ESCAPE_HOLD = saved


def check_hold(d):
    errs = []
    marked, kept, adopted = _fail_then_next(d, 'hold.kicad_pcb', True)
    if not marked:
        errs.append("hold: the pre-pass did not mark the BGA nets")
    if not kept:
        errs.append("hold on: a failed BGA net's dog-bone was released at the "
                    "next net's bracket")
    if not adopted:
        errs.append("hold on: the failed net routing again did not adopt its "
                    "held dog-bone")
    print(f"  knob on, failed BGA bone kept and re-adopted: "
          f"{'ok' if not errs else 'NO'}")
    marked, kept, _ = _fail_then_next(d, 'power.kicad_pcb', True, power=True)
    if not (marked and kept):
        errs.append("hold on: a power-named BGA net with no pour lost its "
                    "dog-bone at the next net's bracket")
    print(f"  knob on, power-named BGA bone kept: {'ok' if marked and kept else 'NO'}")
    return errs


def check_default(d):
    errs = []
    _, kept, _ = _fail_then_next(d, 'off.kicad_pcb', False)
    if kept:
        errs.append("hold off: a failed BGA net's dog-bone outlived the next "
                    "net's bracket")
    print(f"  knob off, failed BGA bone released: {'ok' if not errs else 'NO'}")
    return errs


def main():
    d = tempfile.mkdtemp(prefix='tNNNN_erh_')
    try:
        errs = check_hold(d) + check_default(d)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else f"{len(errs)} failure(s)")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
