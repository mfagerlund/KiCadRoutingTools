#!/usr/bin/env python3
"""Escape reservation: a net the run declares a power net is power-like.

A pour-less power net is not reserved (it routes like a signal, and a
dog-bone it never uses only blocks its neighbours). Power-like used to mean
"named like a rail" only, so a rail the name pattern misses (a decimal
voltage such as P2.5V, or any plain name) got dog-bones although the run
had declared it with --power-nets. The declared set (config.power_net_widths,
filled from --power-nets before the prepass) counts as power-like too.

Fixture: the flank test's single column of 0.5 mm pitch pads, every pin
needing a via. Rows: SIG1 P2.5V SIG2 RAIL_A SIG3, nothing poured.
"""
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import test_NNNN_escape_reserve_flank as flank  # noqa: E402


def main():
    d = tempfile.mkdtemp(prefix='t_er_declp_')
    errs = []
    try:
        pins = ['SIG1', 'P2.5V', 'SIG2', 'RAIL_A', 'SIG3']
        pcb = flank._load(d, 'undeclared.kicad_pcb', pins)
        got = flank._reserved(pcb, flank._config())
        want = ['P2.5V', 'RAIL_A', 'SIG1', 'SIG2', 'SIG3']
        print(f"  undeclared: reserved {', '.join(got)} (want {', '.join(want)})")
        if got != want:
            errs.append(f"undeclared: reserved {got}, want {want} (names alone "
                        f"do not mark these nets power-like)")
        pcb = flank._load(d, 'declared.kicad_pcb', pins)
        cfg = flank._config()
        ids = {v.name: n for n, v in pcb.nets.items()}
        cfg.power_net_widths = {ids['P2.5V']: 0.2, ids['RAIL_A']: 0.25}
        got = flank._reserved(pcb, cfg)
        want = ['SIG1', 'SIG2', 'SIG3']
        print(f"  declared:   reserved {', '.join(got)} (want {', '.join(want)})")
        if got != want:
            errs.append(f"declared: reserved {got}, want {want} (pour-less nets "
                        f"declared as power nets get no dog-bone)")
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
