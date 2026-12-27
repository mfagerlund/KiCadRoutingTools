#!/usr/bin/env python3
"""`read_design_rules` keeps a board's copper-layer count while the file stays
as it was: one read for many asks, a new read after a write, 0 for no file."""
import builtins
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
import list_nets  # noqa: E402


def board(n):
    names = ['F.Cu'] + [f'In{i}.Cu' for i in range(1, n - 1)] + ['B.Cu']
    return '(kicad_pcb (layers\n' + ''.join(
        f'  ({i} "{x}" signal)\n' for i, x in enumerate(names)) + '))\n'


def main():
    with tempfile.TemporaryDirectory() as d:
        pcb = os.path.join(d, 'b.kicad_pcb')
        with open(os.path.join(d, 'b.kicad_pro'), 'w') as f:
            f.write('{"net_settings": {"classes": [{"name": "Default", "clearance": 0.2}]}}')
        with open(pcb, 'w') as f:
            f.write(board(4))
        reads = []
        real = builtins.open

        def counted(path, *a, **k):
            if str(path).endswith('.kicad_pcb'):
                reads.append(path)
            return real(path, *a, **k)
        builtins.open = counted
        try:
            first = list_nets.read_design_rules(pcb)
            assert first['copper_layers'] == 4
            assert all(list_nets.read_design_rules(pcb) == first for _ in range(3))
            assert len(reads) == 1, reads
        finally:
            builtins.open = real
        with open(pcb, 'w') as f:
            f.write(board(8))
        got = list_nets.read_design_rules(pcb)
        assert got['copper_layers'] == 8
        assert got['effective'] == list_nets.effective_floors(got['constraints'], 8, {})
        os.remove(pcb)
        assert list_nets.read_design_rules(pcb)['copper_layers'] == 0
    print('PASS')


if __name__ == '__main__':
    main()
