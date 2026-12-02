"""block_poly with a radius at or near zero: the row-slice shortcut's inner
radius (r minus a guard band) goes negative there, and squaring it marked
cells just outside the polygon as blocked. Such radii must leave every cell
to the exact test, like the per-cell reference."""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))
sys.path.insert(0, os.path.dirname(__file__))

from bga_fanout.underpad import _Occ  # noqa: E402
from test_underpad_block_poly_rows import _reference_block_poly  # noqa: E402


def _both(polys, r):
    a = _Occ((0.0, 0.0, 2.0, 2.0), 0.025, ['F.Cu'])
    b = _Occ((0.0, 0.0, 2.0, 2.0), 0.025, ['F.Cu'])
    a.block_poly(polys, r)
    _reference_block_poly(b, polys, r)
    return a, b


def test_zero_radius_keeps_cell_just_outside_free():
    # vertex 5e-8 below-left of lattice point (20, 20): the cell is outside
    a, b = _both([[(0.5 - 2e-8, 0.5 - 5e-8), (1.5, 1.5), (1.5, 0.4)]], 0.0)
    assert a.blocked(0, 20, 20) == 0
    assert a.grid == b.grid


def test_radii_under_the_guard_band_match_reference():
    rng = random.Random(11)
    for r in (0.0, 3e-8, 9.8e-8, 1.0e-7, 1.2e-7, 5e-7):
        for _ in range(60):
            # vertices a hair off lattice points, where the slice ends decide
            poly = [(0.025 * rng.randrange(8, 72) + rng.uniform(-1.5e-7, 1.5e-7),
                     0.025 * rng.randrange(8, 72) + rng.uniform(-1.5e-7, 1.5e-7))
                    for _ in range(3)]
            a, b = _both([poly], r)
            assert a.grid == b.grid, (r, poly)


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
