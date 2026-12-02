"""The obstacle map's u16 refcounts saturate instead of wrapping: a cell
stamped 65,536 times (or 65,535 + 1) must still read as blocked, and it stays
blocked however many of those stamps are removed again."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'rust_router'))

import grid_router  # noqa: E402


def test_via_stamped_65536_times_stays_blocked():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_vias_batch(np.zeros((65536, 2), dtype=np.int32))
    assert m.is_via_blocked(0, 0)


def test_cell_stamped_65536_times_stays_blocked():
    m = grid_router.GridObstacleMap(1)
    for _ in range(65536):
        m.add_blocked_cell(3, 4, 0)
    assert m.is_blocked(3, 4, 0)


def test_saturated_via_survives_removes():
    m = grid_router.GridObstacleMap(1)
    stamps = np.zeros((65536, 2), dtype=np.int32)
    m.add_blocked_vias_batch(stamps)
    m.remove_blocked_vias_batch(stamps)
    assert m.is_via_blocked(0, 0)


def test_counts_below_saturation_still_balance():
    m = grid_router.GridObstacleMap(1)
    stamps = np.zeros((65534, 2), dtype=np.int32)
    m.add_blocked_vias_batch(stamps)
    m.remove_blocked_vias_batch(stamps)
    assert not m.is_via_blocked(0, 0)


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
