"""Cells at opposite corners of the i32 range must not overflow the dense
window's size arithmetic: they go to the sparse overflow and read back."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'rust_router'))

import numpy as np  # noqa: E402

import grid_router  # noqa: E402

LO, HI = -2147483648, 2147483647


def test_opposite_corner_vias_read_back():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_via(LO, LO)
    m.add_blocked_via(HI, HI)
    assert m.is_via_blocked(LO, LO)
    assert m.is_via_blocked(HI, HI)
    assert not m.is_via_blocked(0, 0)


def test_opposite_corner_cells_read_back():
    m = grid_router.GridObstacleMap(2)
    m.add_blocked_cell(HI, LO, 1)
    m.add_blocked_cell(LO, HI, 1)
    assert m.is_blocked(HI, LO, 1)
    assert m.is_blocked(LO, HI, 1)
    assert not m.is_blocked(HI, LO, 0)


def test_near_cells_stay_dense_after_a_far_one():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_via(10, 10)
    m.add_blocked_via(HI, HI)
    m.add_blocked_via(11, 10)
    m.remove_blocked_vias_batch(np.array([[HI, HI]], dtype=np.int32))
    assert m.is_via_blocked(10, 10) and m.is_via_blocked(11, 10)
    assert not m.is_via_blocked(HI, HI)


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
