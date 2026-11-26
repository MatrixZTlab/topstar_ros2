"""Unit tests for palletize_pattern.py (Part 3, week 1 deliverable).

Pure stdlib unittest -- no ROS2 / Isaac Sim needed to run these:
    python3 -m unittest test_palletize_pattern -v
"""
from __future__ import annotations

import math
import unittest

from palletize_pattern import (
    BoxSpec,
    NeighborClass,
    PalletSpec,
    generate_pattern,
)

_BOX = BoxSpec(size_x=0.4, size_y=0.3, size_z=0.2)


def _pallet(size_x: float, size_y: float, **kwargs) -> PalletSpec:
    return PalletSpec(origin_x=0.0, origin_y=0.0, top_z=1.0, size_x=size_x, size_y=size_y, **kwargs)


class TestBoxCount(unittest.TestCase):
    def test_2x2x2(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=2)
        self.assertEqual(len(placed), 8)

    def test_2x3x2(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.9), nx=2, ny=3, n_layers=2)
        self.assertEqual(len(placed), 12)

    def test_order_is_contiguous(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=2)
        self.assertEqual([p.order for p in placed], list(range(8)))


class TestFitValidation(unittest.TestCase):
    def test_overflow_x_raises(self):
        with self.assertRaises(ValueError):
            generate_pattern(_BOX, _pallet(0.7, 0.6), nx=2, ny=2, n_layers=1)

    def test_overflow_y_raises(self):
        with self.assertRaises(ValueError):
            generate_pattern(_BOX, _pallet(0.8, 0.5), nx=2, ny=2, n_layers=1)

    def test_exact_fit_does_not_raise(self):
        # 2 * 0.4 == 0.8 exactly -- must not be rejected by float slop.
        generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)

    def test_gap_included_in_footprint(self):
        with self.assertRaises(ValueError):
            generate_pattern(_BOX, _pallet(0.8, 0.6, gap=0.05), nx=2, ny=2, n_layers=1)
        # widening the pallet by the gap fixes it
        generate_pattern(_BOX, _pallet(0.85, 0.65, gap=0.05), nx=2, ny=2, n_layers=1)


class TestInvalidInputs(unittest.TestCase):
    def test_nonpositive_box_dims_raise(self):
        with self.assertRaises(ValueError):
            BoxSpec(size_x=0.0, size_y=0.3, size_z=0.2)

    def test_nonpositive_pallet_dims_raise(self):
        with self.assertRaises(ValueError):
            _pallet(0.0, 0.6)

    def test_negative_gap_raises(self):
        with self.assertRaises(ValueError):
            _pallet(0.8, 0.6, gap=-0.01)

    def test_nonpositive_grid_counts_raise(self):
        pallet = _pallet(0.8, 0.6)
        for nx, ny, n_layers in [(0, 2, 1), (2, 0, 1), (2, 2, 0)]:
            with self.assertRaises(ValueError):
                generate_pattern(_BOX, pallet, nx=nx, ny=ny, n_layers=n_layers)


class TestGridCenters(unittest.TestCase):
    def test_flush_spacing(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.9), nx=2, ny=3, n_layers=1)
        by_cell = {(p.row, p.col): p.center_world for p in placed}
        # adjacent centers along x are exactly size_x apart, along y size_y apart
        self.assertAlmostEqual(by_cell[(1, 0)][0] - by_cell[(0, 0)][0], _BOX.size_x)
        self.assertAlmostEqual(by_cell[(0, 1)][1] - by_cell[(0, 0)][1], _BOX.size_y)

    def test_first_cell_center_is_half_box_from_origin(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        self.assertAlmostEqual(origin_cell.center_world[0], _BOX.size_x / 2.0)
        self.assertAlmostEqual(origin_cell.center_world[1], _BOX.size_y / 2.0)

    def test_layer_z_stack(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=2)
        z_by_layer = {p.layer: p.center_world[2] for p in placed}
        self.assertAlmostEqual(z_by_layer[0], 1.0 + _BOX.size_z / 2.0)
        self.assertAlmostEqual(z_by_layer[1] - z_by_layer[0], _BOX.size_z)

    def test_gap_spacing(self):
        placed = generate_pattern(_BOX, _pallet(0.85, 0.65, gap=0.05), nx=2, ny=2, n_layers=1)
        by_cell = {(p.row, p.col): p.center_world for p in placed}
        self.assertAlmostEqual(by_cell[(1, 0)][0] - by_cell[(0, 0)][0], _BOX.size_x + 0.05)


class TestMargins(unittest.TestCase):
    def test_margin_x0_shifts_first_row(self):
        placed = generate_pattern(_BOX, _pallet(0.9, 0.6, margin_x0=0.1), nx=2, ny=2, n_layers=1)
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        self.assertAlmostEqual(origin_cell.center_world[0], 0.1 + _BOX.size_x / 2.0)

    def test_margin_y1_does_not_shift_origin_but_tightens_fit(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.7, margin_y1=0.1), nx=2, ny=2, n_layers=1)
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        self.assertAlmostEqual(origin_cell.center_world[1], _BOX.size_y / 2.0)
        with self.assertRaises(ValueError):
            # same margin, but the grid no longer fits the shrunk usable area
            generate_pattern(_BOX, _pallet(0.8, 0.6, margin_y1=0.1), nx=2, ny=2, n_layers=1)

    def test_margins_do_not_change_spacing_between_boxes(self):
        # margins move WHERE the grid starts, not the pitch between cells
        plain = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        margined = generate_pattern(
            _BOX, _pallet(0.9, 0.7, margin_x0=0.05, margin_y0=0.05), nx=2, ny=2, n_layers=1
        )
        plain_by_cell = {(p.row, p.col): p.center_world for p in plain}
        margined_by_cell = {(p.row, p.col): p.center_world for p in margined}
        self.assertAlmostEqual(
            margined_by_cell[(1, 0)][0] - margined_by_cell[(0, 0)][0],
            plain_by_cell[(1, 0)][0] - plain_by_cell[(0, 0)][0],
        )

    def test_negative_margin_raises(self):
        with self.assertRaises(ValueError):
            _pallet(0.8, 0.6, margin_x0=-0.01)

    def test_margins_exceeding_size_raise(self):
        with self.assertRaises(ValueError):
            _pallet(0.8, 0.6, margin_x0=0.5, margin_x1=0.5)


class TestNeighborClass(unittest.TestCase):
    def test_2x2_single_layer(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        by_cell = {(p.row, p.col): p.neighbor_class for p in placed}
        self.assertEqual(by_cell[(0, 0)], NeighborClass.NONE)
        self.assertEqual(by_cell[(0, 1)], NeighborClass.Y)
        self.assertEqual(by_cell[(1, 0)], NeighborClass.X)
        self.assertEqual(by_cell[(1, 1)], NeighborClass.CORNER)

    def test_resets_per_layer(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=2)
        layer1_origin = next(p for p in placed if p.layer == 1 and p.row == 0 and p.col == 0)
        self.assertEqual(layer1_origin.neighbor_class, NeighborClass.NONE)


class TestApproachDirection(unittest.TestCase):
    def test_default_used_when_no_neighbor(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        self.assertEqual(origin_cell.approach_direction, (-1.0, 0.0))

    def test_custom_default(self):
        placed = generate_pattern(
            _BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1, default_approach=(0.0, -1.0)
        )
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        self.assertEqual(origin_cell.approach_direction, (0.0, -1.0))

    def test_corner_direction_is_diagonal_unit_vector(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        corner_cell = next(p for p in placed if p.row == 1 and p.col == 1)
        dx, dy = corner_cell.approach_direction
        self.assertAlmostEqual(dx, -1.0 / math.sqrt(2))
        self.assertAlmostEqual(dy, -1.0 / math.sqrt(2))
        self.assertAlmostEqual(math.hypot(dx, dy), 1.0)

    def test_x_only_and_y_only_directions(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=2, ny=2, n_layers=1)
        by_cell = {(p.row, p.col): p.approach_direction for p in placed}
        self.assertEqual(by_cell[(1, 0)], (-1.0, 0.0))  # X class
        self.assertEqual(by_cell[(0, 1)], (0.0, -1.0))  # Y class


class TestYaw(unittest.TestCase):
    def test_pallet_yaw_rotates_centers(self):
        pallet = _pallet(0.8, 0.6, yaw_deg=90.0)
        placed = generate_pattern(_BOX, pallet, nx=2, ny=2, n_layers=1)
        origin_cell = next(p for p in placed if p.row == 0 and p.col == 0)
        # a 90 deg yaw sends local +x -> world +y, local +y -> world -x
        self.assertAlmostEqual(origin_cell.center_world[0], -_BOX.size_y / 2.0)
        self.assertAlmostEqual(origin_cell.center_world[1], _BOX.size_x / 2.0)

    def test_box_yaw_included_in_quat(self):
        placed = generate_pattern(_BOX, _pallet(0.8, 0.6), nx=1, ny=1, n_layers=1, box_yaw_deg=90.0)
        w, x, y, z = placed[0].quat_wxyz
        self.assertAlmostEqual(w, math.cos(math.radians(45.0)))
        self.assertAlmostEqual(z, math.sin(math.radians(45.0)))
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)


if __name__ == "__main__":
    unittest.main()
