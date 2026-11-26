"""Unit tests for place_trajectory_staging.py (Part 3, scripted transport &
approach primitive).

Pure stdlib unittest -- no ROS2 / Isaac Sim / placo needed to run these:
    python3 -m unittest test_place_trajectory_staging -v
"""
from __future__ import annotations

import unittest

from place_trajectory_staging import (
    PlaceTrajectoryConfig,
    build_place_stages,
)

_START_BOX = (-0.7232, 0.0, 0.7010)
_TARGET_BOX = (-1.0160, 0.0299, 0.6793)
_START_LIFT = 0.35
_START_PITCH = 0.30
_TARGET_PITCH = 0.90


class TestDegenerateCase(unittest.TestCase):
    def test_start_equals_target_returns_no_stages(self):
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _START_BOX, _START_PITCH
        )
        self.assertEqual(stages, [])

    def test_tiny_delta_within_epsilon_returns_no_stages(self):
        cfg = PlaceTrajectoryConfig(pos_epsilon=1e-3)
        nearly_same = (_START_BOX[0] + 1e-5, _START_BOX[1], _START_BOX[2])
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, nearly_same, _START_PITCH, cfg
        )
        self.assertEqual(stages, [])


class TestStageCountAndOrdering(unittest.TestCase):
    def test_lift_bank_stage_present_when_headroom_available(self):
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH
        )
        self.assertEqual(stages[0].name, "lift_bank")
        self.assertGreater(stages[0].torso_lift, _START_LIFT)
        # lift-bank stage doesn't move pitch or the box target yet
        self.assertEqual(stages[0].torso_pitch, _START_PITCH)
        self.assertEqual(stages[0].box_target_local, _START_BOX)

    def test_lift_bank_omitted_when_already_at_limit(self):
        cfg = PlaceTrajectoryConfig(torso_lift_limit=_START_LIFT)
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH, cfg
        )
        self.assertEqual(stages[0].name, "pitch_reach_1")

    def test_lift_bank_clamped_to_limit(self):
        cfg = PlaceTrajectoryConfig(torso_lift_bank=1.0, torso_lift_limit=0.45)
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH, cfg
        )
        self.assertEqual(stages[0].torso_lift, 0.45)

    def test_pitch_stage_count_matches_config(self):
        cfg = PlaceTrajectoryConfig(n_pitch_stages=6)
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH, cfg
        )
        pitch_stages = [s for s in stages if s.name.startswith("pitch_reach_")]
        self.assertEqual(len(pitch_stages), 6)

    def test_invalid_n_pitch_stages_raises(self):
        with self.assertRaises(ValueError):
            PlaceTrajectoryConfig(n_pitch_stages=0)

    def test_negative_lift_bank_raises(self):
        with self.assertRaises(ValueError):
            PlaceTrajectoryConfig(torso_lift_bank=-0.1)


class TestMonotonicProgress(unittest.TestCase):
    def test_pitch_progresses_monotonically_to_target(self):
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH
        )
        pitch_stages = [s for s in stages if s.name.startswith("pitch_reach_")]
        pitches = [s.torso_pitch for s in pitch_stages]
        self.assertEqual(pitches, sorted(pitches))
        self.assertAlmostEqual(pitches[-1], _TARGET_PITCH, places=9)

    def test_box_target_x_progresses_monotonically(self):
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH
        )
        pitch_stages = [s for s in stages if s.name.startswith("pitch_reach_")]
        xs = [s.box_target_local[0] for s in pitch_stages]
        # target x < start x here, so expect a monotonically decreasing series
        self.assertEqual(xs, sorted(xs, reverse=True))
        self.assertAlmostEqual(xs[-1], _TARGET_BOX[0], places=9)

    def test_final_stage_reaches_target_box_pose(self):
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _TARGET_BOX, _TARGET_PITCH
        )
        last = stages[-1]
        for a, b in zip(last.box_target_local, _TARGET_BOX):
            self.assertAlmostEqual(a, b, places=9)
        self.assertAlmostEqual(last.torso_pitch, _TARGET_PITCH, places=9)


class TestPitchOnlyDegenerateBoxTarget(unittest.TestCase):
    def test_pitch_change_alone_still_produces_stages(self):
        # box target unchanged, only pitch needs to move
        stages = build_place_stages(
            _START_LIFT, _START_PITCH, _START_BOX, _START_BOX, _TARGET_PITCH
        )
        self.assertGreater(len(stages), 0)
        self.assertAlmostEqual(stages[-1].torso_pitch, _TARGET_PITCH, places=9)


if __name__ == "__main__":
    unittest.main()
