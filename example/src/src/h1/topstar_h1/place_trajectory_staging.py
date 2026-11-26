"""Stage schedule for the scripted carry -> place trajectory (Part 3, week 1
"scripted transport & approach primitive"; see docs/PALLETIZING_PROJECT_PLAN.md).

Pure geometry only: given a start and target box pose (base-local frame) plus
a chosen target torso pitch, this produces a sequence of torso lift/pitch +
box-target waypoints that stage the motion (bank lift, then ease torso pitch
toward the target while the box target position eases toward its goal).

The actual IK solve (finding arm joint angles that track each stage's
box-target position) needs placo and lives in h1_quest_teleop.py -- this
module has zero such dependencies so the staging schedule itself is fast to
unit-test.
"""
from __future__ import annotations

import dataclasses
import math


@dataclasses.dataclass(frozen=True)
class PlaceStage:
    name: str
    torso_lift: float
    """hw convention, meters."""
    torso_pitch: float
    """hw convention, radians."""
    box_target_local: tuple[float, float, float]
    """Target box position for this stage, in the robot base-local frame."""


@dataclasses.dataclass(frozen=True)
class PlaceTrajectoryConfig:
    torso_lift_bank: float = 0.10
    """Extra torso_lift (hw, meters) to bank before pitching starts."""
    torso_lift_limit: float = 0.45
    """hw upper bound, Robot_Body_Movement_Joint."""
    n_pitch_stages: int = 4
    pos_epsilon: float = 1e-4
    """Below this combined position+pitch delta, start and target are
    considered equal (degenerate case, zero stages)."""

    def __post_init__(self) -> None:
        if self.n_pitch_stages < 1:
            raise ValueError(f"n_pitch_stages must be >= 1, got {self.n_pitch_stages}")
        if self.torso_lift_bank < 0:
            raise ValueError(f"torso_lift_bank must be >= 0, got {self.torso_lift_bank}")


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _lerp3(
    a: tuple[float, float, float], b: tuple[float, float, float], t: float
) -> tuple[float, float, float]:
    return tuple(_lerp(a[i], b[i], t) for i in range(3))


def _ease_in_out(t: float) -> float:
    """Cosine ease: zero slope at both ends so stage-to-stage motion doesn't
    start or stop abruptly."""
    return 0.5 - 0.5 * math.cos(math.pi * t)


def build_place_stages(
    start_torso_lift: float,
    start_torso_pitch: float,
    start_box_local: tuple[float, float, float],
    target_box_local: tuple[float, float, float],
    target_torso_pitch: float,
    cfg: PlaceTrajectoryConfig = PlaceTrajectoryConfig(),
) -> list[PlaceStage]:
    """Build a staged (lift-bank, then pitch+reach) waypoint schedule.

    `target_torso_pitch` is the caller-chosen final pitch (hw convention) --
    this module only schedules the ramp toward it, it doesn't decide how much
    pitch is needed (that requires FK/reach knowledge this pure module
    doesn't have; see h1_quest_teleop.py's pitch-selection helper).

    Returns an empty list if start and target already coincide (within
    `cfg.pos_epsilon`) -- no motion needed.
    """
    pos_dist = math.dist(start_box_local, target_box_local)
    pitch_dist = abs(target_torso_pitch - start_torso_pitch)
    if pos_dist < cfg.pos_epsilon and pitch_dist < cfg.pos_epsilon:
        return []

    stages: list[PlaceStage] = []

    banked_lift = min(start_torso_lift + cfg.torso_lift_bank, cfg.torso_lift_limit)
    if banked_lift > start_torso_lift + cfg.pos_epsilon:
        stages.append(
            PlaceStage(
                name="lift_bank",
                torso_lift=banked_lift,
                torso_pitch=start_torso_pitch,
                box_target_local=start_box_local,
            )
        )
    else:
        banked_lift = start_torso_lift

    for i in range(1, cfg.n_pitch_stages + 1):
        t = i / cfg.n_pitch_stages
        eased = _ease_in_out(t)
        stages.append(
            PlaceStage(
                name=f"pitch_reach_{i}",
                torso_lift=banked_lift,
                torso_pitch=_lerp(start_torso_pitch, target_torso_pitch, eased),
                box_target_local=_lerp3(start_box_local, target_box_local, eased),
            )
        )

    return stages
