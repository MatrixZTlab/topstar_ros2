"""H1 v2 arm FK/IK on the full h1_v2.urdf (placo / pinocchio).

Unlike v1 (a separate single-arm little_top.urdf plus fitted mount matrices),
v2 solves on the robot's own URDF, so there is no mount constant to get wrong.

Frames, matching the GetArmFK / GetArmIK service contract:
  body frame  Robot_Body_Rotation_Link (moves with torso lift and pitch)
  base frame  base_link
  EE          left_flange / right_flange (flange face, +z out of the flange)

Joint inputs/outputs are H1 hw convention, 7 per arm (slots 4-10 / 11-17),
torso lift (m) and pitch (rad) as slots 0 / 1. See joint_defs_v2 for the
(currently identity, ASSUMED) hw <-> URDF mapping.

No ROS imports; usable from tests and offline tools:
    kin = H1V2Kinematics()
    T_body, T_base = kin.fk("left", q7, torso_lift=0.0, torso_pitch=0.3)
    q7, err = kin.ik("left", T_body_target, seed=q7)
"""
from __future__ import annotations

import os
import re
from pathlib import Path

import numpy as np

from topstar_h1 import joint_defs_v2 as jd

BODY_FRAME = "Robot_Body_Rotation_Link"
EE_FRAMES = {"left": "left_flange", "right": "right_flange"}
_ARM_IDX = {"left": jd.H1V2_LEFT_ARM_IDX, "right": jd.H1V2_RIGHT_ARM_IDX}


def default_urdf_path() -> str:
    """Installed share/ copy if the package is built, else the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("topstar_ros2_example"),
                         "urdf", "h1_v2", "h1_v2.urdf")
        if os.path.isfile(p):
            return p
    except Exception:
        pass
    # src/src/h1/topstar_h1/kinematics_v2.py -> src/urdf/h1_v2/h1_v2.urdf
    return str(Path(__file__).resolve().parents[3] / "urdf" / "h1_v2" / "h1_v2.urdf")


def kinematic_urdf_text(urdf_path: str) -> str:
    """URDF without visual/collision blocks, so meshes need not resolve."""
    txt = Path(urdf_path).read_text()
    return re.sub(r"<(visual|collision)>.*?</\1>", "", txt, flags=re.S)


class H1V2Kinematics:
    """Per-arm placo models; the other arm and the head stay at zero."""

    def __init__(self, urdf_path: str | None = None, max_iters: int = 300,
                 tol: float = 1e-6) -> None:
        import placo  # local import: placo is optional for the rest of the package

        self._placo = placo
        self.urdf_path = urdf_path or default_urdf_path()
        self._urdf_text = kinematic_urdf_text(self.urdf_path)
        self.max_iters = max_iters
        self.tol = tol
        self._arms: dict[str, tuple] = {}
        for arm in ("left", "right"):
            self._arms[arm] = self._make_arm(arm)

    def _make_arm(self, arm: str):
        placo = self._placo
        model = placo.RobotWrapper("", placo.Flags.ignore_collisions, self._urdf_text)
        solver = placo.KinematicsSolver(model)
        solver.mask_fbase(True)
        # placo's hard joint-limit constraint let a step leave the limits and the
        # next QP then turned infeasible (seen 2026-11-21), so limits are enforced
        # here by clamping after every step instead (projected IK).
        solver.enable_joint_limits(False)
        solver.enable_velocity_limits(False)
        arm_joints = [jd.H1V2_URDF_JOINT_NAMES[i] for i in _ARM_IDX[arm]]
        for name in model.joint_names():
            if name not in arm_joints:
                solver.mask_dof(name)
        task = solver.add_frame_task(EE_FRAMES[arm], np.eye(4))
        task.configure(f"{arm}_ee", "soft", 1.0, 1.0)
        solver.add_regularization_task(1e-4)
        return model, solver, task, arm_joints

    # ── helpers ────────────────────────────────────────────────────────────
    def _set_state(self, arm: str, q7_hw, torso_lift: float, torso_pitch: float) -> None:
        model, _, _, arm_joints = self._arms[arm]
        q18 = np.zeros(18)
        q18[0], q18[1] = torso_lift, torso_pitch
        if q7_hw is not None:
            q18[_ARM_IDX[arm]] = np.asarray(q7_hw, dtype=np.float64)
        q_urdf = jd.hw_to_urdf(q18)
        model.set_joint(jd.H1V2_URDF_JOINT_NAMES[0], float(q_urdf[0]))
        model.set_joint(jd.H1V2_URDF_JOINT_NAMES[1], float(q_urdf[1]))
        for name, i in zip(arm_joints, _ARM_IDX[arm]):
            model.set_joint(name, float(q_urdf[i]))
        model.update_kinematics()

    def _read_q7_hw(self, arm: str) -> np.ndarray:
        model, _, _, arm_joints = self._arms[arm]
        q18 = np.zeros(18)
        q18[_ARM_IDX[arm]] = [model.get_joint(n) for n in arm_joints]
        return jd.urdf_to_hw(q18)[_ARM_IDX[arm]]

    def t_base_body(self, torso_lift: float, torso_pitch: float) -> np.ndarray:
        """base_link -> Robot_Body_Rotation_Link at the given torso joints (hw)."""
        model = self._arms["left"][0]
        self._set_state("left", None, torso_lift, torso_pitch)
        return np.array(model.get_T_world_frame(BODY_FRAME))

    # ── public API ─────────────────────────────────────────────────────────
    def fk(self, arm: str, q7_hw, torso_lift: float = 0.0,
           torso_pitch: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        """Return (T_body_ee, T_base_ee), 4x4 each."""
        model = self._arms[arm][0]
        self._set_state(arm, q7_hw, torso_lift, torso_pitch)
        T_base_ee = np.array(model.get_T_world_frame(EE_FRAMES[arm]))
        T_base_body = np.array(model.get_T_world_frame(BODY_FRAME))
        return np.linalg.inv(T_base_body) @ T_base_ee, T_base_ee

    def ik(self, arm: str, T_target: np.ndarray, seed=None,
           torso_lift: float = 0.0, torso_pitch: float = 0.0,
           base_frame: bool = False) -> tuple[np.ndarray, float]:
        """Solve the arm's 7 joints for an EE target.

        T_target is in the body frame, or in base_link if base_frame=True.
        Returns (q7_hw, error_norm) with error_norm = ||dp|| + ||dR||_F of
        the reached pose against the target.
        """
        model, solver, task, _ = self._arms[arm]
        seed = np.zeros(7) if seed is None else np.asarray(seed, dtype=np.float64)
        # Joint limits are hard QP constraints: a seed outside them is infeasible.
        lim = jd.H1V2_JOINT_LIMITS_URDF[_ARM_IDX[arm]]
        seed = np.clip(seed, lim[:, 0] + 1e-6, lim[:, 1] - 1e-6)
        self._set_state(arm, seed, torso_lift, torso_pitch)
        T_base_body = np.array(model.get_T_world_frame(BODY_FRAME))
        T_goal = np.asarray(T_target, dtype=np.float64)
        if not base_frame:
            T_goal = T_base_body @ T_goal
        task.T_world_frame = T_goal

        err = np.inf
        for _ in range(self.max_iters):
            solver.solve(True)
            for name, (lo, hi) in zip(self._arms[arm][3], lim):
                model.set_joint(name, float(np.clip(model.get_joint(name), lo, hi)))
            model.update_kinematics()
            err = _pose_error(np.array(model.get_T_world_frame(EE_FRAMES[arm])), T_goal)
            if err < self.tol:
                break
        return self._read_q7_hw(arm), float(err)


def _pose_error(T_a: np.ndarray, T_b: np.ndarray) -> float:
    return float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3])
                 + np.linalg.norm(T_a[:3, :3] - T_b[:3, :3]))
