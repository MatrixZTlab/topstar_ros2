"""H1 v2 (TEW020-900-DD-S) joint definitions.

v2 keeps v1's 18-slot layout (H1JointIndex): torso lift + pitch, head yaw +
nod, and two 7-joint arms. So /lowcmd, /lowstate, GetArmFK/IK and every
18-float joint vector keep their shape; only the joint names, limits and
kinematics change. Select v2 with TOPSTAR_H1_VARIANT=v2.

Slot -> v2 joint (axis in the zero pose, z up, x forward, arms out along +-y):
  0 TORSO_LIFT          Robot_Body_Movement_Joint   prismatic +z
  1 TORSO_PITCH         Robot_Body_Rotation_Joint   +y (positive bends forward)
  2 HEAD_YAW            Robot_Head_Rotation_Joint   +z
  3 HEAD_PITCH          Robot_Head_Nod_Joint        +y
  4/11 *_SHOULDER_BASE  Robot_*_Hand_1_Joint        +y  shoulder pitch
  5/12 *_SHOULDER       Robot_*_Hand_2_Joint        +x  shoulder roll
  6/13 *_ELBOW_YAW      Robot_*_Hand_3_Joint        +y  upper-arm twist
  7/14 *_ELBOW          Robot_*_Hand_4_Joint        +x  elbow
  8/15 *_WRIST_YAW      Robot_*_Hand_5_Joint        +y  forearm twist
  9/16 *_WRIST_PITCH    Robot_*_Hand_6_Joint        +x  wrist
  10/17 *_WRIST_ROLL    Robot_*_Hand_7_Joint        +y  flange roll
The v1 slot names describe v1's arm; for v2 read them as "arm joint 1..7".

ASSUMED (no v2 controller exists yet): hw convention == URDF convention for
every joint (scale +1, unlike v1's sign flip on slots 0-3), and v1's KP/KD.
Revisit both when the v2 motor map is known.
"""
from __future__ import annotations

import numpy as np

from topstar_h1.joint_defs import H1JointIndex, H1_NUM_JOINTS  # noqa: F401  (re-export)

H1V2_URDF_JOINT_NAMES: list[str] = [
    "Robot_Body_Movement_Joint",
    "Robot_Body_Rotation_Joint",
    "Robot_Head_Rotation_Joint",
    "Robot_Head_Nod_Joint",
    *[f"Robot_Right_Hand_{i}_Joint" for i in range(1, 8)],
    *[f"Robot_Left_Hand_{i}_Joint" for i in range(1, 8)],
]

# Swerve base: steer (revolute, +-2.7053) and drive (continuous) per module.
H1V2_WHEEL_JOINT_NAMES: list[str] = [
    f"Wheel_Rotation_{m}_{k}_Joint" for m in range(1, 5) for k in (1, 2)
]

H1V2_HW_TO_URDF_SCALE: np.ndarray = np.ones(18, dtype=np.float64)  # ASSUMED

# Limits in URDF convention, copied from h1_v2.urdf (test_joint_defs_v2 checks
# they still match the file).
H1V2_JOINT_LIMITS_URDF: np.ndarray = np.array([
    [-0.375,   0.175],    # 0  torso lift (m)
    [ 0.0,     1.6581],   # 1  torso pitch
    [-1.5708,  1.5708],   # 2  head yaw
    [-0.7854,  0.4887],   # 3  head nod
    [-3.0543,  3.0543],   # 4  R hand 1
    [-2.2689,  2.2689],   # 5  R hand 2
    [-3.0543,  3.0543],   # 6  R hand 3
    [-2.4435,  2.4435],   # 7  R hand 4
    [-3.0543,  3.0543],   # 8  R hand 5
    [-2.1817,  2.1817],   # 9  R hand 6
    [-3.0543,  3.0543],   # 10 R hand 7
    [-3.0543,  3.0543],   # 11 L hand 1
    [-2.2689,  2.2689],   # 12 L hand 2
    [-3.0543,  3.0543],   # 13 L hand 3
    [-2.4435,  2.4435],   # 14 L hand 4
    [-3.0543,  3.0543],   # 15 L hand 5
    [-2.1817,  2.1817],   # 16 L hand 6
    [-3.0543,  3.0543],   # 17 L hand 7
], dtype=np.float64)

H1V2_RIGHT_ARM_IDX: list[int] = list(range(4, 11))
H1V2_LEFT_ARM_IDX: list[int] = list(range(11, 18))

H1V2_DEFAULT_KP = np.array([
    5000, 3000, 500, 500,
    800, 800, 800, 800, 600, 600, 600,
    800, 800, 800, 800, 600, 600, 600,
], dtype=np.float32)  # ASSUMED = v1

H1V2_DEFAULT_KD = np.array([
    100, 80, 20, 20,
    30, 30, 30, 30, 20, 20, 20,
    30, 30, 30, 30, 20, 20, 20,
], dtype=np.float32)  # ASSUMED = v1


def hw_to_urdf(q_hw: np.ndarray) -> np.ndarray:
    return H1V2_HW_TO_URDF_SCALE * np.asarray(q_hw, dtype=np.float64)


def urdf_to_hw(q_urdf: np.ndarray) -> np.ndarray:
    return H1V2_HW_TO_URDF_SCALE * np.asarray(q_urdf, dtype=np.float64)
