"""One table per H1 variant: what the node, its backends and the jog panel need to know.

    TOPSTAR_H1_VARIANT=v1|v2      (default v1)

Both variants keep the 18-slot hw layout (`joint_defs.H1JointIndex`), so /lowcmd and
/lowstate keep their shape. What changes:

    model joint names   the MuJoCo / URDF joint each slot drives
    hw_to_model         per-slot sign; model = hw_to_model * hw + model_zero
    model_limits        per-slot limits in the model convention
    xapi split          which slots each xapi controller (robot0 / robot1) carries, in its order
    kp / kd             default LowCmd gains

The xapi controllers speak the hw convention in mm (torso lift) and degrees (all else):
hw == xapi up to units, for v1 measured, for v2 ASSUMED (see below).

v2 has no controller yet. Its sign, zero and xapi split are ASSUMED (`V2_ASSUMED`) until
a bring-up measures them (docs/H1_UPPER_BODY_JOINT_MAPPING.md, "H1 v2 bring-up").
Point TOPSTAR_H1_V2_CALIB at the measured JSON to replace them:

    {"hw_to_model": [18 x +-1], "model_zero": [18 floats, model units],
     "robot0": [9 slots], "robot1": [9 slots], "measured": "2026-..-.. who/how"}

Until then the xapi (hardware) backend refuses v2 unless TOPSTAR_H1_V2_HARDWARE=1, so
nobody drives a v2 arm on an assumed sign by accident.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field

import numpy as np

from topstar_h1 import joint_defs as jd
from topstar_h1 import joint_defs_v2 as jd2

LIFT_SLOT = int(jd.H1JointIndex.TORSO_LIFT)
VARIANTS = ("v1", "v2")
V2_ASSUMED = (
    "hw sign == URDF sign on every slot (scale +1)",
    "hw zero == URDF zero on every slot",
    "the xapi split is v1's (robot0: right arm, torso pitch, torso lift; robot1: left arm, head yaw, head nod)",
    "kp / kd are v1's",
)


@dataclass(frozen=True)
class H1Variant:
    name: str
    model_joint_names: tuple[str, ...]
    hw_to_model: np.ndarray
    model_limits: np.ndarray
    robot0: tuple[int, ...]
    robot1: tuple[int, ...]
    kp: np.ndarray
    kd: np.ndarray
    model_zero: np.ndarray = field(default_factory=lambda: np.zeros(jd.H1_NUM_JOINTS))
    joint_labels: tuple[str, ...] = ()
    assumed: tuple[str, ...] = ()
    calibration: str | None = None

    @property
    def conventions_measured(self) -> bool:
        """Sign, zero and xapi split known (v1, or v2 with a TOPSTAR_H1_V2_CALIB file)."""
        return self.name == "v1" or self.calibration is not None

    # ── conventions ─────────────────────────────────────────────────────
    def hw_to_model_q(self, q_hw) -> np.ndarray:
        return self.hw_to_model * np.asarray(q_hw, dtype=np.float64) + self.model_zero

    def model_to_hw_q(self, q_model) -> np.ndarray:
        return self.hw_to_model * (np.asarray(q_model, dtype=np.float64) - self.model_zero)

    @property
    def hw_limits(self) -> np.ndarray:
        """(18, 2) limits in the hw convention."""
        ends = np.stack([self.model_to_hw_q(self.model_limits[:, 0]),
                         self.model_to_hw_q(self.model_limits[:, 1])], axis=1)
        return np.sort(ends, axis=1)

    def clip_hw(self, q_hw) -> np.ndarray:
        lim = self.hw_limits
        return np.clip(np.asarray(q_hw, dtype=np.float64), lim[:, 0], lim[:, 1])

    # ── xapi (hw convention, mm on the lift, degrees elsewhere) ───────────
    def hw_to_xapi(self, q_hw) -> tuple[np.ndarray, np.ndarray]:
        q_hw = np.asarray(q_hw, dtype=np.float64)
        return tuple(np.array([q_hw[i] * 1000.0 if i == LIFT_SLOT else np.degrees(q_hw[i]) for i in idx])
                     for idx in (self.robot0, self.robot1))

    def xapi_to_hw(self, q0_xapi, q1_xapi) -> np.ndarray:
        q_hw = np.zeros(jd.H1_NUM_JOINTS, dtype=np.float64)
        for idx, q in ((self.robot0, q0_xapi), (self.robot1, q1_xapi)):
            for k, i in enumerate(idx):
                v = float(q[k])
                q_hw[i] = v / 1000.0 if i == LIFT_SLOT else np.radians(v)
        return q_hw


def _v1() -> H1Variant:
    labels = ("Torso Lift", "Torso Pitch", "Head Yaw", "Head Pitch",
              "R Shoulder Base", "R Shoulder", "R Elbow Yaw", "R Elbow", "R Wrist Yaw", "R Wrist Pitch", "R Wrist Roll",
              "L Shoulder Base", "L Shoulder", "L Elbow Yaw", "L Elbow", "L Wrist Yaw", "L Wrist Pitch", "L Wrist Roll")
    return H1Variant("v1", tuple(jd.H1_URDF_JOINT_NAMES), jd.H1_HW_TO_MJ_SCALE.copy(), jd.H1_JOINT_LIMITS_MJ.copy(),
                     tuple(jd.ROBOT0_H1_INDICES), tuple(jd.ROBOT1_H1_INDICES),
                     jd.H1_DEFAULT_KP.copy(), jd.H1_DEFAULT_KD.copy(), joint_labels=labels)


def _v2(calib_path: str | None) -> H1Variant:
    labels = ("Torso Lift", "Torso Pitch", "Head Yaw", "Head Nod",
              *(f"R Arm J{k}" for k in range(1, 8)), *(f"L Arm J{k}" for k in range(1, 8)))
    kw = dict(hw_to_model=jd2.H1V2_HW_TO_URDF_SCALE.copy(), model_zero=np.zeros(jd.H1_NUM_JOINTS),
              robot0=tuple(jd.ROBOT0_H1_INDICES), robot1=tuple(jd.ROBOT1_H1_INDICES), assumed=V2_ASSUMED)
    if calib_path:
        with open(os.path.expanduser(calib_path)) as fh:
            c = json.load(fh)
        scale = np.asarray(c["hw_to_model"], dtype=np.float64)
        zero = np.asarray(c.get("model_zero", [0.0] * jd.H1_NUM_JOINTS), dtype=np.float64)
        r0, r1 = tuple(int(i) for i in c["robot0"]), tuple(int(i) for i in c["robot1"])
        if scale.shape != (18,) or not np.all(np.abs(scale) == 1.0):
            raise ValueError(f"{calib_path}: hw_to_model must be 18 values of +-1")
        if zero.shape != (18,):
            raise ValueError(f"{calib_path}: model_zero must be 18 values")
        if len(r0) != 9 or len(r1) != 9 or sorted(r0 + r1) != list(range(18)):
            raise ValueError(f"{calib_path}: robot0 / robot1 must split the 18 slots 9 + 9")
        kw.update(hw_to_model=scale, model_zero=zero, robot0=r0, robot1=r1,
                  assumed=(V2_ASSUMED[3],))      # the gains are still v1's
    return H1Variant("v2", tuple(jd2.H1V2_URDF_JOINT_NAMES), model_limits=jd2.H1V2_JOINT_LIMITS_URDF.copy(),
                     kp=jd2.H1V2_DEFAULT_KP.copy(), kd=jd2.H1V2_DEFAULT_KD.copy(), joint_labels=labels,
                     calibration=calib_path, **kw)


def name_from_env() -> str:
    v = os.environ.get("TOPSTAR_H1_VARIANT", "v1").strip().lower()
    if v not in VARIANTS:
        raise ValueError(f"TOPSTAR_H1_VARIANT must be one of {VARIANTS}, got {v!r}")
    return v


def get(name: str | None = None) -> H1Variant:
    name = (name or name_from_env()).strip().lower()
    if name == "v1":
        return _v1()
    if name == "v2":
        return _v2(os.environ.get("TOPSTAR_H1_V2_CALIB") or None)
    raise ValueError(f"variant must be one of {VARIANTS}, got {name!r}")


def require_hardware_ok(variant: H1Variant) -> None:
    """Refuse to drive hardware on assumed conventions unless the operator says so."""
    if variant.name != "v2" or variant.calibration:
        return
    if os.environ.get("TOPSTAR_H1_V2_HARDWARE") == "1":
        return
    raise RuntimeError(
        "H1 v2 on hardware with ASSUMED joint conventions:\n  - " + "\n  - ".join(variant.assumed)
        + "\nMeasure them first (docs/H1_UPPER_BODY_JOINT_MAPPING.md, 'H1 v2 bring-up') and set "
          "TOPSTAR_H1_V2_CALIB, or set TOPSTAR_H1_V2_HARDWARE=1 for the bring-up itself.")
