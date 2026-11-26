"""Tests for the H1 v2 model: h1_v2.urdf, joint_defs_v2 and kinematics_v2.

No ROS needed (placo required for the kinematics tests):
    cd example/src/src/h1/topstar_h1 && python3 -m unittest test_kinematics_v2 -v
"""
from __future__ import annotations

import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # .../src/h1

from topstar_h1 import joint_defs_v2 as jd  # noqa: E402
from topstar_h1.kinematics_v2 import default_urdf_path  # noqa: E402

try:
    import placo  # noqa: F401
    _HAVE_PLACO = True
except Exception:
    _HAVE_PLACO = False

URDF = Path(default_urdf_path())
ROOT = ET.parse(URDF).getroot()
JOINTS = {j.get("name"): j for j in ROOT.findall("joint")}


def _rpy(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _axis_angle(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def urdf_fk(frame: str, q_urdf: dict[str, float]) -> np.ndarray:
    """Independent FK: walk h1_v2.urdf joint origins/axes with numpy only."""
    by_child = {j.find("child").get("link"): j for j in JOINTS.values()}
    chain = []
    link = frame
    while link in by_child:
        chain.append(by_child[link])
        link = by_child[link].find("parent").get("link")
    T = np.eye(4)
    for j in reversed(chain):
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz").split()]
        rpy = [float(v) for v in o.get("rpy").split()]
        Tj = np.eye(4)
        Tj[:3, :3] = _rpy(*rpy)
        Tj[:3, 3] = xyz
        q = q_urdf.get(j.get("name"), 0.0)
        Tm = np.eye(4)
        if j.get("type") in ("revolute", "continuous"):
            Tm[:3, :3] = _axis_angle([float(v) for v in j.find("axis").get("xyz").split()], q)
        elif j.get("type") == "prismatic":
            Tm[:3, 3] = q * np.array([float(v) for v in j.find("axis").get("xyz").split()])
        T = T @ Tj @ Tm
    return T


class TestUrdfAndJointDefs(unittest.TestCase):
    def test_18_slot_names_are_movable_joints(self):
        self.assertEqual(len(jd.H1V2_URDF_JOINT_NAMES), 18)
        for name in jd.H1V2_URDF_JOINT_NAMES + jd.H1V2_WHEEL_JOINT_NAMES:
            self.assertIn(name, JOINTS)
            self.assertNotEqual(JOINTS[name].get("type"), "fixed")

    def test_every_movable_joint_is_covered(self):
        movable = {n for n, j in JOINTS.items() if j.get("type") != "fixed"}
        self.assertEqual(movable, set(jd.H1V2_URDF_JOINT_NAMES + jd.H1V2_WHEEL_JOINT_NAMES))

    def test_exporter_typo_fixed(self):
        self.assertFalse([n for n in JOINTS if n.endswith("_Link")])

    def test_limits_match_urdf(self):
        for i, name in enumerate(jd.H1V2_URDF_JOINT_NAMES):
            lim = JOINTS[name].find("limit")
            np.testing.assert_allclose(
                jd.H1V2_JOINT_LIMITS_URDF[i],
                [float(lim.get("lower")), float(lim.get("upper"))], err_msg=name)

    def test_meshes_resolve(self):
        for mesh in ROOT.iter("mesh"):
            uri = mesh.get("filename")
            self.assertTrue(uri.startswith("package://topstar_ros2_example/urdf/h1_v2/meshes/"), uri)
            self.assertTrue((URDF.parent / "meshes" / Path(uri).name).is_file(), uri)


@unittest.skipUnless(_HAVE_PLACO, "placo not installed")
class TestKinematicsV2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from topstar_h1.kinematics_v2 import H1V2Kinematics
        cls.kin = H1V2Kinematics()
        cls.rng = np.random.default_rng(7)

    def _random(self, arm):
        idx = jd.H1V2_LEFT_ARM_IDX if arm == "left" else jd.H1V2_RIGHT_ARM_IDX
        lim = jd.H1V2_JOINT_LIMITS_URDF[idx]
        q = self.rng.uniform(0.7 * lim[:, 0], 0.7 * lim[:, 1])
        return q, self.rng.uniform(-0.3, 0.15), self.rng.uniform(0.0, 1.5)

    def test_fk_matches_independent_urdf_walk(self):
        for arm in ("left", "right") * 10:
            q, tl, tp = self._random(arm)
            T_body, T_base = self.kin.fk(arm, q, tl, tp)
            idx = jd.H1V2_LEFT_ARM_IDX if arm == "left" else jd.H1V2_RIGHT_ARM_IDX
            q_urdf = {jd.H1V2_URDF_JOINT_NAMES[0]: tl, jd.H1V2_URDF_JOINT_NAMES[1]: tp}
            q_urdf.update({jd.H1V2_URDF_JOINT_NAMES[i]: v for i, v in zip(idx, q)})
            ref_base = urdf_fk(f"{arm}_flange", q_urdf)
            ref_body = np.linalg.inv(urdf_fk("Robot_Body_Rotation_Link", q_urdf)) @ ref_base
            np.testing.assert_allclose(T_base, ref_base, atol=1e-9)
            np.testing.assert_allclose(T_body, ref_body, atol=1e-9)

    def test_zero_pose_arms_straight_out(self):
        # Arm length 0.182+0.227+0.1895+0.186+0.2045+0.0895 = 1.0785 m along +-y.
        for arm, sgn in (("left", 1.0), ("right", -1.0)):
            T_body, _ = self.kin.fk(arm, np.zeros(7))
            np.testing.assert_allclose(T_body[:3, 3], [-0.012 + sgn * 0.0002, sgn * 1.191, 0.4293],
                                       atol=1e-9)
            np.testing.assert_allclose(T_body[:3, 2], [0, sgn, 0], atol=1e-9)  # z out of flange

    def test_arms_mirror(self):
        # Left q and right q*S are mirror images in y, up to the CAD's 0.2 mm
        # Hand_7 x-offset asymmetry (left +0.0002, right -0.0002).
        S = np.array([1, -1, 1, -1, 1, -1, -1.0])
        for _ in range(10):
            q = self.rng.uniform(-1, 1, 7)
            _, Tl = self.kin.fk("left", q)
            _, Tr = self.kin.fk("right", S * q)
            np.testing.assert_allclose(Tr[:3, 3], Tl[:3, 3] * [1, -1, 1], atol=5e-4)

    def test_ik_round_trip_with_seed(self):
        for arm in ("left", "right") * 15:
            q, tl, tp = self._random(arm)
            T_body, T_base = self.kin.fk(arm, q, tl, tp)
            seed = q + self.rng.normal(0, 0.2, 7)
            for target, base in ((T_body, False), (T_base, True)):
                q_ik, err = self.kin.ik(arm, target, seed=seed, torso_lift=tl,
                                        torso_pitch=tp, base_frame=base)
                self.assertLess(err, 1e-5)
                T_chk, _ = self.kin.fk(arm, q_ik, tl, tp)
                np.testing.assert_allclose(T_chk, T_body, atol=2e-5)

    def test_ik_respects_limits_for_unreachable_target(self):
        T = np.eye(4)
        T[:3, 3] = [3.0, 3.0, 3.0]
        q, err = self.kin.ik("left", T)
        lim = jd.H1V2_JOINT_LIMITS_URDF[jd.H1V2_LEFT_ARM_IDX]
        self.assertTrue(np.all(q >= lim[:, 0] - 1e-9) and np.all(q <= lim[:, 1] + 1e-9))
        self.assertGreater(err, 1.0)


if __name__ == "__main__":
    unittest.main()
