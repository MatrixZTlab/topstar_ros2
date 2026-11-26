"""Tests for h1_variant: the per-variant table the node, its backends and the jog read.

No ROS needed (MuJoCo for the v2 stand-in, placo for its URDF text):
    cd example/src/src/h1/topstar_h1 && python3 -m unittest test_h1_variant -v
"""
from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # .../src/h1

from topstar_h1 import h1_variant  # noqa: E402
from topstar_h1 import joint_defs as jd  # noqa: E402
from topstar_h1 import joint_defs_v2 as jd2  # noqa: E402

RNG = np.random.default_rng(0)

try:
    # The panel, loaded the way test_base_jog_seer does: Qt, ROS2 and the Seer comm stubbed.
    from test_base_jog_seer import jog_mod as jog
    _HAVE_JOG = True
except Exception:
    _HAVE_JOG = False


def _old_v1_set_joints(joints_hw):
    """H1UpperBodyController.set_joints's conversion before h1_variant, verbatim."""
    joints_mj = np.clip(jd.hw_to_mj(joints_hw), jd.H1_JOINT_LIMITS_MJ[:, 0], jd.H1_JOINT_LIMITS_MJ[:, 1])
    pose0, pose1 = np.zeros(9), np.zeros(9)
    for xapi_idx, h1_idx in enumerate(jd.ROBOT0_H1_INDICES):
        v = joints_mj[h1_idx]
        hw = -v if h1_idx < 4 else v
        pose0[xapi_idx] = hw * 1000.0 if h1_idx == 0 else np.degrees(hw)
    for xapi_idx, h1_idx in enumerate(jd.ROBOT1_H1_INDICES):
        v = joints_mj[h1_idx]
        hw = -v if h1_idx < 4 else v
        pose1[xapi_idx] = np.degrees(hw)
    return pose0, pose1


def _old_v1_get_state(q0_xapi, q1_xapi):
    joints_mj = np.zeros(18)
    for xapi_idx, h1_idx in enumerate(jd.ROBOT0_H1_INDICES):
        v = q0_xapi[xapi_idx]
        unit = v / 1000.0 if h1_idx == 0 else np.radians(v)
        joints_mj[h1_idx] = -unit if h1_idx < 4 else unit
    for xapi_idx, h1_idx in enumerate(jd.ROBOT1_H1_INDICES):
        v = q1_xapi[xapi_idx]
        joints_mj[h1_idx] = -np.radians(v) if h1_idx < 4 else np.radians(v)
    return jd.mj_to_hw(joints_mj), joints_mj


def _random_hw(variant, spread=1.3):
    """Random hw vectors, some past the limits (spread > 1) so the clip is exercised."""
    lim = variant.hw_limits
    mid, half = lim.mean(axis=1), (lim[:, 1] - lim[:, 0]) / 2
    return mid + half * RNG.uniform(-spread, spread, size=18)


class V1Unchanged(unittest.TestCase):
    def test_v1_is_the_old_tables(self):
        v = h1_variant.get("v1")
        np.testing.assert_array_equal(v.hw_to_model, jd.H1_HW_TO_MJ_SCALE)
        np.testing.assert_array_equal(v.model_limits, jd.H1_JOINT_LIMITS_MJ)
        self.assertEqual(list(v.model_joint_names), jd.H1_URDF_JOINT_NAMES)
        self.assertEqual(list(v.robot0), jd.ROBOT0_H1_INDICES)
        self.assertEqual(list(v.robot1), jd.ROBOT1_H1_INDICES)
        self.assertEqual(v.assumed, ())

    def test_the_command_path_matches_the_old_conversion(self):
        v = h1_variant.get("v1")
        for _ in range(200):
            q = _random_hw(v)
            new0, new1 = v.hw_to_xapi(v.clip_hw(q))
            old0, old1 = _old_v1_set_joints(q)
            np.testing.assert_allclose(new0, old0, atol=1e-12)
            np.testing.assert_allclose(new1, old1, atol=1e-12)

    def test_the_state_path_matches_the_old_conversion(self):
        v = h1_variant.get("v1")
        for _ in range(200):
            q0, q1 = RNG.uniform(-150, 450, 9), RNG.uniform(-150, 150, 9)
            old_hw, old_mj = _old_v1_get_state(q0, q1)
            new_hw = v.xapi_to_hw(q0, q1)
            np.testing.assert_allclose(new_hw, old_hw, atol=1e-12)
            np.testing.assert_allclose(v.hw_to_model_q(new_hw), old_mj, atol=1e-12)

    def test_the_default_is_v1(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("TOPSTAR_H1_VARIANT", None)
            self.assertEqual(h1_variant.get().name, "v1")


class V2Table(unittest.TestCase):
    def test_v2_limits_and_names_are_the_urdf_s(self):
        v = h1_variant.get("v2")
        np.testing.assert_array_equal(v.model_limits, jd2.H1V2_JOINT_LIMITS_URDF)
        np.testing.assert_array_equal(v.hw_limits, jd2.H1V2_JOINT_LIMITS_URDF)   # identity, ASSUMED
        self.assertEqual(list(v.model_joint_names), jd2.H1V2_URDF_JOINT_NAMES)
        self.assertEqual(len(v.joint_labels), 18)
        self.assertTrue(v.assumed)

    def test_the_v2_lift_is_not_clipped_into_v1_s_range(self):
        v1, v2 = h1_variant.get("v1"), h1_variant.get("v2")
        q = np.zeros(18)
        q[0] = -0.30                                  # v2: 300 mm below zero, inside -0.375..0.175
        self.assertAlmostEqual(v2.clip_hw(q)[0], -0.30)
        self.assertAlmostEqual(v1.clip_hw(q)[0], -0.01)   # what the v1-only clip used to do to it

    def test_xapi_round_trip(self):
        for name in ("v1", "v2"):
            v = h1_variant.get(name)
            q = v.clip_hw(_random_hw(v))
            np.testing.assert_allclose(v.xapi_to_hw(*v.hw_to_xapi(q)), q, atol=1e-12)
            np.testing.assert_allclose(v.model_to_hw_q(v.hw_to_model_q(q)), q, atol=1e-12)


class V2Calibration(unittest.TestCase):
    def _calib(self, **over):
        c = dict(hw_to_model=[1.0] * 18, model_zero=[0.0] * 18, robot0=jd.ROBOT0_H1_INDICES,
                 robot1=jd.ROBOT1_H1_INDICES, measured="test")
        c.update(over)
        f = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(c, f)
        f.close()
        self.addCleanup(os.unlink, f.name)
        return f.name

    def test_a_measured_file_replaces_the_assumptions(self):
        scale = [1.0] * 18
        scale[5] = -1.0
        zero = [0.0] * 18
        zero[7] = 0.1
        with mock.patch.dict(os.environ, {"TOPSTAR_H1_V2_CALIB": self._calib(hw_to_model=scale, model_zero=zero)}):
            v = h1_variant.get("v2")
        self.assertEqual(v.hw_to_model[5], -1.0)
        q = np.zeros(18)
        self.assertAlmostEqual(v.hw_to_model_q(q)[7], 0.1)
        self.assertEqual(v.assumed, (h1_variant.V2_ASSUMED[3],))   # only the gains
        h1_variant.require_hardware_ok(v)                           # measured: allowed

    def test_a_bad_file_is_refused(self):
        for bad in (dict(hw_to_model=[0.5] * 18), dict(robot0=[0] * 9), dict(model_zero=[0.0] * 3)):
            with mock.patch.dict(os.environ, {"TOPSTAR_H1_V2_CALIB": self._calib(**bad)}):
                with self.assertRaises(ValueError):
                    h1_variant.get("v2")


class HardwareGuard(unittest.TestCase):
    def test_v1_always_passes(self):
        h1_variant.require_hardware_ok(h1_variant.get("v1"))

    def test_v2_on_assumed_conventions_is_refused_unless_acknowledged(self):
        env = {k: v for k, v in os.environ.items() if k not in ("TOPSTAR_H1_V2_HARDWARE", "TOPSTAR_H1_V2_CALIB")}
        with mock.patch.dict(os.environ, env, clear=True):
            v = h1_variant.get("v2")
            with self.assertRaises(RuntimeError):
                h1_variant.require_hardware_ok(v)
            os.environ["TOPSTAR_H1_V2_HARDWARE"] = "1"
            h1_variant.require_hardware_ok(v)

    def test_the_controller_checks_before_touching_hardware(self):
        from topstar_h1.h1_upper_body import H1UpperBodyController
        env = {k: v for k, v in os.environ.items() if k not in ("TOPSTAR_H1_V2_HARDWARE", "TOPSTAR_H1_V2_CALIB")}
        with mock.patch.dict(os.environ, env, clear=True), \
                mock.patch("topstar_h1.h1_upper_body._load_interp_controller") as load:
            with self.assertRaises(RuntimeError):
                H1UpperBodyController(use_mock=False, variant=h1_variant.get("v2"))
            load.assert_not_called()


class _FakeInterp:
    """Stands in for the xapi InterpController: reports `actual` (xapi units), records waypoints."""
    actual = {}

    def __init__(self, robot_ip, **_kw):
        self.ip, self.sent = robot_ip, []

    def get_state(self):
        return {"ActualQ": list(_FakeInterp.actual[self.ip]) + [0.0]}

    def schedule_waypoint(self, pose, gripper_pos, target_time):
        self.sent.append(np.asarray(pose, dtype=np.float64))


class UnmeasuredHardwareClip(unittest.TestCase):
    """v2 before its bring-up: the clip must not pull a joint toward a limit it already reads past."""

    def _controller(self, variant, lift_mm):
        from topstar_h1.h1_upper_body import H1UpperBodyController
        q0 = np.zeros(9)
        q0[8] = lift_mm                                   # robot0 slot 8 = torso lift (the v1 split)
        _FakeInterp.actual = {"192.168.1.10": q0, "192.168.1.9": np.zeros(9)}
        env = dict(os.environ, TOPSTAR_H1_V2_HARDWARE="1")
        env.pop("TOPSTAR_H1_V2_CALIB", None)
        with mock.patch.dict(os.environ, env, clear=True), \
                mock.patch("topstar_h1.h1_upper_body._load_interp_controller", return_value=_FakeInterp), \
                mock.patch("topstar_h1.h1_upper_body.SharedMemoryManager"):
            return H1UpperBodyController(use_mock=False, variant=variant)

    def test_a_joint_past_the_assumed_limit_holds_where_it_is(self):
        ub = self._controller(h1_variant.get("v2"), lift_mm=300.0)    # 0.300 m, past the URDF's 0.175
        q = np.zeros(18)
        q[0] = 0.300
        ub.set_joints(q, target_time=0.0)
        self.assertAlmostEqual(ub._robot0.sent[-1][8], 300.0)          # held, not pulled to 175
        q[0] = 0.350
        ub.set_joints(q, target_time=0.0)
        self.assertAlmostEqual(ub._robot0.sent[-1][8], 300.0)          # and never further out
        q[0] = 0.100
        ub.set_joints(q, target_time=0.0)
        self.assertAlmostEqual(ub._robot0.sent[-1][8], 100.0)          # inside: as commanded

    def test_measured_conventions_clip_as_before(self):
        ub = self._controller(h1_variant.get("v1"), lift_mm=300.0)
        q = np.zeros(18)
        q[0] = 0.600
        ub.set_joints(q, target_time=0.0)
        self.assertAlmostEqual(ub._robot0.sent[-1][8], 450.0)          # v1's limit

    def test_the_jog_row_range_takes_the_reading_in(self):
        from dataclasses import dataclass

        @dataclass
        class Spec:                                                    # JointSpec's fields
            display_name: str
            index: int
            low: float
            high: float
            unit: str = "rad"
        if not _HAVE_JOG:
            self.skipTest("the jog panel's imports are unavailable")
        s = Spec("Torso Lift", 0, -0.375, 0.175, "m")
        self.assertIs(jog.widened(s, 0.1), s)
        w = jog.widened(s, 0.3)
        self.assertEqual((w.low, w.high), (-0.375, 0.3))


try:
    import mujoco  # noqa: F401
    import placo  # noqa: F401
    _HAVE_SIM = True
except Exception:
    _HAVE_SIM = False


@unittest.skipUnless(_HAVE_SIM, "mujoco and placo required")
class V2StandIn(unittest.TestCase):
    def test_the_mock_controller_tracks_a_v2_command(self):
        import mujoco
        from topstar_h1.backends.mujoco import build_v2_model
        from topstar_h1.h1_upper_body import H1UpperBodyController
        v = h1_variant.get("v2")
        m = build_v2_model()
        d = mujoco.MjData(m)
        self.assertEqual((m.nu, m.nq), (18, 18))
        ub = H1UpperBodyController(use_mock=True, mj_model=m, mj_data=d, variant=v)
        target = np.array([-0.2, 0.5, 0.3, 0.2] + [0.4, -0.3, 0.5, 0.8, -0.4, 0.6, 0.3] * 2)
        ub.set_joints(target, target_time=0.0)
        for _ in range(1500):
            ub.step()
            mujoco.mj_step(m, d)
        np.testing.assert_allclose(ub.get_state()["joints_hw"], target, atol=0.01)

    def test_the_viewer_model_has_the_meshes_and_no_contacts(self):
        import mujoco
        from topstar_h1.backends.mujoco import build_v2_model
        m = build_v2_model(visual=True)        # base_link.STL is reduced under MuJoCo's face limit
        d = mujoco.MjData(m)
        self.assertEqual((m.nu, m.nq), (18, 18))
        self.assertGreaterEqual(m.nmesh, 19)   # base, torso, head and 2 x 7 arm links; no wheels
        d.qpos[:] = [-0.375, 1.2, 0.0, 0.5] + [1.5] * 14
        mujoco.mj_forward(m, d)
        self.assertEqual(d.ncon, 0)




@unittest.skipUnless(_HAVE_JOG, "the jog panel's GUI / ROS imports are unavailable")
class JogPanel(unittest.TestCase):
    def test_v1_keeps_its_table_and_v2_gets_the_variant_s(self):
        self.assertEqual(jog.joint_specs(h1_variant.get("v1")), jog._V1_JOINT_SPECS)
        v2 = jog.joint_specs(h1_variant.get("v2"))
        self.assertEqual([s.index for s in v2], list(range(18)))
        self.assertEqual((v2[0].low, v2[0].high), (-0.375, 0.175))

    def test_points_from_another_variant_are_refused(self):
        jog.check_points_variant({"variant": "v2", "points": []}, "v2")
        jog.check_points_variant({"points": []}, "v1")            # untagged lists are v1's
        with self.assertRaises(ValueError):
            jog.check_points_variant({"points": []}, "v2")
        with self.assertRaises(ValueError):
            jog.check_points_variant({"variant": "v2", "points": []}, "v1")


if __name__ == "__main__":
    unittest.main()
