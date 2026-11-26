#!/usr/bin/env python3
"""h1_fk_ik_demo.py — FK / IK service demo and round-trip test for the H1 robot.

Base frame
----------
FK outputs and IK inputs are expressed in **Robot_Body_Rotation_Link** ("body"
frame) by default. That link is the torso upper-body frame — the child of the
TORSO_PITCH revolute joint. Its position in the kinematic chain (at zero
config):

  base_link
    └─ Robot_Body_Movement_Joint (TORSO_LIFT, prismatic, idx 0)
         xyz=[-0.0800, 0, 0.4155]  rpy=[-π, 0, π]
       Robot_Body_Movement_Link
    └─ Robot_Body_Rotation_Joint (TORSO_PITCH, revolute, idx 1)
         xyz=[0.2360, 0, 0]  rpy=[-π/2, 0, 0]
       **Robot_Body_Rotation_Link**  ← body frame origin

In Robot_Body_Rotation_Link coordinates (torso_lift=0, torso_pitch=0):
  +x  ≈ forward / ventral direction
  +y  ≈ vertical upward
  +z  ≈ robot's right lateral direction

FK responses also carry `transform_base_link`: the EE pose composed through
the live torso_lift/torso_pitch values (passed as request fields, H1 hw
convention) down to `base_link`. IK accepts a `transform_base_link` target
plus `use_base_link_frame=True` to solve directly against a base_link-frame
goal instead of a body-frame one.

Static transforms to the arm IK models' base frame
--------------------------------------------------
These map Robot_Body_Rotation_Link → the frame the 7-DOF arm FK/IK is expressed
in, i.e. little_top.urdf's base_link (equivalently IIWAIK's base — the two agree
to 2 µm, which is just DH rounding).

Right arm:  translation [-0.015, 0.5643,  0.265]   rpy=[0,  0, π/2]
Left arm:   translation [-0.015, 0.5643, -0.265]   rpy=[-π, 0, π/2]

CORRECTED 2026-08-04, along with h1_ros2_node.py. These are NOT the
Robot_*_Hand_base_Joint origins from Topstar.urdf (which are
xyz=[-0.015, 0.5643, ±0.1205], rpy=[0,0,0] / [π,0,π]) — this file used to say
"at these mount points, little_top.urdf's base_link is placed", and that claim
was exactly the bug. base_link does not coincide with that joint's frame: it
sits 0.1445 m short along z and is rotated -90° about z from the CAD arm frame,
so the mount separation is 2*0.265 = 0.53 m, not 2*0.1205 = 0.241 m.

The symptom was physically impossible: at a joint configuration that is exactly
mirror-symmetric in hw convention (q_left = [-1,1,-1,1,-1,1,-1] * q_right), the
old transforms put the left EE 1.30 m away from the mirror image of the right
EE. Only the left arm was visibly wrong, because the old right-arm rotation was
identity and so its error was a pure frame redefinition that cancelled in
anything relative. See the comment block on these constants in h1_ros2_node.py
for the derivation.

little_top joints 1–7 map to H1 hw indices:
  right arm → [4, 5, 6, 7, 8, 9, 10]  (shoulder_base … wrist_roll)
  left  arm → [11,12,13,14,15,16,17]

Usage
-----
  # With the H1 node already running:
  python3 h1_fk_ik_demo.py

  # Geometry-only test (no ROS2 required):
  python3 h1_fk_ik_demo.py --dry-run
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

try:
    import rclpy
except ImportError:
    rclpy = None


# ── Static frame data (mirrors h1_ros2_node.py) ──────────────────────────────

_T_BODY_TO_RIGHT_ARM: np.ndarray = np.array([
    [0., -1.,  0., -0.015],
    [1.,  0.,  0.,  0.5643],
    [0.,  0.,  1.,  0.265],
    [0.,  0.,  0.,  1.],
], dtype=np.float64)

_T_BODY_TO_LEFT_ARM: np.ndarray = np.array([
    [ 0.,  1.,  0., -0.015],
    [ 1.,  0.,  0.,  0.5643],
    [ 0.,  0., -1., -0.265],
    [ 0.,  0.,  0.,  1.],
], dtype=np.float64)

RIGHT_ARM_HW_IDX = list(range(4, 11))   # H1 hw indices for right arm
LEFT_ARM_HW_IDX  = list(range(11, 18))  # H1 hw indices for left arm

# Torso chain, base_link → Robot_Body_Rotation_Link (mirrors h1_ros2_node.py)
T_LIFT_ORIGIN: np.ndarray = np.array([
    [-1.,  0.,  0., -0.079985],
    [ 0.,  1.,  0.,  0.],
    [ 0.,  0., -1.,  0.4155],
    [ 0.,  0.,  0.,  1.],
], dtype=np.float64)

T_PITCH_ORIGIN: np.ndarray = np.array([
    [1.,  0., 0., 0.23601],
    [0.,  0., 1., 0.],
    [0., -1., 0., 0.],
    [0.,  0., 0., 1.],
], dtype=np.float64)


def t_base_to_body(torso_lift_hw: float, torso_pitch_hw: float) -> np.ndarray:
    """base_link -> Robot_Body_Rotation_Link, parametrized by the torso joints
    (H1 hw convention; see H1JointIndex.TORSO_LIFT / TORSO_PITCH)."""
    d = -torso_lift_hw
    theta = -torso_pitch_hw

    T_lift = T_LIFT_ORIGIN.copy()
    T_lift[:3, 3] = T_LIFT_ORIGIN[:3, 3] + T_LIFT_ORIGIN[:3, :3] @ np.array([0., 0., d])

    c, s = np.cos(theta), np.sin(theta)
    Rz = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    T_pitch = np.eye(4)
    T_pitch[:3, :3] = T_PITCH_ORIGIN[:3, :3] @ Rz
    T_pitch[:3, 3] = T_PITCH_ORIGIN[:3, 3]

    return T_lift @ T_pitch


def print_frame_summary() -> None:
    print("=" * 64)
    print("H1 FK/IK frame geometry summary")
    print("=" * 64)
    print()
    print("Base frame : Robot_Body_Rotation_Link")
    print("  Origin   : torso upper-body; child of TORSO_PITCH joint")
    print()
    print("Right arm mount (in base frame):")
    print("  translation : [-0.015, 0.5643,  0.265] m")
    print("  rotation    : rpy = [0, 0, pi/2]")
    print()
    print("Left arm mount (in base frame):")
    print("  translation : [-0.015, 0.5643, -0.265] m")
    print("  rotation    : rpy = [-pi, 0, pi/2]")
    print()
    print("  (corrected 2026-08-04; these are little_top base_link, NOT the")
    print("   Robot_*_Hand_base_Joint origins -- see module docstring)")
    print()
    print("FK/IK joint ordering (7-DOF, H1 hw convention):")
    print(f"  right arm hw indices : {RIGHT_ARM_HW_IDX}")
    print(f"  left  arm hw indices : {LEFT_ARM_HW_IDX}")
    print()
    print("  little_top joint1 = shoulder_base,  joint7 = wrist_roll")
    print()


# ── Geometry-only dry-run ─────────────────────────────────────────────────────

def dry_run() -> None:
    """Test FK/IK math locally without ROS2, using IIWAIK directly."""
    import sys, os
    # Make the vendored package importable when running outside the ROS2 install tree.
    _pkg_root = os.path.join(os.path.dirname(__file__), 'src', 'src', 'h1')
    if _pkg_root not in sys.path:
        sys.path.insert(0, _pkg_root)
    from topstar_h1.vendor.topstar.dls_ik import IIWAIK
    ik = IIWAIK()

    print("── Dry-run: local IIWAIK (no ROS2) ──────────────────────────────")
    print()

    # (arm, label, q7, run_ik)
    #
    # Zero config is FK-only, and deliberately so: it is the FULLY EXTENDED arm.
    # little_top's link lengths sum to 0.300 + 0.2447 + 0.1468 = 0.6915 m and FK
    # puts the EE at exactly |r| = 0.6915 m, so the +3 cm displacement used below
    # lands at 0.6922 m — outside the workspace in *every* lateral direction.
    # It is also singular: the joints that bend the arm act in a single plane.
    #
    # This case used to assert an IK round-trip and pass, but only by luck. The
    # old right-arm mount rotation was identity, so the body +x displacement
    # happened to land in the one plane where the solver could fake enough
    # progress to squeak under tolerance; after the 2026-08-04 transform
    # correction the same displacement maps 90 deg away and the error jumps to
    # 24 mm. Nothing about the transforms is wrong -- the test case was.
    # "shoulder raised" below restores the coverage with a reachable pose.
    tests = [
        ("right", "zero config (fully extended - FK only)",
         np.zeros(7), False),
        ("right", "bent elbow",
         np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]), True),
        ("left", "bent elbow",
         np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]), True),
        ("right", "shoulder raised",
         np.array([0.5, -0.9, 0.2, -1.1, 0.3, 0.4, -0.2]), True),
    ]

    all_ok = True
    for arm, label, q7, run_ik in tests:
        T_body_to_arm = _T_BODY_TO_RIGHT_ARM if arm == 'right' else _T_BODY_TO_LEFT_ARM
        T_ee_arm  = ik.forward_kinematics(q7)
        T_ee_body = T_body_to_arm @ T_ee_arm
        pos = T_ee_body[:3, 3]
        rpy = Rotation.from_matrix(T_ee_body[:3, :3]).as_euler('xyz', degrees=True)
        print(f"FK  [{arm:5s} | {label}]")
        print(f"    EE in body frame: pos={np.round(pos,4)}  rpy_deg={np.round(rpy,1)}")
        if not run_ik:
            print(f"    reach |r| = {np.linalg.norm(T_ee_arm[:3,3]):.4f} m "
                  "(arm fully extended -- IK round-trip skipped, see comment)")
            print()
            continue

        # IK round-trip: target = FK result displaced slightly
        T_target_body = T_ee_body.copy()
        T_target_body[0, 3] += 0.03   # 3 cm along body +x
        T_target_arm  = np.linalg.inv(T_body_to_arm) @ T_target_body
        q7_ik, err = ik.inverse_kinematics(
            T_target_arm, initial_angles=q7, max_iterations=200
        )
        T_check_arm  = ik.forward_kinematics(q7_ik)
        T_check_body = T_body_to_arm @ T_check_arm
        pos_err = np.linalg.norm(T_check_body[:3, 3] - T_target_body[:3, 3])
        ok = pos_err < 5e-3   # 5 mm — DLS numeric solver, not analytic
        if not ok:
            all_ok = False
        print(f"IK  [{arm:5s} | {label}] err={pos_err*1000:.3f} mm  {'OK' if ok else 'FAIL (>5 mm)'}")
        print()

    # Torso-composed base_link frame: FK(body) -> base_link, then invert and
    # check we recover the same body-frame pose (pure geometry, no IK solver).
    torso_lift_hw, torso_pitch_hw = 0.2, 0.3
    T_base_to_body = t_base_to_body(torso_lift_hw, torso_pitch_hw)
    arm, q7 = "right", np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0])
    T_body_to_arm = _T_BODY_TO_RIGHT_ARM
    T_ee_arm = ik.forward_kinematics(q7)
    T_ee_body = T_body_to_arm @ T_ee_arm
    T_ee_base = T_base_to_body @ T_ee_body
    T_ee_body_recovered = np.linalg.inv(T_base_to_body) @ T_ee_base
    pos_err = np.linalg.norm(T_ee_body_recovered[:3, 3] - T_ee_body[:3, 3])
    ok = pos_err < 1e-9
    if not ok:
        all_ok = False
    print(f"Torso compose [torso_lift={torso_lift_hw}, torso_pitch={torso_pitch_hw} hw]")
    print(f"    EE in body frame     : pos={np.round(T_ee_body[:3,3],4)}")
    print(f"    EE in base_link frame: pos={np.round(T_ee_base[:3,3],4)}")
    print(f"    base_link->body round-trip err={pos_err*1e9:.3f} nm  {'OK' if ok else 'FAIL'}")
    print()

    # Mirror symmetry — the property the 2026-08-04 transform correction
    # restored, and the one that needs no reference model to check. At a
    # mirror-symmetric hw joint set the two hands must be mirror images about
    # the body's sagittal plane (the mounts sit at body z = +-0.265, so that
    # plane is z = 0). The old transforms failed this by 1.30 m.
    mirror_hw = np.array([-1., 1., -1., 1., -1., 1., -1.])
    worst = 0.0
    for q_right in (np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]),
                    np.array([-0.4, -0.9, 0.6, -1.2, 0.3, -0.5, 0.2])):
        right = (_T_BODY_TO_RIGHT_ARM @ ik.forward_kinematics(q_right))[:3, 3]
        left = (_T_BODY_TO_LEFT_ARM @ ik.forward_kinematics(mirror_hw * q_right))[:3, 3]
        worst = max(worst, float(np.linalg.norm(left - right * np.array([1., 1., -1.]))))
    ok = worst < 1e-4
    if not ok:
        all_ok = False
    print("Mirror symmetry [mirror-symmetric joints -> mirror-symmetric hands]")
    print(f"    worst deviation from sagittal mirror = {worst*1000:.4f} mm  "
          f"{'OK' if ok else 'FAIL (>0.1 mm) -- mount transforms are wrong'}")
    print()

    print("Dry-run result:", "PASS" if all_ok else "FAIL")
    return all_ok


# ── Live ROS2 service tests ────────────────────────────────────────────────────

def call_fk(node, client_fk, arm: str, q7: np.ndarray,
            torso_lift: float = 0.0, torso_pitch: float = 0.0,
            ) -> tuple[bool, np.ndarray, np.ndarray, str]:
    """Call get_arm_fk and return (success, T_body, T_base_link, message)."""
    from topstar_hg.srv import GetArmFK
    req = GetArmFK.Request()
    req.arm = arm
    req.joint_angles = list(q7.astype(float))
    req.torso_lift = float(torso_lift)
    req.torso_pitch = float(torso_pitch)
    future = client_fk.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if not future.done():
        return False, np.eye(4), np.eye(4), "timeout"
    resp = future.result()
    T_body = np.array(resp.transform, dtype=np.float64).reshape(4, 4)
    T_base = np.array(resp.transform_base_link, dtype=np.float64).reshape(4, 4)
    return resp.success, T_body, T_base, resp.message


def call_ik(node, client_ik, arm: str, T_target: np.ndarray,
            method: str = 'placo', seed: np.ndarray | None = None,
            use_base_link_frame: bool = False,
            torso_lift: float = 0.0, torso_pitch: float = 0.0,
            ) -> tuple[bool, np.ndarray, float, str]:
    """Call get_arm_ik and return (success, q7, error_norm, message).

    T_target is in body frame unless use_base_link_frame=True, in which case
    it is in base_link frame and torso_lift/torso_pitch are used to compose
    back down to body frame.
    """
    from topstar_hg.srv import GetArmIK
    req = GetArmIK.Request()
    req.arm = arm
    req.use_base_link_frame = use_base_link_frame
    if use_base_link_frame:
        req.transform_base_link = list(T_target.flatten().astype(float))
        req.torso_lift = float(torso_lift)
        req.torso_pitch = float(torso_pitch)
    else:
        req.transform = list(T_target.flatten().astype(float))
    req.method = method
    if seed is not None:
        req.seed_joints = list(seed.astype(float))
        req.use_seed = True
    else:
        req.use_seed = False
    future = client_ik.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        return False, np.zeros(7), 0.0, "timeout"
    resp = future.result()
    q7 = np.array(resp.joint_angles, dtype=np.float64)
    return resp.success, q7, resp.error_norm, resp.message


def live_test(method: str) -> bool:
    from rclpy.node import Node
    from topstar_hg.srv import GetArmFK, GetArmIK

    rclpy.init()
    node = Node('h1_fk_ik_demo')

    client_fk = node.create_client(GetArmFK, 'get_arm_fk')
    client_ik = node.create_client(GetArmIK, 'get_arm_ik')

    print(f"Waiting for FK/IK services (method={method}) ...")
    if not client_fk.wait_for_service(timeout_sec=10.0):
        print("ERROR: get_arm_fk service not available")
        node.destroy_node(); rclpy.shutdown()
        return False
    if not client_ik.wait_for_service(timeout_sec=10.0):
        print("ERROR: get_arm_ik service not available")
        node.destroy_node(); rclpy.shutdown()
        return False
    print("Services ready.")
    print()

    # Test cases: (arm, label, q7_seed, torso_lift_hw, torso_pitch_hw, run_ik)
    # Zero config is FK-only for the same reason as in dry_run(): the arm is
    # fully extended at |r| = 0.6915 m, so the +3 cm IK target below is outside
    # the workspace in every lateral direction, whatever solver is used.
    test_cases = [
        ("right", "zero config (fully extended - FK only)",
         np.zeros(7), 0.0, 0.0, False),
        ("right", "bent arm",
         np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]), 0.0, 0.0, True),
        ("left",  "bent arm",
         np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]), 0.0, 0.0, True),
        ("right", "torso lifted+pitched",
         np.array([0.2, -0.5, 0.1, -0.8, 0.0, 0.3, 0.0]), 0.2, 0.3, True),
    ]

    all_ok = True
    for arm, label, q7, torso_lift, torso_pitch, run_ik in test_cases:
        print(f"{'─'*60}")
        print(f"Arm: {arm}   Config: {label}")
        print(f"  Input q7 (hw rad): {np.round(q7, 4)}")
        print(f"  torso_lift={torso_lift} torso_pitch={torso_pitch} (hw)")

        # ── FK ──
        ok_fk, T_fk, T_fk_base, msg_fk = call_fk(
            node, client_fk, arm, q7, torso_lift=torso_lift, torso_pitch=torso_pitch,
        )
        if not ok_fk:
            print(f"  FK FAILED: {msg_fk}")
            all_ok = False
            continue
        pos = T_fk[:3, 3]
        rpy = Rotation.from_matrix(T_fk[:3, :3]).as_euler('xyz', degrees=True)
        print(f"  FK EE in body frame:")
        print(f"    pos (m)   : {np.round(pos, 4)}")
        print(f"    rpy (deg) : {np.round(rpy, 2)}")
        pos_base = T_fk_base[:3, 3]
        rpy_base = Rotation.from_matrix(T_fk_base[:3, :3]).as_euler('xyz', degrees=True)
        print(f"  FK EE in base_link frame:")
        print(f"    pos (m)   : {np.round(pos_base, 4)}")
        print(f"    rpy (deg) : {np.round(rpy_base, 2)}")
        if not run_ik:
            print("  IK round-trip skipped (arm fully extended; see comment)")
            print()
            continue

        # ── IK round-trip in body frame: add 3 cm offset along body +x ──
        T_target = T_fk.copy()
        T_target[0, 3] += 0.03
        print(f"  IK target (+3 cm along body x): pos={np.round(T_target[:3,3],4)}")

        ok_ik, q7_ik, err, msg_ik = call_ik(
            node, client_ik, arm, T_target, method=method, seed=q7,
        )
        if not ok_ik:
            print(f"  IK FAILED: {msg_ik}")
            all_ok = False
            continue
        print(f"  IK solution q7 : {np.round(q7_ik, 4)}")
        print(f"  IK error_norm  : {err*1000:.3f} mm  ({msg_ik})")

        # Verify FK(IK result) ≈ target
        ok_fk2, T_check, _, _ = call_fk(node, client_fk, arm, q7_ik)
        if ok_fk2:
            pos_err = np.linalg.norm(T_check[:3, 3] - T_target[:3, 3])
            ok_rt = pos_err < 5e-3   # 5 mm tolerance
            print(f"  Round-trip FK pos error : {pos_err*1000:.3f} mm  "
                  f"{'OK' if ok_rt else 'FAIL (> 5 mm)'}")
            if not ok_rt:
                all_ok = False

        # ── IK round-trip in base_link frame: add 3 cm offset along base_link +x ──
        T_target_base = T_fk_base.copy()
        T_target_base[0, 3] += 0.03
        ok_ik2, q7_ik2, err2, msg_ik2 = call_ik(
            node, client_ik, arm, T_target_base, method=method, seed=q7,
            use_base_link_frame=True, torso_lift=torso_lift, torso_pitch=torso_pitch,
        )
        if not ok_ik2:
            print(f"  IK (base_link) FAILED: {msg_ik2}")
            all_ok = False
        else:
            _, _, T_check_base, _ = call_fk(
                node, client_fk, arm, q7_ik2, torso_lift=torso_lift, torso_pitch=torso_pitch,
            )
            pos_err2 = np.linalg.norm(T_check_base[:3, 3] - T_target_base[:3, 3])
            ok_rt2 = pos_err2 < 5e-3
            print(f"  Round-trip FK (base_link) pos error : {pos_err2*1000:.3f} mm  "
                  f"{'OK' if ok_rt2 else 'FAIL (> 5 mm)'}")
            if not ok_rt2:
                all_ok = False
        print()

    node.destroy_node()
    rclpy.shutdown()
    print("Live test result:", "PASS" if all_ok else "FAIL")
    return all_ok


# ── Main ──────────────────────────────────────────────────────────────────────

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dry-run', action='store_true',
                        help='Run geometry test locally without ROS2')
    parser.add_argument('--method', default='placo', choices=['placo', 'iiwa_ik'],
                        help='IK method to use in live test (default: placo)')
    args = parser.parse_args()

    print_frame_summary()

    if args.dry_run:
        ok = dry_run()
    else:
        import rclpy
        ok = live_test(args.method)

    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
