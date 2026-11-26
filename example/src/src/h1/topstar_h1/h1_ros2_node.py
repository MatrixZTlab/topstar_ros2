#!/usr/bin/env python3

"""h1_ros2_node.py — ROS2 bridge node for the H1 wheeled humanoid.

Arm API (topstar_api request/response on /api/arm/request → /api/arm/response)
-------------------------------------------------------------------------------
API ID 1001 — move_joints_timed
  Request  parameter JSON: {"joints": [<18 floats, hw rad/m>], "duration": <float s>}
  Response data JSON:      {} (empty on success)
  Response status.code:    0 = accepted, non-zero = error (see ARM_API_* constants)
  The motion runs asynchronously; the response is sent as soon as the command is
  validated, not when the motion completes.  Regular /lowcmd joint commands are
  suppressed for the duration of the move so they cannot override the trajectory.

Topics
------
Subscribed:
  /lowcmd           topstar_hg/msg/LowCmd       — joint position commands (slots 0–17)
  /base_cmd         geometry_msgs/msg/Twist     — base velocity (vx, vy, omega)
  /hand/right/cmd   topstar_hg/msg/GripperCmd   — right gripper command
  /hand/left/cmd    topstar_hg/msg/GripperCmd   — left gripper command

Published:
  /lowstate         topstar_hg/msg/LowState     — joint + IMU state (slots 0–17)
  /hand/right/state topstar_hg/msg/GripperState — right gripper state
  /hand/left/state  topstar_hg/msg/GripperState — left gripper state
  /gpio/state       topstar_hg/msg/GpioState    — DI[16] + DO[16] readback (unified logical
                                                  addr 0-15; 0-7 left arm, 8-15 right arm)

Services:
  /gpio/set_do      topstar_hg/srv/SetDO        — set one digital output (addr 0-15, state).
                                                  Blocks until the DO readback confirms the
                                                  change (~0.1 s typical, 0.5 s timeout);
                                                  success=True means verified, not queued.

The node shares an H1Bridge instance with the MuJoCo simulation loop.
It can be instantiated two ways:

  Standalone (simulation):
    bridge = H1Bridge(...)  # already started by caller
    node = H1Ros2Node(bridge)
    rclpy.spin(node, executor=MultiThreadedExecutor())  # SetDO blocks in its own group

  Via launch file (recommended):
    ros2 launch topstar_ros2_example h1_sim.launch.py
"""
from __future__ import annotations

import json
import sys
import os
import threading
import time
from typing import Any

import numpy as np

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist
from topstar_hg.msg import LowCmd, LowState, MotorCmd, MotorState, IMUState, GripperCmd, GripperState, GpioState
from topstar_hg.srv import GetArmFK, GetArmIK, SetDO
from topstar_api.msg import Request as ArmRequest, Response as ArmResponse

from topstar_h1.backends import create_backend
from topstar_h1.joint_defs import H1JointIndex, H1_NUM_JOINTS, H1_MOTOR_SLOTS

# ── Arm kinematics constants ──────────────────────────────────────────────────

# Single-arm URDF (iiwa-like 7-DOF) verified to match H1 arm geometry.
# Resolved at import time from the installed package share directory.
def _resolve_little_top_urdf() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        import os
        return os.path.join(
            get_package_share_directory('topstar_ros2_example'),
            'urdf', 'h1', 'little_top.urdf',
        )
    except Exception:
        return ''

_LITTLE_TOP_URDF: str = _resolve_little_top_urdf()

# Static transforms: Robot_Body_Rotation_Link → little_top.urdf's base_link.
# Valid at any torso joint angle since body_rot is the parent frame for both
# arm mounts.
#
# CORRECTED 2026-08-04. These were previously the raw Robot_*_Hand_base_Joint
# origins from Topstar.urdf (right xyz=[-0.015,0.5643,0.1205] rpy=[0,0,0]; left
# xyz=[-0.015,0.5643,-0.1205] rpy=[pi,0,pi]). That was wrong, because what these
# matrices actually have to map from is little_top.urdf's base_link, and
# base_link does NOT coincide with that joint's frame: it sits 0.1445 m short
# along z and is rotated -90 deg about z from the CAD arm frame.
#
# The symptom was a physical impossibility. At a joint configuration that is
# exactly mirror-symmetric in hw convention (q_left = [-1,1,-1,1,-1,1,-1] *
# q_right, e.g. the H1 palletizing carry pose), the old constants put the left
# EE 1.30 m away from the mirror image of the right EE. It is not an input
# convention problem: all 128 per-joint sign patterns for the left arm were
# swept and the best still left 0.665 m. Only get_arm_fk / get_arm_ik consume
# these, and only the left arm was visibly wrong -- the old right-arm rotation
# was identity, so its error was a pure frame redefinition that cancelled in
# anything relative.
#
# Derivation (not guessed): fit the constant V per arm with B = V @ A @ E over
# 40 random poses, where A is little_top.urdf FK and B is h1_with_ee.urdf FK of
# the same arm at the same hw joint angles, then take
# V @ inv(T_body), residual 1.7e-9. Both arms independently imply the same
# base_link correction to 1.3e-6, which is why the two matrices below differ
# only in the way the mounts genuinely mirror.
#
# Cross-checks after the change: mirror-symmetric joints now give mirror-
# symmetric hands to 4.2e-6 m, and little_top reproduces h1_with_ee's plate
# separation exactly (0.6005 m at the palletizing carry pose, both models).
#
# NOTE the mount separation is 2*0.265 = 0.53 m, not the 2*0.1205 = 0.241 m of
# the Hand_base_Joint origins; the difference is the base_link offset above.
#
# Right arm: rpy=[0, 0, pi/2], xyz=[-0.015, 0.5643, 0.265]
_T_BODY_TO_RIGHT_ARM: np.ndarray = np.array([
    [0., -1.,  0., -0.015],
    [1.,  0.,  0.,  0.5643],
    [0.,  0.,  1.,  0.265],
    [0.,  0.,  0.,  1.],
], dtype=np.float64)

# Left arm: rpy=[-pi, 0, pi/2], xyz=[-0.015, 0.5643, -0.265]
_T_BODY_TO_LEFT_ARM: np.ndarray = np.array([
    [ 0.,  1.,  0., -0.015],
    [ 1.,  0.,  0.,  0.5643],
    [ 0.,  0., -1., -0.265],
    [ 0.,  0.,  0.,  1.],
], dtype=np.float64)

# Torso chain, base_link → Robot_Body_Rotation_Link ("body" frame above), from
# Topstar.urdf joint origins:
#   Robot_Body_Movement_Joint (TORSO_LIFT, prismatic, axis +z)
#     origin xyz=[-0.079985, 0, 0.4155], rpy=[-pi, 0, pi]
#   Robot_Body_Rotation_Joint (TORSO_PITCH, revolute, axis +z)
#     origin xyz=[0.23601, 0, 0], rpy=[-pi/2, 0, 0]
# Joint values below are the URDF/mj convention; H1 hw convention is the
# negation for both (see joint_defs.H1_HW_TO_MJ_SCALE indices 0-1).
_T_LIFT_ORIGIN: np.ndarray = np.array([
    [-1.,  0.,  0., -0.079985],
    [ 0.,  1.,  0.,  0.],
    [ 0.,  0., -1.,  0.4155],
    [ 0.,  0.,  0.,  1.],
], dtype=np.float64)

_T_PITCH_ORIGIN: np.ndarray = np.array([
    [1.,  0., 0., 0.23601],
    [0.,  0., 1., 0.],
    [0., -1., 0., 0.],
    [0.,  0., 0., 1.],
], dtype=np.float64)


def _t_base_to_body(torso_lift_hw: float, torso_pitch_hw: float) -> np.ndarray:
    """base_link -> Robot_Body_Rotation_Link, parametrized by the torso joints.

    Inputs are H1 hw convention (H1JointIndex.TORSO_LIFT / TORSO_PITCH).
    """
    d = -torso_lift_hw
    theta = -torso_pitch_hw

    T_lift = _T_LIFT_ORIGIN.copy()
    T_lift[:3, 3] = _T_LIFT_ORIGIN[:3, 3] + _T_LIFT_ORIGIN[:3, :3] @ np.array([0., 0., d])

    c, s = np.cos(theta), np.sin(theta)
    Rz = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    T_pitch = np.eye(4)
    T_pitch[:3, :3] = _T_PITCH_ORIGIN[:3, :3] @ Rz
    T_pitch[:3, 3] = _T_PITCH_ORIGIN[:3, 3]

    return T_lift @ T_pitch


# H1 arm joint indices in the 18-element hw array (little_top joint1..7)
_RIGHT_ARM_IDX: list[int] = list(range(4, 11))   # shoulder_base, hand_1..6
_LEFT_ARM_IDX:  list[int] = list(range(11, 18))  # shoulder_base, hand_1..6

# placo ships its native deps (pinocchio, eigenpy) inside cmeel.prefix subtrees.
# The launch file discovers those paths and sets LD_LIBRARY_PATH / PYTHONPATH.
try:
    import placo as _placo
    _PLACO_AVAILABLE = True
except Exception:
    _placo = None
    _PLACO_AVAILABLE = False

# Arm API identifiers (topstar_api request/response style)
ARM_API_ID_MOVE_JOINTS_TIMED = 1001

ARM_ERR_OK = 0
ARM_ERR_INVALID_PARAMS = 1001
ARM_ERR_INTERNAL = 1002


# SetDO verification: the xapi controller applies a DO asynchronously
# (~0.07 s measured on hardware) and the DO readback refreshes with the
# 50 Hz control cycle, so end-to-end confirmation typically takes ~0.1 s.
_SET_DO_TIMEOUT_S = 0.5       # ~5x the expected latency
_SET_DO_POLL_PERIOD_S = 0.02  # one readback cycle


# QoS matching the topstar_hg convention (sensor data)
_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
_CMD_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class H1Ros2Node(Node):
    """ROS2 node that bridges H1 topics and H1Bridge.

    Parameters
    ----------
    bridge:
        A started H1Bridge instance (shared with the simulation thread).
    state_hz:
        Rate at which /lowstate is published (default 50 Hz).
    """

    def __init__(self, bridge: Any) -> None:
        super().__init__("h1_ros2_node")
        self._bridge = bridge

        self.declare_parameter("state_hz", 50)
        state_hz = float(self.get_parameter("state_hz").value)

        # ── Subscribers ───────────────────────────────────────────────────
        # /lowcmd is a high-rate position stream: only the *latest* pose
        # matters.  BEST_EFFORT + KEEP_LAST(1) prevents the DDS layer from
        # buffering stale messages that would burst into the callback when the
        # executor is momentarily slow, flooding the InterpController queue.
        self._lowcmd_sub = self.create_subscription(
            LowCmd,
            "/lowcmd",
            self._on_lowcmd,
            _SENSOR_QOS,  # BEST_EFFORT + KEEP_LAST(1) — latest-wins
        )
        self._base_cmd_sub = self.create_subscription(
            Twist,
            "/base_cmd",
            self._on_base_cmd,
            _CMD_QOS,
        )
        self._gripper_right_sub = self.create_subscription(
            GripperCmd, "/hand/right/cmd",
            lambda m: self._on_gripper_cmd(0, m), _CMD_QOS,
        )
        self._gripper_left_sub = self.create_subscription(
            GripperCmd, "/hand/left/cmd",
            lambda m: self._on_gripper_cmd(1, m), _CMD_QOS,
        )

        # ── Publishers ────────────────────────────────────────────────────
        self._lowstate_pub = self.create_publisher(
            LowState,
            "/lowstate",
            _SENSOR_QOS,
        )
        self._gripper_right_pub = self.create_publisher(
            GripperState, "/hand/right/state", _SENSOR_QOS,
        )
        self._gripper_left_pub = self.create_publisher(
            GripperState, "/hand/left/state", _SENSOR_QOS,
        )
        self._gpio_state_pub = self.create_publisher(
            GpioState, "/gpio/state", _SENSOR_QOS,
        )
        # SetDO blocks up to _SET_DO_TIMEOUT_S waiting for hardware readback,
        # so it gets its own callback group: under a MultiThreadedExecutor the
        # wait then cannot stall the state timer or command subscriptions.
        self._set_do_cb_group = MutuallyExclusiveCallbackGroup()
        self._set_do_srv = self.create_service(
            SetDO, "/gpio/set_do", self._on_set_do,
            callback_group=self._set_do_cb_group,
        )
        self._gpio_tick = 0

        # ── Arm API (topstar_api request/response) ────────────────────────
        self._arm_req_sub = self.create_subscription(
            ArmRequest, "/api/arm/request", self._on_arm_request, _CMD_QOS
        )
        self._arm_resp_pub = self.create_publisher(ArmResponse, "/api/arm/response", _CMD_QOS)

        # ── Kinematics backends (FK / IK) ─────────────────────────────────
        self._kine_lock = threading.Lock()
        # TOPSTAR_H1_VARIANT=v2 serves FK/IK from the v2 URDF (kinematics_v2);
        # the 18-slot interfaces are identical, only the kinematics differ.
        from topstar_h1 import h1_variant
        self._variant = h1_variant.name_from_env()
        self._kin_v2 = None
        if self._variant == "v2":
            from topstar_h1.kinematics_v2 import H1V2Kinematics
            self._kin_v2 = H1V2Kinematics()
            self._iiwaik = None
            self._placo_model = self._placo_solver = self._placo_task = None
            self.get_logger().info(f"H1 v2 kinematics ready ({self._kin_v2.urdf_path})")
            v = h1_variant.get("v2")
            if v.assumed:
                self.get_logger().warn(
                    "H1 v2: joint conventions ASSUMED, not measured: " + "; ".join(v.assumed)
                    + ". The xapi backend refuses them unless TOPSTAR_H1_V2_HARDWARE=1 (bring-up)."
                )
            else:
                self.get_logger().info(f"H1 v2: joint conventions from {v.calibration}")
        else:
            self._iiwaik = self._load_iiwaik()
            self._placo_model, self._placo_solver, self._placo_task = self._init_placo()

        # ── FK / IK services ──────────────────────────────────────────────
        self._fk_srv = self.create_service(GetArmFK, 'get_arm_fk', self._on_get_arm_fk)
        self._ik_srv = self.create_service(GetArmIK, 'get_arm_ik', self._on_get_arm_ik)

        # ── State publish timer ───────────────────────────────────────────
        period = 1.0 / state_hz
        self._state_timer = self.create_timer(period, self._publish_lowstate)

        self.get_logger().info(
            f"H1Ros2Node started — publishing /lowstate at {state_hz:.0f} Hz"
        )

    # ── Kinematics helpers ────────────────────────────────────────────────

    def _load_iiwaik(self):
        try:
            from topstar_h1.vendor.topstar.dls_ik import IIWAIK
            ik = IIWAIK()
            self.get_logger().info("IIWAIK loaded")
            return ik
        except Exception as exc:
            self.get_logger().warn(f"IIWAIK not available: {exc}")
            return None

    def _init_placo(self):
        if not _PLACO_AVAILABLE:
            self.get_logger().warn(
                "placo not available — install with: sudo pip3 install placo"
            )
            return None, None, None
        try:
            model = _placo.RobotWrapper(_LITTLE_TOP_URDF, _placo.Flags.ignore_collisions)
            solver = _placo.KinematicsSolver(model)
            solver.mask_fbase(True)
            task = solver.add_frame_task("end_effector", np.eye(4))
            task.configure("end_effector", "soft", 1.0, 1.0)
            self.get_logger().info("placo kinematics ready (little_top.urdf)")
            return model, solver, task
        except Exception as exc:
            self.get_logger().warn(f"placo init failed: {exc}")
            return None, None, None

    def _fk_placo(self, q7: np.ndarray) -> np.ndarray:
        with self._kine_lock:
            for i in range(7):
                self._placo_model.set_joint(f'joint{i+1}', float(q7[i]))
            self._placo_model.update_kinematics()
            return np.array(self._placo_model.get_T_world_frame('end_effector'))

    def _ik_placo(self, T_arm: np.ndarray, seed: np.ndarray | None) -> tuple[np.ndarray, float]:
        with self._kine_lock:
            if seed is not None:
                for i in range(7):
                    self._placo_model.set_joint(f'joint{i+1}', float(seed[i]))
                self._placo_model.update_kinematics()
            self._placo_task.T_world_frame = T_arm
            self._placo_solver.solve(True)
            self._placo_model.update_kinematics()
            q7 = np.array([self._placo_model.get_joint(f'joint{i+1}') for i in range(7)])
            T_result = np.array(self._placo_model.get_T_world_frame('end_effector'))
        err = float(np.linalg.norm(T_result[:3, 3] - T_arm[:3, 3]))
        return q7, err

    def _ik_iiwaik(self, T_arm: np.ndarray, seed: np.ndarray | None) -> tuple[np.ndarray, float]:
        q7, err = self._iiwaik.inverse_kinematics(
            T_arm, initial_angles=seed, max_iterations=100,
        )
        return np.asarray(q7, dtype=np.float64), float(err)

    # ── FK service ────────────────────────────────────────────────────────

    def _on_get_arm_fk(self, req: GetArmFK.Request, resp: GetArmFK.Response) -> GetArmFK.Response:
        if req.arm not in ('right', 'left'):
            resp.success = False
            resp.message = f"arm must be 'right' or 'left', got '{req.arm}'"
            return resp
        if self._kin_v2 is not None:
            return self._on_get_arm_fk_v2(req, resp)
        try:
            q7 = np.array(req.joint_angles, dtype=np.float64)
            T_body_to_arm = _T_BODY_TO_RIGHT_ARM if req.arm == 'right' else _T_BODY_TO_LEFT_ARM

            if self._placo_model is not None:
                T_ee_arm = self._fk_placo(q7)
            elif self._iiwaik is not None:
                T_ee_arm = self._iiwaik.forward_kinematics(q7)
            else:
                resp.success = False
                resp.message = "No kinematics backend available"
                return resp

            T_ee_body = T_body_to_arm @ T_ee_arm
            T_base_to_body = _t_base_to_body(req.torso_lift, req.torso_pitch)
            T_ee_base = T_base_to_body @ T_ee_body

            resp.success = True
            resp.transform = list(T_ee_body.flatten().astype(float))
            resp.transform_base_link = list(T_ee_base.flatten().astype(float))
            resp.message = ""
        except Exception as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    # ── IK service ────────────────────────────────────────────────────────

    def _on_get_arm_ik(self, req: GetArmIK.Request, resp: GetArmIK.Response) -> GetArmIK.Response:
        if req.arm not in ('right', 'left'):
            resp.success = False
            resp.message = f"arm must be 'right' or 'left', got '{req.arm}'"
            return resp
        method = req.method if req.method else 'placo'
        if method not in ('placo', 'iiwa_ik'):
            resp.success = False
            resp.message = f"method must be 'placo' or 'iiwa_ik', got '{req.method}'"
            return resp
        if self._kin_v2 is not None:
            return self._on_get_arm_ik_v2(req, resp)
        try:
            T_body_to_arm = _T_BODY_TO_RIGHT_ARM if req.arm == 'right' else _T_BODY_TO_LEFT_ARM
            if req.use_base_link_frame:
                T_target_base = np.array(req.transform_base_link, dtype=np.float64).reshape(4, 4)
                T_base_to_body = _t_base_to_body(req.torso_lift, req.torso_pitch)
                T_target_body = np.linalg.inv(T_base_to_body) @ T_target_base
            else:
                T_target_body = np.array(req.transform, dtype=np.float64).reshape(4, 4)
            T_target_arm = np.linalg.inv(T_body_to_arm) @ T_target_body
            seed = np.array(req.seed_joints, dtype=np.float64) if req.use_seed else None

            if method == 'placo' and self._placo_model is not None:
                q7, err = self._ik_placo(T_target_arm, seed)
            elif method == 'iiwa_ik' and self._iiwaik is not None:
                q7, err = self._ik_iiwaik(T_target_arm, seed)
            elif self._placo_model is not None:
                q7, err = self._ik_placo(T_target_arm, seed)
                method = 'placo (fallback)'
            elif self._iiwaik is not None:
                q7, err = self._ik_iiwaik(T_target_arm, seed)
                method = 'iiwa_ik (fallback)'
            else:
                resp.success = False
                resp.message = "No kinematics backend available"
                return resp

            resp.success = True
            resp.joint_angles = list(q7.astype(float))
            resp.error_norm = err
            resp.message = f"method={method}"
        except Exception as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    # ── v2 FK / IK (TOPSTAR_H1_VARIANT=v2) ────────────────────────────────

    def _on_get_arm_fk_v2(self, req: GetArmFK.Request, resp: GetArmFK.Response) -> GetArmFK.Response:
        try:
            with self._kine_lock:
                T_body, T_base = self._kin_v2.fk(
                    req.arm, np.array(req.joint_angles, dtype=np.float64),
                    req.torso_lift, req.torso_pitch,
                )
            resp.success = True
            resp.transform = list(T_body.flatten().astype(float))
            resp.transform_base_link = list(T_base.flatten().astype(float))
            resp.message = "variant=v2"
        except Exception as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    def _on_get_arm_ik_v2(self, req: GetArmIK.Request, resp: GetArmIK.Response) -> GetArmIK.Response:
        # v2 has one solver (placo on h1_v2.urdf); req.method is accepted but
        # ignored. error_norm = position error + Frobenius rotation error.
        try:
            if req.use_base_link_frame:
                T = np.array(req.transform_base_link, dtype=np.float64).reshape(4, 4)
            else:
                T = np.array(req.transform, dtype=np.float64).reshape(4, 4)
            seed = np.array(req.seed_joints, dtype=np.float64) if req.use_seed else None
            with self._kine_lock:
                q7, err = self._kin_v2.ik(
                    req.arm, T, seed=seed, torso_lift=req.torso_lift,
                    torso_pitch=req.torso_pitch, base_frame=req.use_base_link_frame,
                )
            resp.success = True
            resp.joint_angles = list(q7.astype(float))
            resp.error_norm = err
            resp.message = "method=placo variant=v2"
        except Exception as exc:
            resp.success = False
            resp.message = str(exc)
        return resp

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _on_lowcmd(self, msg: LowCmd) -> None:
        """Receive a LowCmd and forward joint targets to H1Bridge (slots 0–17 only)."""
        try:
            joints = np.array(self._bridge.get_state()["joints_hw"], dtype=np.float64)
        except Exception:
            joints = np.zeros(H1_NUM_JOINTS, dtype=np.float64)

        for i in range(min(H1_MOTOR_SLOTS, len(msg.motor_cmd))):
            if msg.motor_cmd[i].mode == 1:
                joints[i] = float(msg.motor_cmd[i].q)
        self._bridge.set_upper_body_joints(joints)
        self.get_logger().info(
            "LowCmd received — elbow R={:.3f} L={:.3f} rad".format(
                joints[7], joints[14]),
            throttle_duration_sec=2.0,
        )

    def _on_gripper_cmd(self, arm_idx: int, msg: GripperCmd) -> None:
        """Receive a GripperCmd for one arm and forward to H1Bridge."""
        try:
            gripper = np.array(
                self._bridge.get_state().get("gripper", [0.0, 0.0]), dtype=np.float64
            )
        except Exception:
            gripper = np.zeros(2, dtype=np.float64)
        gripper[arm_idx] = float(msg.position)
        self._bridge.set_gripper(gripper)

    def _on_arm_request(self, msg: ArmRequest) -> None:
        api_id = msg.header.identity.api_id
        req_id = msg.header.identity.id

        resp = ArmResponse()
        resp.header.identity.api_id = api_id
        resp.header.identity.id = req_id

        if api_id == ARM_API_ID_MOVE_JOINTS_TIMED:
            try:
                params = json.loads(msg.parameter)
                joints = np.array(params["joints"], dtype=np.float64)
                duration = float(params["duration"])
                if joints.shape != (H1_NUM_JOINTS,):
                    raise ValueError(f"expected {H1_NUM_JOINTS} joints, got {joints.shape[0]}")
                if duration <= 0:
                    raise ValueError(f"duration must be positive, got {duration}")
                self._bridge.set_upper_body_joints_timed(joints, duration)
                resp.header.status.code = ARM_ERR_OK
                self.get_logger().info(
                    f"arm move_joints_timed: duration={duration:.2f}s accepted",
                    throttle_duration_sec=1.0,
                )
            except Exception as exc:
                resp.header.status.code = ARM_ERR_INVALID_PARAMS
                resp.data = str(exc)
                self.get_logger().error(f"arm move_joints_timed failed: {exc}")
        else:
            resp.header.status.code = ARM_ERR_INVALID_PARAMS
            resp.data = f"unknown api_id {api_id}"
            self.get_logger().warn(f"arm request: unknown api_id {api_id}")

        self._arm_resp_pub.publish(resp)

    def _on_set_do(self, req: SetDO.Request, resp: SetDO.Response) -> SetDO.Response:
        """Set one digital output (logical addr 0-15; 0-7 left arm, 8-15 right arm).

        success=True means the DO *readback* confirmed the requested state,
        not merely that the command was queued.  The wait replaces xapi's
        wait_set_do_done(), which cannot be called from this process (the
        connection handle lives in the InterpController child process, and
        blocking its 50 Hz servo loop would stall arm motion).
        """
        if not (0 <= req.addr <= 15):
            resp.success = False
            resp.message = f"addr must be 0-15, got {req.addr}"
            return resp
        try:
            self._bridge.set_do(req.addr, req.state)
        except Exception as exc:
            resp.success = False
            resp.message = str(exc)
            return resp

        deadline = time.monotonic() + _SET_DO_TIMEOUT_S
        while time.monotonic() < deadline:
            try:
                do = self._bridge.get_gpio_state()["do"]
            except Exception:
                do = None
            if do is not None and bool(do[req.addr]) == bool(req.state):
                resp.success = True
                resp.message = ""
                return resp
            time.sleep(_SET_DO_POLL_PERIOD_S)

        resp.success = False
        resp.message = (
            f"DO{req.addr} readback did not reach {bool(req.state)} "
            f"within {_SET_DO_TIMEOUT_S:.1f}s"
        )
        return resp

    def _on_base_cmd(self, msg: Twist) -> None:
        """Receive a Twist and forward to the wheel base."""
        self._bridge.set_base_velocity(
            vx=msg.linear.x,
            vy=msg.linear.y,
            omega=msg.angular.z,
        )
        # self.get_logger().info(
        #     "BasCmd received — vx={:.3f} vy={:.3f} omega={:.3f}".format(
        #         msg.linear.x, msg.linear.y, msg.angular.z),
        #     throttle_duration_sec=2.0,
        # )

    def _publish_lowstate(self) -> None:
        """Read current robot state and publish LowState."""
        try:
            state = self._bridge.get_state()
        except Exception as exc:
            self.get_logger().warn(f"get_state failed: {exc}")
            return

        msg = LowState()
        joints_hw = state["joints_hw"]

        for i in range(H1_MOTOR_SLOTS):
            ms = MotorState()
            ms.mode = 1
            ms.q = float(joints_hw[i]) if i < len(joints_hw) else 0.0
            ms.dq = 0.0
            ms.ddq = 0.0
            ms.tau_est = 0.0
            msg.motor_state[i] = ms

        # IMU — read from MuJoCo sensordata if bridge exposes it
        imu = IMUState()
        imu_data = state.get("imu", None)
        if imu_data is not None:
            imu.quaternion = [float(x) for x in imu_data.get("quat", [1, 0, 0, 0])]
            imu.gyroscope   = [float(x) for x in imu_data.get("gyro", [0, 0, 0])]
            imu.accelerometer = [float(x) for x in imu_data.get("acc",  [0, 0, 0])]
            imu.rpy         = [float(x) for x in imu_data.get("rpy",  [0, 0, 0])]
        else:
            imu.quaternion = [1.0, 0.0, 0.0, 0.0]
            imu.gyroscope = [0.0, 0.0, 0.0]
            imu.accelerometer = [0.0, 0.0, 0.0]
            imu.rpy = [0.0, 0.0, 0.0]
        msg.imu_state = imu

        self._lowstate_pub.publish(msg)

        gripper_fb = state.get("gripper")
        for arm_idx, pub in enumerate([self._gripper_right_pub, self._gripper_left_pub]):
            gs = GripperState()
            if gripper_fb is not None and arm_idx < len(gripper_fb):
                gs.position = float(gripper_fb[arm_idx])
            pub.publish(gs)

        try:
            gpio = self._bridge.get_gpio_state()
            di, do = gpio["di"], gpio["do"]
        except Exception as exc:
            self.get_logger().warn(f"get_gpio_state failed: {exc}", throttle_duration_sec=5.0)
            di, do = [False] * 16, [False] * 16

        gpio_msg = GpioState()
        gpio_msg.di = [bool(x) for x in di]
        gpio_msg.do_state = [bool(x) for x in do]
        self._gpio_tick += 1
        gpio_msg.tick = self._gpio_tick
        self._gpio_state_pub.publish(gpio_msg)


def main(args=None) -> None:
    """Entry point for ros2 run / launch."""
    import logging
    import os

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)-8s %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    sim_path = os.path.expanduser(os.environ.get(
        "TOPSTAR_SIM_PATH",
        "~/topstar_mujoco/simulate_python",
    ))
    backend_kind = os.environ.get("TOPSTAR_H1_BACKEND", "mujoco")

    upper_body_config = None
    cfg_file = os.environ.get("TOPSTAR_H1_ROBOT_CFG_FILE", "")
    if cfg_file:
        import json
        with open(cfg_file) as f:
            upper_body_config = json.load(f)

    rclpy.init(args=args)

    bridge = create_backend(
        backend_kind,
        sim_path=sim_path,
        upper_body_config=upper_body_config,
        use_mock_upper_body=(backend_kind != "xapi"),
        frequency=50,
    )
    bridge.start()

    node = H1Ros2Node(bridge)
    node.get_logger().info(f"H1 backend selected: {backend_kind}")
    # MultiThreadedExecutor so the blocking SetDO service (own callback
    # group) runs alongside the state timer and command subscriptions.
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        rclpy.spin(node, executor=executor)
    finally:
        node.destroy_node()
        bridge.stop()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
