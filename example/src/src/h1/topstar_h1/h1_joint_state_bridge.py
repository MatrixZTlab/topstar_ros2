#!/usr/bin/env python3
"""h1_joint_state_bridge — publish /joint_states for robot_state_publisher / RViz.

  source:=lowstate  /lowstate (18 hw slots) -> /joint_states in URDF convention
  source:=static    publish the `pose` parameter (18 hw floats) at `rate_hz`

Parameters:
  variant   v1 | v2     which URDF's joint names and hw->URDF signs to use
  source    lowstate | static
  pose      18 floats, hw convention (static source only; default zeros)
  rate_hz   static publish rate (default 20)

Wheel joints are published at 0 so every link of the URDF gets a TF.

  ros2 run topstar_ros2_example h1_joint_state_bridge --ros-args -p variant:=v2
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from topstar_hg.msg import LowState

from topstar_h1 import joint_defs, joint_defs_v2

_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def variant_tables(variant: str) -> tuple[list[str], np.ndarray, list[str]]:
    """(18 joint names, hw->URDF scale, wheel joint names) for a variant."""
    if variant == "v1":
        wheels = [f"Wheel_Rotation_{m}_{k}_Joint" for m in range(1, 5) for k in (1, 2)]
        return list(joint_defs.H1_URDF_JOINT_NAMES), joint_defs.H1_HW_TO_MJ_SCALE, wheels
    if variant == "v2":
        return (list(joint_defs_v2.H1V2_URDF_JOINT_NAMES),
                joint_defs_v2.H1V2_HW_TO_URDF_SCALE,
                list(joint_defs_v2.H1V2_WHEEL_JOINT_NAMES))
    raise ValueError(f"variant must be v1 or v2, got {variant!r}")


class H1JointStateBridge(Node):
    def __init__(self) -> None:
        super().__init__("h1_joint_state_bridge")
        self.declare_parameter("variant", "v2")
        self.declare_parameter("source", "lowstate")
        self.declare_parameter("pose", [0.0] * 18)
        self.declare_parameter("rate_hz", 20.0)

        variant = str(self.get_parameter("variant").value).lower()
        source = str(self.get_parameter("source").value).lower()
        self._names, self._scale, self._wheels = variant_tables(variant)
        self._pub = self.create_publisher(JointState, "/joint_states", 10)

        if source == "lowstate":
            self.create_subscription(LowState, "/lowstate", self._on_lowstate, _SENSOR_QOS)
        elif source == "static":
            pose = np.array(self.get_parameter("pose").value, dtype=np.float64)
            if pose.shape != (18,):
                raise ValueError(f"pose needs 18 values, got {pose.size}")
            self._static = pose
            self.create_timer(1.0 / float(self.get_parameter("rate_hz").value),
                              lambda: self._publish(self._static))
        else:
            raise ValueError(f"source must be lowstate or static, got {source!r}")
        self.get_logger().info(f"/joint_states from {source}, variant {variant}")

    def _on_lowstate(self, msg: LowState) -> None:
        self._publish(np.array([msg.motor_state[i].q for i in range(18)], dtype=np.float64))

    def _publish(self, q_hw: np.ndarray) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self._names + self._wheels
        js.position = [float(x) for x in self._scale * q_hw] + [0.0] * len(self._wheels)
        self._pub.publish(js)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = H1JointStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
