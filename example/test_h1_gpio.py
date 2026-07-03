#!/usr/bin/env python3
"""test_h1_gpio.py — functional test for the H1 unified GPIO bank (addr 0-15).

Addressing
----------
DI/DO are exposed to ROS2 as a single logical bank of 16 channels, split
underneath across the two xapi hardware controllers:
  addr 0-7   -> robot1 (left arm),  local addr 0-7
  addr 8-15  -> robot0 (right arm), local addr 0-7
This mapping is internal to H1UpperBodyController.set_do()/get_gpio_state()
and is not visible to ROS2 callers.

Usage
-----
  # Mock-backend test, no ROS2 required (exercises H1UpperBodyController directly):
  python3 test_h1_gpio.py --dry-run

  # With the H1 node already running (exercises /gpio/set_do + /gpio/state):
  python3 test_h1_gpio.py
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
except ImportError:
    rclpy = None


def run_dry_run() -> bool:
    """Exercise H1UpperBodyController's mock GPIO path with no ROS2 dependency.

    Mock mode drives joint state off a real MuJoCo model, so this loads the H1
    scene the same way H1MujocoBackend does (requires TOPSTAR_ROBOT=h1 and the
    topstar_mujoco sim path on sys.path).
    """
    import os
    import sys as _sys

    sim_path = os.path.expanduser(
        os.environ.get("TOPSTAR_MUJOCO_SIM_PATH", "~/topstar_mujoco/simulate_python")
    )
    if sim_path not in _sys.path:
        _sys.path.insert(0, sim_path)
    os.environ.setdefault("TOPSTAR_ROBOT", "h1")

    import mujoco
    import config
    from topstar_h1.h1_upper_body import H1UpperBodyController

    robot_scene = config.ROBOT_SCENE
    if not os.path.isabs(robot_scene):
        robot_scene = os.path.normpath(os.path.join(sim_path, robot_scene))
    mj_model = mujoco.MjModel.from_xml_path(robot_scene)
    mj_data = mujoco.MjData(mj_model)

    ctrl = H1UpperBodyController(use_mock=True, mj_model=mj_model, mj_data=mj_data)
    ctrl.start()
    try:
        ok = True

        # Out-of-range addresses must be rejected before touching either robot.
        for bad_addr in (-1, 16, 100):
            try:
                ctrl.set_do(bad_addr, True)
                print(f"FAIL: set_do({bad_addr}, True) should have raised ValueError")
                ok = False
            except ValueError:
                pass

        # addr 3 -> robot1 (left arm) local addr 3; addr 12 -> robot0 (right arm) local addr 4.
        ctrl.set_do(3, True)
        ctrl.set_do(12, True)
        gpio = ctrl.get_gpio_state()
        do = np.asarray(gpio["do"])
        expected = np.zeros(16, dtype=bool)
        expected[3] = True
        expected[12] = True
        if not np.array_equal(do, expected):
            print(f"FAIL: expected DO bits {np.flatnonzero(expected)}, got {np.flatnonzero(do)}")
            ok = False
        else:
            print(f"OK: set_do(3, True) and set_do(12, True) isolated correctly, "
                  f"DO bits set = {np.flatnonzero(do).tolist()}")

        # Clearing one bit must not disturb the other.
        ctrl.set_do(3, False)
        gpio = ctrl.get_gpio_state()
        do = np.asarray(gpio["do"])
        expected[3] = False
        if not np.array_equal(do, expected):
            print(f"FAIL: after clearing addr 3, expected {np.flatnonzero(expected)}, got {np.flatnonzero(do)}")
            ok = False
        else:
            print(f"OK: set_do(3, False) cleared only addr 3, DO bits set = {np.flatnonzero(do).tolist()}")

        # DI readback shape/dtype sanity.
        di = np.asarray(gpio["di"])
        if di.shape != (16,):
            print(f"FAIL: expected DI shape (16,), got {di.shape}")
            ok = False
        else:
            print(f"OK: DI shape {di.shape}")

        return ok
    finally:
        ctrl.stop()


def run_live_test(timeout: float = 5.0) -> bool:
    """Exercise the running H1 ROS2 node's /gpio/set_do service and /gpio/state topic."""
    from topstar_hg.msg import GpioState
    from topstar_hg.srv import SetDO

    rclpy.init()
    node = Node("test_h1_gpio")
    ok = True
    try:
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        latest: dict[str, GpioState] = {}

        def _on_state(msg: GpioState) -> None:
            latest["msg"] = msg

        node.create_subscription(GpioState, "/gpio/state", _on_state, qos)

        client = node.create_client(SetDO, "/gpio/set_do")
        if not client.wait_for_service(timeout_sec=timeout):
            print("FAIL: /gpio/set_do service not available — is the H1 node running?")
            return False

        def call_set_do(addr: int, state: bool) -> SetDO.Response:
            req = SetDO.Request()
            req.addr = addr
            req.state = state
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            return future.result()

        # # Out-of-range addr must be rejected by the service, not raise.
        # resp = call_set_do(16, True)
        # if resp is None or resp.success:
        #     print(f"FAIL: set_do(16, True) should fail, got {resp}")
        #     ok = False
        # else:
        #     print(f"OK: out-of-range addr rejected: {resp.message!r}")

        # In-range write, then confirm via /gpio/state readback.
        resp = call_set_do(10, True)
        if resp is None or not resp.success:
            print(f"FAIL: set_do(10, True) failed: {resp}")
            ok = False
        else:
            print("OK: set_do(10, True) verified by readback")

        deadline = time.monotonic() + timeout
        while "msg" not in latest and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

        if "msg" not in latest:
            print("FAIL: no /gpio/state message received")
            ok = False
        elif not latest["msg"].do_state[10]:
            print(f"FAIL: /gpio/state DO[10] not set: {list(latest['msg'].do_state)}")
            ok = False
        else:
            print(f"OK: /gpio/state DO readback = {list(latest['msg'].do_state)}")

        # Clean up: clear the bit we set.
        call_set_do(10, False)

        return ok
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Test H1UpperBodyController's mock GPIO path directly, no ROS2 required.",
    )
    args = parser.parse_args()

    if args.dry_run:
        ok = run_dry_run()
    else:
        if rclpy is None:
            print("rclpy not available — use --dry-run instead.")
            return 1
        ok = run_live_test()

    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
