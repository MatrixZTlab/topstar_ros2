"""Offline checks for SeerBaseJog (h1_upper_body_jog.py's chassis control).

Pure stdlib unittest -- no ROS2, no PySide6, no AGV:

    python3 -m unittest test_base_jog_seer -v

The panel module imports rclpy, PySide6 and the topstar messages at module
scope, and none of those are needed to exercise the chassis half, so they are
stubbed into sys.modules before the import.  ~/hrcb is stubbed the same way, so
these tests cannot reach a real Seer even if one is powered up on the network.

What is worth checking here is exactly what is invisible until the chassis is
already moving: that a held button re-aims instead of firing once, that no call
ever waits for arrival (the bug that stalled the teleop's first hardware run),
that releasing stops the motion still in flight, and that "Forward" means
forward at a heading other than zero.
"""
from __future__ import annotations

import importlib.util
import math
import os
import sys
import time
import types
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))


# ── fakes ────────────────────────────────────────────────────────────────────

class _Reply:
    def __init__(self, data, success=True):
        self.success, self.data = success, data


class _FakeComm:
    # Deliberately NOT heading 0: a target composed in the map frame is
    # indistinguishable from a correct one at heading 0, which is how a
    # reversed 'forward' survived to hardware once already.
    THETA = math.pi / 2

    def __init__(self, **_kw):
        self.stops = 0
        self.connected = False
        self.pose = [0.0, 0.0, self.THETA]

    def connect(self):
        self.connected = True
        return True

    def disconnect(self):
        self.connected = False
        return True

    def get_location(self):
        return _Reply({"x": self.pose[0], "y": self.pose[1], "theta": self.pose[2]})

    def stop_motion(self, timeout=10.0):
        self.stops += 1


class _FakePos:
    def __init__(self, comm):
        self._comm = comm
        self.calls = []
        self.timeouts = []
        self.speeds = []

    def move_to_point_abs_realtime(self, x, y, theta, timeout=None,
                                   speed=None, turn_speed=None, **_kw):
        self.calls.append((x, y, theta))
        self.timeouts.append(timeout)
        self.speeds.append((speed, turn_speed))
        time.sleep(0.01)                      # ~the TCP round trips
        self._comm.pose = [x, y, theta]       # arrives instantly
        return {"success": True,
                "issued": {"translate": True},
                "target": {"x": x, "y": y, "theta": theta}}


def _stub(name: str, **attrs) -> types.ModuleType:
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules.setdefault(name, mod)
    return sys.modules[name]


def _load_module():
    """Import h1_upper_body_jog with everything it does not need stubbed out."""
    class _StubMeta(type):
        # Qt enums are read off the class (Qt.AlignRight), so the metaclass has
        # to answer too -- plain instance __getattr__ never sees those.
        def __getattr__(cls, _name):
            return _Stub()

    class _Stub(metaclass=_StubMeta):
        """Stands in for any Qt/ROS2 class, enum or signal named at import.

        Subclassable (RosBridge(QObject)), callable (Signal(list)), and it
        absorbs attribute access and enum ORs.  Nothing in here is exercised:
        the tests only touch SeerBaseJog, which uses none of it.
        """

        def __init__(self, *_a, **_kw):
            pass

        def __getattr__(self, _name):
            return _Stub()

        def __call__(self, *_a, **_kw):
            return _Stub()

        def __or__(self, _other):
            return self

        __ror__ = __or__

    def _anything(name):
        return type(name, (_Stub,), {})

    class _Module(types.ModuleType):
        __getattr__ = staticmethod(_anything)

    for name in ("rclpy", "rclpy.node", "rclpy.qos",
                 "topstar_hg", "topstar_hg.msg", "topstar_api", "topstar_api.msg",
                 "PySide6", "PySide6.QtWidgets", "PySide6.QtCore", "PySide6.QtGui",
                 "topstar_h1", "topstar_h1.joint_defs", "topstar_h1.h1_drive_example"):
        sys.modules.setdefault(name, _Module(name))

    # box_mover_* are what SeerBaseJog.connect() imports; shadowing them here
    # means the real ~/hrcb is never touched, powered chassis or not.
    _stub("box_mover_communication")
    _stub("box_mover_communication.backends", SeerComm=_FakeComm)
    _stub("box_mover_functions")
    _stub("box_mover_functions.services", PositionService=_FakePos)

    spec = importlib.util.spec_from_file_location(
        "h1_upper_body_jog_under_test", os.path.join(_HERE, "h1_upper_body_jog.py"))
    mod = importlib.util.module_from_spec(spec)
    # Registered before exec: @dataclass looks its own module up in sys.modules.
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


jog_mod = _load_module()

LEAD = 0.05
TURN_LEAD = math.radians(3.0)


def _jog(**kw):
    kw.setdefault("host", "fake")
    kw.setdefault("timeout", 1.0)
    kw.setdefault("cmd_rate", 10.0)
    kw.setdefault("stop_timeout", 1.0)
    kw.setdefault("pub_port", 0)
    return jog_mod.SeerBaseJog(**kw)


# ── body_lead_to_map ─────────────────────────────────────────────────────────

class TestBodyLeadToMap(unittest.TestCase):
    def test_forward_follows_the_heading(self):
        for theta, want in [(0.0, (1.0, 0.0)),
                            (math.pi / 2, (0.0, 1.0)),
                            (math.pi, (-1.0, 0.0))]:
            x, y = jog_mod.body_lead_to_map(0.0, 0.0, theta, 1.0, 0.0)
            self.assertAlmostEqual(x, want[0], places=9, msg=f"theta={theta}")
            self.assertAlmostEqual(y, want[1], places=9, msg=f"theta={theta}")

    def test_left_is_ninety_degrees_off_forward(self):
        x, y = jog_mod.body_lead_to_map(0.0, 0.0, math.pi / 2, 0.0, 1.0)
        self.assertAlmostEqual(x, -1.0, places=9)
        self.assertAlmostEqual(y, 0.0, places=9)

    def test_lead_is_added_to_the_live_pose(self):
        x, y = jog_mod.body_lead_to_map(2.0, -3.0, 0.0, 0.5, 0.25)
        self.assertAlmostEqual(x, 2.5, places=9)
        self.assertAlmostEqual(y, -2.75, places=9)


# ── SeerBaseJog ──────────────────────────────────────────────────────────────

class TestSeerBaseJog(unittest.TestCase):
    def setUp(self):
        self.jog = _jog()
        ok, msg = self.jog.connect()
        self.assertTrue(ok, msg)

    def tearDown(self):
        self.jog.shutdown()

    def test_held_button_reaims_and_never_waits(self):
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.35)
        issued = len(self.jog._pos.calls)
        self.jog.command(0.0, 0.0, 0.0)
        time.sleep(0.15)

        self.assertGreaterEqual(issued, 3, "a held button should re-aim, not fire once")
        self.assertTrue(all(t == 0.0 for t in self.jog._pos.timeouts),
                        "must not wait for arrival")
        self.assertGreaterEqual(self.jog._comm.stops, 1,
                                "releasing should stop the chassis")

    def test_forward_walks_the_body_axis_at_heading_ninety(self):
        """Forward at +90 deg is map +y, and x must never move.

        Composing the target in the map frame -- what every hrcb "relative"
        entry point does -- would walk x instead.
        """
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.25)
        self.jog.command(0.0, 0.0, 0.0)
        calls = list(self.jog._pos.calls)
        self.assertGreaterEqual(len(calls), 2)
        for k, (x, y, theta) in enumerate(calls, 1):
            self.assertAlmostEqual(x, 0.0, places=6)
            self.assertAlmostEqual(y, k * LEAD, places=6)
            self.assertAlmostEqual(theta, _FakeComm.THETA, places=6)

    def test_turn_leaves_position_alone(self):
        self.jog.command(0.0, 0.0, TURN_LEAD)
        time.sleep(0.25)
        self.jog.command(0.0, 0.0, 0.0)
        calls = list(self.jog._pos.calls)
        self.assertGreaterEqual(len(calls), 2)
        for k, (x, y, theta) in enumerate(calls, 1):
            self.assertAlmostEqual(x, 0.0, places=6)
            self.assertAlmostEqual(y, 0.0, places=6)
            self.assertAlmostEqual(theta, _FakeComm.THETA + k * TURN_LEAD, places=6)

    def test_idle_issues_nothing(self):
        time.sleep(0.2)
        self.assertEqual(self.jog._pos.calls, [])
        self.assertEqual(self.jog._comm.stops, 0)
        self.assertIn("idle", self.jog.status())

    def test_stop_now_stops_even_without_a_release(self):
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.15)
        self.jog.stop_now()
        time.sleep(0.2)
        self.assertGreaterEqual(self.jog._comm.stops, 1)
        n = len(self.jog._pos.calls)
        time.sleep(0.2)
        self.assertEqual(len(self.jog._pos.calls), n, "stop must end the aim train")

    def test_speed_reaches_the_call(self):
        self.jog.set_speed(0.07, 0.42)
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.15)
        self.jog.command(0.0, 0.0, 0.0)
        self.assertTrue(self.jog._pos.speeds)
        self.assertEqual(self.jog._pos.speeds[-1], (0.07, 0.42))

    def test_a_dead_socket_does_not_kill_the_worker(self):
        def boom(*_a, **_kw):
            raise OSError("socket is gone")

        self.jog._pos.move_to_point_abs_realtime = boom
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.2)
        self.assertIn("socket is gone", self.jog.status())
        self.assertTrue(self.jog._worker.is_alive())

    def test_shutdown_stops_and_disconnects(self):
        self.jog.command(LEAD, 0.0, 0.0)
        time.sleep(0.15)
        comm = self.jog._comm
        self.jog.shutdown()
        self.assertGreaterEqual(comm.stops, 1)
        self.assertFalse(comm.connected)
        self.assertFalse(self.jog.is_connected())


class TestConnectFailure(unittest.TestCase):
    def test_a_refused_chassis_reports_instead_of_raising(self):
        class _Refuses(_FakeComm):
            def connect(self):
                return False

        sys.modules["box_mover_communication.backends"].SeerComm = _Refuses
        try:
            jog = _jog()
            ok, msg = jog.connect()
            self.assertFalse(ok)
            self.assertIn("no chassis", msg)
            self.assertFalse(jog.is_connected())
            self.assertEqual(jog.status(), "not connected")
            jog.shutdown()          # must be a no-op, not an AttributeError
        finally:
            sys.modules["box_mover_communication.backends"].SeerComm = _FakeComm

    def test_commands_before_connect_are_inert(self):
        jog = _jog()
        jog.command(LEAD, 0.0, 0.0)     # no worker running yet
        jog.stop_now()
        self.assertFalse(jog.is_connected())
        jog.shutdown()


if __name__ == "__main__":
    unittest.main()
