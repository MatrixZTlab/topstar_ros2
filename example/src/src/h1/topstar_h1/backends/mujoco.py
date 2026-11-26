from __future__ import annotations

import logging
import os
import sys
import threading
import time
from typing import Any

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-8s %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)

import numpy as np

from topstar_h1 import h1_variant
from topstar_h1.h1_bridge import H1Bridge


def build_v2_model(urdf_path: str | None = None, visual: bool = False):
    """H1 v2 for the jog / node sim: h1_v2.urdf without wheels, on a fixed base, one
    position actuator `<joint>_act` per hw slot (the variant's kp, its kd as joint damping),
    no gravity. A stand-in to try the panel and the node against, not a physics model: the
    real chassis is a Seer AGV and the arms' dynamics are not modelled.

    visual=False drops the meshes (headless node). visual=True keeps the URDF's visual meshes
    for the MuJoCo viewer, with contacts off: the stand-in has no collision model."""
    import re

    import mujoco

    from topstar_h1 import kinematics_v2

    v = h1_variant.get("v2")
    path = os.path.abspath(urdf_path or kinematics_v2.default_urdf_path())
    if visual:
        txt = open(path).read()
        txt = re.sub(r"<collision>.*?</collision>", "", txt, flags=re.S)
        # package://topstar_ros2_example/urdf/h1_v2/meshes/X.STL -> <urdf dir>/meshes/X.STL
        txt = re.sub(r'filename="package://[^"]*/meshes/', f'filename="{os.path.dirname(path)}/meshes/', txt)
        from topstar_h1.mesh_reduce import mujoco_safe_stl    # base_link.STL is over MuJoCo's face limit
        txt = re.sub(r'filename="([^"]+)"', lambda m: f'filename="{mujoco_safe_stl(m.group(1))}"', txt)
        # MuJoCo drops URDF visuals unless told not to.
        txt = re.sub(r"(<robot[^>]*>)", r'\1<mujoco><compiler discardvisual="false" fusestatic="false"/></mujoco>',
                     txt, count=1)
    else:
        txt = kinematics_v2.kinematic_urdf_text(path)
    txt = re.sub(r'<link name="Wheel_[^"]*">.*?</link>\s*', "", txt, flags=re.S)
    txt = re.sub(r'<joint name="Wheel_[^"]*"[^>]*>.*?</joint>\s*', "", txt, flags=re.S)
    spec = mujoco.MjSpec.from_string(txt)
    if visual:
        for g in spec.geoms:
            g.contype = 0
            g.conaffinity = 0
        # base_link sits 30 mm above the floor on v2 (h1_palletize's sim, base_z)
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3.0, 3.0, 0.1], pos=[0.0, 0.0, -0.030],
                                rgba=[0.55, 0.57, 0.6, 1.0], contype=0, conaffinity=0)
        spec.worldbody.add_light(pos=[0.0, 0.0, 3.0], dir=[0.0, 0.0, -1.0], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.option.gravity = [0.0, 0.0, 0.0]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    for i, name in enumerate(v.model_joint_names):
        spec.joint(name).damping[0] = float(v.kd[i])
        act = spec.add_actuator(name=f"{name}_act", target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=float(v.kp[i]))
        act.ctrllimited = 1
        act.ctrlrange = v.model_limits[i]
    return spec.compile()


class H1MujocoBackend:
    def __init__(
        self,
        sim_path: str,
        upper_body_config: dict | None = None,
        use_mock_upper_body: bool = True,
        frequency: int = 50,
    ) -> None:
        self._sim_path = os.path.expanduser(sim_path)
        self._upper_body_config = upper_body_config
        self._use_mock_upper_body = use_mock_upper_body
        self._frequency = frequency
        self._running = False
        self._sim_thread: threading.Thread | None = None

        if self._sim_path not in sys.path:
            sys.path.insert(0, self._sim_path)

        import mujoco
        import config

        self._mujoco = mujoco
        self._config = config
        self._variant = h1_variant.get()

        if self._variant.name == "v2":
            # topstar_mujoco's scene is v1; v2 is built from the package's own URDF.
            self._mj_model = build_v2_model()
            logging.getLogger(__name__).info("H1 v2 MuJoCo stand-in: arms only, fixed base, no gravity")
        else:
            robot_scene = config.ROBOT_SCENE
            if not os.path.isabs(robot_scene):
                robot_scene = os.path.normpath(os.path.join(self._sim_path, robot_scene))
            self._mj_model = mujoco.MjModel.from_xml_path(robot_scene)
        self._mj_data = mujoco.MjData(self._mj_model)
        self._lock = threading.RLock()
        self._bridge = H1Bridge(
            self._mj_model,
            self._mj_data,
            upper_body_config=upper_body_config or config.H1_UPPER_BODY_CONFIG,
            use_mock_upper_body=use_mock_upper_body,
            lock=self._lock,
            frequency=frequency,
            variant=self._variant,
        )

    def start(self) -> None:
        self._bridge.start()
        self._running = True

        def _sim_loop() -> None:
            dt = self._mj_model.opt.timestep
            while self._running:
                t0 = time.perf_counter()
                with self._lock:
                    self._bridge.step()
                    self._mujoco.mj_step(self._mj_model, self._mj_data)
                elapsed = time.perf_counter() - t0
                if dt - elapsed > 0:
                    time.sleep(dt - elapsed)

        self._sim_thread = threading.Thread(target=_sim_loop, daemon=True)
        self._sim_thread.start()

    def stop(self) -> None:
        self._running = False
        self._bridge.stop()

    def get_state(self) -> dict[str, Any]:
        state = self._bridge.get_state()
        return state

    def set_upper_body_joints(self, joints_hw: np.ndarray) -> None:
        self._bridge.set_upper_body_joints(joints_hw)

    def set_upper_body_joints_timed(self, joints_hw: np.ndarray, duration: float) -> None:
        self._bridge.set_upper_body_joints_timed(joints_hw, duration)

    def set_base_velocity(self, vx: float, vy: float, omega: float) -> None:
        self._bridge.set_base_velocity(vx=vx, vy=vy, omega=omega)

    def set_gripper(self, gripper: np.ndarray) -> None:
        self._bridge.set_gripper(gripper)

    def get_gpio_state(self) -> dict[str, Any]:
        return self._bridge.get_gpio_state()

    def set_do(self, addr: int, state: bool) -> None:
        self._bridge.set_do(addr, state)
