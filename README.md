# Topstar ROS2 Workspace

[简体中文说明](README.zh-CN.md)

[H2 Example Tutorial (中文)](docs/H2_EXAMPLES_TUTORIAL.zh-CN.md)

This repository contains the ROS 2 interface packages and example nodes for
communicating with Topstar robots through CycloneDDS.

Two robots are supported:

- **H1** — 18-DOF wheeled humanoid (upper body + 4-wheel swerve base), Python-based
- **H2** — bipedal humanoid, C++-based

## Repository Layout

```
topstar_ros2/
├── cyclonedds_ws/          # ROS2 interface packages (shared by both robots)
│   └── src/topstar/
│       ├── topstar_hg/     # Low-level robot message + service definitions
│       │   ├── msg/        # LowCmd, LowState, GripperCmd, GripperState, GpioState, …
│       │   └── srv/        # GetArmFK, GetArmIK, SetDO
│       └── topstar_api/    # API request/response message definitions
├── example/
│   ├── src/                # topstar_ros2_example (H1 Python nodes + mujoco_ros2_bridge)
│   │   ├── src/h1/topstar_h1/
│   │   │   └── vendor/topstar/
│   │   │       ├── dls_ik.py       # IIWAIK — Damped Least Squares IK (7-DOF)
│   │   │       └── topstar_kine.py # Analytic DH IK (6-DOF Topstar arm)
│   │   └── urdf/
│   │       ├── h1/
│   │       │   ├── Topstar.urdf    # Full H1 URDF
│   │       │   └── little_top.urdf # Single-arm URDF used by placo / IIWAIK
│   │       └── h1_v2/              # H1 v2 URDF (generated) + meshes, importer
│   ├── isaac_bridge/       # Isaac Sim ↔ ROS2 bridge scripts for H1
│   ├── h1_fk_ik_demo.py   # FK / IK service demo and round-trip test
│   ├── build_h1.sh         # Build H1 package only
│   ├── h1_tune_env.sh      # H1 gain / tuning environment variables
│   ├── h2_motor_plot.py    # H2 joint motor visualizer
│   ├── run_motor_plot.sh   # Launch H2 motor visualizer with env setup
│   ├── test_jog_commands.sh
│   └── test_steering_stability.sh
├── setup_wired.sh          # Robot 2 — wired Ethernet (user-created, not tracked)
├── setup_wired_r1.sh       # Robot 1 — wired Ethernet (user-created, not tracked)
├── setup.sh                # WiFi access (user-created, not tracked)
├── setup_local.sh          # Local loopback (lo) for simulation
├── setup_default.sh        # ROS2 + CycloneDDS, no interface override
└── zip_redeploy.sh         # Create clean archive for redeployment
```

Generated directories (`build/`, `install/`, `log/`) under `cyclonedds_ws` and
`example` are safe to delete and recreate.

## Requirements

**Common:**

- Ubuntu 22.04
- ROS 2 Humble
- CycloneDDS RMW: `rmw_cyclonedds_cpp`

```bash
sudo apt update
sudo apt install \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosidl-generator-dds-idl \
  libyaml-cpp-dev
```

**H1 (Python, system Python 3.10):**

| Package | Required by | Install |
|---|---|---|
| `mujoco` | MuJoCo backend | `pip3 install mujoco` |
| `numpy` | all | already installed |
| `scipy ≥ 1.11` | xapi / hardware backend | `sudo pip3 install --upgrade scipy` |
| `pyzmq` | Isaac Sim backend | `sudo pip3 install pyzmq` |
| `atomics` | xapi hardware backend | `sudo pip3 install atomics` |
| `waiting` | xapi hardware backend | `sudo pip3 install waiting` |
| `xapi` | hardware backend | vendor wheel (see [H1 Hardware Backend](#h1-hardware-backend)) |
| `PySide6` | upper-body jog GUI | `sudo pip3 install PySide6` |
| `placo` | FK/IK services (preferred solver) | `sudo pip3 install placo` |

> ROS2 Humble uses `/usr/bin/python3` (3.10.12). Install packages system-wide
> with `sudo pip3 install` — no virtualenv needed.

**H2 (C++):**

No additional system packages beyond the common requirements.

---

## Build Interface Packages

Build the shared message packages first (required before building either robot):

```bash
source ~/topstar_ros2/setup_wired.sh   # or any other setup script
cd ~/topstar_ros2/cyclonedds_ws
colcon build
```

---

## Environment Setup

Setup helpers are provided for each connection mode:

| Script | DDS Interface | Use case |
|---|---|---|
| `setup_wired.sh` | wired Ethernet (configurable) | Robot 2 — direct wire via switch |
| `setup_wired_r1.sh` | wired Ethernet (configurable) | Robot 1 — direct wire via switch |
| `setup.sh` | WiFi (machine-specific) | WiFi access (rarely used) |
| `setup_local.sh` | `lo` (loopback) | Local simulation, no robot |
| `setup_default.sh` | _(none set)_ | General — let CycloneDDS auto-detect |

Recommended usage:

- Connect to Robot 2: `source ~/topstar_ros2/setup_wired.sh`
- Connect to Robot 1: `source ~/topstar_ros2/setup_wired_r1.sh`
- Test local simulation: `source ~/topstar_ros2/setup_local.sh`
- Once packages are built, sourcing any setup script above is sufficient.
  No extra `source /opt/ros/...` or `source .../install/setup.bash` is needed.

`setup_wired.sh`, `setup_wired_r1.sh`, and `setup.sh` are **not tracked in git** —
their interface names, robot peer IPs, and domain IDs depend on each machine and
network. Create your own from the templates in
[`docs/ROBOT_NETWORK_SETUP.md`](docs/ROBOT_NETWORK_SETUP.md) (see
[Robot Network Setup](#robot-network-setup)). Only the environment-independent
`setup_local.sh` and `setup_default.sh` ship with the repository.

---

## Robot Network Setup

> Full reference: [`docs/ROBOT_NETWORK_SETUP.md`](docs/ROBOT_NETWORK_SETUP.md)

An Ethernet switch inside the robot chassis connects Computer A to developer
workstations through a chassis RJ45 port. The switch is always powered with the
robot, so Computer A's `eno1` always has a carrier — the DDS bridge starts
reliably at boot regardless of which dev PCs are connected.

```
[Ethernet Switch — powered with robot]
  ├── Computer A eno1  (192.168.37.10)
  ├── Computer B eno1  (192.168.37.11, future)
  └── Chassis RJ45     → Dev PC(s) (192.168.37.20+)
```

| Machine | Role | Wired IP | WiFi IP |
|---|---|---|---|
| Computer A (Robot 1) | Motion control, ROS2 bridge | 192.168.37.10 (eno1) | 192.168.1.11 (wlp4s0) |
| Computer A (Robot 2) | Motion control, ROS2 bridge | 192.168.37.10 (eno1) | 192.168.1.12 (wlp4s0) |
| Dev PC | Development / monitoring | 192.168.37.x (static) | — |

Both robots share the same wired IP and are used one at a time. `ROS_DOMAIN_ID`
separates them (Robot 1 = `1`, Robot 2 = `2`).

### Setting Up a New Dev PC

**1. Set a static IP on your wired interface:**

```bash
# Replace "Wired connection 1" with your connection name (nmcli connection show --active)
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual \
  ipv4.addresses 192.168.37.40/24
sudo nmcli connection up "Wired connection 1"
ping 192.168.37.10   # should reach Computer A
```

**2. Create the setup scripts:**

Follow [`docs/ROBOT_NETWORK_SETUP.md`](docs/ROBOT_NETWORK_SETUP.md) to create
`setup_wired.sh` / `setup_wired_r1.sh` with your wired interface name
(`ip link show` to find it) and the robot peer IP. These scripts are
machine-specific and not tracked in git.

**3. Source the appropriate script each session:**

```bash
source ~/topstar_ros2/setup_wired.sh     # Robot 2
source ~/topstar_ros2/setup_wired_r1.sh  # Robot 1
```

See [`docs/ROBOT_NETWORK_SETUP.md`](docs/ROBOT_NETWORK_SETUP.md) for Computer A
configuration, scp/ssh update procedures, and troubleshooting.

---

## H1 Robot

### Build

H1 lives in the `topstar_ros2_example` package (`example/src`).

```bash
source ~/topstar_ros2/setup_local.sh   # or setup_wired.sh for real robot
cd ~/topstar_ros2/example
bash build_h1.sh                       # equivalent to colcon build --packages-select topstar_ros2_example --symlink-install
```

### Quick Start

```bash
# Launch with MuJoCo (default) — opens simulation + ROS2 bridge
ros2 launch topstar_ros2_example h1_sim.launch.py viewer:=true

# Headless MuJoCo
ros2 launch topstar_ros2_example h1_sim.launch.py

# Isaac Sim backend
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=isaac

# Hardware (xapi) backend
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi

# Upper-body jog GUI (separate terminal, after launch)
ros2 run topstar_ros2_example h1_upper_body_jog

# Drive + arm-wave demo
ros2 run topstar_ros2_example h1_drive_example

# Send a single base velocity command
ros2 run topstar_ros2_example h1_send_velocity
```

### H1 Executables

| Executable | Description |
|---|---|
| `h1_ros2_node` | ROS2 bridge node — translates ROS2 topics ↔ active backend |
| `h1_drive_example` | Drive + arm-wave demo node |
| `h1_send_velocity` | Minimal base velocity sender utility |
| `h1_upper_body_jog` | PySide6 GUI for manual upper-body joint jogging |
| `h1_joint_state_bridge` | `/lowstate` (or a static pose) → `/joint_states` for RViz, v1 or v2 names |

### H1 ROS2 Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/lowcmd` | `topstar_hg/LowCmd` | subscribed | Upper-body joint position commands (slots 0–17) |
| `/base_cmd` | `geometry_msgs/Twist` | subscribed | Base velocity (`vx`, `vy`, `omega`) |
| `/lowstate` | `topstar_hg/LowState` | published | Joint + IMU state (slots 0–17), 50 Hz default |
| `/hand/right/cmd` | `topstar_hg/GripperCmd` | subscribed | Right gripper position command |
| `/hand/left/cmd` | `topstar_hg/GripperCmd` | subscribed | Left gripper position command |
| `/hand/right/state` | `topstar_hg/GripperState` | published | Right gripper position + effort + status |
| `/hand/left/state` | `topstar_hg/GripperState` | published | Left gripper position + effort + status |
| `/gpio/state` | `topstar_hg/GpioState` | published | DI[16] + DO[16] readback, same rate as `/lowstate` |
| `/api/arm/request` | `topstar_api/Request` | subscribed | Arm API requests |
| `/api/arm/response` | `topstar_api/Response` | published | Arm API responses |

State publication rate can be overridden at launch: `state_hz:=100`.

### H1 ROS2 Services

| Service | Type | Description |
|---|---|---|
| `/get_arm_fk` | `topstar_hg/GetArmFK` | Forward kinematics — joint angles → EE pose |
| `/get_arm_ik` | `topstar_hg/GetArmIK` | Inverse kinematics — EE pose → joint angles |
| `/gpio/set_do` | `topstar_hg/SetDO` | Set one digital output; blocks until readback confirms (see [H1 GPIO](#h1-gpio-digital-io)) |

Both services express Cartesian poses in the **`Robot_Body_Rotation_Link` frame** (torso
upper-body, parent of both arm mounts) by default.  This frame is independent of
TORSO_LIFT and TORSO_PITCH joint angles — the arm mount transforms are static regardless
of torso state.

To get (or target) a pose in **`base_link`** instead, pass the current `torso_lift` /
`torso_pitch` (H1 hw convention) alongside the request. The node composes the
`base_link → Robot_Body_Movement_Link (TORSO_LIFT, prismatic) → Robot_Body_Rotation_Link
(TORSO_PITCH, revolute)` chain from the URDF joint origins to fold the torso state into
the transform.

**Reference frame geometry** (from URDF joint origins, zero torso config):

| | Translation (m) | Rotation |
|---|---|---|
| Body → right arm mount | `[-0.015, 0.5643, +0.1205]` | identity |
| Body → left arm mount | `[-0.015, 0.5643, −0.1205]` | `Rx(π)·Rz(π)` = `diag(−1,+1,−1)` |

**`GetArmFK` request / response:**

```
string arm              # "right" or "left"
float64[7] joint_angles # arm joints in H1 hw convention (rad), hw indices 4–10 / 11–17
float64 torso_lift      # TORSO_LIFT in H1 hw convention (m), hw index 0; default 0.0
float64 torso_pitch     # TORSO_PITCH in H1 hw convention (rad), hw index 1; default 0.0
---
bool success
float64[16] transform            # row-major 4×4, EE pose in Robot_Body_Rotation_Link frame
float64[16] transform_base_link  # row-major 4×4, EE pose in base_link frame (composes torso_lift/torso_pitch)
string message
```

**`GetArmIK` request / response:**

```
string arm               # "right" or "left"
float64[16] transform    # desired EE pose in Robot_Body_Rotation_Link frame, row-major 4×4
float64[16] transform_base_link # desired EE pose in base_link frame, row-major 4×4; used iff use_base_link_frame=true
bool use_base_link_frame # if true, transform_base_link is used instead of transform
float64 torso_lift       # TORSO_LIFT in H1 hw convention (m); only used when use_base_link_frame=true
float64 torso_pitch      # TORSO_PITCH in H1 hw convention (rad); only used when use_base_link_frame=true
string method            # "placo" (default, preferred) or "iiwa_ik"
float64[7] seed_joints   # optional initial joint guess in H1 hw convention (rad)
bool use_seed
---
bool success
float64[7] joint_angles # result in H1 hw convention (rad)
float64 error_norm      # Euclidean position error at solution (m)
string message
```

**Joint ordering** (both services, 7 elements):

| Index in array | H1 hw slot | Joint name |
|---|---|---|
| 0 | 4 (right) / 11 (left) | shoulder base |
| 1 | 5 / 12 | shoulder |
| 2 | 6 / 13 | elbow yaw |
| 3 | 7 / 14 | elbow |
| 4 | 8 / 15 | wrist yaw |
| 5 | 9 / 16 | wrist pitch |
| 6 | 10 / 17 | wrist roll |

**IK solvers:**

| `method` | Backend | Notes |
|---|---|---|
| `"placo"` | placo optimization solver | Preferred; requires `sudo pip3 install placo` |
| `"iiwa_ik"` | Damped Least Squares (IIWAIK) | Pure numpy, always available |

If the requested method is unavailable the node falls back to whichever solver loaded
successfully, and reports the actual method used in `response.message`.

**Demo and round-trip test** (node must be running):

```bash
# Live test against the running node (placo)
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py

# Live test using IIWAIK solver
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py --method iiwa_ik

# Geometry-only test — no ROS2 node required
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py --dry-run
```

**`GripperCmd` fields:**

| Field | Type | Description |
|---|---|---|
| `position` | `float32` | Target position: `0.0` = fully open, `1.0` = fully closed |
| `mode` | `uint8` | `0` = idle, `1` = position control |

**`GripperState` fields:**

| Field | Type | Description |
|---|---|---|
| `position` | `float32` | Current position: `0.0` = open, `1.0` = closed |
| `effort` | `float32` | Motor effort estimate |
| `status` | `uint8` | `0` = OK, non-zero = error |

### H1 GPIO (Digital I/O)

DI/DO are exposed as a single logical bank of 16 channels, split underneath
across the two xapi arm controllers. The hardware mapping is internal to the
node and not visible to ROS2 callers:

| Logical addr | Hardware | Local addr |
|---|---|---|
| 0–7 | robot1 (left arm) | 0–7 |
| 8–15 | robot0 (right arm) | 0–7 |

**`SetDO` request / response** (`/gpio/set_do`):

```
uint8 addr    # logical addr 0-15 (0-7 left arm, 8-15 right arm)
bool state
---
bool success
string message
```

The service **blocks until the DO readback confirms the requested state**
(~0.1 s typical on hardware, 0.5 s timeout). `success=True` means the output
is verified set, not merely that the command was queued — this replaces xapi's
`wait_set_do_done()`, which cannot be called from the ROS2 node without
stalling the 50 Hz servo loop. On timeout the service returns `success=False`
with a diagnostic message. The service runs in its own callback group under a
multi-threaded executor, so waiting does not delay `/lowstate` publishing or
command subscriptions.

**`GpioState` fields** (`/gpio/state`, published at `state_hz`):

| Field | Type | Description |
|---|---|---|
| `di` | `bool[16]` | Digital input readback, logical addr 0–15 |
| `do_state` | `bool[16]` | Digital output readback, logical addr 0–15 |
| `tick` | `uint32` | Monotonic publish counter |

**Command-line usage** (node must be running):

```bash
# Set DO3 on, then off
ros2 service call /gpio/set_do topstar_hg/srv/SetDO "{addr: 3, state: true}"
ros2 service call /gpio/set_do topstar_hg/srv/SetDO "{addr: 3, state: false}"

# Watch DI/DO readback
ros2 topic echo /gpio/state
```

**Functional test:**

```bash
# Mock-backend test, no ROS2 required
python3 ~/topstar_ros2/example/test_h1_gpio.py --dry-run

# Live test against the running node (/gpio/set_do + /gpio/state)
python3 ~/topstar_ros2/example/test_h1_gpio.py
```

### H1 Backends

| Backend | `backend:=` value | Requirements | Use case |
|---|---|---|---|
| MuJoCo | `mujoco` (default) | `~/topstar_mujoco/simulate_python` present | Physics simulation |
| Isaac Sim | `isaac` | Isaac Sim running, `pyzmq` installed | Sim with RTX rendering |
| Hardware | `xapi` | `xapi` vendor wheel, robot connected | Real robot |

Override the MuJoCo sim binary path at launch:

```bash
ros2 launch topstar_ros2_example h1_sim.launch.py sim_path:=/other/path
# or
export TOPSTAR_SIM_PATH=/other/path
```

### H1 Hardware Backend

The hardware backend requires the vendor-supplied wheel:

```bash
pip3 install ~/topstar_ros2/xapi-3.3.8-cp310-cp310-linux_x86_64.whl
```

Optional arm motion config (speed / limits):

```bash
export TOPSTAR_H1_UPPER_BODY_CFG='{"max_speed": 0.5}'
```

### H1 Gain Tuning

`h1_tune_env.sh` exports all tunable gain and safety parameters as environment
variables (steer Kp/Kd, drive damping, overspeed thresholds, etc.). Source it
before launching to apply custom tuning:

```bash
source ~/topstar_ros2/example/h1_tune_env.sh
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi
```

### Isaac Sim Bridge (H1)

`example/isaac_bridge/` provides a two-process bridge between Isaac Sim and the
ROS2 stack over local ZMQ sockets (ports 15555 / 15556).

**Launch both processes together** (run on the Isaac Sim machine):

```bash
bash ~/topstar_ros2/example/isaac_bridge/launch_h1_bridge.sh          # GUI
bash ~/topstar_ros2/example/isaac_bridge/launch_h1_bridge.sh --headless
```

Isaac Sim takes 15–30 s to start; the script waits 25 s before starting the
bridge. The bridge auto-detects the LAN interface that reaches `192.168.1.0/24`.

Bridge ROS2 topics: `/lowstate` (published), `/lowcmd` (subscribed),
`/base_cmd` (subscribed).

**Sync the repo to the Isaac Sim machine:**

```bash
bash ~/topstar_ros2/sync_to_jqr.sh                    # pushes to jqr@192.168.1.30
bash ~/topstar_ros2/sync_to_jqr.sh user@other-host    # custom target
```

The sync script excludes build artifacts and regenerates `h1_abs.urdf` on the
remote after each push.

### H1 v2 (TEW020-900-DD-S)

H1 v2 keeps v1's 18-slot layout (torso lift + pitch, head yaw + nod, two
7-joint arms), so `/lowcmd`, `/lowstate`, the gripper topics and the FK/IK
services keep their shape. One switch selects the robot:

```bash
export TOPSTAR_H1_VARIANT=v2      # v1 (default) | v2
```

or `variant:=v2` on the launch files, which sets it for their processes and
overrides an exported value. Unset or `v1`, everything behaves as before.

**Not run on a v2 robot yet.** v2's per-slot sign, zero, xapi controller split
and gains are **ASSUMED** (hw == URDF, v1's split and gains) until the bring-up
below measures them.

What the variant switches (`topstar_h1/h1_variant.py`, one table per variant:
joint names, hw → model sign and zero, limits, the 9 slots each xapi controller
carries, default KP / KD):

| Part | On v2 |
|---|---|
| `h1_ros2_node` FK / IK | placo on the full v2 URDF (`kinematics_v2.py`) |
| `backend:=mujoco` | an arms-only stand-in built from `h1_v2.urdf`: fixed base, no gravity, no contacts; `viewer:=true` shows its meshes (`backends/mujoco.py`, meshes decimated by `mesh_reduce.py`, cached in `~/.cache/topstar_h1/meshes`) |
| `backend:=xapi` | refused unless `TOPSTAR_H1_V2_CALIB` points at a measured calibration JSON, or `TOPSTAR_H1_V2_HARDWARE=1` for the bring-up itself |
| `backend:=isaac` | not ported: still the v1 model |
| `h1_upper_body` / `mock_xapi` | v2's limits and controller split; while unmeasured, a reading outside an assumed limit widens the limit instead of being driven onto it |
| `h1_upper_body_jog` | v2 joint names; 0.01 step at start; title says "v2 conventions ASSUMED"; saved points carry their variant (a v1 file is refused on v2 and back) |
| `h1_display.launch.py` | RViz + TF for either model (default v2), from a static pose or `/lowstate` (`h1_joint_state_bridge`) |

```bash
# v2 on the MuJoCo stand-in, headless or in the viewer
ros2 launch topstar_ros2_example h1_sim.launch.py variant:=v2
ros2 launch topstar_ros2_example h1_sim.launch.py viewer:=true variant:=v2
# jog panel and RViz on v2
TOPSTAR_H1_VARIANT=v2 ros2 run topstar_ros2_example h1_upper_body_jog
ros2 launch topstar_ros2_example h1_display.launch.py                    # v2, zero pose
ros2 launch topstar_ros2_example h1_display.launch.py source:=lowstate   # follow /lowstate
ros2 launch topstar_ros2_example h1_display.launch.py variant:=v1
# tests (no ROS needed)
cd example/src/src/h1/topstar_h1 && python3 -m unittest test_h1_variant test_kinematics_v2
```

The `viewer:=true` model is built by `topstar_mujoco` (`simulate_python/topstar_mujoco.py`),
which needs its v2 change to call `build_v2_model(visual=True)` when
`TOPSTAR_H1_VARIANT=v2`.

**Bring-up on the robot** (full procedure and the calibration template in
[docs/H1_UPPER_BODY_JOINT_MAPPING.md](docs/H1_UPPER_BODY_JOINT_MAPPING.md),
"H1 v2 bring-up: measuring the joint conventions"):

```bash
TOPSTAR_H1_V2_HARDWARE=1 ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi variant:=v2
ros2 launch topstar_ros2_example h1_display.launch.py source:=lowstate
TOPSTAR_H1_VARIANT=v2 ros2 run topstar_ros2_example h1_upper_body_jog
```

Check the zero pose against RViz; jog one slot at a time in 0.01 steps to find
which joint each controller slot moves, then its sign; write the calibration
JSON and set `TOPSTAR_H1_V2_CALIB`; check FK against a tape measure. Keep
someone on the e-stop: with a wrong controller split, a different joint moves
from the one you jog.

The model, `example/src/urdf/h1_v2/`:

- `h1_v2.urdf` is **generated** from the vendor SolidWorks export; re-run
  `python3 -I import_vendor_urdf.py <export dir>` after a re-export instead of
  editing it. The importer fixes the joint-name typo
  (`Robot_Left_Hand_2_Link` → `Robot_Left_Hand_2_Joint`), rewrites mesh paths
  and adds `left_flange` / `right_flange` (flange face, +z out of the flange).
- `topstar_h1/joint_defs_v2.py` maps slots to v2 joint names, limits and gains.

### H1 Arm API

The H1 arm API uses the same `topstar_api` request/response envelope as H2.
Clients publish to `/api/arm/request`; responses arrive on `/api/arm/response`
matched by `header.identity.id`.

| `api_id` | Name | Description |
|---|---|---|
| `1001` | `move_joints_timed` | Move all 18 upper-body joints to target positions over a given duration |

`1001` request `parameter` JSON:

```json
{ "joints": [<float> × 18], "duration": <float> }
```

Response codes: `0` = success, `1001` = invalid parameters, `1002` = internal error.

---

## H2 Robot

### Build

H2 C++ examples live in the `topstar_ros2_h2_example` package (`example/src/src/h2/`).
`mujoco_ros2_bridge` lives in the `topstar_ros2_example` package (`example/src/`).

```bash
source ~/topstar_ros2/setup_wired.sh   # or any other setup script
cd ~/topstar_ros2/example
colcon build --packages-select topstar_ros2_h2_example  # H2 examples only
# or
colcon build                                             # all packages
```

### H2 Executables

| Executable | Package | Description |
|---|---|---|
| `read_low_state_hg` | `topstar_ros2_h2_example` | Read and print low-level state topics |
| `h2_low_level_example` | `topstar_ros2_h2_example` | Low-level motor control example |
| `h2_ankle_swing_example` | `topstar_ros2_h2_example` | Ankle swing control example |
| `h2_joint_oscillation_example` | `topstar_ros2_h2_example` | Joint oscillation demo |
| `h2_arm_sdk_dds_example` | `topstar_ros2_h2_example` | DDS-based arm SDK example |
| `h2_arm_action_example` | `topstar_ros2_h2_example` | Arm action example |
| `h2_loco_client_example` | `topstar_ros2_h2_example` | Locomotion client example |
| `h2_ls_hand_example` | `topstar_ros2_h2_example` | LS hand control example |
| `mujoco_ros2_bridge` | `topstar_ros2_example` | DDS relay bridge for MuJoCo digital twin / kinematic mirror |

Run an example:

```bash
cd ~/topstar_ros2/example
source ~/topstar_ros2/setup_wired.sh
ros2 run topstar_ros2_h2_example h2_joint_oscillation_example
```

### H2 Motor Visualizer

A real-time joint motor plot that reads `rt/lowstate` via ROS2:

```bash
# All joints, position + torque
bash ~/topstar_ros2/example/run_motor_plot.sh

# Specific joints or groups
bash ~/topstar_ros2/example/run_motor_plot.sh --joints left_leg --mode torque
bash ~/topstar_ros2/example/run_motor_plot.sh --joints legs --cols 4 --window 15
```

The script sources the wired environment automatically; edit the interface name inside if needed.

### H2 DDS Topics

| Topic | Message | Direction |
|---|---|---|
| `rt/lowstate` | `topstar_hg::msg::LowState` | Robot → ROS2 |
| `rt/lowcmd` | `topstar_hg::msg::LowCmd` | ROS2 → Robot |
| `rt/bms/state` | `topstar_hg::msg::BmsState` | Robot → ROS2 |
| `rt/bms/cmd` | `topstar_hg::msg::BmsCmd` | ROS2 → Robot |
| `rt/api/sport/request` | `topstar_api::msg::Request` | ROS2 → Robot |
| `rt/api/sport/response` | `topstar_api::msg::Response` | Robot → ROS2 |
| `rt/hand/left/cmd` | `topstar_hg::msg::HandCmd` | ROS2 → Robot |
| `rt/hand/left/state` | `topstar_hg::msg::HandState` | Robot → ROS2 |

### MuJoCo Bridge (`mujoco_ros2_bridge`)

Built automatically as part of `topstar_ros2_example` when both conditions are met:

- `~/topstar_mujoco/simulate/src/topstar_hg.c` exists (DDS type definitions)
- CycloneDDS is found by CMake (provided by ROS 2 Humble)

If either is missing the rest of the package still builds.

```bash
# Digital twin: relay rt/lowcmd from real robot into MuJoCo
ros2 run topstar_ros2_example mujoco_ros2_bridge

# Kinematic mirror: also reflect actual joint state in the MuJoCo viewer
# (run topstar_mujoco with --lowstate in a separate terminal)
ros2 run topstar_ros2_example mujoco_ros2_bridge   # relay side
~/topstar_mujoco/simulate/build/topstar_mujoco -n lo --lowstate  # viewer side
```

| Option | Default | Description |
|---|---|---|
| `--robot_interface=IF` | `eno1` | DDS interface for real-robot traffic |
| `--sim_interface=IF` | `lo` | DDS interface for MuJoCo traffic |

The bridge relays two DDS topics:

| Robot interface | → | Sim interface | Notes |
|---|---|---|---|
| `rt/lowcmd` | → | `rt/lowcmd` | Commands into MuJoCo actuators |
| `rt/lowstate` | → | `rt/lowstate_robot` | Read by `--lowstate` kinematic mirror |

---

## Utilities

### Redeployment Archive

Create a clean archive suitable for copying to another machine:

```bash
bash ~/topstar_ros2/zip_redeploy.sh             # topstar_ros2_redeploy_YYYYMMDD.zip
bash ~/topstar_ros2/zip_redeploy.sh custom.zip  # custom filename
```

The archive preserves the sibling layout expected by the code on the target
machine:

- `topstar_ros2/` source, setup scripts, CycloneDDS message workspace, examples
- `topstar_mujoco/` runtime/build inputs: `simulate/`, `simulate_python/`, `topstar_robots/`
- `topstar_h2/h2_model/` H2 meshes and URDF inputs

Build artifacts, logs, caches, and `__pycache__` are excluded. Generated
`topstar_h2/h2_model/urdf/h2_abs.urdf` is also excluded so the target machine
can regenerate it with local absolute mesh paths.

By default the script looks for `~/topstar_mujoco` and `~/topstar_h2` next to
`~/topstar_ros2`. Override those locations if needed:

```bash
TOPSTAR_MUJOCO_DIR=/path/to/topstar_mujoco \
TOPSTAR_H2_DIR=/path/to/topstar_h2 \
bash ~/topstar_ros2/zip_redeploy.sh
```

Extract the archive into `~` on the destination machine so the three folders end
up as siblings again.

Additional packaging behavior:

- If `topstar_mujoco/topstar_robots/h1` contains broken external mesh symlinks,
  `zip_redeploy.sh` auto-fills them from `topstar_ros2/example/src/urdf/h1/meshes`
  when available.
- If any required dependency path is missing, the script exits with a clear error
  instead of producing an incomplete bundle.
