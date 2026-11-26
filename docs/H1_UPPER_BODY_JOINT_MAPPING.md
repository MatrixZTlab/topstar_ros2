# H1 Upper Body Joint Mapping: Code ↔ URDF Correspondence

**Date:** 2026-04-10  
**Relevant files:**
- URDF: `~/topstar_h1/Topstar/Topstar.urdf`
- MuJoCo model: `~/topstar_mujoco/topstar_robots/h1/h1.xml`
- Controller code: `~/lerobot4/src/lerobot/robots/topstar/topstar_human.py`
- Teleop config: `~/lerobot4/configs/teleop_topstar_human.json`

---

## Background

`topstar_human.py` defines an 18-DOF humanoid with two 7-DOF arms plus 2 extra axes each:

| Controller | Arm joints | Extra axis 0 (joint[·,7]) | Extra axis 1 (joint[·,8]) |
|------------|-----------|--------------------------|--------------------------|
| robot0 (192.168.1.10) | joints[0, 0:7] | `torso_pitch` | `torso_z` |
| robot1 (192.168.1.9)  | joints[1, 0:7] | `head_yaw`    | `head_pitch` |

The URDF uses CAD-exported names that do not match these logical names.  
This document resolves the correspondence and documents the sign convention mismatch.

---

## Joint Correspondence Table

| Logical name (code) | URDF / MuJoCo joint name | Joint type | World-frame axis | URDF range |
|---------------------|--------------------------|------------|-----------------|------------|
| `torso_pitch` — robot0 joint[7] | `Robot_Body_Rotation_Joint` | revolute | **+Y** (pitch forward) | [-1.6581, 0] rad = [-95°, 0°] |
| `torso_z` / `torso_lift` — robot0 joint[8] | `Robot_Body_Movement_Joint` | prismatic | **−Z** (height) | [-0.45, 0] m |
| `head_yaw` — robot1 joint[7] | `Robot_Head_Rotation_Joint` | revolute | **−Z** (left-right turn) | [-1.5708, 1.5708] rad = [-90°, +90°] |
| `head_pitch` — robot1 joint[8] | `Robot_Head_Tonod_Joint` | revolute | **+Y** (nod up-down) | [-0.489, 0.559] rad = [-28°, +32°] |

### Kinematic chain in URDF

```
base_link
└── Robot_Body_Movement_Link   ← Robot_Body_Movement_Joint  [prismatic,  torso_z]
    └── Robot_Body_Rotation_Link ← Robot_Body_Rotation_Joint [revolute,   torso_pitch]
        ├── Robot_Head_Rotation_Link ← Robot_Head_Rotation_Joint [revolute, head_yaw]
        │   └── Robot_Head_Tonod_Link ← Robot_Head_Tonod_Joint   [revolute, head_pitch]
        ├── Robot_Left_Hand_base_Link  ← (left arm, 7 DOF)
        └── Robot_Right_Hand_base_Link ← (right arm, 7 DOF)
```

---

## World-Frame Axis Derivation

All URDF joints use local axis `[0 0 1]` or `[0 0 −1]` (SolidWorks export convention).  
The actual world-frame axis is found by propagating the RPY rotations through the kinematic chain.

### Robot_Body_Movement_Joint (torso_z)

Parent body origin: `rpy = (−π, 0, π)`

```
R_base→movement = Rz(π) · Ry(0) · Rx(−π)
                = [[-1, 0, 0],
                   [ 0, 1, 0],
                   [ 0, 0,-1]]

world axis = R · [0, 0, 1]ᵀ = [0, 0, −1]   ← vertical, downward
```

Prismatic along **−Z**: positive hardware displacement lifts the torso (moves along −[0,0,−1] = +Z).

### Robot_Body_Rotation_Joint (torso_pitch)

Parent body origin (in movement_link frame): `rpy = (−π/2, 0, 0)`

```
R_base→rotation = R_base→movement · Rx(−π/2)
               = [[-1, 0, 0],
                  [ 0, 0, 1],
                  [ 0, 1, 0]]

world axis = R · [0, 0, 1]ᵀ = [0, 1, 0]   ← world Y = pitch
```

Revolute around **+Y**: pitches the torso forward.  
> **Note:** The URDF name "Rotation" is ambiguous — it is **pitch**, not yaw.

### Robot_Head_Rotation_Joint (head_yaw)

Parent body origin (in rotation_link frame): `rpy = (π/2, 0, −π)`

```
R_base→head_rot = R_base→rotation · Rz(−π) · Rx(π/2)
               = identity  (numerically)

world axis = I · [0, 0, −1]ᵀ = [0, 0, −1]   ← world −Z = yaw
```

Revolute around **−Z**: left-right head turn.

### Robot_Head_Tonod_Joint (head_pitch)

Parent body origin (in head_rotation_link frame): `rpy = (π/2, 0, 0)`

```
R_base→tonod = R_base→head_rot · Rx(π/2)
             = [[1, 0, 0],
                [0, 0,-1],
                [0, 1, 0]]

world axis = R · [0, 0, −1]ᵀ = [0, 1, 0]   ← world +Y = pitch
```

Revolute around **+Y**: head nod (pitch). "Tonod" = "to nod".

---

## Cross-Verification via Joint Limits

| Joint | URDF range | Hardware config (teleop_topstar_human.json) | Match? |
|-------|-----------|----------------------------------------------|--------|
| `Robot_Body_Movement_Joint` | 0.45 m | limits [-10, 450] mm × scale 0.001 = [-0.01, 0.45] m | ✓ magnitude |
| `Robot_Body_Rotation_Joint` | 95° | limits [0, 95] deg × scale 0.01745 = [0, 1.658 rad] | ✓ magnitude |
| `Robot_Head_Rotation_Joint` | ±90° | limits [-90, 90] deg × scale 0.01745 | ✓ exact |
| `Robot_Head_Tonod_Joint` | [-28°, +32°] | limits [-40, 28] deg × scale 0.01745 | ~ (conservative) |

---

## Sign Convention Inconsistency

The hardware controller and URDF define the **positive direction** of motion oppositely for three joints.

| Joint | Hardware positive direction | URDF positive direction | Sign relationship |
|-------|----------------------------|------------------------|-------------------|
| `torso_pitch` | forward tilt → **+[0°, 95°]** | forward tilt → **−[0, −95°]** | `q_urdf = −q_hw` |
| `torso_z` | raise torso → **+[0, 450 mm]** | raise torso → **−[0, −0.45 m]** | `q_urdf = −q_hw` |
| `head_pitch` | look down → **+[0°, 28°]** | look down → **−[0, −28°]** | `q_urdf = −q_hw` |
| `head_yaw` | turn left → **+[0°, 90°]** | turn left → **+[0, 1.57 rad]** | `q_urdf = q_hw` ✓ |

**Root cause:** The SolidWorks URDF defines torso lift/pitch in the *negative* direction of the joint axis (joint at home = q=0, fully extended = q = lower limit < 0), while the firmware reports physical displacement as a positive value.

---

## Fix: Applying Sign Corrections in the MuJoCo Bridge

When commanding the MuJoCo model from hardware state (or vice versa), apply sign inversions:

```python
# Hardware (radians/meters) → MuJoCo URDF joint value
mj_data.joint("Robot_Body_Movement_Joint").qpos[0] = -torso_z_hw        # negate
mj_data.joint("Robot_Body_Rotation_Joint").qpos[0]  = -torso_pitch_hw   # negate
mj_data.joint("Robot_Head_Rotation_Joint").qpos[0]  =  head_yaw_hw      # no change
mj_data.joint("Robot_Head_Tonod_Joint").qpos[0]     = -head_pitch_hw    # negate

# MuJoCo URDF joint value → hardware command (inverse)
torso_z_cmd     = -mj_data.joint("Robot_Body_Movement_Joint").qpos[0]
torso_pitch_cmd = -mj_data.joint("Robot_Body_Rotation_Joint").qpos[0]
head_yaw_cmd    =  mj_data.joint("Robot_Head_Rotation_Joint").qpos[0]
head_pitch_cmd  = -mj_data.joint("Robot_Head_Tonod_Joint").qpos[0]
```

> The hardware controller and lerobot code are internally consistent (tested on real hardware).  
> The sign correction is only needed at the **MuJoCo interface layer**.

---

## MuJoCo Model Status

In `h1.xml`, both torso joints are currently **locked** (zero-torque equality constraints):

```xml
<!-- from prepare_h1_model.py injection -->
<joint joint1="Robot_Body_Movement_Joint" polycoef="0 0 0 0 0"/>
<joint joint1="Robot_Body_Rotation_Joint" polycoef="0 0 0 0 0"/>
```

This was added to prevent upper-body collapse during base motion testing.  
To enable upper-body control in simulation, remove these equality constraints and add  
position actuators for the four joints above, then apply the sign corrections when  
ingesting commands from the lerobot controller.

## H1 v2 bring-up: measuring the joint conventions

v2 (TEW020-900-DD-S) keeps v1's 18 slots, but nothing about its controller has been
measured. `topstar_h1/h1_variant.py` ASSUMES, for `TOPSTAR_H1_VARIANT=v2`:

| Assumed | Where it matters |
|---|---|
| hw sign == URDF sign on every slot (`hw_to_model` = +1) | FK/IK, RViz, the clip |
| hw zero == URDF zero on every slot (`model_zero` = 0) | FK/IK, RViz, the clip |
| v1's xapi split: robot0 (192.168.1.10) = right arm 1-7, torso pitch, torso lift; robot1 (192.168.1.9) = left arm 1-7, head yaw, head nod | which physical joint each command moves |
| v1's KP / KD | the LowCmd gains |

Try the panel first against the MuJoCo stand-in (`backend:=mujoco variant:=v2`, no viewer:
arms only, fixed base, no gravity). Until a measured file replaces the assumptions, the
xapi backend refuses v2
(`h1_variant.require_hardware_ok`) unless `TOPSTAR_H1_V2_HARDWARE=1` is set for the
bring-up itself. With the conventions unmeasured, the controller and the jog panel also
widen a joint's range to where it reads rather than pull it onto an assumed limit, and the
panel starts with a 0.01 jog step.

### Procedure (one person on the e-stop, arms clear of everything)

1. **Start, publishing off.** Terminal 1:
   `TOPSTAR_H1_V2_HARDWARE=1 ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi variant:=v2`
   (the launch sets `TOPSTAR_H1_VARIANT` from `variant:=`; an exported value is overridden).
   Terminal 2: `ros2 launch topstar_ros2_example h1_display.launch.py variant:=v2 source:=lowstate`.
   Terminal 3: `TOPSTAR_H1_VARIANT=v2 ros2 run topstar_ros2_example h1_upper_body_jog`
   (the title says "v2 conventions ASSUMED"). Do not enable publishing yet.
2. **Zero.** With the robot at rest, compare RViz with the robot joint by joint. Note any
   slot whose reading is clearly not where the URDF puts that pose (`model_zero`), and any
   reading the panel had to widen a range for (printed as `[jog] ... range widened`).
3. **Split.** Enable publishing. For one slot at a time, jog +0.01 rad (lift: +0.01 m)
   and watch WHICH joint moves. Write down the physical joint for every slot of both
   controllers. Stop at the first surprise: a wrong split moves another joint.
4. **Sign.** For each slot, jog + and check RViz moves the same way as the robot. Opposite
   means `hw_to_model` = -1 for that slot.
5. **Write the file** and point the stack at it, dropping the bring-up override:

   ```json
   {"hw_to_model": [1, 1, 1, 1,  1, 1, 1, 1, 1, 1, 1,  1, 1, 1, 1, 1, 1, 1],
    "model_zero":  [0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0],
    "robot0": [4, 5, 6, 7, 8, 9, 10, 1, 0],
    "robot1": [11, 12, 13, 14, 15, 16, 17, 2, 3],
    "measured": "2026-..-.. <who>, <how>"}
   ```

   `export TOPSTAR_H1_V2_CALIB=~/h1_v2_calib.json` (and unset `TOPSTAR_H1_V2_HARDWARE`).
   The node then logs "joint conventions from <file>" and the clip uses the real limits.
6. **FK check.** Put both plates at a few poses and compare `GetArmFK` with a tape
   measurement of the plate positions from base_link; they should agree within a few mm.

The gains stay v1's until someone tunes them on v2.
