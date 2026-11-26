# Topstar ROS2 工作区

本仓库包含 Topstar 机器人与 ROS 2 / CycloneDDS 通信所需的接口包与示例节点。

支持两类机器人：

- H1：18 自由度轮式人形（上半身 + 四轮转向底盘），Python 实现
- H2：双足人形，C++ 实现

对应英文文档： [README.md](README.md)

H2 示例专项教程： [H2_EXAMPLES_TUTORIAL.zh-CN.md](docs/H2_EXAMPLES_TUTORIAL.zh-CN.md)

## 仓库结构

```text
topstar_ros2/
├── cyclonedds_ws/          # ROS2 接口包（H1/H2 共用）
│   └── src/topstar/
│       ├── topstar_hg/     # 底层消息定义
│       └── topstar_api/    # API 请求/响应消息定义
├── example/
│   ├── src/                # topstar_ros2_example（H1 Python 节点 + mujoco_ros2_bridge）
│   ├── isaac_bridge/       # H1 的 Isaac Sim ↔ ROS2 桥接脚本
│   ├── build_h1.sh         # 仅构建 H1 包
│   ├── h1_tune_env.sh      # H1 增益/调参环境变量
│   ├── h2_motor_plot.py    # H2 电机关节可视化
│   ├── run_motor_plot.sh   # 运行 H2 可视化并自动设置环境
│   ├── test_jog_commands.sh
│   └── test_steering_stability.sh
├── setup.sh                # 实机网络（用户自建，不入库）
├── setup_local.sh          # 本机回环（lo）仿真
├── setup_default.sh        # ROS2 + CycloneDDS（不强制网卡）
├── sync_to_jqr.sh          # 同步仓库到远端机器（jqr@192.168.1.30）
└── zip_redeploy.sh         # 打包可重部署归档
```

`cyclonedds_ws` 与 `example` 下的生成目录（`build/`、`install/`、`log/`）可删除后重建。

## 依赖

通用依赖：

- Ubuntu 22.04
- ROS 2 Humble
- CycloneDDS RMW：`rmw_cyclonedds_cpp`

```bash
sudo apt update
sudo apt install \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosidl-generator-dds-idl \
  libyaml-cpp-dev
```

H1（Python，系统 Python 3.10）常见依赖：

- `mujoco`：MuJoCo 后端
- `numpy`：基础数值库
- `scipy >= 1.11`：xapi/硬件后端
- `pyzmq`：Isaac Sim 后端
- `atomics`、`waiting`：xapi 硬件后端
- `xapi`：厂商 wheel 包
- `PySide6`：上半身 jog GUI

> ROS2 Humble 默认使用 `/usr/bin/python3`（3.10.12）。通常直接使用系统 `pip3` 安装。

H2（C++）：除通用依赖外，通常无需额外系统包。

---

## 构建接口包

先构建共享消息包（构建 H1/H2 前都需要）：

```bash
source ~/topstar_ros2/setup.sh
cd ~/topstar_ros2/cyclonedds_ws
colcon build
```

---

## 环境脚本

| 脚本 | DDS 网卡 | 用途 |
|---|---|---|
| `setup.sh` | `eno1`（以太网） | 实机网络 |
| `setup_local.sh` | `lo`（回环） | 本地仿真 |
| `setup_default.sh` | 不指定 | 由 CycloneDDS 自动选择 |

推荐使用方式：

- 连实机：`source ~/topstar_ros2/setup.sh`
- 本地仿真测试：`source ~/topstar_ros2/setup_local.sh`
- 包构建完成后，只需 source 上面其中一个脚本即可。
  不需要再额外执行 `source /opt/ros/...` 或 `source .../install/setup.bash`。

实机联网脚本（`setup.sh`、`setup_wired.sh` 等）中的网卡名、机器人 IP 和
`ROS_DOMAIN_ID` 均依赖各自的机器与网络环境，因此**不纳入 git 管理**。
请参照 [`docs/ROBOT_NETWORK_SETUP.md`](docs/ROBOT_NETWORK_SETUP.md) 中的模板
自行创建；仓库仅自带与环境无关的 `setup_local.sh` 和 `setup_default.sh`。

---

## H1 机器人

### 构建

```bash
source ~/topstar_ros2/setup_local.sh   # 实机可改为 setup.sh
cd ~/topstar_ros2/example
bash build_h1.sh
```

### 快速启动

```bash
# MuJoCo（默认）
ros2 launch topstar_ros2_example h1_sim.launch.py viewer:=true

# MuJoCo 无界面
ros2 launch topstar_ros2_example h1_sim.launch.py

# Isaac Sim 后端
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=isaac

# 硬件（xapi）后端
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi

# 上半身 jog GUI（另开终端）
ros2 run topstar_ros2_example h1_upper_body_jog

# 驱动 + 挥臂示例
ros2 run topstar_ros2_example h1_drive_example

# 发送单次底盘速度
ros2 run topstar_ros2_example h1_send_velocity
```

### H1 主要可执行程序

| 可执行程序 | 说明 |
|---|---|
| `h1_ros2_node` | ROS2 桥接节点（ROS2 话题 ↔ 后端） |
| `h1_drive_example` | 驱动 + 挥臂示例 |
| `h1_send_velocity` | 简易底盘速度发送 |
| `h1_upper_body_jog` | PySide6 上半身关节手动调节 GUI |

### H1 关键话题

| Topic | Type | 方向 | 说明 |
|---|---|---|---|
| `/h1/lowcmd` | `topstar_hg/LowCmd` | 订阅 | 上半身 18 关节位置命令 |
| `/h1/base_cmd` | `geometry_msgs/Twist` | 订阅 | 底盘速度命令（`vx`、`vy`、`omega`） |
| `/h1/lowstate` | `topstar_hg/LowState` | 发布 | 关节 + IMU 状态 |
| `/gpio/state` | `topstar_hg/GpioState` | 发布 | DI[16] + DO[16] 回读，与 `/lowstate` 同频 |
| `/api/arm/request` | `topstar_api/Request` | 订阅 | 机械臂 API 请求 |
| `/api/arm/response` | `topstar_api/Response` | 发布 | 机械臂 API 响应 |

可通过启动参数调整状态发布频率：`state_hz:=100`。

### H1 ROS2 服务

| 服务 | 类型 | 说明 |
|---|---|---|
| `/get_arm_fk` | `topstar_hg/GetArmFK` | 正运动学 —— 关节角 → 末端位姿 |
| `/get_arm_ik` | `topstar_hg/GetArmIK` | 逆运动学 —— 末端位姿 → 关节角 |
| `/gpio/set_do` | `topstar_hg/SetDO` | 设置单个数字输出；阻塞直至回读确认（见 [H1 GPIO](#h1-gpio数字量-io)） |

两个服务默认在 **`Robot_Body_Rotation_Link` 坐标系**（躯干上半身，两臂安装点的父坐标系）
下表达笛卡尔位姿。该坐标系与 TORSO_LIFT、TORSO_PITCH 关节角无关 —— 无论躯干处于何种状态，
臂安装点变换都是静态的。

若需改为在 **`base_link`** 坐标系下获取（或指定目标）位姿，可在请求中附带当前的
`torso_lift` / `torso_pitch`（H1 硬件约定）。节点会依据 URDF 关节原点，将
`base_link → Robot_Body_Movement_Link（TORSO_LIFT，移动关节）→ Robot_Body_Rotation_Link
（TORSO_PITCH，转动关节）` 这一链条组合起来，把躯干状态折算进变换矩阵。

**参考坐标系几何关系**（取自 URDF 关节原点，躯干零位时）：

| | 平移 (m) | 旋转 |
|---|---|---|
| Body → 右臂安装点 | `[-0.015, 0.5643, +0.1205]` | 单位阵 |
| Body → 左臂安装点 | `[-0.015, 0.5643, −0.1205]` | `Rx(π)·Rz(π)` = `diag(−1,+1,−1)` |

**`GetArmFK` 请求 / 响应：**

```
string arm              # "right" 或 "left"
float64[7] joint_angles # 手臂关节角，H1 硬件约定（rad），硬件索引 4–10 / 11–17
float64 torso_lift      # TORSO_LIFT，H1 硬件约定（m），硬件索引 0；默认 0.0
float64 torso_pitch     # TORSO_PITCH，H1 硬件约定（rad），硬件索引 1；默认 0.0
---
bool success
float64[16] transform            # 行主序 4×4，末端在 Robot_Body_Rotation_Link 坐标系下的位姿
float64[16] transform_base_link  # 行主序 4×4，末端在 base_link 坐标系下的位姿（已折算 torso_lift/torso_pitch）
string message
```

**`GetArmIK` 请求 / 响应：**

```
string arm               # "right" 或 "left"
float64[16] transform    # 期望末端位姿，Robot_Body_Rotation_Link 坐标系，行主序 4×4
float64[16] transform_base_link # 期望末端位姿，base_link 坐标系，行主序 4×4；仅当 use_base_link_frame=true 时生效
bool use_base_link_frame # 为 true 时使用 transform_base_link，而非 transform
float64 torso_lift       # TORSO_LIFT，H1 硬件约定（m）；仅当 use_base_link_frame=true 时使用
float64 torso_pitch      # TORSO_PITCH，H1 硬件约定（rad）；仅当 use_base_link_frame=true 时使用
string method            # "placo"（默认，优先）或 "iiwa_ik"
float64[7] seed_joints   # 可选的初始关节猜测值，H1 硬件约定（rad）
bool use_seed
---
bool success
float64[7] joint_angles # 求解结果，H1 硬件约定（rad）
float64 error_norm      # 解算位置在欧氏距离下的误差（m）
string message
```

**关节顺序**（两个服务均为 7 个元素）：

| 数组下标 | H1 硬件槽位 | 关节名称 |
|---|---|---|
| 0 | 4（右）/ 11（左） | shoulder base |
| 1 | 5 / 12 | shoulder |
| 2 | 6 / 13 | elbow yaw |
| 3 | 7 / 14 | elbow |
| 4 | 8 / 15 | wrist yaw |
| 5 | 9 / 16 | wrist pitch |
| 6 | 10 / 17 | wrist roll |

**IK 求解器：**

| `method` | 后端 | 说明 |
|---|---|---|
| `"placo"` | placo 优化求解器 | 优先使用；需 `sudo pip3 install placo` |
| `"iiwa_ik"` | 阻尼最小二乘（IIWAIK） | 纯 numpy 实现，始终可用 |

若请求的求解器不可用，节点会回退到已成功加载的求解器，并在 `response.message`
中报告实际使用的方法。

**演示与往返测试**（需节点已运行）：

```bash
# 针对运行中节点的在线测试（placo）
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py

# 使用 IIWAIK 求解器的在线测试
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py --method iiwa_ik

# 纯几何测试 —— 无需 ROS2 节点
python3 ~/topstar_ros2/example/h1_fk_ik_demo.py --dry-run
```

### H1 GPIO（数字量 I/O）

DI/DO 以统一的 16 通道逻辑编号对外暴露，底层拆分到两台 xapi 机械臂控制器，
硬件映射对 ROS2 调用方不可见：

| 逻辑地址 | 硬件 | 本地地址 |
|---|---|---|
| 0–7 | robot1（左臂） | 0–7 |
| 8–15 | robot0（右臂） | 0–7 |

**`SetDO` 服务**（`/gpio/set_do`，`topstar_hg/srv/SetDO`）：

```
uint8 addr    # 逻辑地址 0-15（0-7 左臂，8-15 右臂）
bool state
---
bool success
string message
```

服务会**阻塞等待 DO 回读确认到达目标状态**（实机典型延迟约 0.1 s，超时 0.5 s）。
`success=True` 表示输出已实际置位并经回读验证，而不仅是命令已入队 —— 这等效于
xapi 的 `wait_set_do_done()`，但不会阻塞 50 Hz 伺服控制循环。超时则返回
`success=False` 并附带诊断信息。该服务运行在独立回调组（多线程执行器）中，
等待期间不影响 `/lowstate` 发布和命令订阅。

**`GpioState` 消息**（`/gpio/state`）：

| 字段 | 类型 | 说明 |
|---|---|---|
| `di` | `bool[16]` | 数字输入回读，逻辑地址 0–15 |
| `do_state` | `bool[16]` | 数字输出回读，逻辑地址 0–15 |
| `tick` | `uint32` | 单调递增发布计数 |

**命令行示例**（需节点已运行）：

```bash
# 置位 / 复位 DO3
ros2 service call /gpio/set_do topstar_hg/srv/SetDO "{addr: 3, state: true}"
ros2 service call /gpio/set_do topstar_hg/srv/SetDO "{addr: 3, state: false}"

# 观察 DI/DO 回读
ros2 topic echo /gpio/state
```

**功能测试：**

```bash
# Mock 后端测试，无需 ROS2
python3 ~/topstar_ros2/example/test_h1_gpio.py --dry-run

# 针对运行中节点的在线测试（/gpio/set_do + /gpio/state）
python3 ~/topstar_ros2/example/test_h1_gpio.py
```

### H1 后端

| 后端 | `backend:=` | 要求 | 场景 |
|---|---|---|---|
| MuJoCo | `mujoco`（默认） | 存在 `~/topstar_mujoco/simulate_python` | 物理仿真 |
| Isaac Sim | `isaac` | Isaac Sim 运行中 + `pyzmq` | 高保真渲染仿真 |
| 硬件 | `xapi` | 厂商 `xapi` wheel + 实机连接 | 实机运行 |

可覆盖 MuJoCo 路径：

```bash
ros2 launch topstar_ros2_example h1_sim.launch.py sim_path:=/other/path
# 或
export TOPSTAR_SIM_PATH=/other/path
```

### H1 硬件后端（xapi）

```bash
pip3 install ~/topstar_ros2/xapi-3.3.8-cp310-cp310-linux_x86_64.whl
```

可选机械臂参数：

```bash
export TOPSTAR_H1_UPPER_BODY_CFG='{"max_speed": 0.5}'
```

### H1 调参

`h1_tune_env.sh` 提供常用增益和安全参数环境变量。先 source 再启动：

```bash
source ~/topstar_ros2/example/h1_tune_env.sh
ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi
```

### H1 Isaac Sim 桥接

在 Isaac Sim 机器上启动：

```bash
bash ~/topstar_ros2/example/isaac_bridge/launch_h1_bridge.sh
bash ~/topstar_ros2/example/isaac_bridge/launch_h1_bridge.sh --headless
```

桥接话题：`/h1/lowstate`（发布）、`/h1/lowcmd`（订阅）、`/h1/base_cmd`（订阅）。

同步到远端：

```bash
bash ~/topstar_ros2/sync_to_jqr.sh
bash ~/topstar_ros2/sync_to_jqr.sh user@other-host
```

脚本会排除构建产物，并在远端重新生成 `h1_abs.urdf`。

### H1 v2（TEW020-900-DD-S）

H1 v2 沿用 v1 的 18 槽位布局（躯干升降 + 俯仰、头部偏航 + 点头、两条 7 关节手臂），
因此 `/lowcmd`、`/lowstate`、夹爪话题和 FK/IK 服务的格式不变。用一个开关选择机型：

```bash
export TOPSTAR_H1_VARIANT=v2      # v1（默认）| v2
```

或在 launch 文件上传 `variant:=v2`，它会为其进程设置该变量并覆盖已导出的值。未设置或为 `v1` 时，一切与之前相同。

**尚未在 v2 实机上运行。** v2 每个槽位的方向、零点、xapi 控制器分配和增益都是**假设值**
（hw == URDF，沿用 v1 的分配与增益），直到下述上电标定测量为止。

型号开关影响的内容（`topstar_h1/h1_variant.py`，每个型号一张表：关节名、hw → 模型的方向与零点、限位、
每个 xapi 控制器负责的 9 个槽位、默认 KP / KD）：

| 部分 | v2 上 |
|---|---|
| `h1_ros2_node` FK / IK | 在完整 v2 URDF 上用 placo（`kinematics_v2.py`） |
| `backend:=mujoco` | 由 `h1_v2.urdf` 生成的仅手臂替身：固定底座、无重力、无碰撞；`viewer:=true` 显示网格（`backends/mujoco.py`，网格由 `mesh_reduce.py` 简化，缓存在 `~/.cache/topstar_h1/meshes`） |
| `backend:=xapi` | 除非 `TOPSTAR_H1_V2_CALIB` 指向实测标定 JSON，或为上电标定设置 `TOPSTAR_H1_V2_HARDWARE=1`，否则拒绝运行 |
| `backend:=isaac` | 未移植：仍为 v1 模型 |
| `h1_upper_body` / `mock_xapi` | v2 的限位与控制器分配；未实测前，读数超出假设限位时放宽限位，而不是把关节驱动回去 |
| `h1_upper_body_jog` | v2 关节名；启动步长 0.01；标题显示 "v2 conventions ASSUMED"；保存的点位带型号标记（v2 上拒绝 v1 文件，反之亦然） |
| `h1_display.launch.py` | 任一型号的 RViz + TF（默认 v2），数据来自静态姿态或 `/lowstate`（`h1_joint_state_bridge`） |

```bash
# 在 MuJoCo 替身上运行 v2，无界面或带查看器
ros2 launch topstar_ros2_example h1_sim.launch.py variant:=v2
ros2 launch topstar_ros2_example h1_sim.launch.py viewer:=true variant:=v2
# v2 的点动面板与 RViz
TOPSTAR_H1_VARIANT=v2 ros2 run topstar_ros2_example h1_upper_body_jog
ros2 launch topstar_ros2_example h1_display.launch.py                    # v2，零位
ros2 launch topstar_ros2_example h1_display.launch.py source:=lowstate   # 跟随 /lowstate
ros2 launch topstar_ros2_example h1_display.launch.py variant:=v1
# 测试（无需 ROS）
cd example/src/src/h1/topstar_h1 && python3 -m unittest test_h1_variant test_kinematics_v2
```

`viewer:=true` 的模型由 `topstar_mujoco`（`simulate_python/topstar_mujoco.py`）构建，需要其 v2 改动：
在 `TOPSTAR_H1_VARIANT=v2` 时调用 `build_v2_model(visual=True)`。

**实机上电标定**（完整流程和标定模板见
[docs/H1_UPPER_BODY_JOINT_MAPPING.md](docs/H1_UPPER_BODY_JOINT_MAPPING.md) 的
"H1 v2 bring-up: measuring the joint conventions" 一节）：

```bash
TOPSTAR_H1_V2_HARDWARE=1 ros2 launch topstar_ros2_example h1_sim.launch.py backend:=xapi variant:=v2
ros2 launch topstar_ros2_example h1_display.launch.py source:=lowstate
TOPSTAR_H1_VARIANT=v2 ros2 run topstar_ros2_example h1_upper_body_jog
```

对照 RViz 检查零位；以 0.01 步长逐个槽位点动，确定每个控制器槽位驱动哪个关节，再确定方向；写出标定 JSON 并设置
`TOPSTAR_H1_V2_CALIB`；用卷尺核对 FK。务必有人守在急停旁：控制器分配错误时，动的会是另一个关节。

模型位于 `example/src/urdf/h1_v2/`：`h1_v2.urdf` 由厂商 SolidWorks 导出**生成**，重新导出后运行
`python3 -I import_vendor_urdf.py <导出目录>`，不要手工编辑；`topstar_h1/joint_defs_v2.py` 定义槽位到 v2 关节名、
限位与增益的映射。

### H1 Arm API

沿用 `topstar_api` 的 request/response 封装：

- 请求话题：`/api/arm/request`
- 响应话题：`/api/arm/response`
- 通过 `header.identity.id` 匹配请求与响应

当前常用 `api_id`：

- `1001`：`move_joints_timed`，在给定时间内移动 18 个上半身关节

请求 `parameter` JSON 示例：

```json
{ "joints": [<float> x 18], "duration": <float> }
```

响应码：`0` 成功，`1001` 参数错误，`1002` 内部错误。

---

## H2 机器人

### 构建

```bash
source ~/topstar_ros2/setup.sh
cd ~/topstar_ros2/example
colcon build --packages-select topstar_ros2_h2_example
# 或
colcon build
```

### H2 主要可执行程序

| 可执行程序 | 包名 | 说明 |
|---|---|---|
| `read_low_state_hg` | `topstar_ros2_h2_example` | 读取并打印底层状态 |
| `h2_low_level_example` | `topstar_ros2_h2_example` | 低层电机控制示例 |
| `h2_ankle_swing_example` | `topstar_ros2_h2_example` | 踝关节摆动示例 |
| `h2_joint_oscillation_example` | `topstar_ros2_h2_example` | 关节振荡示例 |
| `h2_arm_sdk_dds_example` | `topstar_ros2_h2_example` | 机械臂 SDK DDS 示例 |
| `h2_arm_action_example` | `topstar_ros2_h2_example` | 机械臂动作示例 |
| `h2_loco_client_example` | `topstar_ros2_h2_example` | 运动客户端示例 |
| `h2_ls_hand_example` | `topstar_ros2_h2_example` | LS 手部控制示例 |
| `mujoco_ros2_bridge` | `topstar_ros2_example` | MuJoCo 数字孪生/运动镜像桥 |

运行示例：

```bash
cd ~/topstar_ros2/example
source ~/topstar_ros2/setup.sh
ros2 run topstar_ros2_h2_example h2_joint_oscillation_example
```

### H2 电机关节可视化

```bash
bash ~/topstar_ros2/example/run_motor_plot.sh
bash ~/topstar_ros2/example/run_motor_plot.sh --joints left_leg --mode torque
bash ~/topstar_ros2/example/run_motor_plot.sh --joints legs --cols 4 --window 15
```

### H2 DDS 话题

| Topic | Message | 方向 |
|---|---|---|
| `rt/lowstate` | `topstar_hg::msg::LowState` | Robot -> ROS2 |
| `rt/lowcmd` | `topstar_hg::msg::LowCmd` | ROS2 -> Robot |
| `rt/bms/state` | `topstar_hg::msg::BmsState` | Robot -> ROS2 |
| `rt/bms/cmd` | `topstar_hg::msg::BmsCmd` | ROS2 -> Robot |
| `rt/api/sport/request` | `topstar_api::msg::Request` | ROS2 -> Robot |
| `rt/api/sport/response` | `topstar_api::msg::Response` | Robot -> ROS2 |
| `rt/hand/left/cmd` | `topstar_hg::msg::HandCmd` | ROS2 -> Robot |
| `rt/hand/left/state` | `topstar_hg::msg::HandState` | Robot -> ROS2 |

### MuJoCo 桥接（mujoco_ros2_bridge）

满足以下条件时会随 `topstar_ros2_example` 自动构建：

- 存在 `~/topstar_mujoco/simulate/src/topstar_hg.c`
- CMake 能找到 CycloneDDS（ROS 2 Humble）

运行：

```bash
# 数字孪生：将实机 rt/lowcmd 转发到 MuJoCo
ros2 run topstar_ros2_example mujoco_ros2_bridge

# 运动镜像：同时把实机 lowstate 同步到 MuJoCo viewer
ros2 run topstar_ros2_example mujoco_ros2_bridge
~/topstar_mujoco/simulate/build/topstar_mujoco -n lo --lowstate
```

参数：

- `--robot_interface=IF`：默认 `eno1`（实机 DDS 网卡）
- `--sim_interface=IF`：默认 `lo`（MuJoCo DDS 网卡）

---

## 工具

### 可重部署归档（zip_redeploy.sh）

生成用于复制到另一台机器的干净归档：

```bash
bash ~/topstar_ros2/zip_redeploy.sh
bash ~/topstar_ros2/zip_redeploy.sh custom.zip
```

归档会按目标机器期望的兄弟目录结构打包：

- `topstar_ros2/`：源码、setup 脚本、CycloneDDS 消息工作区、example
- `topstar_mujoco/`：`simulate/`、`simulate_python/`、`topstar_robots/`
- `topstar_h2/h2_model/`：H2 mesh 与 URDF 输入

同时会排除构建/日志/缓存与 `__pycache__`。`topstar_h2/h2_model/urdf/h2_abs.urdf` 也会排除，因为它包含机器相关的绝对路径，需在目标机器重新生成。

默认会在 `~/topstar_ros2` 的同级目录查找 `~/topstar_mujoco` 和 `~/topstar_h2`，如有需要可覆盖：

```bash
TOPSTAR_MUJOCO_DIR=/path/to/topstar_mujoco \
TOPSTAR_H2_DIR=/path/to/topstar_h2 \
bash ~/topstar_ros2/zip_redeploy.sh
```

请将压缩包解压到目标机器的 `~` 下，保持三者同级。

附加行为：

- 如果 `topstar_mujoco/topstar_robots/h1` 中存在损坏的外部 mesh 软链接，脚本会优先尝试使用 `topstar_ros2/example/src/urdf/h1/meshes` 自动回填。
- 若关键依赖路径缺失，脚本会直接报错退出，避免产出“不完整但看似成功”的包。
