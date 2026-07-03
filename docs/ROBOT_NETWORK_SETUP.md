# Robot Network Setup

## Overview

The robot exposes ROS2 topics over a direct wired connection from Computer A to the
developer's workstation. The design follows the same pattern as Unitree robots: one
dedicated Ethernet port on Computer A, a fixed subnet, and a one-line environment
variable on the dev PC.

```
Dev PC                         Computer A
192.168.37.x  ── direct wire ──  192.168.37.10 (eno1)
```

| Machine | Role | Wired IP | WiFi IP |
|---|---|---|---|
| Computer A (Robot 1) | Motion control, ROS2 bridge | 192.168.37.10 (eno1) | 192.168.1.11 (wlp4s0) |
| Computer A (Robot 2) | Motion control, ROS2 bridge | 192.168.37.10 (eno1) | 192.168.1.12 (wlp4s0) |
| Dev PC | Development / monitoring | 192.168.37.x (static) | — |

Both robots share the same wired IP and are used exclusively (one at a time).

ROS2 domain IDs separate the two robots:

| Robot | `ROS_DOMAIN_ID` |
|---|---|
| Robot 1 | 1 |
| Robot 2 | 2 |

---

## Setting Up a New Dev PC

### 1. Assign a static IP

Set your wired interface to a static IP in the `192.168.37.x` range (any address from
`.20` to `.99` is free). Example using NetworkManager:

```bash
# Replace enp131s0 with your actual wired interface name (ip link show)
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual \
  ipv4.addresses 192.168.37.40/24
sudo nmcli connection up "Wired connection 1"
```

Verify connectivity:
```bash
ping 192.168.37.10   # should reach Computer A
```

### 2. Create your setup script

Create `~/topstar_ros2/setup_wired.sh` (Robot 2) and/or `setup_wired_r1.sh` (Robot 1):

```bash
# setup_wired.sh — Robot 2
#!/bin/bash
echo "Setup topstar ros2 environment"
source /opt/ros/humble/setup.bash
source $HOME/topstar_ros2/cyclonedds_ws/install/setup.bash
if [ -f "$HOME/topstar_ros2/example/install/setup.bash" ]; then
    source $HOME/topstar_ros2/example/install/setup.bash
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=2
# Replace enp131s0 with your wired interface name (ip link show)
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enp131s0" priority="default" multicast="default"/></Interfaces><MaxMessageSize>1438B</MaxMessageSize></General><Discovery><Peers><Peer Address="192.168.37.10"/></Peers></Discovery></Domain></CycloneDDS>'
timeout 5 ros2 daemon stop 2>/dev/null || true
```

Copy and change `ROS_DOMAIN_ID=1` for Robot 1 (`setup_wired_r1.sh`).

### 3. Use in each shell session

```bash
source ~/topstar_ros2/setup_wired.sh    # Robot 2
source ~/topstar_ros2/setup_wired_r1.sh # Robot 1
```

Verify:
```bash
ros2 topic list --no-daemon   # should show /lowstate, /lowcmd, etc.
```

To persist a default, add the `source` line to `~/.bashrc`.

---

## Computer A Configuration

### CycloneDDS

`/etc/cyclonedds/config.xml` (referenced by `CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml`
in the bridge service):

```xml
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces>
        <NetworkInterface name="eno1"/>
      </Interfaces>
      <MaxMessageSize>1438B</MaxMessageSize>
    </General>
  </Domain>
</CycloneDDS>
```

No peer list is needed — the dev PC initiates discovery by pointing its
`CYCLONEDDS_URI` at Computer A's IP. Computer A responds and bidirectional
discovery is established.

### Bridge Service

`topstar_bridge_v2.service` uses the CycloneDDS config above via the
`CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml` environment variable.
No `--network_interface` flag should be present on the `ExecStart` line.

To update the CycloneDDS config on Computer A:

```bash
# From dev PC — write new config then restart bridge
scp /path/to/config.xml test@192.168.37.10:/tmp/config_new.xml
ssh test@192.168.37.10 "echo '123456' | sudo -kS cp /tmp/config_new.xml /etc/cyclonedds/config.xml && \
  echo '123456' | sudo -kS systemctl restart topstar_bridge_v2.service"
```

---

## Troubleshooting

**`ros2 topic list` hangs or shows no topics**
Use `--no-daemon` to bypass the daemon:
```bash
ros2 topic list --no-daemon
```
If that works, kill any stale daemon: `ros2 daemon stop`, then retry normally.

**`!rclpy.ok()` error**
A stale daemon is running with the wrong DDS environment. Stop it and re-source:
```bash
ros2 daemon stop && sleep 1
source ~/topstar_ros2/setup_wired.sh
```

**Bridge service fails to start or exits immediately**
Check the bridge log:
```bash
ssh test@192.168.37.10 'journalctl -u topstar_bridge_v2.service -n 30 --no-pager'
```
Common cause: `eno1: does not match an available interface` — the Ethernet cable
is not plugged into Computer A. The bridge requires a live `eno1` to start.

**`ping 192.168.37.10` fails**
- Check the cable is connected
- Check the dev PC's static IP is in `192.168.37.x/24` (`ip addr show`)
- Check Computer A is powered on

**Topics visible but data stops after a while**
Likely a transient link interruption caused DDS heartbeat timeouts. Re-source the
setup script (stops the daemon and resets DDS state):
```bash
source ~/topstar_ros2/setup_wired.sh
```

---

## Future: Multiple Dev PCs

When the internal Ethernet switch is installed inside the robot chassis, all dev
PCs share the same wired access port. The configuration above is unchanged —
each dev PC uses a different `192.168.37.x` static IP and the same setup script
(with their own interface name). No per-robot configuration changes required.

```
[Switch, always powered with robot]
  ├── Computer A eno1  (192.168.37.10)
  ├── Computer B eno1  (192.168.37.11, future)
  └── Chassis RJ45     → Dev PC(s) (192.168.37.20+)
```
