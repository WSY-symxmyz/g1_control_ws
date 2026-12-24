# g1_xr_teleop

`g1_xr_teleop` is the Meta Quest teleoperation package in `g1_control_ws`.
It receives WebXR controller poses through the vendored Unitree TeleVuer
server, solves dual-arm IK, maps controller sticks to locomotion velocity, and
uses only the public ROS 2 API provided by `g1_control_interface`.

Published topics:

- `/g1/command/arm_joints`
- `/g1/command/loco`

Subscribed topics:

- `/g1/state/arm`
- `/g1/state/controller_status`

This package never publishes directly to `/arm_sdk` or `/api/sport/request`.
Robot-specific command validation, arm rate limiting, FSM handling, and Unitree
DDS communication remain owned by `g1_control_interface`.

## Supported Configuration

The tested configuration is:

- Ubuntu 22.04 and ROS 2 Humble
- Meta Quest 3 with two controllers
- Unitree G1 23-DoF model, configured as `G1ARM5`
- PC wired interface on the G1 network
- PC Wi-Fi interface on the Quest/router network
- controller input mode and pass-through display mode

`G1ARM7` model construction and offline IK tests are supported, but must be
validated on matching hardware before motion is enabled.

The package vendors the Unitree files needed at runtime:

- TeleVuer Python source
- G1 23-DoF and 29-DoF URDF/MJCF files and meshes
- the Unitree CasADi IK source as a reference backend
- the Unitree weighted moving filter

The package does not depend on the top-level `xr_teleoperate` checkout after it
has been installed. Dexterous-hand retargeting is not included yet.

## Install

### System prerequisites

The parent `unitree_ros2` checkout, ROS 2 Humble, `cyclonedds_ws`, `example`,
and `g1_control_ws` must already be present. Install the standard Python venv
and certificate tools if needed:

```bash
sudo apt update
sudo apt install python3-venv openssl
```

### Python virtual environment

Use a venv with access to the system ROS Python packages. This avoids changing
Ubuntu's system Python while still allowing `rclpy` to be imported:

```bash
python3 -m venv --system-site-packages ~/.venvs/g1_xr_teleop
source ~/.venvs/g1_xr_teleop/bin/activate
export PYTHONNOUSERSITE=1
python3 -m pip install --upgrade pip "setuptools<80"
```

Install the versions used by the tested environment:

```bash
python3 -m pip install \
  "mujoco==3.3.7" \
  "numpy==2.2.6" \
  "scipy==1.15.3" \
  "pin==3.3.1" \
  "vuer[all]==0.0.60" \
  "params-proto==2.13.2" \
  "opencv-python==5.0.0.93" \
  "logging-mp==0.2.2"
```

`params-proto==2.13.2` is important because Vuer 0.0.60 uses an API removed in
params-proto 3.x. The native IK uses ordinary Pinocchio and SciPy; it does not
require `pinocchio.casadi`, CasADi, or Meshcat.

Verify the environment:

```bash
python3 -m pip check
python3 - <<'PY'
import cv2
import numpy
import pinocchio
import rclpy
import scipy
from vuer import Vuer

print("rclpy: OK")
print("numpy:", numpy.__version__)
print("scipy:", scipy.__version__)
print("pinocchio:", pinocchio.__version__)
print("opencv:", cv2.__version__)
print("Vuer: OK")
PY
```

Every terminal that launches this package must activate the same venv before
sourcing the ROS workspace:

```bash
source ~/.venvs/g1_xr_teleop/bin/activate
export PYTHONNOUSERSITE=1
source ~/unitree_ros2/setup.sh
```

### HTTPS certificate

WebXR requires an HTTPS/WSS endpoint. Generate a Quest-compatible self-signed
certificate in the location automatically checked by the vendored TeleVuer:

```bash
mkdir -p ~/.config/xr_teleoperate
openssl req -x509 -nodes -days 365 -newkey rsa:2048 \
  -keyout ~/.config/xr_teleoperate/key.pem \
  -out ~/.config/xr_teleoperate/cert.pem \
  -subj "/CN=g1-xr-teleop"
chmod 600 ~/.config/xr_teleoperate/key.pem
```

The alternative lookup method is to export absolute paths:

```bash
export XR_TELEOP_CERT="$HOME/.config/xr_teleoperate/cert.pem"
export XR_TELEOP_KEY="$HOME/.config/xr_teleoperate/key.pem"
```

Allow the TeleVuer port if UFW is active:

```bash
sudo ufw allow 8012/tcp
```

## Network Setup

The PC must communicate with two IP subnets at the same time. A typical tested
layout is:

```text
G1 robot ---- Ethernet ---- router / G1 wired network
PC wired ---- Ethernet ---- router / G1 wired network
PC Wi-Fi ---- Wi-Fi ------- router Wi-Fi / normal LAN
Quest 3 ----- Wi-Fi ------- same Wi-Fi/LAN as PC Wi-Fi
```

Configure the PC wired interface for G1 and do not give it a default gateway:

```text
address: 192.168.123.160/24
gateway: empty
DNS: empty
```

Configure PC Wi-Fi with router DHCP. Example addresses are:

```text
PC Wi-Fi: 192.168.0.128/24
Quest 3:  192.168.0.160/24
gateway:  192.168.0.1
```

The exact final octets may change. Determine the current PC Wi-Fi address with:

```bash
ip -br addr
ip route
```

The expected routes have this shape:

```text
default via 192.168.0.1 dev wlp...
192.168.0.0/24 dev wlp... src 192.168.0.128
192.168.123.0/24 dev enp... src 192.168.123.160
```

The Quest URL always uses the PC Wi-Fi address, not the Quest address and not
the PC wired G1 address. For the example above:

```text
https://192.168.0.128:8012/?ws=wss://192.168.0.128:8012
```

PC Ethernet and Quest Wi-Fi do not need to be on the same subnet. PC Wi-Fi and
Quest Wi-Fi do need to be mutually reachable; guest Wi-Fi/client isolation must
be disabled.

## Build

Build with the active venv interpreter so the installed ROS console script can
import the venv-only Pinocchio installation:

```bash
cd ~/unitree_ros2
source ~/.venvs/g1_xr_teleop/bin/activate
export PYTHONNOUSERSITE=1
source ./setup.sh
cd g1_control_ws
python3 /usr/bin/colcon build --packages-up-to g1_xr_teleop
source install/setup.bash
```

Confirm the interpreter path:

```bash
head -n 1 install/g1_xr_teleop/lib/g1_xr_teleop/xr_teleop_node
```

It should point to `~/.venvs/g1_xr_teleop/bin/python3`.

Run the tests and offline IK benchmark:

```bash
python3 /usr/bin/colcon test --packages-select g1_xr_teleop
python3 /usr/bin/colcon test-result --test-result-base build/g1_xr_teleop
ros2 run g1_xr_teleop ik_offline_check \
  --arm-model G1ARM5 --samples 200 --rate-hz 30
```

## Start Quest XR

1. Activate the venv and source `~/unitree_ros2/setup.sh`.
2. Launch with `enable_xr:=true`; keep `simulation:=true` for a first deployment.
3. Check that the current process owns port 8012:

   ```bash
   ss -ltnp | grep 8012
   curl -k https://127.0.0.1:8012
   curl -k https://<pc-wifi-ip>:8012
   ```

4. Put on the Quest, connect it to the router Wi-Fi, and open Meta Quest
   Browser.
5. Open `https://<pc-wifi-ip>:8012/?ws=wss://<pc-wifi-ip>:8012`.
6. Accept the self-signed certificate warning, select `Virtual Reality`, and
   grant the requested WebXR/controller permissions.
7. Keep both controllers inside the tracking volume.

If the local page opens but no XR events arrive, try the alternate Unitree
front end:

```text
https://vuer.ai?ws=wss://<pc-wifi-ip>:8012
```

If port 8012 still responds after the launch process was stopped, identify the
old owner with `ss -ltnp | grep 8012` and stop that stale process before
restarting.

## Run

Follow the [MuJoCo startup instructions](../../README.md#mujoco-and-quest).
The default launch starts a simulator with isolated topics under `/g1_sim`.
The unprefixed topics listed above apply to hardware only. The simulation
launch overrides the XR timer to 60 Hz and the IK output step to 0.16 rad.
Hardware retains the original 30 Hz and 0.10 rad defaults.

## Launch Arguments

`g1_xr_teleop.launch.py` exposes the following command-line arguments:

| Argument | Default | Purpose |
| --- | --- | --- |
| `config_file` | installed YAML | Select a complete parameter file. |
| `simulation` | `true` | MuJoCo. False enables hardware topics. |
| `urdf_model` | `both` | both, left, right, mfc_only, stock, dex1 |
| `sim_viewer` | `true` | Display the PC viewer. |
| `xr_backend` | `webxr` | webxr, native (original APK), passthrough (G1 Quest Reader over ADB) or udp (G1 Quest Reader 2.0, direct). All but webxr require simulation and controllers. |
| `pose_frame` | `auto` | world uses independent poses in a frozen operator frame. head keeps the original coupled mapping. auto is world for udp and for passthrough in absolute mode. |
| `udp_port` | `47110` | Port for the udp backend. |
| `collision_guard` | `true` | Simulation. Keep the arms 22 mm from the body and each other. |
| `ik_rotation_weight` | `0.0` | 0 uses 0.1 in simulation and the model value (0.5 for G1ARM5) on hardware. Set 0.5 to reproduce runs before this change. |
| `xr_transport` | `usb` | USB or wifi ADB transport for native input. |
| `quest_serial` | empty | Optional USB serial. Required connected IP:port for Wi-Fi. |
| `sim_tracking` | `velocity` | Simulation only. Choose baseline, interpolated or velocity. |
| `sim_joint_speed` | `4.0` | Joint reference speed limit in rad/s. |
| `gravity_compensation` | `auto` | auto, true, false. Auto enables simulation compensation only. |
| `gravity_reference` | `actual` | actual or target |
| `gravity_scale` | `1.0` | Multiplier from 0 to 1. |
| `enable_xr` | `false` | Start the vendored TeleVuer WebXR server. |
| `enable_ik` | `false` | Construct and run dual-arm IK. |
| `ik_backend` | `native_optimization` | Select `native_optimization` or the optional `unitree_casadi` reference backend. |
| `enable_arm` | `true` | Enable arm target generation/publication. |
| `enable_loco` | `true` | Enable locomotion target generation/publication. |
| `arm_model` | `G1ARM5` | Select `G1ARM5` or `G1ARM7`. Must match `g1_control_interface`. |
| `arm_tracking_mode` | `auto` | relative clutch, absolute mapping, or auto (absolute for udp, else relative). |
| `print_debug` | `false` | Print detailed one-Hz XR, IK, and measured tracking diagnostics. |

Parameters that are normally tuned in `config/xr_teleop.yaml` include:

| Parameter | Purpose |
| --- | --- |
| `control_rate_hz` | ROS teleop update rate. |
| `input_mode` | `controller` or `hand`; controller is the tested mode. |
| `display_mode` | `pass-through`, `immersive`, or `ego`; pass-through is the tested mode. |
| `img_server_ip` | Image server address for modes that display a robot camera feed. It is not the Quest page address. |
| `require_deadman` | Keep `true` for operation. Setting it to `false` bypasses both squeeze gates and is intended only for controlled software tests. |
| `squeeze_threshold` | Analog grip value required to enable that controller side. |
| `max_abs_joint_step_rad` | Final safety-gate limit between measured and generated joint targets. |
| `ik_max_output_step_rad` | Uniform per-cycle IK output-vector limit. |
| `ik_filter_weights` | Newest-to-oldest weighted output smoothing coefficients. |
| `ik_max_position_error_m` | Reject raw IK candidates above this position error. |
| `ik_max_rotation_error_rad` | Reject raw IK candidates above this rotation error. |
| `loco_max_vx`, `loco_max_vy`, `loco_max_omega` | Maximum mapped walking velocities. |
| `loco_deadzone` | Thumbstick deadzone. |
| `xr_controller_command_timeout_sec` | Safety timeout for controller events. Both arm/loco gates close when no new event arrives within this interval. |
| `xr_stuck_timeout_sec` | Time without active XR events before reporting stale input. |

Changing source YAML requires rebuilding the package, or passing a different
file through `config_file:=/absolute/path/to/file.yaml`.

## Phase 8 simulation tracking

The interpolated and velocity profiles override the simulation IK filter weights
with [1.0], regularization with 0.001 and smoothness with 0.01. Smoothing in the
velocity profile runs at the physics rate. The default is unchanged for hardware.
The offline benchmark uses synthetic reachable TCP poses, without WebXR or DDS.

```bash
ros2 run g1_xr_teleop tracking_benchmark both
ros2 run g1_xr_teleop tracking_benchmark stock --case continuous quest --mode baseline velocity
```

See the [tracking report](../g1_mujoco_sim/TRACKING.md) for metrics and limitations.

## Controller Mapping

The two controller grip/squeeze inputs are independent safety gates:

| Input | Function while pressed |
| --- | --- |
| Left squeeze | Enables left wrist tracking, left-trigger gripper input, and left-stick `vx/vy`. |
| Right squeeze | Enables right wrist tracking, right-trigger gripper input, and right-stick `omega`. |
| Both squeezes | Enables both arms and complete locomotion control. |
| Right A button | Holds current measured arm positions and stops locomotion while held. |

With `enable_gripper:=true`, each squeeze enables its own trigger. Thumbstick press
values are received but currently have no command assignment.

Locomotion axes follow the Unitree convention used by this package:

```text
vx    = -left_stick_y * loco_max_vx
vy    = -left_stick_x * loco_max_vy
omega = -right_stick_x * loco_max_omega
```

Releasing one squeeze immediately zeros that side's locomotion contribution.
On the release edge, that arm's measured joint position is latched and remains
the fixed hold target until the squeeze is pressed again. Releasing both closes
the global safety gate and sends a locomotion stop plus an arm hold command.

The controller event stream is also part of the safety gate. If no new
`CONTROLLER_MOVE` event arrives within `xr_controller_command_timeout_sec`,
arm and locomotion gates close even when the cached squeeze and stick values are nonzero.
After events recover, each squeeze must be observed released once before that
side resumes arm or locomotion control. Grippers follow the separate behavior below.

## Dex1-1 grippers

From the XR venv and sourced workspace, preview the mapping with:

```bash
ros2 launch g1_xr_teleop g1_xr_teleop.launch.py enable_xr:=true enable_gripper:=true enable_arm:=false enable_loco:=false simulation:=true print_debug:=true
```

With fresh feedback and the same-side squeeze pressed, trigger release, half pull
and full pull request 5.40, 2.70 and 0 rad. The command advances at up to
0.90 rad/s and stays within 0.18 rad of feedback while tracking. Observed full-open
feedback was approximately 5.36 rad left and 5.32 rad right. Changing direction
is immediate and independent of endpoint tolerance.

Squeeze release, right A, invalid input or controller-event timeout keeps sending
the last bounded position target, preserving closing preload on contact. A fresh
pressed squeeze resumes tracking immediately. Grippers use their own feedback and
always require squeeze, even with the arm deadman disabled. Simulation publishes to isolated topics. Hardware uses `simulation:=false`.
If motor feedback expires, publishing for that side stops until fresh feedback
returns. Active hold requires continuous power, a running node and a working DDS
link. Grip force and retention under load must be verified for the object.

## Arm Tracking Modes

### `relative`

Each side captures its own XR wrist pose and measured robot wrist pose on that
side's squeeze rising edge. Subsequent XR SE(3) deltas are applied to that robot
anchor. Releasing only the left squeeze clears only the left anchor; the right
side can continue tracking, and vice versa.

This is the safest mode for initial testing because the capture cycle holds the
current measured joints and cannot request an immediate posture jump.
`arm_position_scale` and `arm_rotation_scale` apply only to this mode.

### `absolute`

TeleVuer converts OpenXR controller poses into the Unitree robot waist
convention, including the head-yaw and head-to-waist transforms. This mode sends
the resulting poses to IK with the Dex TCP local X half-turn applied on equipped sides, closely following the
official Unitree teleoperation mapping.

There are no relative anchors, but each squeeze rising edge still resets the IK
filter and holds the current joints for one cycle. Re-engaging at a very
different controller pose may then request a large motion, so absolute mode
must be checked in simulation before robot use.

With `pose_frame` world, absolute mode instead uses the operator frame frozen by
holding left X. See [direct UDP](../../README.md#quest-3-direct-udp-simulation-only).
In either frame a grip starts from the measured TCP pose and blends to the hand.
Beyond `takeover_max_distance_m` the arm approaches slowly in simulation, up to
`takeover_far_distance_m`. Otherwise the grip is refused until released.

## Debug Output

Detailed output is disabled by default. Enable it with `print_debug:=true`.
The one-Hz line includes:

- `enabled`: independent left/right squeeze decisions
- `gate`: raw squeeze, controller-stream health, and per-side re-arm state
- `tracking`: per-side mode, state, capture count, and last transition
- `arm_hold`: per-side release-edge hold latch and its fixed joint target
- `arm_target`: final joint target after IK limiting and inactive-side hold
- `ik.solver_*`: error of the raw optimizer candidate
- `ik.left/right_*`: error after IK output limiting and filtering
- `measured_pose_error`: FK error from measured robot joints to the current XR
  target, with position in meters and rotation-vector magnitude in radians
- controller buttons, wrist/head poses, locomotion command, XR event counters,
  and XR health

The three error layers answer different questions:

1. Small solver error but large filtered-output error indicates IK output
   limiting/filter lag.
2. Small filtered-output error but large measured error indicates robot or
   `g1_control_interface` tracking lag.
3. Large solver error indicates an unreachable or conflicting wrist pose,
   especially on the 5-DoF arm where arbitrary 6D poses cannot be matched
   exactly.

For controller-level arm tracking, also inspect:

```bash
ros2 topic echo /g1/debug/arm_command
```

Compare its measured, target, and commanded joint arrays.

## Safety and Known Limits

- Start with `simulation:=true`, then test arms with locomotion disabled.
- Use small arm motions and maintain clear space around the robot.
- `arm_model` must match the real robot and `g1_control_interface` launch.
- The two squeeze gates are operational controls, not a certified emergency
  stop. Keep access to the robot's physical emergency stop.
- Controller-event timeout is fail-closed. Keep
  `xr_controller_command_timeout_sec` comfortably above the normal event
  period but short enough to stop cached commands; the tested default is
  `0.25 s`.
- G1ARM5 has 5 DoF per arm and cannot match every wrist position and orientation
  simultaneously.
- Hand retargeting, episode recording, and policy-training data
  export are not implemented yet.
- Tracking speed and difficult-pose error require further measured-data tuning.

## Development Status

Historical validation stages for the earlier hardware baseline:

1. ROS package build and dry-run startup.
2. G1 state/status subscriptions and command interfaces.
3. Quest HTTPS/WebXR connection and controller data stability.
4. Stick mapping and real locomotion control.
5. Native optimization IK offline performance and rejection behavior.
6. Relative-clutch dry-run and real arm tracking.
7. Unitree-absolute dry-run and combined real arm/loco tracking.
8. Independent squeeze gating and measured pose-error diagnostics in software
   tests.

On 2026-11-18 the maintainer confirmed that the local code had been tested
and performed the required functions. Commit `b1a219f` captures that baseline.
See the [XR validation history](LOG_zh-CN.md) for the recorded test scope.

The next engineering phase is quantitative tracking analysis: record XR target,
IK output, interface commanded joints, and measured joints to isolate filter,
rate-limit, controller, and workspace contributions to speed and pose error.
