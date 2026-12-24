# G1 Control Workspace

`g1_control_ws` is a ROS 2 workspace that provides a unified control interface
for the Unitree G1 robot.

The goal of this workspace is to offer a safer and cleaner entry point for:

- upper-body joint control through the dedicated `arm_sdk` channel
- lower-body locomotion through the Unitree high-level locomotion API
- teleoperation, scripted testing, and future simulation or policy training

This workspace is designed to sit next to the original `unitree_ros2`
repository content and reuse the existing Unitree ROS 2 dependencies that are
already built in `cyclonedds_ws` and `example`.

## Installation in `unitree_ros2`

Clone this repository directly under the root of your existing
`unitree_ros2` workspace. The expected final path is:

```bash
~/unitree_ros2/g1_control_ws
```

For example:

```bash
cd ~/unitree_ros2
git clone https://github.com/<YOUR_GITHUB_USER>/<YOUR_REPOSITORY>.git g1_control_ws
```

Make sure the repository-level `setup.sh` sources this workspace after the
Unitree dependencies. Add the following block to `~/unitree_ros2/setup.sh` if it
is not already present:

```bash
# Load the unified G1 control workspace when it has been built.
if [ -f "$HOME/unitree_ros2/g1_control_ws/install/setup.bash" ]; then
  source "$HOME/unitree_ros2/g1_control_ws/install/setup.bash"
fi
```

The block is safe before the first build because it only sources
`g1_control_ws/install/setup.bash` when that file exists.

## Workspace Layout

The workspace currently contains five ROS 2 packages:

- `g1_control_msgs`
  - custom ROS 2 messages and services used by the unified control interface
- `g1_control_interface`
  - the runtime node, arm controller, locomotion controller, and launch/config
    files
- `g1_changer_description` supplies six 23-DoF models, TCPs and dynamics
- `g1_mujoco_sim` simulates the arms and grippers in free space
- `g1_xr_teleop`
  - Meta Quest WebXR input, dual-arm optimization IK, independent controller
    safety gates, and arm/locomotion teleoperation mapping

Important directories:

- `src/g1_control_msgs`
- `src/g1_control_interface`
- `src/g1_xr_teleop`
- `install/setup.bash`
- `src/g1_control_interface/config`
- `src/g1_control_interface/launch`

## Control Design

This workspace intentionally separates arm and locomotion control:

- **Arm control**
  - uses the dedicated `/arm_sdk` topic
  - consumes `/lowstate`
  - exposes named upper-body joints
  - provides a high-rate streaming interface for teleoperation or RL
  - provides a service-based queued interface for single position moves
  - performs command validation, joint-limit clamping, velocity limiting, and
    official-style arm_sdk release behavior
  - publishes `/arm_sdk` from a dedicated 50 Hz control thread so locomotion
    API calls or status reporting cannot block arm position control

- **Locomotion control**
  - uses the Unitree `/api/sport/request` and `/api/sport/response` interface
  - supports the locomotion mode based on `fsm_id = 500`
  - exposes velocity commands rather than low-level leg joint control
  - includes keepalive and timeout stop behavior
  - creates one persistent response subscription and matches replies by Unitree
    request identity, avoiding per-command DDS endpoint creation
  - checks FSM once after startup, requests `fsm_id=500` only when needed, and
    verifies the result before accepting velocity commands

This split is important for long-term reliability. In normal usage, the arm
should be controlled through `/arm_sdk`, while walking and turning should be
controlled through the high-level locomotion interface.

Arm control has two public command paths:

- `/g1/command/arm_joints` is the servo/streaming path. Use this for keyboard,
  joystick, RL teleoperation, or policies that send frequent small target
  updates. New commands replace the previous target immediately; they are not
  queued.
- `/g1/arm/set_pose` is the queued single-position path. Use this for larger
  absolute-position targets during testing or task-level scripted motion.
  Requests are executed in FIFO order.

Both paths are converted into absolute joint positions before publishing
`unitree_hg/msg/LowCmd` on `/arm_sdk`. The controller always limits the actual
published command step, so `/arm_sdk` does not receive sudden large position
jumps.

## Dependencies

Before using this workspace, make sure the following are available:

- ROS 2 Humble
- `cyclonedds_ws/install/setup.bash`
- the Unitree packages already used by this repository
  - `unitree_api`
  - `unitree_hg`

The repository-level `setup.sh` already sources the expected dependencies and,
when present, also sources:

- `example/install/setup.bash`
- `g1_control_ws/install/setup.bash`

## Build

Build the control interface and its dependencies from the `g1_control_ws` directory:

```bash
cd ~/unitree_ros2
source ./setup.sh
cd g1_control_ws
colcon build --packages-up-to g1_control_interface
```

`g1_xr_teleop` uses a dedicated Python venv for Pinocchio, SciPy, and Vuer.
When building that package, follow the [XR build instructions](src/g1_xr_teleop/README.md#build) and invoke colcon through
the active venv interpreter.

After a successful build:

```bash
source ~/unitree_ros2/g1_control_ws/install/setup.bash
```

For new terminals after the first successful build, it is enough to source the
repository-level setup file:

```bash
cd ~/unitree_ros2
source ./setup.sh
```

## MuJoCo and Quest

The default launch uses an isolated fixed-base simulation. No robot interface
or robot network is needed. Install the [XR dependencies](src/g1_xr_teleop/README.md#install)
and create the [Quest certificate](src/g1_xr_teleop/README.md#https-certificate) once.
Rebuild after changing the ArmJointCommand message, including any external consumers.

```bash
cd ~/unitree_ros2/g1_control_ws
source ~/.venvs/g1_xr_teleop/bin/activate
source ../setup.sh
python3 /usr/bin/colcon build --packages-up-to g1_control_interface g1_xr_teleop
source install/setup.bash
```

For each simulation terminal use the following setup. Keep the Quest and PC on
the same Wi-Fi network. Loopback applies only to ROS, WebXR uses HTTPS on 8012.

```bash
cd ~/unitree_ros2/g1_control_ws
source ~/.venvs/g1_xr_teleop/bin/activate
source ../setup.sh
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch g1_xr_teleop g1_xr_teleop.launch.py \
  simulation:=true urdf_model:=both arm_tracking_mode:=relative \
  enable_xr:=true enable_ik:=true enable_gripper:=true enable_loco:=false
```

On Quest open `https://<pc-wifi-ip>:8012/?ws=wss://<pc-wifi-ip>:8012` in the browser,
accept the local certificate and enter Virtual Reality. With both grips initially
released, press one grip to anchor that arm, then move slowly. Trigger controls
the corresponding gripper. Release to hold. Right A requests a hold. Use Ctrl+C
to exit. The MuJoCo view is on the PC. This setup does not stream simulated D405
video to the headset.

- `urdf_model` selects `both`, `left`, `right`, `mfc_only`, `stock` or `dex1`.
  The same URDF supplies IK, gravity, both TCP frames and MuJoCo. Only installed
  grippers are enabled. See the [model assumptions](src/g1_changer_description/README.md).
- `arm_tracking_mode` accepts `relative` and `absolute`. Use relative first.
- `sim_tracking:=velocity` is the Phase 8 simulation default. It interpolates
  waypoints over 17 physics steps and adds filtered velocity feedforward with a
  bounded lead. Use `interpolated` for the same simulation gains and IK settings
  without feedforward, or `baseline` for the earlier PD and IK settings.
  These profiles only affect simulation. The shared G1ARM5 IK solver also handles
  tiny nonzero initial joint readings near rest.
- `sim_viewer:=false` runs headless. `sim_joint_speed:=4.0` limits the joint
  reference in rad/s. Simulation uses a 60 Hz XR timer and 1 ms physics steps.
  The rate limit applies to the reference, not the measured motor speed.
- `gravity_compensation:=auto` enables gravity in simulation only.
  `gravity_reference:=actual` uses measured angles, `target` uses the rate-limited
  reference in simulation. `gravity_scale` is in [0, 1]. The simulator computes
  compensation once per physics step, including during a hold.
- All simulation topics use the `/g1_sim` prefix. Locomotion is disabled. Pelvis,
  legs and waist are fixed. The fingers are kinematically synchronized. Contact
  is disabled for free-space validation. No grasp forces, balance or gait are tested.
- `simulation:=false` routes commands to hardware topics and requires a separately
  started robot interface. Never start that interface in the simulation terminal.
  Hardware speed limits are unchanged. Optional hardware feedforward assumes upright
  posture and zero waist angle, with no grasped payload. It requires validation
  before use. Legacy `dry_run` launch arguments are rejected.

Run these offline checks with the same terminal setup, without the launch process.

```bash
ros2 run g1_mujoco_sim gravity_benchmark both
ros2 run g1_xr_teleop tracking_benchmark both
ros2 run g1_xr_teleop tracking_benchmark both --case quest --mode velocity --seed 7
ros2 run g1_xr_teleop mode_benchmark left --mode absolute relative
ros2 run g1_xr_teleop guard_benchmark left --seconds 35
ros2 run g1_xr_teleop tracking_map workspace --model left --out log/tracking_map
ros2 run g1_xr_teleop ik_offline_check --urdf-model both --samples 100 --rate-hz 60
python3 src/g1_xr_teleop/scripts/sim_smoke.py
```

The gravity benchmark intentionally keeps the Phase 7 baseline. The Phase 8
tracking benchmark compares actual TCP positions with the original path at
the same time. On `both`, RMS was 0.94 mm for the continuous path and 2.61 mm
for synthetic Quest input (seed 42). The latter had a 4.44 mm P95 and a
5.81 mm maximum. These are simulated values, without a live headset or network.

[Phase 8 methods and results](src/g1_mujoco_sim/TRACKING.md) ·
[Phase 7 gravity results](src/g1_mujoco_sim/RESULTS.md)

## Hardware arm teleoperation from Quest

**This moves the real robot.** Arms only, absolute mode, with an operator holding the
emergency stop. The arms avoid the body and each other using the model. Cables, covers
and surroundings are not checked. Use it only with the operator present.

```bash
./scripts/quest_robot.sh --check     # read-only checks, sends nothing
./scripts/quest_robot.sh --fake      # rehearse on a MuJoCo robot, same programs
./scripts/quest_robot.sh             # left model, normal speed, gripper off, asks for MOVE
./scripts/quest_robot.sh --speed slow     # 0.5 rad/s. normal is 1.0, fast is 1.5
./scripts/quest_robot.sh --gripper   # also commands the installed gripper
./scripts/quest_robot.sh --box first # optional small hand area. Default is none
./scripts/quest_robot.sh --wear head # headset over the eyes. Default is neck
./scripts/quest_robot.sh --gap 20    # larger distance to the body in mm. Default is 5
./scripts/quest_robot.sh --no-smooth # turn the joint friction compensation off
./scripts/quest_wear_setup.sh        # measure the neck position once. Needed for the default
```

Nothing is commanded until a grip engages. Lower the arms before Ctrl+C, because the
robot then returns them to its own pose. Logs go to `log/robot/`. Test changes first
against the MuJoCo robot with `python3 src/g1_xr_teleop/scripts/robot_smoke.py` in the
isolated simulation environment. `feature_smoke.py SCENARIO` in the same folder runs
one focused fault scenario. Without a scenario it lists them.

## Hardware launch

Start the unified control node:

```bash
cd ~/unitree_ros2
source ./setup.sh
ros2 launch g1_control_interface g1_control_interface.launch.py arm_model:=G1ARM5
```

If your robot uses the 7-DoF arm layout:

```bash
ros2 launch g1_control_interface g1_control_interface.launch.py arm_model:=G1ARM7
```

## Topics and Services

### Input Topics

- `/g1/command/arm_joints`
  - type: `g1_control_msgs/msg/ArmJointCommand`
- `/g1/command/loco`
  - type: `g1_control_msgs/msg/LocoCommand`

### Output Topics

- `/g1/state/arm`
  - type: `g1_control_msgs/msg/ArmJointState`
- `/g1/state/controller_status`
  - type: `g1_control_msgs/msg/ControllerStatus`
- `/g1/debug/arm_command`
  - type: `g1_control_msgs/msg/ArmCommandDebug`
  - publishes measured, target, and commanded arm positions for debugging

### Services

- `/g1/arm/set_pose`
  - type: `g1_control_msgs/srv/SetArmPose`
- `/g1/arm/stop`
  - type: `g1_control_msgs/srv/StopArm`
- `/g1/loco/set_mode`
  - type: `g1_control_msgs/srv/SetLocoMode`
- `/g1/loco/stop`
  - type: `g1_control_msgs/srv/StopLoco`

## Message and Service Summary

### `ArmJointCommand`

Used for streaming arm commands over a topic. This is the preferred interface
for teleoperation and RL.

Fields:

- `joint_names`
- `is_delta`
- `positions`
- `deltas`
- `velocities`
- `kp`
- `kd`
- `duration`
- `hold`
- `feedforward_torques` (optional Nm in joint order, empty clears the target).
  The hardware interface limits each value to ±10 Nm and changes it by at most
  40 Nm/s. After 150 ms without a fresh command the target returns to zero.

When `is_delta` is false, `positions` contains absolute joint targets. When
`is_delta` is true, `deltas` contains increments that are added to the current
servo target. Delta commands are clamped per command. Absolute streaming
commands are also clamped per command relative to the latest measured pose, or
to the last commanded pose if `/lowstate` is briefly stale. This keeps
teleoperation responsive without allowing a single large target jump.

Streaming commands use a latest-command-wins policy. If a new command arrives
before the arm reaches the previous target, the internal target is updated
immediately. The already published command position remains continuous and
continues moving toward the latest target under the configured velocity limit.
The controller then clamps the resulting absolute targets to joint limits and
publishes smooth absolute commands to `/arm_sdk`.

### `ArmCommandDebug`

Used to inspect the controller's internal arm command pipeline.

Fields:

- `joint_names`
- `measured_positions`
- `target_positions`
- `commanded_positions`
- `control_active`
- `trajectory_mode`
- `release_after_motion`

`measured_positions` comes from `/lowstate`. `target_positions` is the latest
internal target after applying absolute or delta commands. `commanded_positions`
is the actual position vector sent to `/arm_sdk` after velocity limiting.

### `LocoCommand`

Used for velocity-based locomotion commands.

Fields:

- `vx`
- `vy`
- `omega`
- `duration`
- `continuous`
- `enable`

### `SetArmPose`

Used for simple service-based arm motion requests.
The request is interpreted as a sparse joint command: only joints listed in
`joint_names` are moved to new targets, while all unlisted joints hold their
latest measured positions. `velocities`, `kp`, and `kd` are optional per-joint
arrays and must not be longer than `joint_names`. Requests are queued; if a new
request arrives while another service target is still moving, the new target is
executed after the controller's commanded position reaches the current target.

### `SetLocoMode`

Used to enable or disable locomotion mode. The current unified interface only
supports `fsm_id = 500` for locomotion. The controller automatically queries the
FSM once after startup. If the robot is already in FSM 500, it becomes ready
without sending a mode command. Otherwise it requests FSM 500 and verifies the
result. Enabling through this service re-runs that initialization only when FSM
500 is not currently confirmed.

Disabling sends zero velocity and stops accepting motion commands. `StopLoco`
only stops the current motion, so later commands can resume. Neither operation
switches the robot out of FSM 500, and velocity commands never set the FSM
themselves.

## Parameters

The main parameters are in:

- `src/g1_control_interface/config/controller.yaml`
- `src/g1_control_interface/config/g1_arm5.yaml`
- `src/g1_control_interface/config/g1_arm7.yaml`
- `src/g1_control_interface/config/joint_limits.yaml`

Notable parameters:

- `arm_model`
- `arm_control_period_sec`
- `arm_servo_max_delta_per_command_rad`
- `arm_servo_max_abs_step_per_command_rad`
- `arm_max_position_step_rad`
- `arm_lowstate_fresh_timeout_sec`
- `arm_release_duration_sec`
- `arm_default_kp`
- `arm_default_kd`
- `arm_waist_kp_scale`
- `arm_waist_kd_scale`
- `loco_command_timeout_sec`
- `loco_keepalive_period_sec`
- `loco_fsm_startup_delay_sec`
- `loco_api_response_timeout_sec`
- `loco_velocity_duration_sec`
- `loco_api_failure_limit`
- `loco_max_vx`
- `loco_max_vy`
- `loco_max_omega`

The arm joint list and the joint limits are also parameterized, so they can be
adjusted without changing source code.

`arm_max_position_step_rad` limits how much the commanded joint position may
change on each control tick. The default `0.01` rad at a 20 ms control period
matches the original `g1_arm_sdk_dds_example` default of about `0.5 rad/s`.
Per-joint velocity limits in `joint_limits.yaml` are also applied, so the
effective step is the smaller of `arm_max_position_step_rad` and
`joint_limit_max_velocity * arm_control_period_sec`.

`arm_servo_max_delta_per_command_rad` limits a single incoming delta command
before it is accumulated into the streaming target. This protects keyboard,
joystick, and RL clients from accidentally sending one very large relative
step.

`arm_servo_max_abs_step_per_command_rad` limits a single incoming absolute
streaming command relative to the latest measured or commanded pose. Large
absolute targets are therefore converted into safe small servo steps instead of
being rejected.

`arm_release_duration_sec` controls how long `/g1/arm/stop` takes to lower the
arm_sdk control weight from `1.0` to `0.0`. Stop releases arm_sdk control; it
does not move the arm to a configured home pose.

## Minimal Verification

### 1. Check node status

In a second terminal:

```bash
cd ~/unitree_ros2
source ./setup.sh
ros2 topic echo /g1/state/controller_status
```

Look for:

- `lowstate_online: true`

The locomotion FSM check starts asynchronously after
`loco_fsm_startup_delay_sec`, so it does not block node construction or the arm
control thread. Before sending locomotion commands, wait for:

- `fsm_id: 500`
- `message: locomotion ready; FSM already 500`, or
  `message: locomotion ready; FSM set and verified as 500`

If the query, mode change, or verification fails, `fsm_id` remains `-1` and
velocity commands are rejected.

If `lowstate_online` is false, do not proceed with arm commands.

### 2. Test arm control

For teleoperation/RL-style streaming, start with a very small delta command:

```bash
ros2 topic pub --once /g1/command/arm_joints g1_control_msgs/msg/ArmJointCommand "{joint_names: ['left_shoulder_pitch'], is_delta: true, positions: [], deltas: [0.02], velocities: [], kp: [40.0], kd: [1.0], duration: {sec: 0, nanosec: 0}, hold: true}"
```

You can also run the minimal keyboard delta teleoperation demo:

```bash
ros2 run g1_control_interface g1_arm_keyboard_delta_teleop
```

Keyboard mapping:

- `w` / `s`: increase/decrease `left_shoulder_pitch`
- `a` / `d`: increase/decrease `left_shoulder_roll`
- up/down arrows: increase/decrease `right_shoulder_pitch`
- left/right arrows: increase/decrease `right_shoulder_roll`
- `q`: quit

The demo publishes `ArmJointCommand` messages with `is_delta=true`. Holding a
key relies on the terminal's key-repeat behavior, so repeated key events keep
sending small delta commands through the same streaming/RL path. The default
step is `0.01 rad` per key event and can be changed with a ROS parameter:

```bash
ros2 run g1_control_interface g1_arm_keyboard_delta_teleop --ros-args -p delta_step_rad:=0.005
```

You can also stream small absolute targets:

```bash
ros2 topic pub --once /g1/command/arm_joints g1_control_msgs/msg/ArmJointCommand "{joint_names: ['left_shoulder_pitch'], is_delta: false, positions: [0.35], deltas: [], velocities: [], kp: [40.0], kd: [1.0], duration: {sec: 0, nanosec: 0}, hold: true}"
```

For a larger debug or task-level move, use the service path:

```bash
ros2 service call /g1/arm/set_pose g1_control_msgs/srv/SetArmPose "{joint_names: ['left_shoulder_pitch'], positions: [0.2], velocities: [0.0], kp: [40.0], kd: [1.0], duration_sec: 2.0, hold: true}"
```

To stop arm control:

```bash
ros2 service call /g1/arm/stop g1_control_msgs/srv/StopArm "{}"
```

This keeps the current commanded pose while the arm_sdk control weight is
lowered to zero, then stops publishing arm commands.

### 3. Test locomotion control

First verify that startup FSM initialization completed:

```bash
ros2 topic echo /g1/state/controller_status
```

Wait for `fsm_id: 500`. The service below is only needed to re-enable the
command interface or retry FSM initialization after an error:

```bash
ros2 service call /g1/loco/set_mode g1_control_msgs/srv/SetLocoMode "{enable: true, continuous: true, requested_fsm_id: 500}"
```

Publish a very small forward command:

```bash
ros2 topic pub --once /g1/command/loco g1_control_msgs/msg/LocoCommand "{vx: 0.05, vy: 0.0, omega: 0.0, duration: {sec: 2, nanosec: 0}, continuous: false, enable: true}"
```

Publish a very small turn command:

```bash
ros2 topic pub --once /g1/command/loco g1_control_msgs/msg/LocoCommand "{vx: 0.0, vy: 0.0, omega: 0.15, duration: {sec: 2, nanosec: 0}, continuous: false, enable: true}"
```

Stop locomotion:

```bash
ros2 service call /g1/loco/stop g1_control_msgs/srv/StopLoco "{}"
```

The interface follows the official non-continuous `Move()` behavior by sending
`7105 SetVelocity` with a default one-second validity horizon while refreshing
it every `loco_keepalive_period_sec`. If the ROS command stream becomes stale,
the independent `loco_command_timeout_sec` watchdog immediately sends zero
velocity. A stop does not resend `7101` and does not invalidate the confirmed
FSM 500 state.

For API-level verification, observe the shared Unitree request topic:

```bash
timeout 10s ros2 topic echo /api/sport/request
```

Requests from this interface use nanosecond-scale identity values. With the
robot already in FSM 500, startup should produce one `7001` query and no `7101`
mode change. A sustained velocity command should then produce uninterrupted
`7105` requests at approximately `1 / loco_keepalive_period_sec`, with
`duration` equal to `loco_velocity_duration_sec`. There should be no five-second
gap. Other bare DDS applications may publish their own requests on this shared
topic, so identify this interface by its identity range and payload.

## Debugging Arm Streaming

When testing teleoperation or RL streaming, echo the debug topic:

```bash
ros2 topic echo /g1/debug/arm_command
```

To focus on the first joint in the G1ARM5 list, compare:

- `target_positions[0]`
- `commanded_positions[0]`
- `measured_positions[0]`

Interpretation:

- If `target_positions[0]` grows smoothly but `commanded_positions[0]` grows in
  jumps, the issue is inside the interface control loop or QoS.
- If `commanded_positions[0]` grows smoothly but `measured_positions[0]` moves
  in delayed jumps, the interface is publishing smoothly and the jump is coming
  from robot-side response, stiffness, friction, or `/arm_sdk` takeover
  behavior.
- If all three grow in jumps, check the upstream command source rate and QoS.

## Safety Notes

- Start with small arm motions and small locomotion commands.
- Ensure enough free space around the robot.
- Do not test large arm motions and walking at the same time as the first
  validation step.
- Use the correct arm model:
  - `G1ARM5`
  - `G1ARM7`
- Joint limits in `joint_limits.yaml` should be reviewed and tuned for your
  exact hardware configuration before aggressive testing.

## Current Scope and Known Limits

This workspace is intended to be a solid starting point, but it is not a full
robot framework yet.

Current limitations:

- locomotion is intentionally limited to the high-level `fsm_id = 500` path
- there is no command-source arbitration yet
- there is no dedicated emergency-stop topic or service yet
- the arm controller currently focuses on position-oriented commands
- the MuJoCo backend currently covers fixed-base arm motion only

## Recommended Next Steps

For long-term use, the following additions are recommended:

- quantitative XR target, command, and measured-pose recording
- hand retargeting
- a Python client library for testing and training scripts
- a command arbitration layer for multiple command sources
- a dedicated emergency-stop path
- tighter, robot-specific joint limit tuning
- contact and whole-body simulation

## License and Usage

This workspace is intended to be used together with the existing Unitree ROS 2
repository content. Please review and follow the license terms of the upstream
Unitree packages and any local modifications in this repository.

控制接口变更见[工作区中文修改日志](CHANGELOG_CN.md)。Quest 遥操作的安装和使用见 [XR README](src/g1_xr_teleop/README.md)，开发和验证记录见 [XR 中文修改日志](src/g1_xr_teleop/LOG_zh-CN.md)。

### Quest recording session

Run `./scripts/quest_sim.sh webxr` in the workspace. This entry point uses only
MuJoCo and velocity tracking, with ROS localhost domain 97. Model and mode default
to both and auto. It prints the Wi-Fi URL and records local telemetry in `log/quest/<session>/session.jsonl`.
The recorder is opt-in via G1_SIM_SESSION and is disabled on hardware. No camera
images or audio are logged. Start with both controllers visible and released.

For repeatable segments, release both grips for two seconds between tasks.
Hold the left grip still for 5 s, move vertically over 10 cm for three 4 s
cycles, repeat for three 2 s cycles, draw three 10 cm circles on the right,
then exercise both arms and triggers. Keep the head and wrist orientation steady.
Close the viewer or press Ctrl+C to generate segments.csv and samples.csv.

To reprocess an existing log after sourcing the XR environment, run
`python3 scripts/quest_report.py <session>/session.jsonl`. The script interpolates
feedback at the PC target timestamp, rejects feedback gaps of 50 ms or more and
compares the mapped XR target, commanded FK and measured FK. RMS uses 3D position
without lag compensation. Component errors are vectors and their RMS values do
not add linearly. Lag is a trajectory fit over a common time window, unavailable
for short or still segments. It excludes upstream device and downstream display
latency. Use `/usr/bin/python3 -I scripts/quest_plot.py <session>/samples.csv`
with system matplotlib to generate tracking.png.

### Quest 3 direct UDP (simulation only)

G1 Quest Reader 2.0 sends independent head and controller poses to this PC over
authenticated UDP. After the one-time setup it needs no USB, ADB or browser.
It is the default of `quest_sim.sh`. The launch file still defaults to WebXR.

Live test on 2026-12-23, both, absolute, Wi-Fi without USB, simulation only: 72.0 Hz,
no lost packets and a longest arrival interval of 19.8 ms over 84 s. TCP RMS was
2.27 mm (right) and 3.16 mm (left) for vertical strokes of 25 to 27 cm. With the
hands held still, turning the head by up to 122 degrees moved the controller
positions by 1.1 and 1.3 mm RMS. Reaching beyond the arm adds error that no
transport can remove. At hand speeds near 1 m/s the arm lags by roughly 30 to 70 mm. A ten-minute run has not been done.

Keep the headset's Settings window closed. While open it scans Wi-Fi every 10 s,
which stalled earlier wireless runs. The app requests low-latency Wi-Fi, which
stopped those stalls in a controlled comparison.

One-time setup with the USB cable attached:

```bash
./scripts/quest_udev.sh                   # persistent USB permission, needs sudo
./scripts/quest_apk_build.sh
./scripts/quest_passthrough_install.sh
./scripts/quest_pair.sh                   # after opening the app once
```

Daily use, on the same Wi-Fi network:

```bash
./scripts/quest_sim.sh                                    # UDP, absolute mode, both
./scripts/quest_sim.sh udp --mode relative --model left
./scripts/quest_sim.sh udp --mode relative --frame head   # original head-coupled mapping
```

1. Open G1 Quest Reader in the headset. It finds the PC by broadcast. If the
   network blocks broadcast, repeat `quest_pair.sh --peer PC_WIFI_IP`.
2. Release both grips. Stand naturally, upper arms down, elbows at 90 degrees,
   both controllers pointing forward, head level and facing forward.
3. Hold left X for one second. The terminal prints `Calibrated` or the reason for
   rejection. The frame is then frozen, and head motion no longer moves targets.
4. Hold a grip to engage. The arm blends from its current pose to the hand. If they
   are over 30 cm apart it approaches slowly while you hold, and stops on release.
   This path has no collision check and exists only in simulation. Beyond 1.2 m,
   or outside simulation beyond 30 cm, the grip is refused with a direction hint.
5. Keep both controllers in view of the headset. Raised overhead or behind you they
   are lost, and both arms stop after 0.3 s.
6. Right A stops. After any stop, release both grips to re-arm. After a recenter,
   tracking jump or app restart, calibrate again.

Discovery does not grant control. A session needs the 32-byte key that
`quest_pair.sh` copies over authorized USB (`~/.config/g1_quest/pair.key`, mode
600). Packets use XChaCha20-Poly1305 with replay protection. Input age is measured
from headset capture time, so delayed bursts are not treated as fresh. The 0.25 s
timeout is unchanged. The port is UDP 47110.

`arm_tracking_mode:=auto` selects absolute for UDP and relative otherwise. In
simulation the IK orientation weight is 0.1 instead of 0.5 in both modes, since five
joints cannot meet a full pose. Set `ik_rotation_weight:=0.5` in the launch file to
reproduce earlier relative results.

Diagnose the link without ROS or a simulator. With USB attached, `--adb usb` records
the same frames over both transports. Reports go to `log/quest/*-diag-*`.

```bash
python3 scripts/quest_diag.py --seconds 60 --adb usb --label udp_vs_usb
python3 scripts/quest_diag.py --seconds 30 --fixed --label head_only
```

Checks without a headset (models run in domain 90 to 99):

```bash
python3 -m pytest -q src/g1_xr_teleop/test/test_quest_link.py
python3 src/g1_xr_teleop/scripts/udp_smoke.py both
```

### Quest 3 pure passthrough (simulation only)

The [G1 Quest Reader guide](android/g1_quest_reader/README.md) covers the
independent APK build, installation and USB probe. The monitor is visible
through the headset's local color passthrough. No video is streamed.
After installing, use one of the following from this workspace.

```bash
./scripts/quest_sim.sh passthrough usb  # G1 Quest Reader
./scripts/quest_sim.sh native usb       # original Oculus Reader
./scripts/quest_sim.sh webxr            # WebXR
```

Use Ctrl+C to finish each run and generate the plots. For wireless testing
on a trusted LAN only, keep USB attached for the first command, allow the
debugging prompt and wait for serial verification. Unplug the cable and
replace IP with the printed address. Close the app before restoring USB.

```bash
./scripts/quest_wifi.sh start
./scripts/quest_sim.sh passthrough wifi IP:5555
log/phase9/platform-tools/adb -s IP:5555 shell am force-stop com.asanolab.g1.questreader
./scripts/quest_wifi.sh stop IP:5555
```

The launch equivalent is `simulation:=true xr_backend:=passthrough` with
`xr_transport:=usb` or `xr_transport:=wifi quest_serial:=IP:5555`. Both
APK modes are blocked when simulation is false. WebXR remains the launch default.

The 2026-12-23 passthrough tests used both + relative at 60 Hz. USB reached
about 72 Hz with a maximum observed active update interval of 27.62 ms.
Wi-Fi showed bursts of up to 20 events per control tick and two input
interruptions during motion. Prefer USB. See `input_timing.json` for active
segments. Intervals between observed counter changes exclude the final wait
before a safety stop and do not measure full latency. Replay the analysis with
`python3 scripts/quest_input_report.py PATH_TO_SESSION_JSONL`.

### Quest native input (simulation only)

WebXR remains the default. Native input uses the [Quest 3 beta fork](https://github.com/jborbik/oculus_reader/tree/9689484d319c4798e54d59509b192436647b7427)
and Android Platform Tools. Use the phone Meta Horizon app and the headset
administrator account. Select the headset icon, paired headset, Headset Settings,
Developer Mode, On. Connect a USB data cable and accept Allow USB debugging on
the headset. Do not enable Quest Link. See [Meta setup](https://developers.meta.com/vr/documentation/native/android/mobile-device-setup/?device=QUEST).

After the workspace build, in the XR environment, run the USB probe before teleoperation.

```bash
cd ~/unitree_ros2/g1_control_ws
source ~/.venvs/g1_xr_teleop/bin/activate
source ../setup.sh
export G1_ADB="$PWD/log/phase9/platform-tools/adb"
"$G1_ADB" devices -l
./scripts/quest_usb_setup.sh
ros2 run g1_xr_teleop quest_probe --seconds 30
./scripts/quest_sim.sh native usb
```

Use an absolute path to the official adb executable if installed elsewhere.
The setup script verifies the pinned APK hash and skips any existing installation.
The probe launches the APK if its process is absent and reads only tag wE9ryARX.
If already open, resume it manually in the headset. Repeated launches have
coincided with a native abort on Quest 3. It does not start ROS.
A pale green screen with unlabeled blue panels was observed on the beta APK.
No panel interaction is required. Check both virtual controllers and the probe
output. The field `packet_hz` counts all arrivals and `hz` counts valid pairs.
If Linux reports no permissions despite a correct device ACL, restart the ADB
server when no other ADB jobs are running and accept the debugging dialog.
Keep both controllers tracked. Release both grips after startup, lost tracking,
right A or a timeout. Avoid the app's Lag On control. Try each grip, trigger,
stick and face button. Check the surroundings before movement, since passthrough
is not guaranteed. To close the app after the probe use
`"$G1_ADB" -d shell am force-stop com.rail.oculus.teleop`.

For a temporary classic ADB session, use only a trusted, isolated Wi-Fi LAN.
This exposes an unencrypted debugging port to the LAN. Leave USB connected for
`./scripts/quest_wifi.sh start`, then unplug after serial verification.
After the test run `./scripts/quest_wifi.sh stop IP:5555` to return to USB.
If Wi-Fi drops, reconnect USB and run `"$G1_ADB" -d usb`.

For a previously authorized Wi-Fi ADB session on a trusted network, replace
`IP:PORT` below with the actual connected Quest endpoint. Check the serial and
unplug USB before measuring wireless performance. This does not enable network
debugging by itself. Disable wireless debugging after testing.

```bash
ros2 run g1_xr_teleop quest_probe --transport wifi --serial IP:PORT
./scripts/quest_sim.sh native wifi IP:PORT
```

`./scripts/quest_sim.sh webxr` starts WebXR. The two backends share
XRFrame, relative/absolute mapping, IK, gripper and session logging. Native poses
are already relative to the entire head rotation, including pitch and roll.
Unlike WebXR head_yaw, this stream provides no independent head pose. Keep
the head level. Absolute mode uses the same fixed waist offset and needs
separate validation. The upstream serializer does not report stick clicks.
An incomplete hand pair is rejected because upstream single-hand pose tags
can refer to the other hand. Controller rate is measured from valid packet
arrivals at the PC. ADB delivery delay and device capture time are not measured.

Quest 3 test on 2026-12-23 with both arms in relative mode measured about
60.3 valid packets/s over USB and 53.9–55.0 over Wi-Fi during movement.
At 60 Hz control ticks, the longest observed gap between event counter
updates was about 34 ms on USB and 150 ms on Wi-Fi. Use USB as the baseline.
These are application-level observations, not motion-to-display latency.
See CHANGELOG_CN.md for the two session directories and tracking results.
