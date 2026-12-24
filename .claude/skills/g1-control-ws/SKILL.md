---
name: g1-control-ws
description: >
  Project rules and workflows for the Unitree G1 workspace g1_control_ws and its
  parent unitree_ros2. Use for any work here: building, testing or launching ROS 2
  packages, MuJoCo simulation, Quest 3 teleoperation (WebXR, native or passthrough
  APK, ADB, UDP), IK, gravity compensation, URDF and TCP models, G1 arm, gripper or
  locomotion interfaces, DDS and network setup, session logs, Phase planning, and
  committing or publishing this repository.
---

# G1 control workspace

Paths are relative to `g1_control_ws` unless stated otherwise.

This is the Claude Code counterpart of the Codex skill
`.agents/skills/unitree-g1-ros2/SKILL.md`. It carries the same rules plus the
simulation and Quest workflow. Do not edit `.agents/` or `.codex` from here. If a
shared rule changes, tell the user both files need it. If the two disagree, follow
the stricter safety rule and report the difference.

## Safety boundary

Default to offline computation, Quest input tests and MuJoCo. Hardware work needs the
user's explicit authorization in chat for that session. A plan, a README command or a
passing test is not authorization. The user authorized one arm teleoperation session
with the left model on 2026-12-23. The operator starts it with
`scripts/quest_robot.sh` and types MOVE. Never answer that prompt for them. Read-only
subscriptions are fine. Run `robot_smoke.py` at 0.5, 1.0 and 1.5 rad/s and
`guard_benchmark` after changing any hardware path, plus the matching
`feature_smoke.py` scenario. `twin.ServoLaw` mirrors
`ArmSdkController`, so change both together. Tune on the twin, not on the ideal
simulator. Phase 14 and later wait until the user finishes the hardware setup.

- Do not start `g1_control_interface`, pass `simulation:=false`, or publish to
  `/arm_sdk`, `/lowcmd`, `/api/sport/request` or the unprefixed `/g1/command/*`
  and `/dex1/*/cmd` topics. The README contains hardware commands. Do not run them.
- PC2 is the robot's onboard computer. Do not modify its software, services,
  configuration or calibration. Any later change needs the reason, impact and
  recovery options explained first, then approval for that specific change.
- Keep locomotion disabled in simulation. Keep both APK backends simulation-only.
- Do not relax timeouts, squeeze gates, re-arm logic, step or rate limits to hide a
  communication problem. Measure and fix the cause.
- Do not copy simulation gains, speeds or timeouts to hardware settings.
- If hardware work is authorized later, confirm `lowstate_online: true` first, start
  with small commands, and do not combine first arm tests with walking.

## Project shape

The parent `~/unitree_ros2` holds three ROS 2 workspaces:

- `cyclonedds_ws` and `example`: Unitree upstream. Avoid changes. If one is needed,
  keep it narrow and explain why.
- `g1_control_ws`: our workspace and an independent Git repository.

`../xr_teleoperate` is a Unitree reference checkout. Read it, do not modify it.

| Package or directory | Role |
|---|---|
| `src/g1_control_msgs` | Messages and services |
| `src/g1_control_interface` | C++ hardware interface, arm and locomotion |
| `src/g1_changer_description` | Six URDFs, TCPs, dynamics, previews |
| `src/g1_mujoco_sim` | Fixed-base simulator under `/g1_sim` |
| `src/g1_xr_teleop` | Quest input, calibration, IK, safety gates, logging |
| `android/g1_quest_reader` | Passthrough APK, built outside colcon |
| `scripts` | Quest simulation, APK, ADB and report tools |

Arm control uses `/arm_sdk` and `/lowstate`. Locomotion uses the high-level sport
API. Keep them separate. Validation, clamping, rate limits, timeouts and status
reporting belong in the interface layer. Teleoperation, RL and task code call the
public `g1_control_ws` API, never Unitree internals.

## Which document to read

- Current plan and constraints: `docs/PHASE11_HANDOFF_CN.md`
- Public API and launch: `README.md`. History: `CHANGELOG_CN.md`
- XR arguments, modes and gates: `src/g1_xr_teleop/README.md`, history in
  `src/g1_xr_teleop/LOG_zh-CN.md`
- Models and TCP assumptions: `src/g1_changer_description/README.md`
- Gravity and tracking results: `src/g1_mujoco_sim/RESULTS.md`, `TRACKING.md`
- APK: `android/g1_quest_reader/README.md`

When a document and the code disagree, verify against code, launch files and tests,
then report the mismatch.

## Build and test

Shell state does not persist between Bash calls, so put the environment setup and
the command in the same call. Use the venv interpreter for colcon, otherwise the
installed scripts cannot import Pinocchio.

```bash
cd ~/unitree_ros2/g1_control_ws
source ~/.venvs/g1_xr_teleop/bin/activate
source ../setup.sh
python3 /usr/bin/colcon build --packages-up-to g1_xr_teleop g1_mujoco_sim g1_changer_description
source install/setup.bash
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 -m pytest -q src/g1_xr_teleop/test src/g1_mujoco_sim/test
python3 src/g1_xr_teleop/scripts/native_smoke.py
python3 src/g1_xr_teleop/scripts/sim_smoke.py
```

- `../setup.sh` selects CycloneDDS on the robot's wired interface. That is the
  hardware environment. The last two setup lines override it for simulation and must
  come after sourcing. Set them per shell, never globally.
- Source and `install/` can differ. Rebuild after changes before launching.
- After a message or service change, rebuild `g1_control_msgs` and all dependents.
- Before a smoke test, check that no other simulation is running in domain 97. If one
  is running and you did not start it, ask the user.
- `~/.venvs/g1_description` is a separate venv for model previews only.

## Quest and simulation

```bash
./scripts/quest_sim.sh udp                    # direct UDP, absolute, paired app
./scripts/quest_sim.sh passthrough usb        # G1 Quest Reader APK
./scripts/quest_sim.sh native usb             # original Oculus Reader APK
./scripts/quest_sim.sh webxr                  # WebXR
```

This is the preferred entry point. It forces simulation and ROS isolation and
records to `log/quest/<session>/`. It opens a viewer and needs the operator, so
start it only when the user is ready.

- Keep four choices distinct: input backend, transport, tracking mode, robot model.
- Keep the WebXR, original APK and USB paths working. Change a default only after
  the new path is validated.
- Do not resend the launch intent to a running APK, and do not uninstall either APK.
- ADB is `log/phase9/platform-tools/adb`. After wireless ADB, run
  `./scripts/quest_wifi.sh stop IP:5555` and confirm the port is closed.
- Preserve `log/phase10/local-debug.jks`. Losing it blocks in-place APK upgrades.
- When the user must operate the headset, give the exact English menu names, the
  action, its duration and the sign of completion, then wait for their report.

## Evidence

- Label each result as synthetic, live Quest with MuJoCo, or hardware.
- State the model, tracking mode, transport, sample window and failures with every
  number. Do not present targets or past runs as current verified behavior.
- `input_timing.json` is sampled at the 60 Hz control tick. It is not packet arrival
  time or end-to-end latency, and it omits the wait before a safety stop.
- Do not subtract Quest and PC timestamps without an estimated clock offset.
- G1ARM5 has five joints per arm. Separate unreachable poses from network, IK and
  servo errors.
- Validate `both` first, then `left`, `right`, `mfc_only`, `stock` and `dex1`.

## Finishing a phase and Git

- Update `README.md` and `CHANGELOG_CN.md` with measured results, what was not
  tested, file locations and reproduction commands. Do not create `CHANGELOG_CN.log`.
- Run Git inside `g1_control_ws`, not the parent. Check status, branch and remote
  first, preserve the user's changes, and never force-push.
- Commit or push only when asked. Never commit `build/`, `install/`, `log/`, signing
  keys, certificates, device serials, photos or raw session data.
- Reply to the user in Chinese.
