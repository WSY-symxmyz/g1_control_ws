---
name: unitree-g1-ros2
description: >
  Use when working inside the unitree_ros2 project, especially for the Unitree G1
  ROS 2 workspace structure, setup/build workflows, official-code boundaries,
  g1_control_ws interface development, RL/task-control integration, DDS/network
  setup, or GitHub publishing of the local G1 control workspace.
context: project
classification: project
category: robotics
version: 0.2.0
---

# Unitree G1 ROS 2 Project

## Project Shape

This skill describes how `g1_control_ws` fits into the parent `unitree_ros2`
project. The expected parent project contains three main ROS 2 workspaces:

- `cyclonedds_ws`: Unitree-provided dependency workspace. Treat as upstream
  official code.
- `example`: Unitree-provided example workspace. Treat as upstream official
  code, except for necessary local setup or configuration.
- `g1_control_ws`: local interface workspace for controlling the Unitree G1 arm
  and locomotion APIs. This is the main development area.

Within `g1_control_ws`, the ROS 2 packages are:

- `src/g1_control_msgs`: custom messages and services.
- `src/g1_control_interface`: runtime node, arm controller, locomotion
  controller, launch files, and configuration.
- `src/g1_xr_teleop`: Quest WebXR input, arm IK and locomotion mapping.

Paths in this skill are relative to `g1_control_ws` unless otherwise stated.
Read `README.md` for the public API and `CHANGELOG_CN.md` for interface history.
For XR, use `src/g1_xr_teleop/README.md` and `src/g1_xr_teleop/LOG_zh-CN.md`.

## Ownership Boundaries

PC2 is the G1's onboard computer. Develop and test on the external control PC
where possible. Keep PC2 diagnostics read-only by default. Before changing PC2
software, services, configuration or calibration, explain the need, impact and
recovery options and obtain the operator's explicit approval for that change.

Default to minimal changes in `cyclonedds_ws` and `example`. If changes are
needed there, prefer narrowly scoped configuration or setup edits and explain
why the official workspace must be touched.

Use `g1_control_ws` for new project behavior, especially:

- arm and locomotion interface changes
- RL or policy-facing APIs
- teleoperation helpers
- task-execution bridge nodes
- message/service additions
- safety, command validation, and status reporting

Do not commit generated workspace outputs:

- `build/`
- `install/`
- `log/`

This applies both at the parent `unitree_ros2` level and inside
`g1_control_ws`.

## Environment Setup

The expected setup order is:

```bash
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
source ~/unitree_ros2/example/install/setup.bash
source ~/unitree_ros2/g1_control_ws/install/setup.bash
```

The parent `setup.sh` should source optional workspaces conditionally, so a
fresh checkout can be sourced before `example` or `g1_control_ws` has been
built.

Keep `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. The CycloneDDS network interface
may need machine-specific configuration in `setup.sh`.

## Build Workflow

For the control interface and its dependencies:

```bash
cd ~/unitree_ros2
source ./setup.sh
cd g1_control_ws
colcon build --packages-up-to g1_control_interface
```

For XR, activate the dedicated venv and follow the Build section of
`src/g1_xr_teleop/README.md`. Use `python3 /usr/bin/colcon` so the
installed console scripts use the interpreter that has Pinocchio.

If message or service definitions change, rebuild both `g1_control_msgs` and
all packages that depend on it.

## Runtime Entry Points

Launch the unified control node from the parent project environment:

```bash
cd ~/unitree_ros2
source ./setup.sh
ros2 launch g1_control_interface g1_control_interface.launch.py arm_model:=G1ARM5
```

Use `arm_model:=G1ARM7` for the 7-DoF arm layout.

The intended public interface is the `g1_control_ws` ROS 2 API, not direct
editing or extension of Unitree official examples.

## Control Design Notes

Arm and locomotion control should remain separated:

- Arm control uses `/arm_sdk` and consumes `/lowstate`.
- Locomotion control uses the Unitree high-level sport API request/response
  path.

Keep command validation, joint-limit clamping, velocity limiting, timeout
behavior, and clear status/debug topics in the interface layer. RL, task
execution, and teleoperation code should call the stable `g1_control_ws` API
rather than depending on lower-level Unitree internals.

## Verification

Build the affected packages using the workflow above. XR package tests and
the offline IK benchmark are documented in the XR README.

For robot-facing behavior, verify status topics before motion and start with
small commands. Do not combine first-time large arm motions with walking tests.

Useful checks include:

```bash
ros2 topic echo /g1/state/controller_status
ros2 topic echo /g1/debug/arm_command
```

Only proceed with arm commands when `/lowstate` is online.

## GitHub Publishing

`g1_control_ws` is also maintained as its own GitHub repository. When publishing
or updating it, operate from:

```bash
cd ~/unitree_ros2/g1_control_ws
```

Keep its repository independent from the parent `unitree_ros2` repository, and
push only source, configuration, launch, message/service, README, changelog, and
other intentional project files.
