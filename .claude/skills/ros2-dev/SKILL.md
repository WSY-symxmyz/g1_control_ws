---
name: ros2-dev
description: >
  ROS 2 Humble engineering reference for g1_control_ws. Use when writing or reviewing
  rclpy or rclcpp nodes, executors and callbacks, QoS and DDS, launch files, custom
  messages, colcon or ament packages, tf2 and URDF, ros2_control, real-time code,
  rosbag2, launch_testing or ROS 2 debugging. Not for general Python, C++ or Android
  code unrelated to ROS 2.
---

# ROS 2 engineering

Follow `g1-control-ws` for project rules and safety. It takes precedence over this
reference and over the upstream files below.

This adapts the third-party Codex skill `ros2-engineering-skills` (dbwls99706,
Apache-2.0) for Claude Code. Its detailed references stay in one place, in the parent
project, and are read from there:

`~/unitree_ros2/.agents/skills/ros2-engineering-skills/references/`

Read the one or two files that match the task. Treat that directory as read-only. If
it is missing, as in a fresh clone of only `g1_control_ws`, continue with this file
and the official Humble documentation.

| Task | File |
|---|---|
| Workspace, package, build | `workspace-build.md` |
| Nodes, executors, callback groups | `nodes-executors.md` |
| Topics, services, actions, QoS | `communication.md` |
| Lifecycle and components | `lifecycle-components.md` |
| Launch files | `launch-system.md` |
| tf2, URDF, xacro | `tf2-urdf.md` |
| Message types, units, frames | `message-types.md` |
| ros2_control, hardware interfaces | `hardware-interface.md` |
| Real-time, jitter, memory | `realtime.md` |
| Tests | `testing.md` |
| Tracing, rosbag2, CLI | `debugging.md` |
| Gazebo, Isaac Sim, sim time | `simulation.md` |
| Cameras, depth, point clouds | `perception.md` |
| MoveIt 2, grasping | `manipulation.md` |
| Docker, deployment | `deployment.md` |
| SROS2, DDS security | `security.md` |
| Nav2, SLAM | `navigation.md` |
| micro-ROS | `micro-ros.md` |
| Multiple robots | `multi-robot.md` |
| ROS 1 migration | `migration-ros1.md` |

## Where this project differs from upstream

- The target is Humble on Ubuntu 22.04, not Jazzy. Skip Jazzy and Kilted APIs.
- `ROS_LOCALHOST_ONLY` is correct on Humble. Do not replace it with
  `ROS_AUTOMATIC_DISCOVERY_RANGE`.
- Existing nodes are plain nodes with established interfaces. Do not convert them to
  lifecycle nodes, rename topics or restructure packages without a request.
- Messages belong in `g1_control_msgs`.
- Do not use the upstream hooks or append to its pitfall table or `.skill-runs.log`.

## Core checks

- Never block in a timer or subscription callback. Use a dedicated thread for
  sockets, subprocesses and slow I/O, and guard shared state with a lock.
- Do not call `spin_until_future_complete` inside a callback. Use an async call, with
  the client in a separate callback group.
- Set QoS explicitly and verify both ends with `ros2 topic info -v`. A best-effort
  publisher does not match a reliable subscriber.
- For streaming commands use keep-last depth 1 and act on the newest valid sample.
  Do not replay a backlog.
- Measure intervals and timeouts with a monotonic clock. Use ROS time for message
  stamps.
- Declare parameters with types and defaults, and reject invalid values at startup.
- Fail closed on stale or invalid input, and send a safe hold on shutdown.
- Declare every dependency in `package.xml`, and find files with `FindPackageShare`.
- Report errors at the right severity. Do not swallow them.

## Optional upstream checkers

These read files and print findings. Run them only when useful, and check `--help`
first. Treat Jazzy-specific warnings as not applicable.

```bash
python3 ~/unitree_ros2/.agents/skills/ros2-engineering-skills/scripts/launch_validator.py --help
python3 ~/unitree_ros2/.agents/skills/ros2-engineering-skills/scripts/qos_checker.py --help
```
