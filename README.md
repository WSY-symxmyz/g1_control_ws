# G1 Control Workspace

Dual-arm teleoperation of the Unitree G1 (23 DoF) with a Meta Quest 3, in MuJoCo and on
the real robot. ROS 2 Humble, Ubuntu 22.04. [中文快速上手](docs/QUICKSTART_CN.md)

The headset sends both controller poses over encrypted Wi-Fi UDP at 72 Hz. The PC solves
the arm IK, compensates gravity and joint friction, keeps the arms away from the body and
from each other, and commands the robot through Unitree's `arm_sdk`. No USB cable, browser
or change to the robot's onboard computer is needed.

| Part | State |
|---|---|
| Arm teleoperation in MuJoCo, six robot models | Works |
| Arm teleoperation on the real G1 | Works. Tested on one robot, `left` model |
| Gripper (Dex1-1) teleoperation | Simulated. Not yet tested on hardware |
| Walking, camera calibration, demonstration recording, learning | Planned |

On that robot, with the hand below 0.1 m/s, the left gripper followed with about 5 mm RMS
error. Fast motion lags more. Limits and measurements are in the
[change log](CHANGELOG_CN.md) (Chinese).

> **Safety.** The real robot moves. Keep the emergency stop in your hand and everybody out
> of reach. Collision protection uses the robot model only. It does not know about cables,
> covers, tables or people.

## 1. Install

You need Ubuntu 22.04 on x86-64 and [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
Clone this repository **inside** Unitree's `unitree_ros2`, then run the installer:

```bash
cd ~
git clone https://github.com/unitreerobotics/unitree_ros2
cd unitree_ros2
git clone https://github.com/WSY-symxmyz/g1_control_ws
cd g1_control_ws
./scripts/install.sh
```

It installs system packages with sudo, creates `~/.venvs/g1_xr_teleop`, builds everything
and checks it. It can be repeated. Run it in a terminal where no other ROS workspace is
sourced. You do not need to edit Unitree's `setup.sh`: the scripts here find the
workspace and the robot's network interface themselves.

Check the installation without a headset or a robot:

```bash
./scripts/quest_robot.sh --fake --check
```

A MuJoCo window opens briefly, and the check ends without a line that starts with `STOP`.

## 2. Prepare the Quest 3 (once)

1. In the Meta Horizon phone app, turn on **Headset settings > Developer mode**.
2. Connect the headset by USB and accept **Allow USB debugging** inside it.
3. Build, install and pair the headset app. The first script downloads the Android NDK and
   Meta SDK (about 1 GB). Run it only if you accept their terms.

```bash
sudo apt install openjdk-11-jdk-headless
./scripts/quest_udev.sh                 # USB permission. Reconnect the cable afterwards
./scripts/quest_android_deps.sh
./scripts/quest_apk_build.sh
./scripts/quest_passthrough_install.sh
```

Open **App Library > Unknown Sources > G1 Quest Reader** in the headset once, then run

```bash
./scripts/quest_pair.sh
```

Unplug the cable. From now on the headset and the PC only need the same Wi-Fi network.

## 3. Rehearse on the simulated robot

`--fake` runs exactly the programs used on the hardware against a MuJoCo robot.

```bash
./scripts/quest_robot.sh --fake --wear head --model stock
```

1. Close the headset's **Settings** window and open **G1 Quest Reader**.
2. Type `MOVE` in the terminal and wait for `Quest connected`.
3. Stand still, elbows at 90 degrees, controllers forward. Hold **X** on the left
   controller until the terminal prints `Calibrated`.
4. Hold a **grip** (middle finger) to move that arm. The arm first comes slowly to your
   hand. Release to stop it. **A** on the right controller stops both arms.
5. To finish, lower your hands, release the grips and press **Ctrl+C** once.

Stay where you calibrated. If you walk away, hold X again.

`./scripts/quest_sim.sh` is a second simulation without the hardware limits. It is faster
than the robot can be and also drives the simulated grippers.

## 4. Real robot

1. Connect the PC to the robot by Ethernet and give that interface a fixed address such as
   `192.168.123.222/24`. `ping 192.168.123.161` must answer.
2. Put the robot in its normal standing mode with the remote. These scripts never change
   the mode and never make it walk.
3. Run the read-only check. It compares the measured arm torque with the chosen model.

```bash
./scripts/quest_robot.sh --check --model stock
```

4. If no `STOP` appears, start slowly and with a large gap to the body:

```bash
./scripts/quest_robot.sh --model stock --wear head --speed slow --gap 20
```

The steps are the same as in the rehearsal. After Ctrl+C the robot takes its arms back, so
keep clear. **If anything looks wrong: release the grip, then right A, then the emergency stop.**

### Options

| Option | Default | Meaning |
|---|---|---|
| `--model NAME` | `left` | What is mounted on the arms, see below. A wrong model gives wrong gravity compensation |
| `--speed slow\|normal\|fast` | `normal` | Joint speed limit 0.5, 1.0 or 1.5 rad/s |
| `--gap MM` | `5` | Distance kept between the arms and the body, 5 to 50 mm |
| `--wear neck\|head` | `neck` | Headset hanging on the neck, or over the eyes |
| `--no-smooth` | off | Turn friction compensation off |
| `--gripper` | off | Also command the installed Dex1-1 gripper |
| `--fake` | off | MuJoCo robot instead of the real one |
| `--check` | off | Only check, send nothing |

| Model | Left arm | Right arm |
|---|---|---|
| `stock` | rubber hand | rubber hand |
| `dex1` | Dex1-1, D405 | Dex1-1, D405 |
| `both` | tool changer, Dex1-1, D405 | tool changer, Dex1-1, D405 |
| `left` | tool changer, Dex1-1, D405 | tool changer only |
| `right` | tool changer only | tool changer, Dex1-1, D405 |
| `mfc_only` | tool changer only | tool changer only |

**Neck position.** Wearing the headset on the neck keeps your view free. Measure it once
with `./scripts/quest_wear_setup.sh`, which needs no robot. The headset must not fall
asleep there, so its wear sensor has to be covered.

**Friction compensation.** The values were fitted on one robot, in
`src/g1_control_interface/launch/g1_control_interface.launch.py`. If an arm of yours hums or
shakes at rest, use `--no-smooth`.

### Results of a run

Each run writes to `log/robot/<time>/`: `tracking_error.png`, `evaluation.txt` with errors,
friction and load estimates, and the raw data. These files stay on your PC.

## Troubleshooting

| Symptom | Remedy |
|---|---|
| `Missing ... Run scripts/install.sh first` | Run the installer. If `unitree_ros2` is elsewhere, set `UNITREE_ROS2` |
| `STOP: no network interface has a 192.168.123.x address` | Check the cable and the PC address, or set `G1_NET_IF=<interface>` |
| No `Quest connected` | Same Wi-Fi? App open? Allow UDP port 47110 in the firewall. If the router blocks broadcast: `./scripts/quest_pair.sh --peer <PC Wi-Fi address>` |
| Wi-Fi stutters every 10 s | Close the headset's Settings window, which scans for networks |
| `Calibration rejected` | Read the reason. Keep still, both controllers in view |
| `controller out of camera view` | Bring the controllers back into view, release the grips, grip again |
| `hand too far from the robot` | Move the hand as printed, then grip again |
| The arms are offset from your body | You moved after calibrating. Release the grips and hold X again |
| Simulation programs hang at start | `./scripts/sim_dds_clean.sh` |

## For developers

```bash
source scripts/env.sh                       # prepares a terminal
python3 "$(command -v colcon)" build        # always with this Python environment
python3 -m pytest -q src/g1_xr_teleop/test src/g1_mujoco_sim/test
```

Tests with the real controller against a simulated robot need the isolated domain:

```bash
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 src/g1_xr_teleop/scripts/robot_smoke.py
python3 src/g1_xr_teleop/scripts/feature_smoke.py        # lists the scenarios
```

They use the pairing key, so run `quest_pair.sh` first.

| Package | Role |
|---|---|
| `g1_control_msgs` | Messages and services |
| `g1_control_interface` | C++ node that talks to the robot: arms through `arm_sdk`, walking through the sport API |
| `g1_changer_description` | Robot models, tool frames, gravity |
| `g1_mujoco_sim` | Simulation and the simulated robot |
| `g1_xr_teleop` | Quest input, calibration, IK, contact protection |
| `android/g1_quest_reader` | Headset app |

- [Reference](docs/REFERENCE.md): topics, services, parameters, manual launch, WebXR and USB input
- [Models and assumptions](src/g1_changer_description/README.md)
- [Headset app](android/g1_quest_reader/README.md)
- [Change log and test results](CHANGELOG_CN.md) (Chinese)

## License

The packages declare their licenses in `package.xml`. Models and code from Unitree, the
Oculus Reader and Monocypher keep their own licenses. The repository as a whole has no
license file yet.
