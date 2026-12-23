# G1 23DOF 模型与离线验证

每套模型的入口为 `urdf/<config>.urdf`，根为 pelvis。机身 23 个转动关节，每个 Dex1-1 另有两个滑动关节，第二指 mimic 第一指。模型按机器人自身左右命名。默认使用 both。

| config | 末端 | 移动关节 / 独立坐标 | 整机质量 kg |
|---|---|---:|---:|
| stock | 宇树 G1 23DOF mode 10 原装橡胶手 | 23 / 23 | 32.105857 |
| dex1 | 双侧直装 Dex1-1，含 D405，安装位姿暂定 | 27 / 25 | 32.652410 |
| both | 双侧快换、Dex1-1、D405 | 27 / 25 | 33.505070 |
| left | 左侧完整，右侧仅主盘和腕侧接口 | 25 / 24 | 32.689208 |
| right | 右侧完整，左侧仅主盘和腕侧接口 | 25 / 24 | 32.689208 |
| mfc_only | 两侧仅主盘和腕侧接口 | 23 / 23 | 31.873346 |

## 构建

在 g1_control_ws 下运行。新终端重新加载 ROS 和工作区环境。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select g1_changer_description
source install/setup.bash
share=$(ros2 pkg prefix --share g1_changer_description)
ls "$share/urdf"
```

STL 以米为单位，使用 package://g1_changer_description/meshes/。Pinocchio 加载几何时传入 package_dirs=[str(share.parent)]，其中 share 为包所在的 pathlib.Path。应用程序按关节名映射状态，单手配置会改变数组索引。当前遥操项目仍有独立的模型选择逻辑。

## MuJoCo

本机使用独立的 ~/.venvs/g1_description。其他机器可用 python3 -m venv ~/.venvs/g1_description 创建环境，再在其中安装 mujoco==3.3.7 和 Pillow。以下命令在已加载工作区的终端中执行。

```bash
source ~/.venvs/g1_description/bin/activate
ros2 run g1_changer_description view both
MUJOCO_GL=egl ros2 run g1_changer_description view dex1 --png /tmp/dex1.png
deactivate
```

1、2、3 控制闭合、半开和全开，4、5、6 控制双腕镜像角度。查看器在内存中配置网格路径，用 mj_forward 更新位姿，显式同步双指。碰撞网格采用压缩包原件，MuJoCo 凸包可能导致手指间虚假接触。当前预览不积分接触动力学。夹爪 effort 和 velocity 的零值是占位值。

## Pinocchio 动力学

本机在已有的 g1_xr_teleop 虚拟环境中使用 pin 3.3.1。计算固定骨盆、重力沿 -Z、无外力的整机质量、质心、重力补偿、逆动力学和质量矩阵。整机统计包含固定骨盆惯量。转动关节使用 rad、Nm，滑动关节使用 m、N。无摩擦、控制器和驱动器辨识参数。

```bash
source ~/.venvs/g1_xr_teleop/bin/activate
ros2 run g1_changer_description dynamics all
cat > /tmp/g1_state.json <<'JSON'
{
  "q": {"left_shoulder_pitch_joint": -0.8, "left_Dex1_finger_joint_1": 0.02},
  "dq": {"left_elbow_joint": 0.2},
  "ddq": {"left_elbow_joint": -0.5}
}
JSON
ros2 run g1_changer_description dynamics both --state /tmp/g1_state.json --json > /tmp/g1_result.json
deactivate
```

输入按独立关节名指定，缺省量取零。指关节 1 取 0 至 0.0400038859781 m，名义开口为两倍位移。选择 all 时只输入六套共有的机身关节。JSON 结果为数组，每项含 joints、mass_kg、com_m、gravity、effort、mass_matrix。joints 给出向量和矩阵的顺序。使用 q_full = S q 将独立坐标展开到两指，输出 Sᵀτ 和 SᵀMS。夹爪广义力对应两指联动的滑动坐标，实际电机力矩还需传动关系。

## RViz 与 Gazebo

```bash
ros2 launch g1_changer_description display.launch.py config:=left opening:=0.75
```

RViz 固定帧为 pelvis，opening 范围为 0 至 1。静态预览使用 /g1_preview 下的 joint_states、robot_description、tf 和 tf_static。rviz:=false 可单独运行状态发布。KDL 对根连杆惯量的警告不影响 TF。

```bash
source ~/.venvs/g1_xr_teleop/bin/activate
ros2 run g1_changer_description gazebo_world right /tmp/g1_right.sdf --opening 0.75
deactivate
gz sim /tmp/g1_right.sdf
```

Gazebo Sim 需单独安装。导出器用正运动学合并静态视觉网格，SDF 引用当前机器上的绝对文件路径。迁移后需要重新导出。该场景用于查看外观，关节驱动、接触和相机出图需另行配置。

## 几何与数据来源

- stock 使用 [宇树 G1 mode 10](https://github.com/unitreerobotics/unitree_ros/blob/743b282fe037feace1e4a4b7e3439fbbdb16c4b6/robots/g1_description/g1_23dof_mode_10.urdf)。网格逐个核对官方 Git blob。统一包路径，查看器负责添加 MuJoCo compiler 设置。
- both、left、right、mfc_only 来自 G1_Changer_4configs.zip。保留原关节、惯性和网格，腕侧主盘 STL 重命名为 left/right_changer_mfc.STL，与原厂同名橡胶手网格区分。配置中的 wrist_roll_rubber_hand 接口名指腕侧主盘。带夹爪侧的 gripper_tcp 位于腕轴前约 226.868 mm。d405_link 是机械帧，光心外参待标定。
- dex1 是基于 both 的派生参考配置。移除两侧主盘、接口及工具侧总成，保留双侧 D405 和原夹爪姿态。腕滚转输出帧为 left/right_wrist_roll_link。夹爪安装面暂与腕原点重合，TCP 距腕原点 143.059 mm。未计入潜在直装转接件及其惯量。使用实机前须核对直装位姿、腕部保留件、负载和相机外参。

## 双臂 TCP 与重力计算

六套模型均提供 `left_gripper_tcp` 和 `right_gripper_tcp`。装有夹爪时沿用原始夹爪 TCP。未装工具的主盘侧以腕滚转坐标系沿 X 正向 51.460274 mm 的网格最前端为参考。stock 沿用旧版遥操 IK 的 200 mm 虚拟操作点。后两者都是软件参考点，未经实机标定。源 URDF 补入的是无质量固定坐标系。

Python 模块 `g1_changer_description.arms` 中的 `arm_robots` 生成双臂十关节约简模型，`Gravity.compute` 在整机模型上计算双臂重力项。默认骨盆直立、腰部零位、无额外负载。Dex 的 0 至 5.4 rad 电机量按线性关系映射到每指 0 至约 40 mm，零位闭合。此关系尚未实测拟合。
