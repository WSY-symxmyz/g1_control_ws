# 新会话提示词｜Unitree G1 双臂遥操，Phase 10 基线 → Phase 11

请用中文与我合作，接续 2026-12-23 保存的 Phase 10 基线。先读这份交接和当前代码，简短复述当前状态、优先级、风险及第一步。如果我只让你导入上下文，就先停在这里。若我已明确要求开始 Phase 11，按下文顺序推进，先做 11.1，不必再让我复述已确认的方案。不要把计划、验收目标或过去某次实验当作当前已经验证的功能。

## 1. 最重要的边界与目标

- 我们自己从零搭建 G1 控制工作区。最终想用同一套模型和控制接口完成双臂与夹爪遥操、腕部 D405 手眼标定、示教记录与回放、仿真训练、IL/RL 和安全的实机迁移。近期先解决无线实时性、稳定坐标系和绝对遥操。以后再讨论虚拟手柄、坐标轴、机器人状态面板、相机回传、碰撞与接触、Isaac Sim 等。
- 当前只允许外部 Ubuntu 电脑上的离线运算、Quest 3 输入、ROS 2 本机仿真和 MuJoCo。**暂不控制 G1 实机**。不要启动实机节点、发布实机命令、启用行走、修改 PC2（机载电脑）或放宽安全门。Quest 硬件测试不等于机器人实机测试。后续实机阶段须另获明确授权。需要我操作头显时，给我英文菜单名、明确动作、时长、完成标志，等我反馈。
- 我已同意 Phase 11 的顺序和目标。最高优先级是 Wi-Fi 无线，优先解决卡顿，日常摆脱 USB、ADB 和浏览器。**未来默认模式为 absolute**，保留 relative。当前已测基线仍为 relative，现有 WebXR 仍为默认后端。先保留可复现基线，新路径验证后再改默认。保留原版 APK、自研纯透视 APK 的 USB 回退和 WebXR。不要混淆输入后端、传输方式、跟踪模式与机器人配置。
- 默认先用 both，稳定后回归另外五套。每阶段给出实测结果、未通过项、文件位置和复现命令，更新 README.md 和 CHANGELOG_CN.md，别再创建 CHANGELOG_CN.log。没有证据时不要声称根因或性能已达标。

## 2. 仓库与环境

- 本机父目录 /home/asanolab_user/unitree_ros2，独立 Git 仓库 /home/asanolab_user/unitree_ros2/g1_control_ws，远端 git@github.com:WSY-symxmyz/g1_control_ws.git。本文其余相对路径以该独立仓库为基准。先检查 git status、分支、远端与最新提交，保留用户改动。不要在父仓库误提交，不要强推，不上传 build、install、log、密钥、个人照片或原始实验数据。
- 遵循本地 unitree-g1-ros2、ros2-engineering-skills 适用说明。优先阅读 README.md、CHANGELOG_CN.md 最新部分、src/g1_xr_teleop/README.md、src/g1_changer_description/README.md、src/g1_mujoco_sim/RESULTS.md 与 TRACKING.md、android/g1_quest_reader/README.md。旧文档若与代码冲突，核实代码、launch、脚本和实际测试。官方参考在父目录 xr_teleoperation，避免改官方工作区。
- Ubuntu、ROS 2 Humble、Python 虚拟环境 ~/.venvs/g1_xr_teleop，MuJoCo 3.3.7、Pinocchio 3.3.1。模型预览另有 ~/.venvs/g1_description。ROS 环境按父目录 setup.sh 顺序加载。仿真入口 scripts/quest_sim.sh 强制 simulation=true，ROS_LOCALHOST_ONLY=1、ROS_DOMAIN_ID=97、rmw_fastrtps_cpp、取消 CYCLONEDDS_URI，运动话题仅 /g1_sim/，禁用行走。不要全局改动实机 DDS 环境。
- 可用的本机回归命令如下。注意源码和 install 中副本可能不同，改后先构建，在新终端重新加载。消息接口有变化时重编全部依赖。运行冒烟测试前关闭其他同域仿真。

```bash
cd /home/asanolab_user/unitree_ros2/g1_control_ws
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

## 3. 模型、控制和已完成的工作

- src/g1_control_msgs 与 src/g1_control_interface 是消息、控制管理与实机接口层。历史上解决过 locomotion 高频请求阻塞、FSM 500、臂与行走独立门控等。ArmJointCommand 增加可选 feedforward_torques。实机前馈默认关闭，含有限值、维度、±10 Nm、40 Nm/s、150 ms 等保护。不要将仿真增益、速度或超时直接搬到实机。
- src/g1_changer_description 统一六套 URDF、STL、TCP、动力学、MuJoCo 预览、RViz 和 Gazebo 静态导出。both 双快换 + Dex1-1 + D405，left/right 仅相应侧完整、另一侧保留腕侧主盘，mfc_only 双侧仅主盘，stock 宇树原厂 23DOF mode 10 橡胶手，dex1 双侧直装参考配置。前四套以 G1_Changer_4configs.zip 为基础，以当前仓库模型为准，别退回旧的照片估算版。
- 早期左臂测量的法兰至夹爪安装面约 90 mm、支架环至安装面约 23 mm 仅供复核。不要额外添加此前圆柱占位件。dex1 直装位姿和惯量仍待核对。D405 机械帧不是已标定光心。两侧统一 left_gripper_tcp/right_gripper_tcp。stock 的 200 mm 和无工具主盘侧约 51.46 mm 是软件参考点。夹爪电机 0–5.4 rad 至单指约 0–40 mm 的线性映射待辨识，碰撞模型暂缓。质量惯量、摩擦、实际负载和外参未做完整实机辨识。
- Phase 1–7 已将 g1_xr_teleop 的 IK、重力补偿、模型选择与 g1_mujoco_sim 接通。G1ARM5 每臂 5 轴，双臂共 10 轴，无法保证任意六维 TCP 位姿同时可达。仿真固定骨盆、腿腰固定、自由空间、无外载。仿真使用 actual 反馈姿态计算重力。18 组重力对照和 600 个 IK 样本已完成。both 的 off/target/actual 动态 TCP RMS 约 30.53/10.16/10.96 mm。旧 unitree 模式已改名 absolute，原 dry_run 已改为 simulation。
- Phase 8 已实现 baseline/interpolated/velocity 对照、1 kHz 仿真、速度前馈、插值、低通、变化率限制和有界提前量。仿真 XR 控制 60 Hz，参考限速 4 rad/s，IK 限步 0.16 rad。both 连续轨迹 0.94 mm，合成 Quest 离散输入 2.61 mm，六模型该组回归均在 3 mm 内。只适用于给定合成轨迹，真实 Quest 未普遍达到 3 mm。关注力矩峰值、姿态误差和超调。
- Phase 9 用 jborbik/oculus_reader 维护分支 9689484，包名 com.rail.oculus.teleop，绿色画面、蓝框缺字。WebXR 实测约 30.28 Hz，原版 APK USB 约 60.3 Hz，ADB Wi-Fi 约 54–55 Hz。原版单手报文存在左右标记问题，PC 拒绝缺少任一手的报文。避免对运行中 APK 重复发送启动意图。
- Phase 10 已在 android/g1_quest_reader 实现独立 APK，包名 com.asanolab.g1.questreader，入口 app/src/main.cpp。复用 Meta OpenXR SDK v85 和 Oculus Reader 的头部相对协议，仅提交 XR_FB_passthrough 重建层。已验证彩色透视能直接看电脑和 MuJoCo。没有绿色面板、虚拟手柄、摄像头视频回传或 UDP。两个 APK 均在 Quest 上。当前输入以 Android 日志 G1QuestPose，经 ADB USB 或 TCP、Python subprocess 到 native_input.py。APK 状态标签 G1QuestReader。安全门含失焦、追踪无效、超时、右 A 停止和松开双握把再使能。64 项自动化测试通过。
- Android 构建脚本为 scripts/quest_android_deps.sh、quest_apk_build.sh、quest_passthrough_install.sh。使用 JDK 11、CMake、NDK r27、Khronos Loader 1.1.53，本机依赖缓存 log/phase10，保留 local-debug.jks 以便原签名升级。绝不提交签名密钥。ADB 在 log/phase9/platform-tools/adb。下载和缓存文件不随 Git 迁移。改 APK 前保留可回退版本，不卸载原版。

## 4. 最近实测、如何复现和分析

```bash
cd /home/asanolab_user/unitree_ros2/g1_control_ws
./scripts/quest_sim.sh passthrough usb
# 其他独立选择，逐次运行，Ctrl+C 结束并生成报告
./scripts/quest_sim.sh native usb
./scripts/quest_sim.sh
```

旧无线对照仅限可信局域网，USB 连接时用 ./scripts/quest_wifi.sh start，核对序列号后拔线，执行 ./scripts/quest_sim.sh passthrough wifi IP:5555。结束后用 ./scripts/quest_wifi.sh stop IP:5555，核验端口关闭。IP 动态分配。上一轮已关闭仿真、应用和无线调试。当前尚无可用的 udp 启动命令。

- 本机 log/quest/ 下原版 USB 20261223-175633-lyrEiF、原版 Wi-Fi 20261223-180114-vloEh4、新版 USB 20261223-181419-Ne0oc1、新版 Wi-Fi 20261223-181644-z6zd2z。文件包括 session.jsonl、segments.csv、samples.csv、tracking.png，新版另有 input_timing.json。参阅 scripts/quest_report.py、quest_input_report.py、quest_replay.py 和 src/g1_xr_teleop/g1_xr_teleop/session_log.py。
- 新版 both + relative，USB 71.93–72.02 Hz，活动段最长观察更新间隔 27.62 ms，右/左单臂 TCP RMS 7.78/7.82 mm，无运动中断。操作者主要做上下动作，但目标 X 方向范围约 151/136 mm，Z 约 178/154 mm。头部耦合是待检验假设。
- ADB Wi-Fi 约 65–72 Hz，最长活动段更新间隔 233.58 ms，单个控制周期计数最多增加 20。用户明确感到卡顿，运动中两次输入失效停止。右侧较长有效段/左侧 TCP RMS 18.23/13.53 mm。补测确认双夹爪可完成全行程。两轮轨迹不同。控制周期观察到的计数增量不等于精确网络包时刻，间隔统计不包括失效前最后等待，不能据此断言根因。
- 实测 TCP RMS 按相同时刻映射目标位置与仿真反馈 FK 位置的三维距离平方均值开根，不作事后时间平移。另报目标至 IK、IK 至伺服反馈、姿态、P95、峰值、拟合滞后、有效时长及失效次数。误差分量不能直接相加。拟合滞后不等于网络端到端延迟。

## 5. Phase 11 已同意的执行顺序，尚未实施

1. **11.1 先诊断**。保留 USB 和 ADB Wi-Fi 对照，增加会话 ID、递增序号、追踪/焦点标志、Quest 采集与发送、PC 到达与控制取样、IK 完成、仿真反馈等时间戳。区分 OpenXR 预测显示时间和实际采样时间，使用单调时钟。不同设备先估计时钟偏移、漂移和 RTT，不直接相减。量化抖动、间隔 P50/P95/P99/最大、丢包、乱序、突发、数据年龄和重复取样。检查无线信号、频段、节能、ADB、Logcat、接收队列和调度，先测再改。
2. **11.2 原生 UDP**。自研 APK 增加网络能力，C++ 发送端和 PC 独立接收线程。版本化紧凑报文预留头和双手独立位姿、按钮、摇杆、握把、扳机、有效性和认证。约定字节序、单位、四元数顺序、时间基准。只消费最新有效帧，丢弃旧帧、异常和乱序，不补执行积压动作。保留原有诊断通道和回退选择。
3. **11.3 发现与安全**。探索 mDNS 或局域网广播发现、手动 IP 回退、首次可信配对及记忆。发现不授予控制权。使用成熟库做会话认证、完整性与防重放。停止事件应锁存和重复传递，失联、失焦、无效追踪、重定位均安全保持，恢复时松开握把再使能。30/80–100 ms 是仿真候选值，先测再定。不得靠放宽超时掩盖卡顿。日常目标是手动打开 APK 后自动连接，不依赖 USB、ADB、5555 端口或浏览器。首次安装与升级仍可走 USB。
4. **11.4 三路对照**。同场景、同配置、同轨迹尽量控制变量，对比 USB、ADB Wi-Fi、直接 UDP。保留 relative 基线，先隔离传输差异，再引入坐标变化。离线回放、丢包/延时/乱序/断流测试结合真实 Quest，记录每轮日志。
5. **11.5 独立位姿**。当前 APK 用 inverse(T_world_head) × T_world_controller，头部平移、俯仰和滚转会进入动作。改为同一追踪空间和同一时刻输出头、左右手柄 grip pose，优先 STAGE，支持 LOCAL 回退。保留参考空间类型、有效性与重置事件。不要把头显当身体固定基座。
6. **11.6 标定**。建立并冻结操作者标定坐标系，标定朝向、位置、手柄至 TCP 旋转和机器人工作空间映射。检查 OpenXR 与机器人坐标轴、左右符号、比例和工具偏置。固定手柄，单独转头、低头、前移，测虚假目标位移。追踪重定位或空间突变时暂停并重新标定。
7. **11.7 absolute 默认**。检查 calibration.py、xr_input_adapter.py、native_input.py、xr_teleop_node.py、launch、YAML、脚本和文档，尤其 scripts/quest_sim.sh 当前硬编码 relative。绝对模式沿用固定标定关系，初始比例 1.0，握把仅使能，松开保持，重新握住不重新定义原点。加入接管距离、平滑过渡、关节限速与不可达处理，防止跳变。relative 继续支持按握把建立增量锚点。两种模式均剔除头部运动耦合。
8. **11.8 验证**。both 优先，先合成/回放再 Quest + MuJoCo。静止、单臂上下约 10 cm、双臂、扳机、转头、松开再接管、右 A、失焦、断网恢复及持续运行。比较动态 TCP、姿态、IK/伺服、通信时序与操作者体验。不要把 5DOF 不可达误判为网络问题。
9. **11.9 USB 持久化**。本机多次出现 no permissions。Bus/Device 编号会变，见过 2833:5012 和 2833:5013，硬件序列号一致。现有 setfacl 是临时方案。拟配置仅匹配目标设备的最小权限 udev 规则，优先本地登录用户 uaccess，避免全局放开权限。系统写入需本机管理员认证。Android 的 Always allow from this computer 和稳定的 ADB 密钥与 Linux 设备权限是两个问题。无需在提示词或 Git 暴露设备序列号。
10. **11.10 六模型回归与文档**。保留所有兼容入口，覆盖 ROS 仿真隔离、APK 选择、重连、拒绝非仿真、控制门与报文测试。更新构建、安装、回退、启动、日志分析命令和 CHANGELOG_CN.md。报告已测/未测、失败、风险，不自动进入实机阶段。

## 6. 候选验收目标

无线有效输入 ≥70 Hz，接收间隔 P95 ≤20 ms、P99 ≤30 ms，活动段最长间隔尽量 <50 ms，持续 10 分钟没有异常中断。固定手柄时头动引起的目标位移 RMS 尽量 <3 mm。真实动态跟踪另行评估，长期希望降至 3 mm 以内。上述为仿真工程目标，未验证达标，不构成实机准入标准。后续再讨论工具与相机外参、实测动力学、接触碰撞、数据集质量、策略训练及分阶段的实机安全验证。
