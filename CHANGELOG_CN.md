# G1 Control Workspace 修改日志

本文件用于记录 `g1_control_ws` 中控制接口、消息、参数和安全逻辑的主要变更。之后每次修改接口或控制逻辑时，都应在这里追加记录，方便长期维护和实机测试追踪。

## 2026-12-23

### 六模型 absolute 与 relative 误差对照（合成输入）

- 新增 mode_benchmark，走真实门控、标定、映射、IK 与 MuJoCo，输入为 72 Hz 合成手柄（0.5 mm、0.1° 噪声，头部持续运动）。动作为上下 10 cm、前后 8 cm、左右 8 cm、腕部滚转 40°，各 3 次，每次 4 s。原始结果在 src/g1_xr_teleop/mode_results.csv，144 行，IK 无拒绝。
- 四种动作合并的位置 RMS，有工具侧（含 stock）absolute 1.3–1.6 mm、relative 3.0–4.8 mm。无工具侧 absolute 2.9 mm、relative 约 9.8 mm。姿态 RMS 有工具侧 5–7°，无工具侧 absolute 10.8°、relative 8.2°。
- relative 改用 0.1 姿态权重后位置误差与 absolute 相同，说明差异来自 IK 权重，不是映射模式。据此将仿真 relative 的默认姿态权重也改为 0.1，实机仍为原值 0.5。设 ik_rotation_weight:=0.5 可复现旧结果。上述 relative 数值为修改前的 0.5。
- 仅为慢速合成动作，不含真人、网络和快速运动。
- **left 模型真人 absolute 仿真** log/quest/20261223-231237-GFd8m5：活动段 72.0 Hz、丢包 0、到达间隔最大 17.7 ms，左夹爪完成全行程。手速低于 0.1 m/s 时误差中位数左 1.3、右 2.6 mm。0.2–0.4 m/s 时 RMS 左 19.3、右 23.7 mm，0.4–0.8 m/s 时左 33.8、右 30.9 mm。整段 RMS 左 15.7–18.5、右 16.4–18.2 mm，拟合滞后 42–70 ms。右侧最大误差 94 mm 出现在重新接管后的限速追赶期。双手中途离开视野停止一次，恢复正常。

### Phase 11 直接 UDP、独立位姿与 absolute

- **卡顿根因（已用对照确认）**：头显的 Settings 窗口（com.oculus.panelapp.settings）打开时，每 10.0 s 请求一次含 DFS 信道的全信道扫描，每次约 3.2 s，期间 Wi-Fi 反复停顿约 0.1–0.2 s。旧会话 z6zd2z 的 165 次停顿分成 13 组，周期和时长一致，两次运动中断都在组内。Settings 保持打开，仅关闭新 APK 的 Wi-Fi 低延迟锁时，UDP 出现 60 次超过 60 ms 的停顿，周期 10.03 s，同时 ping Quest 同步变慢，ping 路由器正常。开启该锁后为 0 次，最长 17.96 ms。因此仅改用 UDP 不能消除卡顿，低延迟锁是关键。
- **真机结果** log/quest/20261223-223441-PdTF9D（both、absolute、纯 Wi-Fi、MuJoCo）：运动段 84 s 为 72.0 Hz，丢包 0，到达间隔 P95 14.19、P99 15.06、最大 19.77 ms，RTT 中位数 3.77 ms。右、左单臂上下 27、25 cm，TCP RMS 2.27、3.16 mm。目标距肩 0.50 m 以内的样本，左、右 RMS 1.38、1.52 mm。双夹爪完成全行程。
- **头部耦合**：手持手柄静止，头转动最多 122°、移动 236 mm，冻结坐标下手柄位置 RMS 左 1.11、右 1.33 mm（含手抖）。同一数据按旧的头部相对映射为 235、253 mm。
- **真机发现的问题**：双手举过头顶后手柄离开摄像头视野，0.3 s 后按设计停止。此前手已超出手臂可达范围，误差最大约 267 mm。恢复时手与机械臂相距 50–60 cm，被 30 cm 接管上限反复拒绝。现改为仿真中按住握把低速靠近，松开即停，超过 1.2 m 才拒绝。非仿真仍拒绝。所有接管过程增加 0.6 rad/s 关节限速，之后逐步放开。新增超出可达范围提示。该修改通过六模型仿真。
- **真人复测** log/quest/20261223-225330-yTnNW6：4 次举高丢失追踪后均能重新接管，含相距 54–69 cm 的情况，靠近途中松开即停。85 s 内 72.0 Hz、丢包 0、到达间隔最大 19.3 ms。
- **已知限制**：复测动作更快、更大。手速约 1 m/s 时位置误差约 30–70 mm，慢速且可达时多为 1–5 mm。前两段去掉接管限速回放，RMS 23.6/20.5、28.4/24.6 mm，实测 24.4/21.4、29.9/29.8 mm，说明快速滞后主要不是限速或通信造成。接管过渡期手臂会落后于目标，误差统计包含这一段。快速跟踪待后续优化。
- quest_sim.sh 默认改为 UDP，launch 的 arm_tracking_mode 默认改为 auto。launch 的 xr_backend 默认仍为 webxr。
- **APK 2.0**：同一追踪空间、同一预测时刻输出头和双手 grip 位姿，带有效与追踪标志、空间代数、停止计数。新增 UDP 与 Wi-Fi 低延迟锁。原有 G1QuestPose 日志保留，另加 G1QuestFrame 供 USB 使用。v1 APK 备份在本机 log/phase10/G1QuestReader-v1.apk。版本号已升高，退回 v1 需先卸载本应用。
- **通信**：g1_link.hpp 与 quest_link.py。局域网广播发现、USB 配对密钥、BLAKE2b 会话密钥、XChaCha20-Poly1305（Monocypher 4.0.2 与 PyNaCl）、防重放、往返时钟同步。旧帧不排队、不补执行。新鲜度按头显采集时刻计算，超时仍为 0.25 s。
- **坐标**：operator_frame.py 在标定时冻结朝向、位置和手柄倾角。按住左 X 1 秒标定。重定位、追踪跳变、重启应用后必须重新标定。--frame head 可复现原耦合映射。
- **absolute**：接管时从当前 TCP 平滑过渡，超过 30 cm 拒绝并提示方向。arm_tracking_mode:=auto 在 UDP 下为 absolute。其他后端默认仍为 relative。
- **IK**：新增 ik_rotation_weight。用两份真实 Quest 轨迹离线回放，权重 0.5 改为 0.1 后，TCP RMS 由 7.54、5.15 mm 降至 2.58、3.31 mm，姿态 RMS 由 11.6°、6.3° 升至 12.8°、6.8°。只在仿真 absolute 下默认启用 0.1。
- **测试**：含真实 C++ 发送端的丢包、乱序、重复、重放、断流和密钥错误测试。六套模型 UDP 到 MuJoCo 冒烟均通过，抬手 8 cm 后稳态误差 1.2–5.4 mm，合成转头时 TCP 位移不超过 0.01 mm，40 cm 远距离接管峰值 0.25–0.37 m/s。此项均为本机回环。共 99 项 pytest 通过。
- 测试中修复：同一发现报文经多条广播路径到达时会生成多个会话，导致无法连接。
- **USB 权限**：新增 scripts/quest_udev.sh 与仅匹配 2833:5012/5013 的 uaccess 规则，已安装并在重新插拔后生效。
- **未测**：APK 2.0 的 ADB Wi-Fi 对照、both 以外五套模型的真人操作、10 分钟连续运行。未控制实机，未修改 PC2。

### Phase 10.1–10.8  Quest 3 纯彩色透视

- 先以 NDK r27、Meta OpenXR SDK v85 和 Khronos Loader 1.1.53 编译原版 C++ 入口，再构建独立的 G1 Quest Reader（com.asanolab.g1.questreader）。仅提交 XR_FB_passthrough 重建层，保留头部相对手柄位姿协议，采用独立日志标签。没有虚拟手柄、蓝框或摄像头视频回传。新旧应用共存，WebXR 仍为默认。
- 增加依赖下载校验、APK 编译签名、USB 安装脚本和 android/g1_quest_reader/README.md。新增 xr_backend:=passthrough，原生两种后端均限制为仿真。64 项自动化测试通过，未控制实机。
- USB 测试 log/quest/20261223-181419-Ne0oc1。用户确认彩色透视可见电脑和仿真跟随，双夹爪全行程，运动段输入 71.93–72.02 Hz。右、左单臂 TCP RMS 7.78、7.82 mm。活动段内相邻输入计数更新最长间隔 27.62 ms。
- Wi-Fi 测试 log/quest/20261223-181644-z6zd2z。透视正常，操作者反馈跟随卡顿。右臂和首次双臂运动期间两次因输入失效关闭安全门，松开后恢复。右臂较长有效段、左臂有效段 TCP RMS 18.23、13.53 mm。补测双夹爪均完成全行程。活动段中可观测到 233.58 ms 更新间隔及一个控制周期计数增加 20。无线调试已恢复 USB 并确认端口拒绝连接。
- 新增 input_timing.json，依据控制循环采样的事件计数统计重复帧、最大增量与更新间隔，不包含失效段末尾的等待，不代表端到端延迟。轨迹和速度不相同，不能把误差差异全部归于网络。未放宽安全门，推荐优先使用 USB。

### Phase 9 原生 Quest 输入与仿真测试

- Quest 3 通过 USB 授权并安装已校验的测试 APK。实测浅绿色背景、蓝框缺字，仍能输出双手位姿、握把和扳机。增加总报文和有效报文分频统计。重复启动时观察到原生进程异常退出，改用 pidof 复用运行中的进程，并新增两项测试，合计 60 项通过。
- USB 实测 both、relative、重力补偿 actual、速度前馈，单右/单左上下行程 186.8/216.8 mm，TCP RMS 5.08/9.72 mm。双手小幅动作左/右为 2.15/2.22 mm，运动段输入约 60.3 Hz。记录目录 log/quest/20261223-175633-lyrEiF。均为 PC 端目标到仿真反馈的误差。
- 增加 scripts/quest_wifi.sh，使用可信网络临时开启 ADB 并比对序列号。本次结束已切回 USB 并确认网络端口拒绝连接。
- Wi-Fi 拔线实测，运动段 53.9–55.0 Hz。单右/单左上下行程 186.5/172.0 mm，TCP RMS 8.25/14.26 mm，双手小幅动作左/右 2.34/3.09 mm。记录目录 log/quest/20261223-180114-vloEh4。两轮动作速度、轨迹不相同。按 60 Hz 控制循环观察，运动段内相邻事件计数更新最长间隔 USB 约 34 ms，Wi-Fi 约 150 ms，不代表端到端时延。
- 保留默认 WebXR。新增仅限仿真的 native 后端、quest_probe、USB 安装校验和显式 Wi-Fi 设备选择。使用 jborbik/oculus_reader 维护分支 9689484 的数据格式。
- 原生 APK 输出头部相对手柄位姿，不含独立头部位姿。缺失任一手柄、无效数据、超时或右 A 会禁止跟踪，需松开双握把重新启用。
- 自动化测试包含六种模型的相对与绝对位姿映射和 IK 限步检查。使用合成原生报文完成 both 相对模式 ROS/MuJoCo 测试，原有仿真回归通过。右 A 和断流恢复逻辑通过合成数据测试。

## 2026-12-21

### Quest 仿真记录

- 新增 scripts/quest_sim.sh、quest_report.py 和 quest_plot.py。仅在本机仿真中按需记录手柄输入、映射后的 TCP 目标、关节命令和反馈，按握把分段输出轨迹误差与拟合滞后。

### Phase 8 双臂速度前馈与离散输入回归

- 仿真新增 sim_tracking 三种配置。默认 velocity 在 1 kHz 下使用线性插值、速度低通滤波、变化率限制和有界提前量。interpolated 采用相同增益和 IK 权重并关闭速度前馈。baseline 保留旧参数。实机不启用这些仿真参数。
- 修复 G1ARM5 近零反馈导致优化器初始步长过小的问题。仅调整求解初值，限步和回退仍以实测值为准。增加插值、超时清零、限幅、阶跃和近零初值测试。
- 新增 tracking_benchmark。both 连续轨迹 TCP RMS 从 10.96 降至 0.94 mm，合成 Quest 输入从 16.54 降至 2.61 mm。默认随机种子下 P95 为 4.44 mm，峰值力矩从 4.62 增至 8.15 Nm。详见[回归报告](src/g1_mujoco_sim/TRACKING.md)。
- 只运行仿真和本机离线测试，未控制实机。删除误建的 .log 软链接，统一维护本文件。

### 双臂模型切换、MuJoCo 与重力补偿

- 新增 g1_mujoco_sim。g1_xr_teleop 使用 g1_changer_description 的 both、left、right、mfc_only、stock、dex1，统一双侧 TCP、关节顺序和重力模型。补全原厂手和无工具主盘的参考 TCP。
- 模式改为 relative 和 absolute。simulation 默认真，拒绝旧 dry_run 参数。仿真只使用 /g1_sim 下的运动话题并禁用行走。仿真 XR 60 Hz、IK 输出限步 0.16 rad、参考速度 4 rad/s，保留实机原速度限制。
- ArmJointCommand 新增可选 feedforward_torques，所有消息使用方需重编。实机前馈默认关闭，增加维度和有限值检查、±10 Nm 限幅、40 Nm/s 变化率、150 ms 超时和状态失效清零。
- 完成 18 组动力学对照和 600 个 IK 样本。both 反馈补偿保持偏移约 0.0002 mm，动态 TCP RMS 10.96 mm，左肩超调 4.50%。详见[结果与限制](src/g1_mujoco_sim/RESULTS.md)。
- 仅执行离线仿真、本机 ROS 闭环、图形及 HTTPS 启停检查。无实机控制，无真实头显操作。

## 2026-07-17

### 修复 locomotion 高频 API 请求的 5 秒阻塞

- 根据实机 `/api/sport/request` 和 `/api/sport/response` 日志，确认旧实现
  每次调用 Unitree API 都临时创建 response subscription。高频发送 `7105`
  时偶发错过 response，随后同步等待固定 `5 s`，导致机器人只执行一小段
  `0.15 s` 速度后长时间停顿。
- 将 `BaseApiClient` 改为持久订阅 `/api/sport/response`：
  - request publisher 和 response subscriber 都在 client 构造时创建。
  - 使用 Unitree `identity.id` 在 pending request 表中匹配响应。
  - 增加异步调用和请求超时清理，不再以 20 Hz 创建/销毁 DDS endpoint。
  - 超时日志打印 `api_id` 和 `identity.id`，方便定位 `7001`、`7101`、
    `7105` 的具体故障。
- `7105 SetVelocity` 改为异步响应处理，不再阻塞 ROS command subscription
  或 keepalive timer；连续多次响应失败后关闭 locomotion gate 并发送零速度。

### 调整 FSM 500 初始化与停止语义

- 节点启动后异步执行一次 `7001 GetFsmId`：
  - 已处于 FSM 500 时直接进入 ready，不发送 `7101`。
  - 不为 500 时调用官方 `Start` 对应的 `7101 SetFsmId(500)`，然后再次
    查询并验证结果。
  - 初始化完成前拒绝速度命令，避免执行启动期间缓存的过期非零速度。
- 速度命令不再隐式设置 FSM；正常运行阶段只发送 `7105`。
- 分离“FSM 已确认”和“当前运动命令 active”状态。`StopMove` 只发送零速度、
  清除当前运动命令，不再把 FSM 500 标记为失效，因此下一次移动不会重复
  发送 `7101`。
- 参考 Unitree 官方 `Move(..., continuous=false)`，新增默认 `1.0 s` 的速度
  有效期，同时保留 `0.30 s` ROS 输入 watchdog 和显式零速度停止。
- 新增参数：
  - `loco_fsm_startup_delay_sec`
  - `loco_api_response_timeout_sec`
  - `loco_velocity_duration_sec`
  - `loco_api_failure_limit`
- 更新 `README.md` 中 FSM 初始化、状态检查、StopMove 和实机调试说明。

## 2026-06-04

### 新增键盘 delta 遥操作 demo

- 新增 `g1_arm_keyboard_delta_teleop` 节点，源码位于
  `src/g1_control_interface/src/apps/g1_arm_keyboard_delta_teleop.cpp`。
- 该 demo 不直接发布 `/arm_sdk`，而是向 `/g1/command/arm_joints` 发布
  `g1_control_msgs/msg/ArmJointCommand`，并设置 `is_delta=true`，复用现有
  arm interface 中用于 RL/遥操作的 delta 累加、关节限位和速度限幅逻辑。
- 默认按键映射：
  - `w` / `s` 控制 `left_shoulder_pitch` 增减。
  - `a` / `d` 控制 `left_shoulder_roll` 增减。
  - 方向键上/下控制 `right_shoulder_pitch` 增减。
  - 方向键左/右控制 `right_shoulder_roll` 增减。
  - `q` 退出 demo。
- 默认每次 key event 发送 `0.01 rad` 的 delta，可通过 ROS 参数
  `delta_step_rad` 调整；按住按键时依赖终端 key-repeat 持续发送小步
  delta 命令。
- 更新 `README.md`，补充键盘 demo 的运行命令、按键映射和
  `delta_step_rad` 参数示例。

### 解耦 arm 实时控制与 loco/FSM 查询

- 发现 `/arm_sdk` 在 unified interface 中只有约 1~3 Hz，且最大间隔约
  `5 s`；官方 `g1_arm_sdk_dds_example` 在相同环境下 `/arm_sdk` 稳定约
  49 Hz。对照后判断问题来自 interface 内部阻塞，而不是 `/arm_sdk`
  topic 或官方 QoS 本身。
- 定位到旧状态发布路径会周期性查询 loco FSM：
  `PublishStatus()` -> `RobotModeManager::snapshot()` ->
  `LocoController::get_fsm()` -> `BaseApiClient::Call()`，其中 API 等待
  response 的超时时间为 `5 s`。当 FSM 查询未及时返回时，会阻塞 ROS
  callback，并影响 arm 的 ROS timer 发布。
- 将 arm `/arm_sdk` 发布从 ROS timer 改为独立控制线程，保持与官方示例
  更接近的结构：
  - 独立线程按 `arm_control_period_sec` 调用控制发布逻辑。
  - ROS executor 中的 service、status、loco API 调用不再阻塞 arm 的
    50 Hz 位置控制循环。
  - `/arm_sdk` publish 放在 mutex 外执行，避免 DDS publish 偶发阻塞时
    长时间占用 arm 状态锁。
- `ControllerStatus` 不再自动查询 FSM，只发布缓存值：
  - 启动时 `fsm_id=-1`、`fsm_mode=-1`，表示尚未查询。
  - `/g1/loco/set_mode` 显式设置 locomotion mode 后更新缓存。
  - `/g1/loco/stop` 和 disable 只更新缓存 message，不主动查询 FSM。
- 不新增手动 FSM 查询 service；如需实时确认 FSM，使用 Unitree 官方查询
  API/工具手动查询。原则是：与实时位置控制无关的状态查询不得阻塞 arm
  或其他位置控制路径。
- 更新 `README.md`，说明 arm 独立 50 Hz 控制线程、FSM 缓存语义，以及
  启动时不阻塞查询 FSM 的设计。

### 调整 set_pose 队列完成判断

- 侧平举测试中，`commanded_positions` 已经等于 `target_positions`，但
  `left_shoulder_roll` 和 `right_shoulder_roll` 的实测误差分别约为
  `0.058 rad` 和 `0.086 rad`，超过原先 `0.04 rad` measured 到达阈值。
  因此 controller 一直认为当前 service target 未完成，后续回原位
  set_pose 命令进入 FIFO 队列后无法开始执行。
- 对照官方 `g1_arm_sdk_dds_example.cpp`：官方示例不使用 `/lowstate`
  判断动作是否实际到达目标，而是按内部命令位置和固定时长推进动作。
- 将 `/g1/arm/set_pose` 队列切换条件改为：内部 `commanded_positions`
  已按限速走到 `target_positions` 时，即认为当前 service target 的命令
  轨迹完成，可以执行下一个队列目标。
- 删除不再使用的 `arm_service_reached_tolerance_rad` 参数。实际关节角误差
  仍通过 `/g1/debug/arm_command` 暴露给用户观察，但不再阻塞 service 队列。

### 从零重建上肢 arm interface

- 基于官方示例 `example/src/src/g1/high_level/g1_arm_sdk_dds_example.cpp`
  的控制思路重写 `ArmSdkController`：
  - 启动后先等待 `/lowstate`。
  - 第一次接管时从实测关节角初始化 `target` 和 `commanded`。
  - 接管后按 `arm_control_period_sec` 固定周期发布 `/arm_sdk`，默认
    `0.02 s`，即 50 Hz。
  - 每次发布完整 arm/waist joints 的 `unitree_hg/msg/LowCmd`。
  - `q` 使用限速后的绝对关节角，`dq=0`，`tau=0`，`kp/kd` 使用默认值
    或命令中给出的稀疏覆盖值。
  - `NOT_USED_JOINT.q=1.0` 表示 arm_sdk 接管；调用 `/g1/arm/stop`
    时按 `arm_release_duration_sec` 逐步降到 `0.0` 并停止发布。
- 重新定义 `/g1/command/arm_joints` 为 RL/遥操作实时 servo 入口：
  - subscription 使用 keep-last-1 + best-effort QoS，避免高频命令排队。
  - `is_delta=true` 时，单条 delta 由
    `arm_servo_max_delta_per_command_rad` 限幅后累加到目标。
  - `is_delta=false` 时，绝对目标不拒绝远目标，而是相对最新实测姿态
    或最近发布姿态按 `arm_servo_max_abs_step_per_command_rad` 裁剪成安全小步。
  - 新命令到达后直接更新当前 servo target，不进入队列。
- 重新定义 `/g1/arm/set_pose` 为单次位置控制入口：
  - service request 被转换成完整 absolute target。
  - 未指定 joint 使用接收请求时的 `/lowstate` 实测角作为保持目标。
  - 如果已有 service target 正在执行，新 request 进入 FIFO 队列。
  - 当前目标的内部 `commanded_positions` 按限速走到 `target_positions`
    后，执行下一个队列目标。
- 清理旧 trajectory/home-return 相关实现和配置：
  - 删除 `arm_trajectory_generator.hpp/.cpp`。
  - 从 `CMakeLists.txt` 移除旧 trajectory generator 编译项。
  - 删除 `arm_home_positions` 配置。
  - 废弃旧参数：`arm_command_timeout_sec`、
    `arm_servo_command_timeout_sec`、`arm_stop_return_home_duration_sec`、
    `arm_stop_return_home_timeout_sec`、`arm_home_reached_tolerance_rad`、
    `arm_home_release_settle_sec`、`arm_hold_on_timeout`。
- 新增/保留的上肢主要参数：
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
- 更新 `README.md` 中 arm 控制、参数和 stop 行为说明，使其与当前实现一致。
- 调整 debug 发布顺序：在每个控制周期内先发布
  `/g1/debug/arm_command`，再发布 `/arm_sdk`。这样当 `/arm_sdk` DDS
  发布链路出现阻塞或 backpressure 时，debug topic 更适合判断 controller
  timer 本身是否稳定。

### 增加上肢命令调试 topic 与实时 QoS

- 新增 `g1_control_msgs/msg/ArmCommandDebug.msg`。
- 新增 `/g1/debug/arm_command` topic，用于发布：
  - `measured_positions`：来自 `/lowstate` 的实测关节角。
  - `target_positions`：interface 内部最新目标角。
  - `commanded_positions`：经过限速后实际发送到 `/arm_sdk` 的绝对位置命令。
  - `control_active`、`trajectory_mode`、`release_after_motion`：控制器状态标志。
- 将 `/g1/command/arm_joints` 订阅 QoS 改为 keep-last-1 + best-effort，避免遥操作/RL 高频命令排队。
- `/arm_sdk` publisher 保持官方示例风格的 reliable depth-10 QoS。此前尝试 keep-last-1 + reliable 可能在部分 DDS 网络中引入 backpressure，导致 controller timer/debug topic 出现低频或长间隔。
- 将 `/g1/debug/arm_command` 改为 best-effort QoS，并把 debug 发布移动到 `/arm_sdk` 发布之前。这样 debug topic 更适合判断 interface 控制循环本身是否稳定，避免被 `/arm_sdk` DDS 发布阻塞误导。
- 将 `/g1/command/arm_joints` 订阅 QoS 从 keep-last-1 + best-effort 回退为默认 depth-10，便于单独排查 QoS 改动是否导致低频或间歇响应。debug topic 保留。
- README 增加 debugging 方法，用于区分 interface 输出不连续和机器人实际响应不连续。

### 上肢控制接口重构：区分 streaming/servo 与 trajectory/debug

- 将 `/g1/command/arm_joints` 明确定位为高频 streaming/servo 控制入口，用于键盘、手柄、遥操作、RL policy 等实时小步命令。
- 将 `/g1/arm/set_pose` 保留为 service-based trajectory/debug 入口，用于单次或多次较大幅度绝对位置目标。
- 新增 `ArmJointCommand` 字段：
  - `is_delta`：为 `true` 时表示使用相对增量命令。
  - `deltas`：相对目标增量，最终会被 interface 累加为 `/arm_sdk` 所需的绝对位置命令。
- `/g1/command/arm_joints` 采用 latest-command-wins 策略：如果尚未到达旧目标就收到新命令，不排队、不等待，直接更新内部目标。
- 控制器内部继续以固定周期向 `/arm_sdk` 发布 `unitree_hg/msg/LowCmd`，并对实际发布的绝对位置命令做每周期限速，保证命令连续。
- streaming 模式下收到新命令时，不再重置已经发布的 commanded position，避免高频控制中的二次动作感和延迟。
- service/trajectory 模式下，大目标会从当前实测姿态开始，按统一速度限制安全移动。

### 新增和调整的安全参数

- 新增 `arm_servo_command_timeout_sec`：streaming 命令超时时间。超过该时间未收到新命令时，控制器保持当前实测姿态，避免继续执行过期目标。
- 新增 `arm_servo_max_delta_per_command_rad`：单条相对增量命令的最大允许幅度，防止键盘、手柄或 RL 客户端误发过大的相对步长。
- `arm_max_position_step_rad` 继续作为每个控制周期的全局最大发布步长，默认 `0.01 rad`，对应官方 `g1_arm_sdk_dds_example` 中 `0.5 rad/s * 0.02 s`。
- 每关节 `joint_limit_max_velocities` 也参与限速，实际每周期步长取 `arm_max_position_step_rad` 和 `joint_limit_max_velocity * arm_control_period_sec` 中较小者。

### 文档更新

- 更新 `README.md`，说明：
  - streaming topic 和 service trajectory 的用途差异。
  - 绝对位置 streaming 命令示例。
  - 相对增量 streaming 命令示例。
  - 新增参数的含义。

### 后续注意事项

- RL/遥操作应优先使用 `/g1/command/arm_joints`，不要用 service 高频控制。
- `/arm_sdk` 仍然只接收绝对位置命令，所有相对增量命令都必须先在 interface 内部转换为绝对目标。
- 后续如果增加 emergency stop、command arbitration、Python client 或仿真适配，也应在本文件中记录。
