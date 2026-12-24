# G1 Control Workspace 修改日志

本文件用于记录 `g1_control_ws` 中控制接口、消息、参数和安全逻辑的主要变更。之后每次修改接口或控制逻辑时，都应在这里追加记录，方便长期维护和实机测试追踪。

## 2026-12-25

### 部署整理

- 双臂遥操（不含夹爪）的仿真与真机部分作为稳定基线，之后以修复问题为主。
- 新增 scripts/install.sh、scripts/env.sh、requirements.txt 和 requirements-webxr.txt。脚本不再依赖上级 setup.sh。原版 setup.sh 写死 foxy 和 enp3s0，克隆后无法直接使用。网卡按 192.168.123.x 地址自动识别，可用 G1_NET_IF、UNITREE_ROS2、G1_VENV 覆盖。
- 补全依赖：PyNaCl 此前未写明，新环境还需要较新的 packaging 和 typing_extensions。package.xml 补充 unitree_hg、unitree_api、g1_control_interface、python3-yaml。
- README 重写为安装、练习、真机和故障排除，新增 docs/QUICKSTART_CN.md。原有接口与参数说明移至 docs/REFERENCE.md。
- 仓库采用 Apache-2.0，第三方部分见 NOTICE 和 LICENSES。
- 推送后的代码对真机做只读检查通过：网卡自动识别正确，/lowstate 1052 Hz，最长间隔 7.7 ms。FSM 为 0，未测试控制。
- 验证：在同一台电脑的全新目录中克隆宇树原版仓库，使用空的 HOME 和新虚拟环境安装。129 项 pytest、robot_smoke、stock、dex1、both 的 udp_smoke、quest_robot.sh --fake --check 和 quest_sim.sh 启动均通过。系统软件包、APK 构建和另一台电脑未验证。

### 首次戴头显的假机器人演练与活动范围调整（真机待测）

- left 模型、slow 档、228 s。72 Hz 输入 0 丢包。左臂 14 次停稳误差中位数 2.0、最大 4.6 mm。力矩拟合得到负载系数 0.97–1.00、摩擦 0.75–0.79 Nm，与设定值 1.0 和 0.8 相符。计算耗时 P99 18.5 ms，超过 16.7 ms 周期，未造成停止。
- 操作者反映靠近腹部和伸直举高跟不上。主因是首次实机时设的 TCP 限位盒（前 0.42、上 0.35、内侧 0.06 m），不是碰撞保护。手最远到前 0.66、上 0.79 m，左臂可达约前 0.52、上 0.83 m。
- 限位盒改为可选。quest_robot.sh --box first|wide，假机器人默认 wide，**实机仍默认 first**。wide 为前 0.55、上 0.65、内侧越过中线 0.06 m，身体由碰撞保护负责，22 mm 限值不变。
- 用同一轨迹在孪生回放，左手误差中位数 first → wide：腹部 45 → 12，双手靠拢 41 → 8，前伸 203 → 110，举高 409 → 185 mm。后两项剩余误差来自手超出臂长。最小间隙 22.4 mm，关节力矩峰值由 7.4 升到 9.5 Nm。
- 修复误判堵转：控制器肘部软限位为 2.0 rad，IK 用 URDF 的 2.09 rad，手臂举高折叠后目标永远到不了，1.5 s 后被放松。实机 launch 现从 joint_limits.yaml 读取限位并内缩 0.02 rad 交给 IK。
- 随后按操作者意见取消限位盒：IK 本身受关节限位约束，够不到时停在最近处，身体由碰撞保护负责。假机器人和实机默认均为 --box none，first 和 wide 仅作可选。
- 第二次演练（left、slow、124 s、0 丢包、无限位盒）：左手前 23 s 未跟随，因为接管距离约 47–50 cm，超过 45 cm 上限，5 次握持均被拒绝。静止位到标定位本来就有约 43 cm。上限改为 80 cm，接近速度仍为平均 0.12 m/s。
- 同一次演练中，操作者头部在标定后前移约 13–22 cm，手贴腹部时目标仍在机器人前 0.20 m，机械臂误差仅约 1–2 cm。坐标系在标定时固定，人移动后手与机器人身体的对应关系随之偏移。新增一次性终端提示，水平偏移超过 10 cm 并持续 1 s 时触发，不改变控制。
- 双臂靠近段的最佳匹配延迟，左 120、右 140 ms，左臂没有固有的更慢现象。
- 第三次演练（left、slow、99 s、0 丢包，含前平举、上举、侧平举和屈肘）：总误差中位数左 41、右 76 mm。扣除够不到的距离后，RMS 左 103、右 83 mm。分别有 58% 和 65% 的时间至少一个关节达到 0.5 rad/s 限速。屈肘段左 172、右 61 mm RMS，左手确实更慢。
- 同一动作在孪生回放，跟随误差 RMS：slow 左 104、右 84，normal 44、35，fast 22、21 mm。slow 与实测一致。力矩峰值 9.5、10.5、10.4 Nm，最小间隙均为 19.1 mm。
- 修复误停：IK 目标超前实测 0.2 rad 时，跳变检查会停住双臂，本次停了 1.4 s。现把超前量限制在 0.18 rad，控制器自身的 0.05 rad 窗口不变。
- 新增 quest_error_plot.py，每次运行后自动生成 tracking_error.png，区分够不到的距离与尚未追上的误差。
- **佩戴方式**：quest_robot.sh 和 quest_sim.sh 新增 --wear head|neck。neck 先用 scripts/quest_wear_setup.sh 测量一次头显挂在脖子上的倾角，以及双手中点相对头显的位置，以头戴标定为基准，存于 ~/.config/g1_quest/wear_neck.json，不入库。脖戴标定用该倾角换算人的朝向，并按脖子与手的相对位置检查姿势，目标位置仍以双手为基准。单元测试中两种佩戴的目标一致。首次真人测量 3 轮，头显下倾约 22°，左右偏 6.5°，比头戴低 16 cm，各轮倾角相差最多 5.0°。此后两个脚本的 UDP 方式默认 neck，launch 文件和其他输入方式仍为 head。
- **碰撞间隙**由 22 mm 改为 5 mm，仿真、假机器人和实机相同，实机可用 --gap 5–50 调整。上臂最小外张角由 0.12 改为 0.06 rad，标定姿态下上臂离躯干约 18 mm。外张角为 0 时手臂会卡在其他构型，回标定位差 102 mm，与间隙大小无关，因此未采用。
- 5 mm 随机对抗，六模型、两种对象、共 24 次：无接触，实机孪生最近 9.0，理想仿真最近 2.0 mm。模型不含线缆、外壳和安装误差，实机余量未知。
- 验证：128 项 pytest，reach、clap、robot_smoke、udp_smoke 通过，测量程序到脖戴遥操的全流程用合成头显通过。
- 首次脖戴遥操（left、slow、5 mm、99 s、0 丢包）：停稳误差中位数左 3.1、右 2.7 mm，最小间隙 6.6 mm，无接触。双手高于骨盆约 0.53–0.56 m 和 0.83–0.87 m 时各有一次手柄丢失，0.35 m 以下没有。前伸方向比头戴那次偏右约 6°，与带子造成的偏转相当，未修正。大幅动作时左手末端最多偏离直线约 12 cm，推测为各关节分别限速所致，待验证。
- **第二次实机**（left、slow、脖戴、--gap 20、155 s、0 丢包）：左手误差中位数 8.5、RMS 13.9 mm，右手 12.9 mm。左臂负载系数 1.011，称重得到验证。左右肩俯仰摩擦 0.57 与 0.29 Nm，左右肘 0.54 与 0.43 Nm。右手装的是原假手，与模型不同，未处理。
- 实机左臂一停一冲，有两个原因。(1) 静摩擦黏滑：指令平滑，但肩和肘有 15–18% 的运动时间几乎停住。单关节模型取静摩擦 0.8、动摩擦 0.5 Nm 可复现。(2) 指令未执行：反推执行的指令年龄，有 6 次电机持续使用旧指令，最长 0.73 s，其中一次双臂同时冻结。首次实机和假机器人没有。最可疑的是后来加入的记录程序也订阅了 /arm_sdk，使 DDS 可能改用组播，尚未证实。
- 记录程序改为读取 /g1/debug/arm_command，不再订阅 /arm_sdk。ArmCommandDebug 新增 kp、kd、feedforward_torques、weight。发给电机的指令不变。
- **第三次实机**（left、normal、脖戴、--gap 20、约 100 s 操作、0 丢包）：误差中位数左 11.9、右 12.6 mm，手速 0.3 m/s 以上时约 35 和 40 mm。旧指令冻结 0 次，上次为 2.5 次/分钟，支持记录程序订阅 /arm_sdk 是起因。左肩俯仰停顿比例随关节速度下降：0.04–0.15 rad/s 时 21%，0.15–0.35 时 6%，0.35 以上 0%，与静摩擦黏滑一致。左右肩俯仰摩擦 0.68 与 0.40 Nm。电机最高 46 °C，左臂力矩峰值 7.6 Nm。
- **静摩擦补偿**（默认关闭，quest_robot.sh --smooth 开启）。对第三次实机的手部动作做对照回放：无摩擦时左肩停顿约 1%，加入静摩擦后 20%，实机 19%，均与 20 mm 间隙无关。该次左上臂 98% 的时间贴着间隙边界，只让误差多约 2–3 mm。
  - 控制器对肩俯仰、肩外展和肘附加推力，按指令速度和剩余误差平滑变化，静止时趋于 0，上限为实测滑动摩擦的 80%（0.22–0.50 Nm）。这些关节阻尼由 1.5 改为 3，与宇树 xr_teleoperate 的手臂设置相同。指令超时或反馈丢失时立即取消。
  - 孪生回放：左肩停顿 20 → 7%，误差中位数 10.6 → 7.3 mm。真实摩擦为假设值 30% 时不发生振荡。加大跟踪噪声静止时，末端抖动 0.25 → 0.61 mm。
  - 真实控制器对接假机器人，匀速慢速上下：左肩停顿 10.3 → 0%。obstacle、feedback_loss、network、clap 在开启时通过。
  - 假机器人默认改用实机拟合的各关节摩擦，静动摩擦比 1.6 为假设值。
- **第四次实机，开启静摩擦补偿**（left、normal、脖戴、--gap 20 --smooth、208 s、0 丢包）：左手误差中位数 11.9 → 3.5、右手 12.6 → 5.6 mm，左手停稳误差 5.7 → 1.3 mm。左肩俯仰慢速停顿 21 → 6%，左肘 17 → 7%。指令冻结 0 次。操作者观察到慢速更顺，静止时无抖动。
  - 操作者指出目标指令也在跳。逐级检查：关闭补偿时，左肩发出指令的速度波动 0.77，高于同一手部动作单独求 IK 的 0.51；开启后为 0.62 与 0.65，额外的跳动消失。推测为关节卡住后经实测角反馈回指令。
  - 开启补偿时，上臂贴近躯干与打开的慢速误差为 4.2 与 4.0 mm，无明显差别。
  - 快速大幅动作误差仍大，手速 0.4 m/s 以上 RMS 约 88 mm。孪生回放同一动作，开关补偿为 71 与 72 mm，与补偿无关。电机最高 50 °C。
- **第五次实机**（left、fast、5 mm、摩擦补偿、146 s、0 丢包）：误差中位数左 4.4、右 5.8 mm，最小间隙 6.6 mm，电机最高 52 °C。慢速误差左 4.8 mm，normal 那次为 3.6 mm，左肩停顿 6% 与 5%，左肘 4% 与 2%。
- **修复贴近身体时的剧烈抖动**：左手用力靠近腹部时，碰撞保护每帧在不同滑动方向间切换，指令以 60 Hz 跳变。3.5 Hz 以上的关节速度，实机 0.38、孪生复现 0.37 rad/s，正常运动约 0.11。与速度档、摩擦补偿和间隙无关。
  - 距边界 12 mm 以内时，每周期步长上限由 0.06 改为 0.02 rad，并对步长取平均（0.3），平均后仍检查真实间隙。
  - 孪生中降到 0.12，再向内推 6 和 10 cm 同样平稳。六模型随机对抗无接触。离开边界时略慢，可能向外冲过约 0.8°，约 0.5 s 收敛。**实机待验证。**
- **第六次实机，验证抖动修复**（left、默认设置、仅左手、73 s、0 丢包）：贴腹部停留约 5 s，最小间隙 6.4 mm，3.5 Hz 以上的关节速度为 0.08–0.09 rad/s，上次同等力度时为 0.17–0.37。误差中位数 4.6 mm。这次手最多比手臂多压 17 mm，上次剧烈抖动时为 79 mm，因此**用力压的情况仍只在孪生中验证**。右手未测。
- 默认值：quest_robot.sh 为 normal、neck、absolute、5 mm、摩擦补偿开启。
- 会话记录新增 hands，即限位前的手部目标。此前的评估只看限位后的目标，会漏掉这类误差。
- 新增 quest_robot_eval.py（自动生成 evaluation.txt）、feature_smoke 的 protocol 和 reach 场景。
- 更正：此前“左臂超重 25%”是假设。零件均已称重，质心偏 2 cm 只改变肩部力矩约 0.17 Nm。假机器人默认负载改为 1.0。
- 验证：116 项 pytest，reach 10/10，obstacle、clap、gripper、independent、robot_smoke 通过。举高区域的随机对抗 35 轮最小间隙 16.8 mm，均能恢复。

## 2026-12-24

### Phase 12 快速跟踪与 Phase 13 碰撞保护（离线完成，真机待测）

- **仿真与实机差异**：新增 g1_mujoco_sim/twin.py，复现实机控制律、增益、摩擦和负载。用首次实机的左臂目标逐项回放，TCP RMS 从仿真的 4.0 mm，加入 0.5 rad/s 关节限速后为 50.6 mm，再加实机控制器、摩擦 0.8 Nm、躯干接触和 25% 额外负载后中位数为 16.7 mm。实机为 60.2 mm，中位数 18.9 mm。孪生与真实轨迹的 RMS 差由 60 降到 27 mm。限速是首要因素。摩擦与负载为假设值，待力矩数据辨识。
- **实机跟踪**：控制器新增 arm_speed_rps（上限 1.5）和 arm_velocity_feedforward，默认不变。IK 可从上次指令求解（ik_reference:=command）。孪生含 0.8 Nm 摩擦和 25% 超重，回放实机动作 RMS：原方案 35.6 mm，slow 31.9、normal 17.6、fast 14.8 mm，均含碰撞保护，力矩峰值约 9 Nm。
- **仿真跟踪**：速度前馈范围由 ±1 扩到 ±4 rad/s。快速晃动回放 RMS 由 23.1 降到 18.5 mm，启用碰撞保护后为 22.4 mm。Phase 8 合成 Quest 回归 both 由 2.61 变为 2.24 mm，力矩峰值由 8.15 增至 9.04 Nm。
- **碰撞保护**：clearance.py 同时约束最近的 12 对部件，按剩余间隙减速，并沿边界滑动。考虑关节滞后造成的实际路径和张开的夹爪。限值 22 mm，梯度与数值差分一致，单次约 4 ms。仿真默认开启，collision_guard:=false 可关闭。
- guard_benchmark 随机让双手穿胸、交叉、贴髋。最终代码 36 次运行共 288 轮，六模型均未穿入，均能恢复。实机孪生最小间隙 16.6 mm，理想仿真最小 2.7 mm（stock）。关闭保护时最深穿入约 89 mm。未建模线缆、外壳、衣物和环境物体。
- **专项测试** scripts/feature_smoke.py，用真实控制器、实机 launch 与 APK 链路代码对接假机器人，13 个场景均通过：重力补偿开关、四种速度请求、障碍物堵转、负载突增、反馈丢失、丢包与断流、双臂独立、夹爪、双手对撞、1 分钟连续双臂运动。
  - 重力补偿关闭时左臂抬高误差 220 mm，开启后 2.4 mm。位置项受 0.05 rad 窗口限制，kp 60 时最多 3 Nm，与电机能力无关。
  - 请求 5 rad/s 时指令仍限制在 1.5 rad/s。负载突增到 1.75 倍时误差约 25 mm，无误报堵转。
  - 1 分钟连续双臂运动无异常停止，最小间隙 22.1 mm。
- **专项测试发现并修复**：/lowstate 中断后控制器仍报告在线，手臂盲动约 10°，现按新鲜度上报，遥操立即停止且须松开再握，盲动降到 2.5°。保护未考虑手臂惯性，高速时有一次穿入 7.3 mm，现按当前速度预测。IK 改用解析雅可比，耗时减半，结果差异小于 1e-5 rad。
- **其他保护**：堵转 1.5 s 后放松该臂，需松开再握。IK 持续误差超过 30 mm 时尝试另一构型。接管限速同样约束碰撞保护的绕行。修复保护首周期的手腕跳动。
- **手柄振动**：APK 2.1，接管 1 短，标定 2 短，警告 3 短，停止 1 长。协议回环测试通过，头显尚未安装和测试。
- 启用保护后双臂连续运动的单次计算 P95 9.3、P99 14.4 ms，60 Hz 周期为 16.7 ms。
- quest_robot.sh 新增 --speed slow|normal|fast，默认 slow。--fake 打开带窗口的假机器人，运行同一套实机程序，可戴头显演练。
- **跟踪误差普查** tracking_map，实机孪生，left 模型 870 次试验，其余五套抽查 845 次。原始数据与图在本机 log/tracking_map。
  - 工作空间（25% 超重、0.8 Nm 摩擦、手保持水平、停稳）：限位盒内左臂 74% 可达，可达处位置误差中位数 7.5、P90 14.8 mm，姿态中位数 20°。无工具的右臂在同一限位盒内仅 24% 可达，可达处中位数 7.0 mm。贴近身体处因碰撞保护误差可达 25–110 mm。
  - 手速（10 cm 往返、负载准确）：左臂 RMS 达到 10 mm 时的峰值手速，slow 0.13、normal 0.22、fast 0.25 m/s。0.5 m/s 以上三档接近，均为 33 mm 以上，主要受 3 Nm 位置项限制。
  - 敏感度（240 组随机参数）：停稳误差主要由负载偏差决定，标准化秩回归系数 0.92，摩擦 0.11，反馈延迟 0.04。负载偏差 ±10% 内中位数 3.0 mm，+45% 以上为 34 mm。
  - 全部试验中的最小间隙约 20 mm。
- 验证：114 项 pytest、六模型 UDP 冒烟、三档速度加 25% 超重的 robot_smoke 均通过。
- 仿真进程被强制结束后可能残留 Fast DDS 共享内存锁，使同一域的后续节点启动时卡住，`fastdds shm clean` 不一定能清除。仿真脚本启动前会运行 scripts/sim_dds_clean.sh，只删除本仿真域内无人使用的文件。实机使用 CycloneDDS，不受影响。

## 2026-12-23

### 实机双臂遥操入口与首次实机遥操

- 新增 scripts/quest_robot.sh，仅双臂、UDP、absolute，默认 left 模型且不启用夹爪。先做只读检查，操作者输入 MOVE 后才启动。Ctrl+C 先停遥操，再调用 /g1/arm/stop 释放，最后关闭控制器。普通 launch 仍禁止 UDP 控制实机。
- 控制器新增 enable_loco:=false，不发送任何行走接口请求。原实现启动 0.5 s 后会自动请求 FSM 500。关节反馈由 10 Hz 提高到 50 Hz，状态仍为 10 Hz。
- 修复：按住右 A 时持续以实测角为目标，无补偿时会缓慢下沉，改为只锁存一次。实机启用重力前馈，松开和断流后继续支撑锁存姿态。接管成功前不发送任何手臂命令，包括接管被拒绝时。
- 实机限制：TCP 工作空间限位盒、接管上限 45 cm、平均 0.12 m/s、接管关节限速 0.35 rad/s，控制器仍为 0.5 rad/s。没有碰撞检查。
- robot_smoke.py 用真实控制器程序对接 MuJoCo 假机器人，负载误差 0、±20% 均通过。保持漂移不超过 0.2°，右 A 不超过 0.6°，遥操进程崩溃后下沉约 4°，关节峰值 0.86 rad/s。
- 真机只读检查：站立、FSM 500、手臂力矩与 left 模型最大相差 0.44 Nm。未发送控制命令。
- **首次实机遥操** log/robot/20261223-234732-zvknj1（left、absolute、夹爪关闭）：输入 72.0 Hz、丢包 0、最大间隔 34.3 ms，关节峰值 0.68 rad/s，三次因手柄离开视野停止。左臂停稳的 8 处中 6 处误差 1–7 mm，另 2 处 43–47 mm。
- **左上臂接触躯干**：左肩侧摆的 11 段停滞都是向内收，抽查 9 个姿态，网格间隙均为 0–3 mm，控制器当时仍在向内施力。左肩俯仰上抬时，侧摆卡住的样本 96% 停滞，未卡住的为 31%，速度也低于正常的 0.5 rad/s，说明接触是主因，负载或摩擦仍有影响。工作空间盒只限制 TCP，不能防止该接触。零位时间隙仅 9 mm。已在下方修复。
- **双臂互相拖慢**：IK 对两臂共用一个限步比例。右臂离目标超过 0.5 rad 时，左臂指令由约 0.095 降到 0.024 rad，速度由 0.50 降到 0.23 rad/s。
- 右臂无工具，可达半径约 0.36 m，部分目标超出范围。本次未记录电机力矩，无法单独量化额外负载。
- **接触保护与力矩记录（假机器人验证，真机待测）**：实机 IK 肩部外展下限 0.12 rad。clearance.py 以分层凸包计算手臂对躯干、骨盆、大腿和另一臂的距离，单次约 0.6 ms，与精确网格相差 1–6 mm 且偏小。预测距离低于 22 mm 时保持该臂，允许远离。用本次真实目标回放，左臂间隙低于 10 mm 的比例由 52% 降为 0%，稳态误差不变。假机器人负载误差 ±20% 时最小间隙 12.8 mm，+40% 时 7.5 mm。不含线缆、外壳和环境。
- 两臂独立限步，仿真与实机均生效。quest_robot.sh 同时运行只读记录器，robot.csv 约 100 Hz，含关节角、速度、估计力矩、温度、arm_sdk 目标、增益和前馈。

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
