# Phase 8 · 双臂跟踪回归

2026-12-21，MuJoCo 3.3.7，固定骨盆，无接触，夹爪全开。先对 both 做三组对照，再对其他五套回归。详见[全部 36 组数据](tracking_results.csv)。

## 结果与适用范围

以同一时刻原始目标和实际 TCP 的三维距离计算 RMS。六种模型在本次连续和离散轨迹上均低于 3 mm。both 的合成 Quest 测试在五个种子下为 2.58 至 2.70 mm。种子 42 的 P95 为 4.44 mm，单点最大值为 5.81 mm，峰值关节力矩由 4.62 上升到 8.15 Nm。没有使用事后时间对齐。精度只适用于下述运动速度、负载和合成输入，不代表真实 Quest、网络或实机表现。

| 配置 | 连续 RMS mm | 离散基线 RMS mm | 离散新 RMS mm | 离散 P95 mm | 离散最大 mm | 姿态 RMS ° | 峰值 Nm |
|---|---:|---:|---:|---:|---:|---:|---:|
| both | 0.94 | 16.54 | 2.61 | 4.44 | 5.81 | 0.43 | 8.15 |
| left | 0.79 | 15.11 | 2.18 | 4.03 | 5.49 | 0.42 | 8.15 |
| right | 0.60 | 14.93 | 2.18 | 3.94 | 5.81 | 0.42 | 7.91 |
| mfc_only | 0.32 | 13.33 | 1.64 | 2.76 | 4.62 | 0.41 | 6.00 |
| stock | 0.50 | 15.83 | 2.23 | 3.71 | 5.33 | 0.40 | 6.23 |
| dex1 | 0.59 | 14.88 | 2.10 | 3.46 | 4.99 | 0.42 | 7.08 |

## 方法

- 2 秒预热，随后 4 秒正弦平方轨迹，沿用 Phase 7 的关节幅度和镜像方向。both 理想轨迹峰值约 231 mm/s。物理步长 1 ms，每 10 ms 比较双侧 TCP，共 800 个距离样本。raw_mm 为原始轨迹误差，ref_mm 为相对限速插值后、加提前量前参考的误差。提前量会让实际轨迹领先这条内部参考，因此 both 离散 ref_mm 为 4.19 mm。rotation_deg 使用与原始目标的最短旋转角。joint_deg 为十轴相对原始关节轨迹的 RMS。
- continuous 每毫秒提供关节目标。joint60 每秒提供 60 个关节点。pose60 在 60 Hz 使用可达 TCP 位姿并通过原生 IK 求解。quest 采用 90 Hz 合成手柄位姿，在 60 Hz 取最新帧，每个轴独立加入标准差 0.5 mm、0.1° 的高斯噪声，首帧后每次有 2% 概率跳过更新。每个命令随机延迟 2 至 6 ms，测量反馈每 12 ms 刷新。
- 上述频率、延迟和噪声是测试假设。位姿由可达路径的 FK 构造，已在机器人坐标系内，不包含真实 WebXR、标定、握把切换、DDS 调度或不可达姿态。真实求解耗时不计入仿真时钟。没有用将来帧作插值。
- baseline 使用原 PD 和默认 IK 权重。interpolated 与 velocity 均将每个新目标从当前参考线性插值 17 步，连续输入直接更新，参考限速 4 rad/s。每臂 Kp 为 [160,160,160,160,80]，Kd 为 [8.5,8.5,5.1,5.1,2.55]。IK 关闭四帧均值，正则与平滑权重为 0.001 和 0.01。三种模式共用修正后的近零 IK 初值处理。
- velocity 额外使用限幅 ±1 rad/s 的参考速度、3 ms 一阶低通及 40 rad/s² 变化率限制。前馈为 Kd 乘滤波速度，加 Kp 乘有界提前量。离散输入提前 1.35 个指令周期，最多 0.02 rad，并限制在关节范围内。连续输入不提前。每臂从静止开始的单个跳变禁用前馈，仿真超时 250 ms 时锁定实测角并清空滤波器。该限制仅约束前馈速度，不保证实际关节加速度。
- 原生 IK 的 TRF 优化器在约 1e-18 rad 的微小非零初值处可能提前终止。G1ARM5 所有反馈角绝对值均小于 1e-6 rad 时将求解起点设为精确零，保留反馈用于代价、限步和失败回退。stock 和 mfc_only 均已重新验证。

## 复现

按[工作区说明](../../README.md#mujoco-and-quest)加载环境，不需要启动 ROS 控制器。

```bash
ros2 run g1_xr_teleop tracking_benchmark both
for model in left right mfc_only stock dex1; do
  ros2 run g1_xr_teleop tracking_benchmark "$model" --case continuous quest --mode baseline velocity
done
for seed in 7 100 101 102; do
  ros2 run g1_xr_teleop tracking_benchmark both --case quest --mode velocity --seed "$seed"
done
python3 -m pytest -q src/g1_mujoco_sim/test src/g1_xr_teleop/test
```
