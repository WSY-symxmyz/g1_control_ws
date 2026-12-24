# 快速上手

用 Meta Quest 3 遥操宇树 G1（23 自由度）的双臂，支持 MuJoCo 仿真和真机。
完整说明、参数和故障排除见 [README](../README.md)。

**安全：真机会动。** 急停拿在手里，手臂范围内不要有人。碰撞保护只认识机器人模型，
不认识线缆、外壳、桌子和人。

## 1. 安装

需要 Ubuntu 22.04（x86-64）和 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。
本仓库必须克隆在 `unitree_ros2` 里面：

```bash
cd ~
git clone https://github.com/unitreerobotics/unitree_ros2
cd unitree_ros2
git clone https://github.com/WSY-symxmyz/g1_control_ws
cd g1_control_ws
./scripts/install.sh
./scripts/quest_robot.sh --fake --check
```

最后一条不需要头显和机器人，没有出现以 `STOP` 开头的行就说明安装成功。
不需要修改宇树的 `setup.sh`。

## 2. 准备 Quest 3（只需一次）

在手机 Meta Horizon 应用中打开 **Developer mode**，用 USB 连接头显并允许调试，然后：

```bash
sudo apt install openjdk-11-jdk-headless
./scripts/quest_udev.sh                 # 完成后重新插拔 USB
./scripts/quest_android_deps.sh         # 下载约 1 GB，运行前请确认接受 Android 和 Meta 的条款
./scripts/quest_apk_build.sh
./scripts/quest_passthrough_install.sh
```

在头显中打开一次 **App Library > Unknown Sources > G1 Quest Reader**，再配对：

```bash
./scripts/quest_pair.sh
```

之后拔掉 USB，头显和电脑在同一 Wi-Fi 即可。

## 3. 先用模拟机器人练习

```bash
./scripts/quest_robot.sh --fake --wear head --model stock
```

1. 关闭头显的 **Settings** 窗口，打开 **G1 Quest Reader**。
2. 终端输入 `MOVE`，等待 `Quest connected`。
3. 站好，手肘弯 90°，手柄朝前，按住左手 **X**，直到出现 `Calibrated`。
4. 按住**中指键**移动对应的手臂，松开即停。右手 **A** 停止双臂。
5. 结束时放低双手，松开中指键，按一次 **Ctrl+C**。

标定后不要走动。走动了就重新按 **X** 标定。

## 4. 真机

1. 网线连接机器人，电脑网口设为固定地址，例如 `192.168.123.222/24`。
2. 用遥控器让机器人正常站立。脚本不会切换模式，也不会让它走路。
3. 先只读检查，再以低速、大间隙启动：

```bash
./scripts/quest_robot.sh --check --model stock
./scripts/quest_robot.sh --model stock --wear head --speed slow --gap 20
```

`--model` 必须与手臂末端实际安装的部件一致，否则重力补偿不正确。模型列表见 README。
Ctrl+C 之后机器人会自己收回手臂，请保持距离。

**异常时：松开中指键 → 右手 A → 急停。**
