# gongchenDM7 — reBot 双臂主从项目

基于 [Seeed reBot Arm B601-DM](https://github.com/Seeed-Projects/reBot-DevArm) 的双臂主从控制系统骨架。

## 仓库内容

| 目录 | 说明 |
|---|---|
| `software/` | reBotArm_control_py 官方 Python SDK（运动学 / 动力学 / 重力补偿 / 轨迹规划）|
| `ros2_ws_skeleton/` | ROS2 工作空间骨架（基于 digitaltwin_dm 裁剪，6 个包）|

`ros2_ws_skeleton/src/` 包含：

- `rebotarmcontroller` — 控制节点（话题 / 服务 / Action 实现）
- `rebotarm_bringup` — launch、配置、URDF
- `rebotarm_msgs` — 消息 / 服务 / Action 定义
- `rebotarm_moveit_config` — MoveIt2 配置
- `rebotarm_moveit_demos` — MoveIt2 示例
- `rebotarm_mujoco` — MuJoCo 仿真桥

---

## 一、clone 后必做的第一步：建立软链

`ros2_ws_skeleton/third_party/` 被 `.gitignore` 排除，**clone 后必须手动建立软链**，否则 ROS2 找不到 SDK：

```bash
git clone git@github.com:AASDFVB/gongchenDM7.git
cd gongchenDM7/ros2_ws_skeleton

mkdir -p third_party
ln -sfn ../../software third_party/reBotArm_control_py

# 验证（应输出 software 目录的绝对路径）
readlink -f third_party/reBotArm_control_py
```

> **为什么需要**：ROS2 代码执行 `from reBotArm_control_py.actuator import RebotArm`，
> 而 `hardware_config.py` 会去 `third_party/reBotArm_control_py` 找这个包并加入 `sys.path`。
>
> ⚠️ 必须用**相对路径** `../../software`，不要用绝对路径，否则换机器就断。

---

## 二、环境依赖

| 项 | 版本 / 说明 |
|---|---|
| 操作系统 | Ubuntu 24.04 |
| ROS2 | **Jazzy** |
| Python | **系统 Python 3.12**（不要用 venv）|
| DDS | CycloneDDS（`rmw_cyclonedds_cpp`）|

### 安装 ROS2 依赖

```bash
sudo apt install -y \
  ros-jazzy-control-msgs \
  ros-jazzy-trajectory-msgs \
  ros-jazzy-tf-transformations \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-pinocchio \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-moveit \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  python3-colcon-common-extensions
```

### 安装 Python 依赖（系统级）

```bash
python3 -m pip install --user --break-system-packages motorbridge numpy pyyaml
```

### 设默认 DDS（写入 `~/.bashrc`）

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

---

## 三、编译与启动

```bash
cd gongchenDM7/ros2_ws_skeleton
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 无硬件仿真（推荐先跑这个）
ros2 launch rebotarm_bringup fake_bringup.launch.py use_rviz:=true
```

真机启动（需接入 USB2CAN，默认 `/dev/ttyACM0`）：

```bash
sudo chmod 666 /dev/ttyACM0
ros2 launch rebotarm_bringup bringup.launch.py use_rviz:=true
```

详细命令见 [`docs/启动工作空间.md`](docs/启动工作空间.md)。

---

## 四、⚠️ 已知环境坑

### pinocchio 版本冲突

`software/uv.lock` 锁定的 `pin==3.9.0` + `eigenpy==3.12.0` 存在符号不匹配：

```
ImportError: undefined symbol: EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION
```

升到 `pin==4.1.0` 后又缺 `libtinyxml2.so.11`（cmeel-urdfdom 打包缺陷）。

**解法**：**不要用 venv**，直接用 ROS 自带的 `ros-jazzy-pinocchio`（4.1.0）：

```bash
/usr/bin/python3 -c "import pinocchio; print(pinocchio.__version__)"   # 应输出 4.1.0
```

ROS2 节点也必须用系统 Python 3.12 运行，因为 ROS 的 pinocchio 是为 3.12 编译的。

### 关节状态来回跳

若关节在目标值和 0 之间反复跳变，说明**有多个驱动进程**在发 `/rebotarm/joint_states`：

```bash
ros2 topic info /rebotarm/joint_states --verbose | grep "Publisher count"   # 必须为 1
```

清理残留：

```bash
pkill -9 -f FakeReBotArmDriver
pkill -9 -f "fake_bringup.launch"
pkill -9 -f robot_state_publisher
```

> 注意 `pkill -f fake_bringup` **只杀 launch，不杀子进程** `FakeReBotArmDriver`。

---

## 五、上游来源

| 内容 | 上游仓库 | 许可证 |
|---|---|---|
| `software/` | [Seeed-Projects/reBotArm_control_py](https://github.com/Seeed-Projects/reBotArm_control_py) | Apache-2.0 |
| `ros2_ws_skeleton/` | [Yang-Ci/ReBot_Arm_DigitalTwin_DM](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_DM) | 见上游 |
| 硬件设计 | [Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) | CERN-OHL-W-2.0 |

本仓库的改动：删除 `rebotarm_agent`（LLM/语音，主从用不到）、修复 pinocchio 环境、补充文档。
