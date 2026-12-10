# src/ 架构说明

> 位置：`~/Desktop/gongchenDM7/ros2_ws_skeleton/src/`
> 6 个 ROS2 包，约 100M（其中 99M 是 URDF/mesh）

## 一、包总览

| 包 | 体积 | 类型 | 作用 |
|---|---|---|---|
| `rebotarmcontroller` | 260K | ament_python | ⭐ **核心**：控制节点实现 |
| `rebotarm_bringup` | 99M | ament_python | 启动配置 + URDF/mesh |
| `rebotarm_msgs` | 68K | ament_cmake | 消息 / 服务 / Action 定义 |
| `rebotarm_mujoco` | 348K | ament_python | MuJoCo 仿真 + 滑块 GUI |
| `rebotarm_moveit_config` | 116K | ament_cmake | MoveIt2 配置 |
| `rebotarm_moveit_demos` | 112K | ament_python | MoveIt2 示例 |

### 依赖关系

```
rebotarm_msgs  ← 所有包都依赖它（接口定义）
      ↑
rebotarmcontroller  ← 依赖 rebotarm_msgs + software/ 的 SDK
      ↑
rebotarm_bringup    ← 提供 launch / config / URDF
rebotarm_mujoco     ← 依赖 controller + msgs
rebotarm_moveit_*   ← 依赖 controller + msgs
```

---

## 二、rebotarmcontroller — 核心包

**路径**：`src/rebotarmcontroller/rebotarmcontroller/`

| 文件 | 行数 | 作用 |
|---|---|---|
| **`hardware_manager.py`** | **1146** | ⭐ **最核心**。硬件抽象层：连 SDK、读电机、发指令、重力补偿、轨迹、状态机 |
| `ros_actions.py` | 474 | Action 服务端（MoveToPose / FollowJointTrajectory / GripperCommand）|
| `fake_driver.py` | 330 | 假驱动：不接硬件，纯软件模拟机械臂 |
| `ros_services.py` | 326 | Service 服务端（16 个服务）|
| `hardware_config.py` | 273 | 配置解析：合并 YAML、解析 `package://` URDF、注入 SDK |
| `rebotarm_controller.py` | 133 | 节点入口 `reBotArmController`，组装所有模块 |
| `ros_publishers.py` | 114 | 发布 joint_states / arm_status |
| `motor_passthrough.py` | 64 | 单电机直通 + 命令仲裁 |
| `conversions.py` | 39 | Pose ↔ xyz+rpy 格式转换 |

### 模块关系图

```
                    reBotArmController（入口节点）
                              │
        ┌─────────────────────┼─────────────────────┐
        │                     │                     │
   ros_publishers       ros_services           ros_actions
   （发布状态）          （处理服务）            （处理 Action）
        │                     │                     │
        └─────────────────────┼─────────────────────┘
                              ▼
                       HardwareManager
                    （真正干活，1146 行）
                              │
                    ┌─────────┴─────────┐
                    ▼                   ▼
          software/ 的 SDK        motorbridge
        （运动学/动力学/重力）        （CAN 底层）
                              │
                              ▼
                        DM 电机（CAN/串口）
```

### hardware_manager.py 关键方法（44 个公开方法）

| 分类 | 方法 |
|---|---|
| **连接** | `connect()`、`shutdown()` |
| **使能** | `enable()`、`disable()` |
| **状态** | `get_joint_state()`、`state_machine`、`error_codes`、`get_joint_status_codes()` |
| **模式** | `set_mode()`、`ensure_pos_vel_control()` |
| **运动** | `safe_home()`、`hold_current_position()`、`send_joint_motor_cmd()` |
| **重力补偿** | `start_gravity_compensation()`、`stop_gravity_compensation()`、`gravity_compensation_active()` |
| **夹爪** | `set_gripper_target()`、`wait_gripper_target()`、`get_gripper_state()`、`set_gripper_position()` |
| **位姿** | `current_pose()`、`endpos_ctrl` |
| **零点** | `set_zero()` |

### 三个 Action（ros_actions.py）

| Action | 作用 | 特性 |
|---|---|---|
| `MoveToPose` | 末端位姿移动 | 带进度反馈、可取消 |
| `FollowJointTrajectory` | 标准关节轨迹 | 兼容 MoveIt2 |
| `GripperCommand` | 标准夹爪控制 | ROS 标准接口 |

### 16 个 Service（ros_services.py）

| 服务 | 作用 |
|---|---|
| `enable` / `disable` | 使能 / 失能 |
| `safe_home` | 安全回零 |
| `set_zero` | 设零点 |
| `set_mode` | 切换控制模式 |
| `move_to_pose_ik` | IK 预检（只求解不执行）|
| `gravity_compensation/start` `stop` `status` | 重力补偿 |
| `gripper/set` | 设夹爪位置 |
| `gripper/hold` / `gripper/release` | 夹爪保持 / 释放 |
| `gripper/assist/start` `stop` `status` | 夹爪辅助（自适应抓取）|

### motor_passthrough.py（单电机直通）

订阅 `/rebotarm/joints/<name>/cmd`，绕过 IK/轨迹，直接给单个电机发指令。

**包含命令仲裁**：
```python
if self._hardware.state_machine == "TRAJ_RUNNING":
    if self._arbitration == "reject":      # 轨迹执行中，拒绝新命令
        return
    # preempt: 抢占轨迹
```

---

## 三、rebotarm_bringup — 启动配置

**路径**：`src/rebotarm_bringup/`

| 子目录 | 大小 | 内容 |
|---|---|---|
| `description/` | **99M** | URDF + 44 个 STL 网格（体积大头）|
| `launch/` | 40K | 7 个 launch 文件 |
| `config/` | 20K | 电机参数、重力补偿、硬件选择 |
| `rviz/` | 8K | RViz 配置 |

### 7 个 launch 文件

| 文件 | 启动内容 | 用途 |
|---|---|---|
| **`bringup.launch.py`** | reBotArmController + robot_state_publisher（+RViz 可选）| ⭐ **真机启动** |
| **`fake_bringup.launch.py`** | FakeReBotArmDriver + robot_state_publisher（+RViz 可选）| ⭐ **仿真启动** |
| `driver.launch.py` | 只有 reBotArmController | 只启动驱动 |
| `driver_only.launch.py` | 只有 reBotArmController（精简）| 只启动驱动 |
| `rviz.launch.py` | robot_state_publisher + rviz2 | 只看模型（配合滑块）|
| `colored_rviz.launch.py` | 带颜色的 RViz | 可视化 |
| `rviz_urdf_compat.py` | URDF 兼容处理脚本（非 launch）| 工具 |

### config/ 关键配置文件

| 文件 | 作用 |
|---|---|
| `rebotarm_hardware.yaml` | **硬件选择**：`default_model: dm`、`urdf_path`、`end_effector_frame` |
| `arm.yaml` | **6 个臂关节**：motor_id、model、MIT/POS_VEL 参数、**重力补偿参数** |
| `gripper.yaml` | 夹爪电机配置（motor_id 0x07）|
| `driver_params.yaml` | 节点参数（joint_state_rate 等）|

**arm.yaml 示例**：
```yaml
channel: /dev/ttyACM0     # 达妙 USB2CAN
rate: 100
gravity_compensation:
  kp: 1.5
  kd: 1.0
  joint_direction: [1.0 × 6]
  tau_scale: [1.0 × 6]
joints:
  - name: joint1
    motor_id: 0x01
    feedback_id: 0x11
    model: "4340P"
    vendor: "damiao"
```

---

## 四、rebotarm_msgs — 接口定义

**路径**：`src/rebotarm_msgs/`

### 消息（msg）

| 消息 | 字段 | 用途 |
|---|---|---|
| `JointMotorCmd` | mode + use_pos/use_vel/... + pos/vel/kp/kd/tau/vlim | ⭐ **单电机指令** |
| `ArmStatus` | mode / enabled / control_loop_active / state_machine / per_joint_status_code / error_codes | 机械臂状态 |
| `JointMotorState` | position / velocity / torque / status_code | 单电机状态 |
| `JointMitCmd` | pos / vel / kp / kd / tau | MIT 模式指令 |
| `JointPosVelCmd` | pos / vlim | 位置速度指令 |

### 服务（srv）

| 服务 | 用途 |
|---|---|
| `SetMode` | 切换模式 |
| `SetZero` | 设零点 |
| `SetGripper` | 设夹爪位置 |
| `MoveToPoseIK` | IK 求解 |
| `GripperCommand` | 夹爪命令 |

### Action

| Action | 用途 |
|---|---|
| `MoveToPose` | 末端位姿移动（目标 Pose + duration → 成功/最终位姿 + 进度反馈）|

---

## 五、rebotarm_mujoco — 仿真与可视化

**路径**：`src/rebotarm_mujoco/rebotarm_mujoco/`

| 文件 | 作用 |
|---|---|
| **`joint_slider_gui.py`** | ⭐ **滑块 GUI**（Tkinter，7 个滑块：6 关节 + 夹爪，30Hz 发布）|
| `real2sim_sync.py` | **Real-to-Sim**：真机状态同步到 MuJoCo |
| `mujoco_torque_control.py` | MuJoCo 力矩控制仿真 |
| `mujoco_physics_grasp.py` | 物理抓取仿真 |
| `sim_task_server.py` | 仿真任务服务 |
| `sim_rgb_camera.py` | 仿真 RGB 相机 |
| `sim_color_detector.py` | 颜色检测（视觉抓取用）|

---

## 六、rebotarm_moveit_config / demos

| 包 | 内容 |
|---|---|
| `rebotarm_moveit_config` | MoveIt2 配置：SRDF、KDL 运动学、OMPL 规划器、碰撞矩阵 |
| `rebotarm_moveit_demos` | 4 个 Python 示例，演示 MoveIt2 控制 |

**用途**：图形化运动规划（RViz MotionPlanning 插件）、碰撞检测、自动避障路径规划。

---

## 七、开发时的改动位置速查

| 你要做的事 | 改哪个文件 |
|---|---|
| **调电机参数**（kp/kd/限速）| `bringup/config/arm.yaml` |
| **调重力补偿手感** | `bringup/config/arm.yaml` 的 `gravity_compensation` |
| **换 URDF 模型** | `bringup/description/urdf/` |
| **改串口** | `bringup/config/arm.yaml` 的 `channel` |
| **加新的控制逻辑**（主从）| `rebotarmcontroller/hardware_manager.py` 或新建模块 |
| **加新的 ROS 接口** | `rebotarm_msgs/` 定义 + `ros_services.py` / `ros_actions.py` 实现 |
| **改控制频率** | `bringup/config/driver_params.yaml` 的 `joint_state_rate` |
| **改假驱动行为** | `rebotarmcontroller/fake_driver.py` |

---

## 八、主从开发建议的接入点

你的双臂主从项目，建议这样接：

```
新建一个包（如 dual_arm_bridge）或在现有包加模块：
    ├── leader_bridge.py     ← 读主臂状态（订阅 /master/joint_states）
    ├── wireless_tx.py       ← 无线串口发送（pyserial）
    └── task_state_machine.py ← 按键状态机

复用现有：
    ├── hardware_manager.py 的 send_joint_motor_cmd()  ← 下发指令
    ├── ros_services.py 的 gravity_compensation        ← 主臂浮空
    └── ros_actions.py 的 MoveToPose                   ← 轨迹移动
```

**不需要改动的**：`rebotarm_msgs`（接口够用）、`rebotarm_bringup`（配置够用）。

---

*文档生成：2026-12-04*
