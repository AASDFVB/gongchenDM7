# gongchenDM7 —— reBot 具身智能课程 · 全部阶段代码

> 采集自 https://wiki.seeedstudio.com/cn/robotics/rebot_physical_ai_course_introduction/
> **8 阶段 / 39 章，课程引用的全部项目代码已下载完毕。**

## 目录结构（总计 1.3G）

```
gongchenDM7/
├── README*.md                    主仓库说明（中/英/日/法/西）
├── LICENSE                       CERN-OHL-W-2.0
├── hardware/                     279M  硬件蓝图：BOM / STEP / 3D打印件 / 钣金件 / 装配文档
├── Rebot_Arm_description/        147M  URDF 描述（DM / RS / 相机）
├── community/ media/ assets/     课程图片与社区资源
├── tools/                        README 同步脚本
│
├── software/                     107M  ★ 官方 Python SDK：reBotArm_control_py
│   ├── reBotArm_control_py/        actuator / kinematics / dynamics / controllers / trajectory
│   ├── config/  example/  urdf/  tools/  tests/
│   └── pyproject.toml  uv.lock
│
├── ros2_ws/                      108M  ★ ROS2 工作空间：reBotArmController_ROS2
│   └── src/                        rebotarmcontroller / bringup / msgs / moveit_config / moveit_demos / agent / mujoco_rs
│
└── code/                         506M  ★ 课程 8 阶段引用的其余代码
    ├── rebotArm_ctrl/             140K  第8章 轻量 SDK（hopcan/rebotArm_ctrl）
    ├── motorbridge_ctrl/           84K  第7章 MotorBridge 电机库
    ├── respeaker/                 116K  第30章 语音交互
    ├── grasp/                      62M  第29章 自主视觉抓取
    ├── digitaltwin_dm/            108M  第33/35-39章 DM 数字孪生（ROS2 + MuJoCo + 网页控制台）
    ├── digitaltwin_rs/            337M  第33/35-39章 RS 数字孪生
    └── rebotArm_control_py_vectorBH6/  90M  第29/30章 另一版 SDK
```

## 8 阶段 → 代码对应

| 阶段 | 章节 | 主题 | 对应代码 |
|---|---|---|---|
| 一 | 1-3 | 基本概念与教具准备 | `hardware/`、`Rebot_Arm_description/` |
| 二 | 4-8 | 组装/CAN/MotorBridge/Python SDK | `code/rebotArm_ctrl`、`code/motorbridge_ctrl`、`software/` |
| 三 | 9-17 | 模仿学习与 LeRobot、**Leader-Follower 遥操作** | 需 pip 装 `Seeed-Projects/lerobot` |
| 四 | 18-22 | VLA 与 Isaac GR00T | 需 pip 装 `NVIDIA/Isaac-GR00T`（40GB+）|
| 五 | 23-26 | 数学与运动控制、Pinocchio+MeshCat | `software/` |
| 六 | 27-30 | 视觉与自主抓取、语音 | `code/grasp`、`code/rebotArm_control_py_vectorBH6`、`code/respeaker` |
| 七 | 31-34 | ROS2 集成、MoveIt2 | `ros2_ws/`、`code/digitaltwin_dm`、`code/digitaltwin_rs` |
| 八 | 35-39 | MuJoCo / Isaac Sim / Real-to-Sim | `code/digitaltwin_dm`、`code/digitaltwin_rs` |

## 未下载的第三方大依赖（官方教程用 pip/apt 安装）

- `Seeed-Projects/lerobot` — LeRobot 模仿学习框架（阶段三）
- `NVIDIA/Isaac-GR00T` — VLA 基础模型，权重 40GB+（阶段四）
- `stack-of-tasks/pinocchio`、`rdeits/meshcat` — pip 依赖（`software/` 已声明）
- `graspnet/graspnet-baseline`、`graspnetAPI` — 6-DoF 抓取（阶段六）
- `orbbec/OrbbecSDK_v2`、`pyorbbecsdk` — 奥比中光相机 SDK
- `conda-forge/miniforge` — 环境工具
- `Seeed-Studio/wiki-documents` — wiki 源文档（非代码库）

## 关键信息

- **目标环境**：Ubuntu 24.04 + ROS2 Jazzy（或 22.04 + Humble）
- **DM 供电 24V，RS 供电 48V**；DM 用 CAN2.0 标准帧，RS 用扩展帧
- **DM 推荐控制模式：POS_VEL**
- **DM 关节范围**：J1 ±150°，J2/J3 −220~0°，J4/J5 ±90°，J6 ±180°，夹爪 −325~0°
- **PyPI 依赖装法**：`python3 -m pip install --user --break-system-packages motorbridge`

## ⚠️ pinocchio 已知问题与解法

`software/uv.lock` 锁定的 `pin==3.9.0` + `eigenpy==3.12.0` 存在符号不匹配：

```
ImportError: undefined symbol: EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION
```

升到 `pin==4.1.0` 后又缺 `libtinyxml2.so.11`（cmeel-urdfdom 打包缺陷）。

**解法**：ROS2 环境直接用 **`ros-jazzy-pinocchio` 4.1.0**（`package.xml` 已依赖），
不要用 venv 里的 cmeel 版。注意 ROS Jazzy 的 pinocchio 为 **Python 3.12** 编译，
必须用系统 `python3`（非 `software/.venv` 的 3.10）。
