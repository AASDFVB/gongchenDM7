#!/usr/bin/env python3
"""viser 3D 可视化：真机姿态 + 单关节点动 + 位姿轨迹规划。

三大功能
  ① 实时显示：真机姿态、末端 end_link 的 (x,y,z,r,p,y)
  ② 单关节点动：6 个关节各一组 −/＋ 按钮，走 FollowJointTrajectory
  ③ 规划路线：笛卡尔直线插补 → 逐点 IK → 轨迹预览 → 一键执行

坐标与模型和驱动的 IK 完全一致：
  URDF   = install/rebotarm_bringup/.../ReBot_Arm_DM.urdf
  FK/IK  = Pinocchio（与 SDK kinematics 同一套）
  末端帧 = end_link
所以这里显示的坐标可以直接填进 move_to_pose_ik。

用法（在 gongchenDM7 目录）：
    ./run_viser.sh
浏览器打开 http://localhost:8080
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np

_WS = Path(__file__).resolve().parents[1]          # ros2_ws_skeleton
DEFAULT_URDF = (
    _WS / "install/rebotarm_bringup/share/rebotarm_bringup"
    "/description/urdf/ReBot_Arm_DM.urdf"
)

try:
    import pinocchio as pin
except ImportError:
    sys.exit("缺少 pinocchio，请先 source /opt/ros/jazzy/setup.bash")

try:
    import viser
    import trimesh
except ImportError:
    sys.exit("缺少 viser/trimesh，请用 ./run_viser.sh 启动")

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Pose
    from rebotarm_msgs.msg import JointMotorState
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    from rebotarm_msgs.srv import MoveToPoseIK, SetGripper
    from std_srvs.srv import Trigger
except ImportError:
    sys.exit("缺少 ROS2 包，请先 source ros2_ws_skeleton/install/local_setup.bash")


ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
GRIPPER_JOINTS = ["finger_right", "gripper"]

# ┌──────────────────────────────────────────────────────────────────────┐
# │ 坐标系（重要！三个坐标系不一致，必须换算）                            │
# ├──────────────────────────────────────────────────────────────────────┤
# │ 原始坐标系  raw  = 电机直接读数                                        │
# │   驱动 FollowJointTrajectory 和 IK 内部都用这个                        │
# │                                                                       │
# │ 发布坐标系  pub  = (raw - soft_zero_offset) × 方向翻转                 │
# │   /rebotarm/joint_states 用的是这个（viser 显示的也是这个）            │
# │                                                                       │
# │ 换算：raw = ±pub + offset     （j1/j4 需要先反号）                     │
# └──────────────────────────────────────────────────────────────────────┘
FLIP_INDICES = {0, 3}                    # joint1 / joint4 方向相反

# 减速比：电机转 gear_ratio 圈 = 关节转 1 圈（与 rebotarm_dm.yaml 一致）
GEAR_RATIO = {
    "joint1": 2.0, "joint2": 1.0, "joint3": 2.0,
    "joint4": 1.0, "joint5": 1.0, "joint6": 1.0,
}

SOFT_ZERO_PATH = Path.home() / ".config" / "rebotarm_soft_zero.yaml"


def load_soft_zero() -> dict[str, float]:
    """读软零位偏移；读不到就全 0（等价不换算）。"""
    try:
        import yaml

        if SOFT_ZERO_PATH.exists():
            data = yaml.safe_load(SOFT_ZERO_PATH.read_text()) or {}
            return {k: float(v) for k, v in data.items()}
    except Exception as e:
        print(f"[viser] 警告：读软零位失败（{e}），按 0 处理")
    return {}


def pub_to_raw(pub_q: list[float], offsets: dict[str, float]) -> list[float]:
    """发布坐标系（关节角）→ 原始坐标系（电机角），给 FollowJointTrajectory 用。

    链路：关节角 --乘 gear--> 电机侧 --加 offset--> 电机原始读数
    （j1/j4 需先反号，与发布侧对称）
    """
    raw = []
    for i, name in enumerate(ARM_JOINTS):
        v = float(pub_q[i])
        if i in FLIP_INDICES:
            v = -v
        v *= float(GEAR_RATIO.get(name, 1.0))
        raw.append(v + float(offsets.get(name, 0.0)))
    return raw


def raw_to_pub(raw_q: list[float], offsets: dict[str, float]) -> list[float]:
    """原始坐标系（电机角）→ 发布坐标系（关节角）。"""
    pub = []
    for i, name in enumerate(ARM_JOINTS):
        v = float(raw_q[i]) - float(offsets.get(name, 0.0))
        v /= float(GEAR_RATIO.get(name, 1.0))     # 减速比 -> 关节角
        if i in FLIP_INDICES:
            v = -v
        pub.append(v)
    return pub

# 关节限位（取自 URDF）
# 关节限位（URDF 值 + 零位标定余量）
#
# ⚠️ URDF 里的机械限位是「理论零位」下的值，但 set_zero 标定的软零位
# 有 mm 级偏差：实测 joint2=-0.0065、joint3=-0.0149、joint5=+0.0004,
# 都落在 URDF 限位外一点点。若按 URDF 原值判限位，正常拖动会全部被
# 判成「越限」（表现为小球拖不动）。
#
# 因此这里给每个限位留 _ZERO_MARGIN 余量，覆盖标定偏差。
_ZERO_MARGIN = 0.05          # rad，约 3°，覆盖零位偏差

JOINT_LIMITS = {
    "joint1": (-3.1416 + _ZERO_MARGIN, 3.1416 - _ZERO_MARGIN),
    "joint2": (-3.1416 + _ZERO_MARGIN, 0.0 + _ZERO_MARGIN),
    "joint3": (0.0 - _ZERO_MARGIN, 4.7124 - _ZERO_MARGIN),
    "joint4": (-1.5708 + _ZERO_MARGIN, 1.5708 - _ZERO_MARGIN),
    "joint5": (-2.4435 + _ZERO_MARGIN, 0.0 + _ZERO_MARGIN),
    "joint6": (-3.1416 + _ZERO_MARGIN, 3.1416 - _ZERO_MARGIN),
}

LINK_MESH = {
    "base_link": "v25_base_link.STL",
    "j0_Link": "v25_j0_Link.STL",
    "j1_Link": "v25_j1_Link.STL",
    "j2_Link": "v25_j2_Link.STL",
    "j3_Link": "v25_j3_Link.STL",
    "j4_Link": "v25_j4_Link.STL",
    "j5_Link": "v25_j5_Link.STL",
    "j6_Link_r": "v25_j6_Link_r.STL",
    "j6_Link_l": "v25_j6_Link_l.STL",
}
LINK_COLOR = {
    "base_link": (70, 70, 80),
    "j0_Link": (100, 100, 110),
    "j1_Link": (225, 228, 232),
    "j2_Link": (225, 228, 232),
    "j3_Link": (225, 228, 232),
    "j4_Link": (225, 228, 232),
    "j5_Link": (225, 228, 232),
    "j6_Link_r": (90, 150, 235),
    "j6_Link_l": (235, 130, 85),
}


def rot_to_wxyz(R: np.ndarray) -> tuple[float, float, float, float]:
    q = pin.Quaternion(R)
    q.normalize()
    return (float(q.w), float(q.x), float(q.y), float(q.z))


def load_meshes(mesh_dir: Path) -> dict:
    buf = {}
    for link, fname in LINK_MESH.items():
        p = mesh_dir / fname
        if not p.exists():
            print(f"[viser] 警告：缺 mesh {p}")
            continue
        m = trimesh.load(str(p), force="mesh")
        m.visual.vertex_colors = np.tile(
            np.array([*LINK_COLOR[link], 255], dtype=np.uint8),
            (len(m.vertices), 1),
        )
        buf[link] = m
    return buf


class StateNode(Node):
    def __init__(self, namespace: str):
        super().__init__("viser_viewer")
        self.latest: dict[str, float] = {}
        self.last_stamp: float | None = None
        self.lock = threading.Lock()
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            JointState, f"/{namespace}/joint_states", self._cb, qos
        )
        self.gripper_pos_m = 0.0
        self.create_subscription(
            JointMotorState, f"/{namespace}/gripper/state", self._grip_cb, qos
        )
        self.ik_client = self.create_client(
            MoveToPoseIK, f"/{namespace}/move_to_pose_ik"
        )
        self.traj_client = ActionClient(
            self, FollowJointTrajectory, f"/{namespace}/follow_joint_trajectory"
        )
        self.home_client = self.create_client(
            Trigger, f"/{namespace}/safe_home"
        )
        self.gripper_client = self.create_client(
            SetGripper, f"/{namespace}/gripper/set"
        )
        self.offsets = load_soft_zero()

    def _grip_cb(self, msg: JointMotorState) -> None:
        # gripper/state 的 position 已经是 0~0.08 的闭合量
        self.gripper_pos_m = float(msg.position)

    def _cb(self, msg: JointState) -> None:
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                self.latest[n] = float(p)
            self.last_stamp = time.time()

    def snapshot(self) -> dict[str, float]:
        with self.lock:
            return dict(self.latest)

    def age(self) -> float:
        with self.lock:
            return 1e9 if self.last_stamp is None else time.time() - self.last_stamp

    def diagnose(self) -> str:
        """返回驱动在线状态的简明诊断，用于 GUI 显示。"""
        age = self.age()
        if age > 5.0:
            return (
                "❌ 收不到 /rebotarm/joint_states —— 驱动没起或已退出\n"
                "   先起驱动：ros2 launch rebotarm_bringup bringup.launch.py "
                "channel:=/dev/ttyACM0"
            )
        return "✅ 驱动在线"

    def call_safe_home(self, timeout: float = 40.0) -> tuple[bool, str]:
        """一键回零（调 /rebotarm/safe_home）。"""
        if self.age() > 5.0:
            return False, "收不到 joint_states —— 驱动没起"
        if not self.home_client.wait_for_service(timeout_sec=3.0):
            return False, "safe_home 服务不存在"
        fut = self.home_client.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        if not fut.done():
            return False, f"超时（>{timeout:.0f}s）"
        r = fut.result()
        return bool(r.success), str(r.message)

    def set_gripper(self, position_m: float, effort: float = 0.0) -> tuple[bool, str]:
        """夹爪：position 0.0=闭合，0.08=全开。"""
        if not self.gripper_client.wait_for_service(timeout_sec=3.0):
            return False, "gripper/set 服务不存在"
        req = SetGripper.Request()
        req.position = float(position_m)
        req.max_effort = float(effort)
        fut = self.gripper_client.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 15.0:
            time.sleep(0.05)
        if not fut.done():
            return False, "夹爪调用超时"
        r = fut.result()
        return bool(r.success), f"reached={r.reached_position:.3f}m"

    def send_recorded_trajectory(
        self, frames: list[tuple[float, list[float]]]
    ) -> tuple[bool, str]:
        """发送一整条**已记录**的关节轨迹（带时间戳），用于原路倒放。

        frames: [(relative_time_sec, q_pub_6), ...]，必须时间非递减、按时间排序。
        这里做 发布坐标 -> 电机坐标 的换算后一次性发出，驱动自己按时间插补。
        """
        if self.age() > 5.0:
            return False, "收不到 joint_states —— 驱动没起"
        if not self.traj_client.wait_for_server(timeout_sec=3.0):
            return False, "FollowJointTrajectory 服务不存在"
        if len(frames) < 2:
            return False, "记录点太少"
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        traj.points = []
        last_t = -1.0
        for rel_t, q_pub in frames:
            raw = pub_to_raw(q_pub, self.offsets)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in raw]
            pt.velocities = [0.0] * 6
            # 时间必须严格递增且 >= 0
            tk = max(float(rel_t), last_t + 0.01, 0.0)
            last_t = tk
            sec = int(tk)
            pt.time_from_start = Duration(sec=sec, nanosec=int((tk - sec) * 1e9))
            traj.points.append(pt)
        goal.trajectory = traj
        total = last_t
        fut = self.traj_client.send_goal_async(goal)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.02)
        if not fut.done():
            return False, "goal 发送超时"
        gh = fut.result()
        if not gh.accepted:
            return False, "goal 被拒绝（可能起点离当前太远，先回到记录起点）"
        rf = gh.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time() - t0 < total + 25.0:
            time.sleep(0.05)
        if not rf.done():
            return False, "执行超时"
        code = rf.result().result.error_code
        return code == 0, f"error_code={code}"

    def send_joint_trajectory(
        self, q_target_pub: list[float], seconds: float
    ) -> tuple[bool, str]:
        """q_target_pub 是「发布坐标系」的目标，内部自动转成原始坐标系。

        ⚠️ FollowJointTrajectory 用的是原始电机坐标，而 joint_states
        发布的是经过软零位偏移和方向翻转的值。不换算会被驱动拒绝
        （"first trajectory point is too far from current joint state"）。
        """
        # 先确认驱动在发数据，避免"点了没反应"却不知道为什么
        if self.age() > 5.0:
            return False, (
                "收不到 joint_states —— 驱动没起或已退出。"
                "请先启动 bringup.launch.py"
            )
        if not self.traj_client.wait_for_server(timeout_sec=3.0):
            return False, (
                "FollowJointTrajectory 服务不存在 —— 驱动没起，"
                "或节点崩溃。检查驱动终端输出"
            )
        # 发布坐标系 → 原始坐标系
        q_target = pub_to_raw(q_target_pub, self.offsets)

        # 驱动拒绝「第一个点离当前位置超过 0.10 rad」的轨迹，
        # 所以把整段运动拆成多个 <= 0.06 rad 的中间点。
        snap = self.snapshot()
        q_now_pub = [snap.get(j, 0.0) for j in ARM_JOINTS]
        q_now_raw = pub_to_raw(q_now_pub, self.offsets)
        delta = np.array(q_target) - np.array(q_now_raw)
        max_delta = float(np.max(np.abs(delta)))
        step_max = 0.06
        n_seg = max(1, int(np.ceil(max_delta / step_max)))

        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        traj.points = []

        # 用 minimum-jerk 曲线 q(s) = q0 + Δq(10s³ − 15s⁴ + 6s⁵)
        # 速度 v(s) = Δq/T · (30s² − 60s³ + 30s⁴)，两端速度为 0、中间平滑
        # 这样驱动不会在每个中间点被强制减速，能按时到位。
        T = max(float(seconds), 0.5)
        for k in range(1, n_seg + 1):
            s = k / n_seg
            jerk = 10 * s**3 - 15 * s**4 + 6 * s**5
            djerk = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
            pt = JointTrajectoryPoint()
            pt.positions = [
                float(q_now_raw[i] + jerk * delta[i]) for i in range(6)
            ]
            pt.velocities = [float(djerk * delta[i]) for i in range(6)]
            tk = T * s
            sec = int(tk)
            pt.time_from_start = Duration(sec=sec, nanosec=int((tk - sec) * 1e9))
            traj.points.append(pt)
        goal.trajectory = traj

        exec_seconds = T
        fut = self.traj_client.send_goal_async(goal)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.02)
        if not fut.done():
            return False, "goal 发送超时"
        gh = fut.result()
        if not gh.accepted:
            return False, "goal 被拒绝（限位/未使能？）"
        rf = gh.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time() - t0 < exec_seconds + 20.0:
            time.sleep(0.05)
        if not rf.done():
            return False, "执行超时"
        code = rf.result().result.error_code
        return code == 0, f"error_code={code}"


def plan_cartesian_line(
    model, data, end_fid, q_start, target_xyz, n_steps, ik_params,
    relax_orientation: bool = False,
):
    """笛卡尔直线插补 + 逐点 IK。

    relax_orientation=False：起始姿态锁死，只动位置（最严格，容易失败）
    relax_orientation=True ：只约束位置，姿态由 IK 自己找（成功率高得多）
    """
    from kinematics.inverse_kinematics import solve_ik

    pin.forwardKinematics(model, data, q_start)
    pin.updateFramePlacements(model, data)
    T0 = data.oMf[end_fid]
    p0 = T0.translation.copy()
    R0 = T0.rotation.copy()
    dp = target_xyz - p0

    qs = np.tile(q_start, (n_steps, 1))
    pts = np.zeros((n_steps, 3))
    q_seed = q_start.copy()

    for i in range(n_steps):
        s = i / (n_steps - 1)
        p = p0 + s * dp
        T = np.eye(4)
        T[:3, :3] = R0
        T[:3, 3] = p
        res = solve_ik(
            model, data, end_fid, pin.SE3(T), q_seed, ik_params,
            controlled_joints=6,
            position_only=bool(relax_orientation),
        )
        if not res.success:
            # 只要有部分点可解，就给用户一段**可用**的预览路径，
            # 让他知道往哪个方向能走多远，而不是整条丢弃。
            if i >= 3:
                return (
                    True,
                    f"⚠ 只规划到第 {i}/{n_steps} 步（剩余不可达，err={res.error:.1e}）",
                    qs[:i, :].copy(),
                    pts[:i, :].copy(),
                )
            return (
                False,
                f"第 {i + 1}/{n_steps} 步 IK 未收敛（err={res.error:.1e}）",
                np.zeros((0, len(q_start))),
                np.zeros((0, 3)),
            )
        q_seed = res.q[:6].copy()
        qs[i, :6] = q_seed
        pts[i] = p
    return True, "规划成功", qs, pts


# 拖动预览用的插补步数（越大越平滑，规划越慢）
_PREVIEW_STEPS = 25

# 轨迹保存目录（每次记录可存成 JSON，重启后还能加载回来）
TRAJ_DIR = Path.home() / ".config" / "rebotarm_trajectories"

# 限位判定容差：零位噪声（±0.002 rad）不应该被误判成越限。
# 之前用 1e-3 太小，joint3 静止在 -0.0015 就直接判越限，导致拖不动。
_LIMIT_EPS = 0.01


def check_limits(qs: np.ndarray) -> list[str]:
    issues = []
    for idx, name in enumerate(ARM_JOINTS):
        lo, hi = JOINT_LIMITS[name]
        col = qs[:, idx]
        if col.min() < lo - _LIMIT_EPS:
            issues.append(f"{name} {col.min():+.2f} < 限位 {lo:+.2f}")
        if col.max() > hi + _LIMIT_EPS:
            issues.append(f"{name} {col.max():+.2f} > 限位 {hi:+.2f}")
    return issues


def main() -> None:
    ap = argparse.ArgumentParser(description="viser 3D 可视化 + 点动 + 规划")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--namespace", default="rebotarm")
    ap.add_argument("--urdf", default=str(DEFAULT_URDF))
    ap.add_argument("--mesh-dir", default=None)
    ap.add_argument("--sdk", default="/home/ubuntu-24-04/Desktop/gongchenDM7/software/reBotArm_control_py")
    args = ap.parse_args()

    urdf_path = Path(args.urdf)
    if not urdf_path.exists():
        sys.exit(f"URDF 不存在：{urdf_path}")
    mesh_dir = Path(args.mesh_dir) if args.mesh_dir else urdf_path.parents[1] / "meshes"
    if str(args.sdk) not in sys.path:
        sys.path.insert(0, str(args.sdk))

    model = pin.buildModelFromUrdf(str(urdf_path))
    data = model.createData()
    nq = model.nq
    end_fid = model.getFrameId("end_link")
    print(f"[viser] URDF   {urdf_path}")
    print(f"[viser] joints {nq}  末端帧 end_link")

    try:
        from kinematics.inverse_kinematics import IKParams

        # tolerance 用 5e-3 而不是 SDK 默认的 1e-4：
        # 1e-4 在近伸直位形下太严格（残差 4e-4 就判失败），
        # 导致明明可达的目标也报"IK 未收敛"。
        ik_params = IKParams(
            max_iter=400, tolerance=5e-3, step_size=0.8, damping=1e-6
        )
    except Exception as e:
        print(f"[viser] 警告：IK 参数加载失败（{e}），规划不可用")
        ik_params = None

    meshes = load_meshes(mesh_dir)
    print(f"[viser] mesh   {len(meshes)} 个")

    rclpy.init(args=None)
    node = StateNode(args.namespace)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    server = viser.ViserServer(host=args.host, port=args.port)
    server.scene.set_up_direction("+z")

    link_handles = {
        link: server.scene.add_mesh_trimesh(f"/robot/{link}", m)
        for link, m in meshes.items()
    }
    end_axis = server.scene.add_frame(
        "/robot/end_effector", axes_length=0.06, axes_radius=0.004
    )
    end_dot = server.scene.add_icosphere(
        "/robot/end_dot", radius=0.014, color=(235, 60, 60)
    )

    # ★ 可拖拽目标手柄：直接把小球拖到哪，机械臂就走到哪
    #   只开放平移三轴（disable_rotations=True），因为 IK 只定位置
    # scale 调大 + 关掉深度测试，保证手柄始终可见、好点中
    drag_handle = server.scene.add_transform_controls(
        "/target_handle",
        scale=0.16,                 # 原来 0.09 太小，箭头不好点
        disable_rotations=True,     # IK 只定位置，不给旋转
        active_axes=(True, True, True),
        disable_sliders=False,
        depth_test=False,           # 不被机器人模型遮挡
        position=(0.2438, -0.0806, 0.1225),
    )
    # 预测路径线（拖动时实时更新，松手后保留）
    ghost_path = {"h": None}
    ghost_dot = server.scene.add_icosphere(
        "/ghost_dot", radius=0.010, color=(80, 220, 120), visible=False
    )

    grid = server.scene.add_grid("/grid", width=1.6, height=1.6, plane="xy")

    state = {
        "q": np.zeros(nq), "end": (0.0,) * 6, "planned": None,
        "busy": False, "drag_plan": None, "slider_plan": None,
    }

    # ================= GUI =================
    # 顶部常驻状态条：驱动在线与否一眼可见
    driver_banner = server.gui.add_text(
        "驱动状态", initial_value="检查中…", disabled=True
    )

    with server.gui.add_folder("末端位置 (base_link)"):
        pos_text = server.gui.add_text("XYZ (m)", initial_value="—")
        rpy_text = server.gui.add_text("RPY (rad)", initial_value="—")

    jog_buttons = {}
    jog_val_text = {}
    with server.gui.add_folder("① 单关节点动"):
        step = server.gui.add_slider("步长 (rad)", 0.01, 0.30, 0.005, 0.05)
        dur_slider = server.gui.add_slider("运动时长 (s)", 0.3, 5.0, 0.1, 1.2)
        for name in ARM_JOINTS:
            lo, hi = JOINT_LIMITS[name]
            with server.gui.add_folder(f"{name} [{lo:+.2f},{hi:+.2f}]"):
                bm = server.gui.add_button("−")
                bv = server.gui.add_text("当前", initial_value="—", disabled=True)
                bp = server.gui.add_button("+")
            jog_buttons[name] = (bm, bp)
            jog_val_text[name] = bv
        jog_status = server.gui.add_text("状态", initial_value="就绪")

    def make_jog(name: str, sign: int):
        def _handler(_event):
            if state["busy"]:
                return
            lo, hi = JOINT_LIMITS[name]
            idx = ARM_JOINTS.index(name)
            q = state["q"].copy()
            new = q[idx] + sign * float(step.value)
            if new < lo or new > hi:
                jog_status.value = f"❌ {name} 到限位（{new:+.3f} 超出 [{lo:+.2f}, {hi:+.2f}]）"
                return
            q[idx] = new
            state["busy"] = True
            jog_status.value = f"{name} → {new:+.3f} rad 运动中…"
            ok, msg = node.send_joint_trajectory(q[:6].tolist(), float(dur_slider.value))
            state["busy"] = False
            jog_status.value = f"✅ {name} = {new:+.3f} rad" if ok else f"❌ {msg}"
        return _handler

    for name in ARM_JOINTS:
        jog_buttons[name][0].on_click(make_jog(name, -1))
        jog_buttons[name][1].on_click(make_jog(name, +1))

    # ============ ★ 滑块指定目标位姿（同步小球手柄）============
    with server.gui.add_folder("② 目标位姿（同步小球）"):
        tx = server.gui.add_slider("目标 x", -0.6, 0.6, 0.005, 0.2438)
        ty = server.gui.add_slider("目标 y", -0.6, 0.6, 0.005, -0.0806)
        tz = server.gui.add_slider("目标 z", -0.1, 0.7, 0.005, 0.1225)
        btn_fill = server.gui.add_button("① 填入当前末端位姿")
        btn_sync = server.gui.add_button("② 把手柄移到该目标")
        btn_plan = server.gui.add_button("③ 规划（只预览）")
        btn_exec = server.gui.add_button("④ 执行 ⚠ 会动")
        btn_clear = server.gui.add_button("清除预览")
        plan_status = server.gui.add_text("状态", initial_value="就绪")
        plan_info = server.gui.add_text("路径信息", initial_value="—", multiline=True)

    path_handle = {"h": None}

    def _slider_xyz():
        return np.array([float(tx.value), float(ty.value), float(tz.value)])

    @btn_fill.on_click
    def _(_e):
        e = state["end"]
        tx.value, ty.value, tz.value = e[0], e[1], e[2]
        plan_status.value = f"已填入 ({e[0]:+.4f}, {e[1]:+.4f}, {e[2]:+.4f})"

    @btn_sync.on_click
    def _(_e):
        """把小球手柄移到滑块设定的目标 —— 滑块与手柄双向同步。"""
        drag_handle.position = _slider_xyz()
        drag_state["last_sync"] = time.time()
        plan_status.value = "小球手柄已移到该目标"

    @btn_plan.on_click
    def _(_e):
        if ik_params is None:
            plan_status.value = "❌ IK 参数未加载"
            return
        if not node.snapshot():
            plan_status.value = "❌ 收不到 joint_states"
            return
        tgt = _slider_xyz()
        plan_status.value = "规划中…"
        ok, msg, qs, pts = plan_cartesian_line(
            model, data, end_fid, state["q"].copy(), tgt,
            _PREVIEW_STEPS, ik_params, True,
        )
        if not ok:
            plan_status.value = f"❌ {msg}"
            return
        issues = check_limits(qs)
        if issues:
            plan_status.value = "❌ 轨迹越限：\n  " + "\n  ".join(issues)
            return
        dq = np.abs(qs[-1][:6] - qs[0][:6])
        length = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
        plan_info.value = f"直线 {length*1000:.0f} mm\nΔq=" + " ".join(f"{d:.2f}" for d in dq)
        if path_handle["h"] is not None:
            path_handle["h"].remove()
        path_handle["h"] = server.scene.add_spline_catmull_rom(
            "/planned_path", pts, line_width=3.0, color=(80, 220, 120)
        )
        state["slider_plan"] = qs
        plan_status.value = "✅ 规划成功，可点④执行"

    @btn_exec.on_click
    def _(_e):
        qs = state.get("slider_plan")
        if qs is None:
            plan_status.value = "❌ 先点③规划"
            return
        if state["busy"]:
            return
        state["busy"] = True
        plan_status.value = "执行中…"
        try:
            ok, msg = node.send_joint_trajectory(qs[-1][:6].tolist(), 3.0)
            plan_status.value = f"✅ 完成 {msg}" if ok else f"❌ {msg}"
        finally:
            state["busy"] = False

    @btn_clear.on_click
    def _(_e):
        if path_handle["h"] is not None:
            path_handle["h"].remove()
            path_handle["h"] = None
        state["slider_plan"] = None
        plan_info.value = "—"
        plan_status.value = "已清除"

    # ============ ③ 记录轨迹 / 原路倒放 ============
    rec_state = {
        "recording": False,
        "frames": [],      # [(t_sec, q_pub_6, gripper_m)]
        "t0": 0.0,
        "replaying": False,
    }
    rec_path_handle = {"h": None}

    with server.gui.add_folder("③ 记录轨迹 / 原路倒放"):
        rec_btn_start = server.gui.add_button("● 开始记录")
        rec_btn_stop = server.gui.add_button("■ 停止记录")
        rec_btn_replay = server.gui.add_button("▶ 原路倒放 ⚠ 会动")
        rec_btn_replay_grip = server.gui.add_button("▶ 倒放 + 夹爪同步")
        rec_btn_clear = server.gui.add_button("清除记录")
        rec_speed = server.gui.add_slider(
            "倒放倍速", 0.25, 3.0, 0.05, 1.0,
            hint="1.0 = 按原始节奏，>1 更快，<1 更慢",
        )
        rec_btn_save = server.gui.add_button("💾 保存轨迹到文件")
        rec_btn_load = server.gui.add_button("📂 加载最近保存的轨迹")
        rec_name = server.gui.add_text(
            "文件名", initial_value="", hint="留空则自动用时间戳命名"
        )
        rec_status = server.gui.add_text("记录状态", initial_value="未记录")
        rec_info = server.gui.add_text("统计", initial_value="—", multiline=True)
        rec_show_path = server.gui.add_checkbox("显示记录路径", initial_value=True)

    def _update_rec_info():
        n = len(rec_state["frames"])
        if n == 0:
            rec_info.value = "—"
            return
        dur = rec_state["frames"][-1][0] - rec_state["frames"][0][0]
        g0 = rec_state["frames"][0][2]
        g1 = rec_state["frames"][-1][2]
        rec_info.value = (
            f"{n} 帧 / {dur:.2f} s\n"
            f"夹爪 {g0:.3f} → {g1:.3f} m"
        )

    def _redraw_rec_path():
        if rec_path_handle["h"] is not None:
            rec_path_handle["h"].remove()
            rec_path_handle["h"] = None
        if not rec_show_path.value or len(rec_state["frames"]) < 2:
            return
        pts = []
        for _, q_pub, _g in rec_state["frames"]:
            qq = np.zeros(model.nq)
            qq[:6] = q_pub
            pin.forwardKinematics(model, data, qq)
            pin.updateFramePlacements(model, data)
            pts.append(data.oMf[end_fid].translation.copy())
        rec_path_handle["h"] = server.scene.add_spline_catmull_rom(
            "/recorded_path", np.array(pts),
            line_width=2.5, color=(255, 170, 60),
        )

    @rec_btn_start.on_click
    def _(_e):
        rec_state["recording"] = True
        rec_state["frames"] = []
        rec_state["t0"] = time.time()
        rec_status.value = "● 记录中…（用点动/拖拽/夹爪操作机械臂）"
        _update_rec_info()

    @rec_btn_stop.on_click
    def _(_e):
        rec_state["recording"] = False
        n = len(rec_state["frames"])
        rec_status.value = f"■ 已停止，记录 {n} 帧"
        _update_rec_info()
        _redraw_rec_path()

    @rec_btn_clear.on_click
    def _(_e):
        rec_state["recording"] = False
        rec_state["frames"] = []
        rec_status.value = "已清除"
        rec_info.value = "—"
        _redraw_rec_path()

    @rec_btn_save.on_click
    def _(_e):
        """把当前记录存成 JSON，重启 viser 后仍可加载。"""
        frames = rec_state["frames"]
        if len(frames) < 2:
            rec_status.value = "❌ 还没有记录，先录一段"
            return
        try:
            TRAJ_DIR.mkdir(parents=True, exist_ok=True)
            name = (rec_name.value or "").strip()
            if not name:
                name = time.strftime("traj_%Y%m%d_%H%M%S")
            if not name.endswith(".json"):
                name += ".json"
            path = TRAJ_DIR / name
            payload = {
                "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                "frames": [
                    {"t": float(tt), "q": [float(v) for v in qp],
                     "gripper": float(g)}
                    for tt, qp, g in frames
                ],
            }
            with open(path, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=1)
            rec_status.value = f"💾 已保存 {len(frames)} 帧 → {path.name}"
        except Exception as exc:  # noqa: BLE001
            rec_status.value = f"❌ 保存失败：{exc}"

    @rec_btn_load.on_click
    def _(_e):
        """加载最近一次保存的轨迹（或指定文件名）。"""
        try:
            TRAJ_DIR.mkdir(parents=True, exist_ok=True)
            name = (rec_name.value or "").strip()
            if name:
                if not name.endswith(".json"):
                    name += ".json"
                path = TRAJ_DIR / name
            else:
                cands = sorted(TRAJ_DIR.glob("*.json"),
                               key=lambda p: p.stat().st_mtime, reverse=True)
                if not cands:
                    rec_status.value = f"❌ {TRAJ_DIR} 里没有轨迹文件"
                    return
                path = cands[0]
            with open(path, "r", encoding="utf-8") as f:
                payload = json.load(f)
            frames = [
                (float(fr["t"]), [float(v) for v in fr["q"]], float(fr.get("gripper", 0.0)))
                for fr in payload.get("frames", [])
            ]
            if len(frames) < 2:
                rec_status.value = "❌ 文件里没有有效帧"
                return
            rec_state["frames"] = frames
            rec_state["recording"] = False
            rec_status.value = f"📂 已加载 {len(frames)} 帧 ← {path.name}"
            _update_rec_info()
            _redraw_rec_path()
        except Exception as exc:  # noqa: BLE001
            rec_status.value = f"❌ 加载失败：{exc}"

    def _do_replay(with_gripper: bool):
        frames = list(rec_state["frames"])
        if len(frames) < 2:
            rec_status.value = "❌ 先记录至少 2 帧"
            return
        if rec_state["recording"]:
            rec_status.value = "❌ 先停止记录"
            return
        if node.age() > 5.0:
            rec_status.value = "❌ 驱动离线"
            return
        if state["busy"] or rec_state["replaying"]:
            rec_status.value = "❌ 忙，等当前动作结束"
            return

        rec_state["replaying"] = True
        state["busy"] = True
        try:
            # 倒放 = 按**倒序**时间轴回放（从最后一帧走回第一帧）
            speed = max(float(rec_speed.value), 0.05)
            t_last = frames[-1][0]
            t_first = frames[0][0]

            # ① 缓冲点：当前位姿，时间必须 > 0
            #    （驱动会把 time_from_start<=0 的首点整个跳过）
            cur = [float(state["q"][i]) for i in range(6)]
            rev = [(0.08, cur)]

            # ② 关键：把记录帧**真正倒序**行走 —— 从最后一帧倒回第一帧。
            #    时间按「距终点的间隔」正向累加，保证严格递增。
            acc = 0.0
            prev_rel = t_last
            for rel_t, q_pub, _g in reversed(frames):
                dt = max(0.0, prev_rel - rel_t) / speed
                acc += dt
                prev_rel = rel_t
                rev.append((acc + 0.40, q_pub))

            # ③ 时间兜底：严格递增
            fixed = [rev[0]]
            for rel_t, qp in rev[1:]:
                if rel_t <= fixed[-1][0]:
                    rel_t = fixed[-1][0] + 0.02
                fixed.append((rel_t, qp))
            rev = fixed

            # 若夹爪终点和当前不同，先回到记录终点（倒放会从终点开始）
            if with_gripper:
                rec_status.value = "① 同步夹爪到记录终点…"
                okg, msg_g = node.set_gripper(frames[-1][2], 0.0)
                if not okg:
                    rec_status.value = f"⚠ 夹爪同步失败：{msg_g}（继续倒放）"

            rec_status.value = f"② 原路倒放中（{len(rev)} 点，{rev[-1][0]:.1f}s）…"
            ok, msg = node.send_recorded_trajectory(rev)

            if with_gripper and ok:
                rec_status.value = f"③ 夹爪回放到起点…"
                okg2, msg_g2 = node.set_gripper(frames[0][2], 0.0)
                rec_status.value = (
                    f"✅ 倒放完成，夹爪 {msg_g2}"
                    if okg2 else f"⚠ 倒放完成但夹爪失败：{msg_g2}"
                )
            else:
                rec_status.value = f"✅ 倒放完成 {msg}" if ok else f"❌ 倒放失败：{msg}"
        finally:
            rec_state["replaying"] = False
            state["busy"] = False

    @rec_btn_replay.on_click
    def _(_e):
        _do_replay(False)

    @rec_btn_replay_grip.on_click
    def _(_e):
        _do_replay(True)

    @rec_show_path.on_update
    def _(_e):
        _redraw_rec_path()

    # ============ ④ 一键回零 / 夹爪 ============
    with server.gui.add_folder("④ 一键回零 / 夹爪"):
        home_btn = server.gui.add_button("🏠 一键回零（safe_home）⚠ 会动")
        home_status = server.gui.add_text("回零状态", initial_value="就绪")
        server.gui.add_markdown(
            "**夹爪**：`0.0` 闭合 / `0.04` 半开 / `0.08` 全开"
        )
        grip_slider = server.gui.add_slider(
            "夹爪位置 (m)", 0.0, 0.08, 0.005, 0.0
        )
        grip_btn = server.gui.add_button("应用夹爪位置")
        grip_close_btn = server.gui.add_button("闭合 (0.0)")
        grip_open_btn = server.gui.add_button("全开 (0.08)")
        grip_status = server.gui.add_text("夹爪状态", initial_value="就绪")

    @home_btn.on_click
    def _(_e):
        if state["busy"] or rec_state["replaying"]:
            home_status.value = "❌ 忙，等当前动作结束"
            return
        state["busy"] = True
        home_status.value = "回零中…（关节空间平滑插值，不避障）"
        try:
            ok, msg = node.call_safe_home()
            home_status.value = f"✅ {msg}" if ok else f"❌ {msg}"
        finally:
            state["busy"] = False

    def _apply_gripper(pos_m: float):
        ok, msg = node.set_gripper(pos_m, 0.0)
        grip_status.value = f"✅ {pos_m:.3f}m {msg}" if ok else f"❌ {msg}"

    @grip_btn.on_click
    def _(_e):
        _apply_gripper(float(grip_slider.value))

    @grip_close_btn.on_click
    def _(_e):
        grip_slider.value = 0.0
        _apply_gripper(0.0)

    @grip_open_btn.on_click
    def _(_e):
        grip_slider.value = 0.08
        _apply_gripper(0.08)

    with server.gui.add_folder("显示"):
        show_mesh = server.gui.add_checkbox("模型", initial_value=True)
        show_grid = server.gui.add_checkbox("网格", initial_value=True)

    @show_mesh.on_update
    def _(_e):
        for h in link_handles.values():
            h.visible = show_mesh.value

    @show_grid.on_update
    def _(_e):
        grid.visible = show_grid.value

    # ============ ★ 拖拽小球控制机械臂 ============
    drag_state = {
        "origin": None, "last_preview": 0.0,
        "planning": False, "dragging": False, "last_sync": 0.0,
        "synced_once": False,
    }

    def _clear_ghost():
        if ghost_path["h"] is not None:
            ghost_path["h"].remove()
            ghost_path["h"] = None
        ghost_dot.visible = False

    def _preview(tgt_xyz) -> bool:
        """规划到目标，画绿色预测路径。返回是否可解。"""
        if ik_params is None:
            return False
        ok, msg, qs, pts = plan_cartesian_line(
            model, data, end_fid, state["q"].copy(), np.array(tgt_xyz),
            _PREVIEW_STEPS, ik_params, True,   # 松弛姿态，成功率最高
        )
        if not ok:
            # 不清掉已有绿线，避免用户正在看预览时突然消失
            drag_status.value = f"⛔ 当前位置不可达：{msg.splitlines()[0]}"
            return False
        issues = check_limits(qs)
        if issues:
            drag_status.value = "⛔ 越限：" + issues[0]
            return False
        if ghost_path["h"] is not None:
            ghost_path["h"].remove()
        ghost_path["h"] = server.scene.add_spline_catmull_rom(
            "/ghost_path", pts, line_width=3.0, color=(80, 220, 120)
        )
        ghost_dot.visible = True
        ghost_dot.position = pts[-1]
        state["drag_plan"] = qs
        drag_status.value = (
            f"✅ 可解，松手执行（Δ={np.linalg.norm(np.array(tgt_xyz)-np.array(state['end'][:3]))*1000:.0f}mm）"
        )
        return True

    @drag_handle.on_update
    def _on_drag(event):
        phase = getattr(event, "phase", "update")

        # ---- 开始拖动 ----
        if phase == "start":
            drag_state["origin"] = drag_handle.position
            drag_state["dragging"] = True
            drag_status.value = "拖动中…（松手执行）"
            return

        # ---- 拖动中：限流预览 ----
        if phase == "update":
            # 小球 -> 滑块：把当前手柄位置写回滑块，保持双向同步
            p_now = drag_handle.position
            tx.value = float(p_now[0])
            ty.value = float(p_now[1])
            tz.value = float(p_now[2])
            now = time.time()
            if now - drag_state["last_preview"] < 0.12:
                return
            drag_state["last_preview"] = now
            if drag_state["planning"] or state["busy"]:
                return
            drag_state["planning"] = True
            try:
                _preview(drag_handle.position)
            finally:
                drag_state["planning"] = False
            return

        # ---- 松手：**只保留预览，不执行** ----
        # 之前松手就执行并清掉绿线，导致根本看不到预览轨迹。
        # 现在松手后绿线和终点都留着，用户确认后点「执行拖拽目标」才动。
        if phase == "end":
            drag_state["dragging"] = False
            drag_state["last_sync"] = time.time()
            if state.get("drag_plan") is None:
                drag_status.value = "该位置不可达，未生成预览"
                return
            drag_status.value = "👀 预览已就绪 —— 确认后点「执行拖拽目标」"
            return

    # 拖拽区 GUI
    with server.gui.add_folder("② 拖拽小球（推荐）"):
        drag_status = server.gui.add_text(
            "状态", initial_value="拖动手柄 → 看绿线预览 → 点执行"
        )
        drag_exec_btn = server.gui.add_button("▶ 执行拖拽目标 ⚠ 会动")
        drag_cancel_btn = server.gui.add_button("取消预览")
        btn_snap = server.gui.add_button("手柄回到末端当前位置")
        snap_auto = server.gui.add_checkbox(
            "自动跟随末端", initial_value=False,
            hint="勾选后手柄会缓慢贴回末端位置（可能干扰拖动）",
        )

    @drag_exec_btn.on_click
    def _(_e):
        qs = state.get("drag_plan")
        if qs is None:
            drag_status.value = "❌ 没有待执行的预览，先拖手柄"
            return
        if node.age() > 5.0:
            drag_status.value = "❌ 驱动离线"
            return
        if state["busy"]:
            drag_status.value = "❌ 忙，等当前动作结束"
            return
        state["busy"] = True
        drag_status.value = "执行中…"
        try:
            ok, msg = node.send_joint_trajectory(qs[-1][:6].tolist(), 3.0)
            drag_status.value = f"✅ 完成 {msg}" if ok else f"❌ 失败 {msg}"
        finally:
            state["busy"] = False
            state["drag_plan"] = None
            _clear_ghost()

    @drag_cancel_btn.on_click
    def _(_e):
        state["drag_plan"] = None
        _clear_ghost()
        drag_status.value = "已取消预览"

    @btn_snap.on_click
    def _(_e):
        e = state["end"]
        drag_handle.position = (e[0], e[1], e[2])
        _clear_ghost()
        drag_status.value = "手柄已复位"

    host_disp = "localhost" if args.host == "0.0.0.0" else args.host
    print(f"\n[viser] 浏览器打开 → http://{host_disp}:{args.port}\n")

    try:
        while True:
            snap = node.snapshot()
            q = np.zeros(nq)
            for i, name in enumerate(ARM_JOINTS):
                if name in snap:
                    q[i] = snap[name]
            for i, name in enumerate(GRIPPER_JOINTS):
                if name in snap:
                    q[nq - len(GRIPPER_JOINTS) + i] = snap[name]
            state["q"] = q

            # ---- 记录采样：抓关节角 + 夹爪位置 ----
            if rec_state["recording"]:
                g_snap = float(node.gripper_pos_m)
                q_pub = [float(q[i]) for i in range(6)]
                rel = time.time() - rec_state["t0"]
                frames = rec_state["frames"]
                # 20Hz 采样；关节或夹爪变化超过阈值才存，减少点数
                if (not frames) or (rel - frames[-1][0]) >= 0.05:
                    store = True
                    if frames:
                        dq = max(abs(a - b) for a, b in zip(q_pub, frames[-1][1]))
                        dg = abs(g_snap - frames[-1][2])
                        if dq < 0.002 and dg < 0.001:
                            store = False
                    if store:
                        frames.append((rel, q_pub, g_snap))
                        if len(frames) % 10 == 0:
                            _update_rec_info()

            pin.forwardKinematics(model, data, q)
            pin.updateFramePlacements(model, data)

            for link in LINK_MESH:
                if link not in link_handles:
                    continue
                M = data.oMf[model.getFrameId(link)]
                link_handles[link].position = M.translation
                link_handles[link].wxyz = rot_to_wxyz(M.rotation)

            M = data.oMf[end_fid]
            end_axis.position = M.translation
            end_axis.wxyz = rot_to_wxyz(M.rotation)
            end_dot.position = M.translation

            # 手柄跟随末端：**只在未拖拽、且没有待执行规划时**才同步，
            # 且限制频率（每 0.5s 一次），避免与拖拽手势抢写同一个字段。
            # 之前每帧 30Hz 写 position，导致拖动时被立即弹回、拖不动。
            # 首次拿到真实末端位置时，把手柄放过去（否则手柄停在硬编码初值）
            if not drag_state["synced_once"] and node.age() < 1.5:
                drag_handle.position = M.translation
                drag_state["synced_once"] = True
                drag_state["last_sync"] = time.time()
            # 之后仅在用户开启"自动跟随"时才缓慢贴回
            elif snap_auto.value and not drag_state["dragging"]:
                if state.get("drag_plan") is None:
                    now_t = time.time()
                    if now_t - drag_state["last_sync"] > 0.5:
                        drag_state["last_sync"] = now_t
                        drag_handle.position = M.translation
            rpy = pin.rpy.matrixToRpy(M.rotation)
            state["end"] = (
                float(M.translation[0]), float(M.translation[1]),
                float(M.translation[2]), float(rpy[0]), float(rpy[1]),
                float(rpy[2]),
            )

            if node.age() > 1.5:
                banner = "❌ 驱动离线：收不到 /rebotarm/joint_states"
                if node.age() < 1e8:
                    banner += f"（{node.age():.0f}s 无数据）"
                driver_banner.value = banner
                pos_text.value = "⚠ 无 joint_states（驱动没起？）"
                rpy_text.value = ""
                for name in ARM_JOINTS:
                    jog_val_text[name].value = "—"
            else:
                driver_banner.value = "✅ 驱动在线"
                e = state["end"]
                pos_text.value = f"x={e[0]:+.4f}  y={e[1]:+.4f}  z={e[2]:+.4f}"
                rpy_text.value = f"r={e[3]:+.3f}  p={e[4]:+.3f}  y={e[5]:+.3f}"
                for i, name in enumerate(ARM_JOINTS):
                    jog_val_text[name].value = f"{q[i]:+.3f}"

            time.sleep(0.033)
    except KeyboardInterrupt:
        print("\n[viser] 退出")
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
