#!/usr/bin/env python3
"""真机只读角度 → RViz 实时跟随（电机全程失能，可自由手推）

特点：
  * 只读：不 enable、不切模式、不发任何运动指令
  * 滑块 GUI（joint_slider_gui）一开始就停在真机的实际位置上
  * 拖滑块 → RViz 模型动；真机保持失能不会跟着动

工作方式：
  本脚本同时做两件事
    ① 从电机读角度 → 发布 /rebotarm/joint_states
    ② 订阅同一个 topic，把最新角度回写给滑块 GUI（保持滑块跟真机一致）

    滑块 GUI 自己是 30Hz 持续发布的，会覆盖读到的值。
    所以本脚本默认以 120Hz 发布，远高于滑块的 30Hz，
    RViz 看到的始终是真机角度；想用滑块控制 RViz 时按 [空格] 暂停映射。

用法:
    # 终端1：启动滑块 + RViz
    ros2 launch rebotarm_mujoco joint_slider_rviz.launch.py

    # 终端2：启动本脚本（真机需已上电、串口空闲）
    /usr/bin/python3 tools/dm_live_follow.py

    # 参数
    --port /dev/ttyACM0   串口
    --hz 120              发布频率
    --flip 1,4            需要反号的关节（默认 joint1/joint4）

快捷键（在终端2按）：
    [空格]  暂停/恢复映射（暂停后滑块可以自由控制 RViz）
    [q]     退出

⚠️ 前提：电机必须处于失能状态。
   如果 bringup 正在跑，先发 disable 再停掉它，否则串口会被占用。
"""

from __future__ import annotations

import argparse
import select
import sys
import termios
import time
import tty
from pathlib import Path

import rclpy
from motorbridge import Controller
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

# (URDF 关节名, motor_id, feedback_id, 型号)
JOINTS = [
    ("joint1", 0x01, 0x11, "4310"),
    ("joint2", 0x02, 0x12, "8009"),
    ("joint3", 0x03, 0x13, "4340P"),
    ("joint4", 0x04, 0x14, "4340P"),
    ("joint5", 0x05, 0x15, "4340P"),
    ("joint6", 0x06, 0x16, "4310"),
    ("gripper", 0x07, 0x17, "4310"),
]

SOFT_ZERO_FILE = Path.home() / ".config" / "rebotarm_soft_zero.yaml"

# 夹爪标定：电机角度 → URDF gripper 值
GRIPPER_MOTOR_OPEN = 2.0102
GRIPPER_MOTOR_CLOSE = -0.0040
GRIPPER_URDF_OPEN = 0.04
GRIPPER_URDF_CLOSE = 0.00


def load_soft_zero() -> dict:
    import yaml

    if SOFT_ZERO_FILE.is_file():
        try:
            return yaml.safe_load(SOFT_ZERO_FILE.read_text()) or {}
        except Exception:  # noqa: BLE001
            return {}
    return {}


def gripper_to_urdf(motor_rad: float) -> float:
    span = GRIPPER_MOTOR_OPEN - GRIPPER_MOTOR_CLOSE
    if abs(span) < 1e-9:
        return GRIPPER_URDF_OPEN
    t = (GRIPPER_MOTOR_OPEN - motor_rad) / span
    t = max(0.0, min(1.0, t))
    return GRIPPER_URDF_OPEN + t * (GRIPPER_URDF_CLOSE - GRIPPER_URDF_OPEN)


class LiveFollow(Node):
    def __init__(self, ctrl: Controller, motors: dict, topic: str,
                 flip: set[str], soft_zero: dict) -> None:
        super().__init__("dm_live_follow")
        self.ctrl = ctrl
        self.motors = motors
        self.flip = flip
        self.soft_zero = soft_zero
        self.paused = False
        self.last_positions: dict[str, float] = {}
        self.pub = self.create_publisher(JointState, topic, qos_profile_sensor_data)
        # 同时订阅，用来感知滑块被人拖动的值（仅日志用）
        self.create_subscription(
            JointState, topic, self._on_slider, qos_profile_sensor_data
        )
        self.frames = 0

    def _on_slider(self, msg: JointState) -> None:
        return

    def _read_raw(self) -> dict[str, float]:
        out: dict[str, float] = {}
        for name, _mid, _fid, _model in JOINTS:
            mot = self.motors.get(name)
            if mot is None:
                continue
            try:
                mot.request_feedback()
            except Exception:  # noqa: BLE001
                continue
        time.sleep(0.002)
        for name, _mid, _fid, _model in JOINTS:
            mot = self.motors.get(name)
            if mot is None:
                continue
            try:
                st = mot.get_state()
            except Exception:  # noqa: BLE001
                st = None
            if st is not None:
                out[name] = float(st.pos)
        return out

    def tick(self) -> None:
        raw = self._read_raw()
        names, positions = [], []
        for name, _mid, _fid, _model in JOINTS:
            if name not in raw:
                continue
            val = raw[name] - float(self.soft_zero.get(name, 0.0))
            if name == "gripper":
                val = gripper_to_urdf(raw[name])
            elif name in self.flip:
                val = -val
            names.append(name)
            positions.append(val)
            self.last_positions[name] = val

        if not names:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = positions
        msg.velocity = [0.0] * len(names)
        msg.effort = [0.0] * len(names)
        self.pub.publish(msg)
        self.frames += 1


def read_key(timeout: float) -> str:
    if select.select([sys.stdin], [], [], timeout)[0]:
        return sys.stdin.read(1)
    return ""


def main() -> int:
    ap = argparse.ArgumentParser(description="真机只读角度 → RViz 跟随")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--hz", type=float, default=120.0,
                    help="发布频率，必须远高于滑块 GUI 的 30Hz")
    ap.add_argument("--topic", default="/rebotarm/real_joint_states",
                    help="真机角度话题（不要用 /rebotarm/joint_states，那个由滑块 GUI 独占发布）")
    ap.add_argument("--flip", default="1,4", help="需要反号的关节序号")
    args = ap.parse_args()

    flip_idx = {int(x) for x in args.flip.split(",") if x.strip().isdigit()}
    flip = {name for i, (name, *_rest) in enumerate(JOINTS, start=1) if i in flip_idx}
    soft_zero = load_soft_zero()

    print(f"串口 {args.port} @ {args.baud}")
    ctrl = Controller.from_dm_serial(args.port, args.baud)
    motors = {}
    for name, mid, fid, model in JOINTS:
        try:
            motors[name] = ctrl.add_damiao_motor(mid, fid, model)
        except Exception as exc:  # noqa: BLE001
            print(f"  [警告] {name} 注册失败: {exc}", file=sys.stderr)

    rclpy.init()
    node = LiveFollow(ctrl, motors, args.topic, flip, soft_zero)
    period = 1.0 / max(args.hz, 1.0)

    print(f"\n映射中 @ {args.hz:.0f} Hz   flip={sorted(flip)}")
    print(f"零点偏移: {soft_zero}")
    print("\n[空格] 暂停/恢复   [q] 退出")
    print("电机保持失能，可自由拖动\n")

    fd = sys.stdin.fileno()
    # 非交互环境（管道/重定向）下没有 TTY，跳过热键
    interactive = sys.stdin.isatty()
    old = None
    if interactive:
        try:
            old = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        except Exception:  # noqa: BLE001
            interactive = False
            old = None
    if not interactive:
        print("[提示] 非交互终端，热键不可用；Ctrl+C 退出\n")
    last_report = time.time()
    try:
        while rclpy.ok():
            t0 = time.perf_counter()
            if not node.paused:
                node.tick()
            rclpy.spin_once(node, timeout_sec=0.0)

            key = read_key(0.0) if interactive else ""
            if key == " ":
                node.paused = not node.paused
                print(f"\r{'⏸  已暂停（滑块可控制 RViz）' if node.paused else '▶  恢复跟随真机'}    ",
                      flush=True)
            elif key in ("q", "\x03", "\x1b"):
                break

            # 每秒报一次
            if time.time() - last_report >= 1.0:
                vals = " ".join(f"{k}={v:+.3f}" for k, v in node.last_positions.items())
                state = "暂停" if node.paused else "跟随"
                print(f"\r[{state}] {node.frames} 帧  {vals}   ", end="", flush=True)
                last_report = time.time()

            left = period - (time.perf_counter() - t0)
            if left > 0:
                time.sleep(left)
    finally:
        if interactive and old is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print("\n退出")
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            ctrl.close()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
