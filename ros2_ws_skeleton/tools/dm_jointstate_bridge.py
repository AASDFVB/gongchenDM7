#!/usr/bin/env python3
"""真机只读角度 → RViz 实时映射（电机完全不上力）

原理：
  1. 只用 motorbridge 读取电机反馈（不 enable、不发控制指令）
  2. 把角度转成 sensor_msgs/JointState 发布到 /rebotarm/joint_states
  3. robot_state_publisher 收到后驱动 RViz 模型跟随

电机状态：全程失能/零出力，可以自由用手拖动。

用法:
    # 终端1：启动 RViz（不启动任何电机相关节点）
    ros2 launch rebotarm_bringup rviz.launch.py publish_demo_joints:=false

    # 终端2：启动本脚本
    /usr/bin/python3 dm_jointstate_bridge.py

    # 指定串口 / 频率 / 方向
    /usr/bin/python3 dm_jointstate_bridge.py --port /dev/ttyACM0 --hz 30
    /usr/bin/python3 dm_jointstate_bridge.py --flip 2,3

⚠️ 前提：电机必须处于失能状态。若已被其他程序使能，先停止那个程序。
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from motorbridge import Controller

# 电机配置：(URDF关节名, motor_id, feedback_id, model)
# 注意：finger_right 在 URDF 里是 mimic，不需要发布
JOINTS = [
    ("joint1",  0x01, 0x11, "4340P"),
    ("joint2",  0x02, 0x12, "4340P"),
    ("joint3",  0x03, 0x13, "4340P"),
    ("joint4",  0x04, 0x14, "4310"),
    ("joint5",  0x05, 0x15, "4310"),
    ("joint6",  0x06, 0x16, "4310"),
    ("gripper", 0x07, 0x17, "4310"),
]


class JointStateBridge(Node):
    # 夹爪标定（实测：电机 2.0102 rad = 张开 40mm；-0.0040 rad = 闭合 0mm）
    # URDF 约定：gripper=0.00 张开，gripper=0.04 闭合
    GRIPPER_MOTOR_OPEN = 2.0102     # 张开时的电机角度 (rad)
    GRIPPER_MOTOR_CLOSE = -0.0040   # 闭合时的电机角度 (rad)
    GRIPPER_URDF_OPEN = 0.04        # 电机张开时 → URDF 0.04
    GRIPPER_URDF_CLOSE = 0.00       # 电机闭合时 → URDF 0.00

    # 关节零点偏移（电机读数 raw → RViz 显示 raw - offset）
    # 把该值位置当作零点。key=关节名, value=电机在该零位的读数(rad)
    ZERO_OFFSET = {
        "joint6": -0.4648,  # 电机读数减去该值后发布（负值=加正数）
    }

    def __init__(self, ctrl: Controller, motors: dict, topic: str,
                 flip: set[int], gripper_max: float):
        super().__init__("dm_jointstate_bridge")
        self.ctrl = ctrl
        self.motors = motors
        self.flip = flip                    # 需要反向的关节序号 (1-based)
        self.gripper_max = gripper_max
        self.pub = self.create_publisher(JointState, topic, 10)
        self.get_logger().info(
            f"发布关节状态到 {topic}，{len(motors)} 个关节，flip={sorted(flip)}")

    def _gripper_motor_to_urdf(self, motor_rad: float) -> float:
        """电机角度(rad) → URDF gripper 值(0~0.04)

        标定：motor 2.0102 rad = 张开(40mm) → URDF 0.00
              motor -0.0040 rad = 闭合(0mm) → URDF 0.04
        线性插值并限幅。
        """
        m_open = self.GRIPPER_MOTOR_OPEN
        m_close = self.GRIPPER_MOTOR_CLOSE
        span = m_open - m_close
        if abs(span) < 1e-9:
            return self.GRIPPER_URDF_OPEN
        t = (m_open - motor_rad) / span          # 0=张开, 1=闭合
        t = max(0.0, min(1.0, t))                # 限幅
        return (self.GRIPPER_URDF_OPEN
                + t * (self.GRIPPER_URDF_CLOSE - self.GRIPPER_URDF_OPEN))

    def tick(self) -> None:
        # 请求反馈（只读，不下发控制指令）
        for m in self.motors.values():
            try:
                m.request_feedback()
            except Exception:
                pass
        time.sleep(0.003)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names, positions = [], []
        for idx, (name, mid, fid, model) in enumerate(JOINTS, start=1):
            motor = self.motors.get(name)
            if motor is None:
                continue
            try:
                st = motor.get_state()
            except Exception:
                st = None
            if st is None:
                continue
            pos = float(st.pos)

            # 零点偏移：把标定位置当作 0
            if name in self.ZERO_OFFSET:
                pos -= self.ZERO_OFFSET[name]

            # 夹爪：单独处理（标定映射已含方向，不参与 flip）
            if name == "gripper":
                pos = self._gripper_motor_to_urdf(pos)
            elif idx in self.flip:
                pos = -pos

            names.append(name)
            positions.append(pos)

        if names:
            msg.name = names
            msg.position = positions
            msg.velocity = [0.0] * len(names)
            msg.effort = [0.0] * len(names)
            self.pub.publish(msg)


def main() -> int:
    ap = argparse.ArgumentParser(description="真机只读角度 → RViz 映射")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--hz", type=float, default=30.0)
    ap.add_argument("--topic", default="/rebotarm/joint_states")
    ap.add_argument("--flip", default="1,4",
                    help="需要反号的关节序号，逗号分隔（默认 1,4 = joint1/joint4）")
    args = ap.parse_args()

    if not os.path.exists(args.port):
        print(f"[错误] 串口不存在: {args.port}", file=sys.stderr)
        return 1

    flip = set()
    if args.flip.strip():
        for x in args.flip.split(","):
            x = x.strip()
            if x.isdigit():
                flip.add(int(x))

    # 打开串口，注册电机（不使能）
    print(f"串口: {args.port} @ {args.baud}")
    ctrl = Controller.from_dm_serial(args.port, args.baud)
    motors = {}
    for name, mid, fid, model in JOINTS:
        try:
            motors[name] = ctrl.add_damiao_motor(mid, fid, model)
        except Exception as exc:
            print(f"[警告] 注册 {name} 失败: {exc}", file=sys.stderr)

    rclpy.init()
    node = JointStateBridge(ctrl, motors, args.topic, flip, 0.04)
    period = 1.0 / max(args.hz, 1.0)

    print(f"\n开始映射 @ {args.hz} Hz（Ctrl+C 退出）")
    print("电机保持失能状态，可自由用手拖动机械臂\n")

    try:
        while rclpy.ok():
            t0 = time.perf_counter()
            node.tick()
            rclpy.spin_once(node, timeout_sec=0.0)
            left = period - (time.perf_counter() - t0)
            if left > 0:
                time.sleep(left)
    except KeyboardInterrupt:
        print("\n[已停止]")
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        try:
            ctrl.close_bus()
            ctrl.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
