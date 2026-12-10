#!/usr/bin/env python3
"""reBotArm 实时状态监视（重力补偿 / 手动拖动时使用）

订阅 /rebotarm/joint_states 和 /rebotarm/arm_status，
单屏刷新显示 7 个关节的位置/速度/力矩 + 系统状态。

用法:
    # 需先启动 bringup（真机驱动）
    cd ~/Desktop/gongchenDM7/ros2_ws_skeleton
    source install/local_setup.bash
    /usr/bin/python3 tools/arm_monitor.py

    # 自定义刷新率 / CSV 记录
    /usr/bin/python3 tools/arm_monitor.py --hz 5 --csv log.csv
"""
from __future__ import annotations

import argparse
import csv
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from rebotarm_msgs.msg import ArmStatus

RAD2DEG = 57.29577951308232


class Monitor(Node):
    def __init__(self):
        super().__init__("arm_monitor")
        self.js = None
        self.status = None
        self.js_count = 0
        self.create_subscription(JointState, "/rebotarm/joint_states", self._on_js,
                                 qos_profile_sensor_data)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(ArmStatus, "/rebotarm/arm_status", self._on_status, latched)

    def _on_js(self, msg):
        self.js = msg
        self.js_count += 1

    def _on_status(self, msg):
        self.status = msg


def clear_screen():
    sys.stdout.write("\033[2J\033[H")   # ANSI 清屏 + 光标归位
    sys.stdout.flush()


def fmt_bool(v):
    return "✅" if v else "❌"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hz", type=float, default=5.0, help="刷新率（默认 5Hz）")
    ap.add_argument("--csv", default="", help="可选：记录到 CSV")
    args = ap.parse_args()

    rclpy.init()
    node = Monitor()
    period = 1.0 / max(args.hz, 0.5)

    writer = None
    fh = None
    if args.csv:
        fh = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(fh)
        writer.writerow(["time", "joint", "pos_rad", "pos_deg", "vel", "effort"])

    # 等首帧数据
    t0 = time.time()
    while node.js is None and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.js is None:
        print("⚠️ 未收到 /rebotarm/joint_states，请确认 bringup 已启动", file=sys.stderr)
        rclpy.shutdown()
        return 1

    try:
        while rclpy.ok():
            loop_t0 = time.perf_counter()
            rclpy.spin_once(node, timeout_sec=0.0)

            js = node.js
            st = node.status
            clear_screen()
            ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            print(f"═══ reBotArm 实时状态  {ts} ═══")
            if st is not None:
                print(f"模式: {st.mode:8s}  使能: {fmt_bool(st.enabled)}  "
                      f"控制环: {fmt_bool(st.control_loop_active)}  "
                      f"状态机: {st.state_machine}")
                if st.error_codes:
                    print(f"⚠️ 错误: {list(st.error_codes)}")
            print()
            print(f"{'关节':10s} {'位置(rad)':>11s} {'角度(°)':>9s} {'速度(rad/s)':>12s} {'力矩(N·m)':>10s}")
            print("─" * 60)
            if js is not None:
                n = len(js.name)
                for i in range(n):
                    name = js.name[i]
                    pos = js.position[i] if i < len(js.position) else 0.0
                    vel = js.velocity[i] if i < len(js.velocity) else 0.0
                    eff = js.effort[i] if i < len(js.effort) else 0.0
                    print(f"{name:10s} {pos:>+11.4f} {pos*RAD2DEG:>9.2f} "
                          f"{vel:>+12.4f} {eff:>+10.3f}")
                    if writer:
                        writer.writerow([ts, name, f"{pos:.6f}", f"{pos*RAD2DEG:.3f}",
                                         f"{vel:.6f}", f"{eff:.6f}"])
            print()
            print(f"joint_states 已收到 {node.js_count} 帧 | Ctrl+C 退出")

            if fh:
                fh.flush()

            left = period - (time.perf_counter() - loop_t0)
            if left > 0:
                time.sleep(left)
    except (KeyboardInterrupt, Exception) as e:
        if type(e).__name__ not in ("KeyboardInterrupt", "ExternalShutdownException"):
            pass
    finally:
        if fh:
            fh.close()
            print(f"\n[CSV 已保存] {args.csv}")
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
