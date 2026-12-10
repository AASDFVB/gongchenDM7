#!/usr/bin/env python3
"""逐个关节测量真实机械行程，生成 URDF 限位建议。

工作方式（必须按顺序）：
  1. 先把机械臂 CUT 使能（失能 = 可以手推）
  2. 把某个关节推到它的一个机械硬限位
  3. 跑 `--mark lower`（或 --joint joint3 --mark lower）
  4. 推到另一端硬限位
  5. 跑 `--mark upper`
  6. 6 个关节都测完，跑 `--report`

脚本只读电机反馈，不使能、不运动。

用法：
    # 标记（可一次标全部，也可 --joint 单个）
    python3 tools/joint_limit_calib.py --mark lower
    python3 tools/joint_limit_calib.py --mark upper

    # 查看进度 / 生成 URDF 建议
    python3 tools/joint_limit_calib.py --report
    python3 tools/joint_limit_calib.py --report --write-urdf   # 直接改 URDF

存档: ~/.config/rebotarm_joint_limits.yaml
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from motorbridge import Controller

RAD2DEG = 57.29577951308232
STORE = Path.home() / ".config" / "rebotarm_joint_limits.yaml"

ARM_JOINTS = [
    ("joint1", 0x01, 0x11),
    ("joint2", 0x02, 0x12),
    ("joint3", 0x03, 0x13),
    ("joint4", 0x04, 0x14),
    ("joint5", 0x05, 0x15),
    ("joint6", 0x06, 0x16),
]

# joint_states 的换算：发布值 = (raw - soft_zero) * (flip ? -1 : 1)
FLIP = {"joint1", "joint4"}
SOFT_ZERO_FILE = Path.home() / ".config" / "rebotarm_soft_zero.yaml"


def load_yaml(path: Path) -> dict:
    import yaml

    if path.is_file():
        return yaml.safe_load(path.read_text()) or {}
    return {}


def save_yaml(path: Path, data: dict) -> None:
    import yaml

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        yaml.safe_dump(data, sort_keys=True, allow_unicode=True, default_flow_style=False)
    )


def open_controller(port: str, baud: int) -> Controller:
    for _ in range(20):
        try:
            return Controller.from_dm_serial(port, baud)
        except Exception:  # noqa: BLE001
            time.sleep(2.0)
    raise RuntimeError(f"无法打开 {port}（被占用？先 Ctrl+C 停掉 bringup）")


def read_raw(ctrl: Controller) -> dict[str, float]:
    motors = {}
    for name, mid, fid in ARM_JOINTS:
        try:
            motors[name] = ctrl.add_damiao_motor(mid, fid, "4340")
        except Exception as exc:  # noqa: BLE001
            print(f"  ✗ {name} 注册失败: {exc}")
    out: dict[str, float] = {}
    for name, _mid, _fid in ARM_JOINTS:
        m = motors.get(name)
        if m is None:
            continue
        samples = []
        for _ in range(5):  # 多次采样取中位，抖动的接触点更稳
            try:
                m.request_feedback()
                time.sleep(0.06)
                samples.append(float(m.get_state().pos))
            except Exception:  # noqa: BLE001
                pass
        if samples:
            samples.sort()
            out[name] = samples[len(samples) // 2]
    return out


def to_published(joint: str, raw: float, soft_zero: dict) -> float:
    """电机原始读数 -> joint_states 里发布的值（与 ros_publishers 一致）。"""
    val = raw - float(soft_zero.get(joint, 0.0))
    if joint in FLIP:
        val = -val
    return val


def cmd_mark(args) -> int:
    store = load_yaml(STORE)
    soft_zero = load_yaml(SOFT_ZERO_FILE)

    ctrl = open_controller(args.port, args.baud)
    try:
        raw = read_raw(ctrl)
    finally:
        ctrl.close()

    if not raw:
        print("✗ 读不到任何电机位置")
        return 1

    targets = [args.joint] if args.joint else [n for n, _, _ in ARM_JOINTS]
    for name in targets:
        if name not in raw:
            print(f"✗ {name} 无读数，跳过")
            continue
        raw_v = raw[name]
        pub_v = to_published(name, raw_v, soft_zero)
        store.setdefault(name, {})
        store[name][args.mark] = {"raw": raw_v, "published": pub_v}
        print(
            f"  {name:<8} {args.mark:<6} raw={raw_v:+.4f} rad ({raw_v * RAD2DEG:+8.2f}°)"
            f"   published={pub_v:+.4f} rad ({pub_v * RAD2DEG:+8.2f}°)"
        )

    save_yaml(STORE, store)
    print(f"\n已记录到 {STORE}")
    return 0


def cmd_report(args) -> int:
    store = load_yaml(STORE)
    soft_zero = load_yaml(SOFT_ZERO_FILE)

    print(f"{'关节':<9}{'lower(rad)':<13}{'upper(rad)':<13}{'行程(rad)':<12}{'行程(°)':<10}{'状态'}")
    print("-" * 78)
    result = {}
    for name, _m, _f in ARM_JOINTS:
        rec = store.get(name, {})
        lo = rec.get("lower", {}).get("published")
        hi = rec.get("upper", {}).get("published")
        if lo is None or hi is None:
            miss = "缺 " + ("lower " if lo is None else "") + ("upper" if hi is None else "")
            print(f"{name:<9}{'-':<13}{'-':<13}{'-':<12}{'-':<10}{miss}")
            continue
        if lo > hi:
            lo, hi = hi, lo
        span = hi - lo
        result[name] = (lo, hi)
        print(f"{name:<9}{lo:<13.4f}{hi:<13.4f}{span:<12.4f}{span * RAD2DEG:<10.1f}✅")

    if len(result) == len(ARM_JOINTS):
        print(f"\n6 个关节全部测完，可以直接 --write-urdf")

    if args.write_urdf and result:
        if len(result) != len(ARM_JOINTS):
            print("\n⚠️ 还没测完，不写 URDF")
            return 1
        write_urdf(args.urdf, result)
    return 0


def write_urdf(urdf_path: str, limits: dict[str, tuple[float, float]]) -> None:
    """把测出来的限位写进 URDF（保留一位小数，留一点余量）。"""
    import re
    from pathlib import Path as P

    p = P(urdf_path)
    if not p.is_file():
        print(f"✗ 找不到 {p}")
        return
    text = p.read_text(encoding="utf-8")
    original = text

    for joint, (lo, hi) in limits.items():
        # 给一点余量，避免标定当天的抖动造成 RViz 红线
        lo_w = round(lo - 0.02, 2)
        hi_w = round(hi + 0.02, 2)
        pattern = re.compile(
            r'(<joint\s+name="' + re.escape(joint) + r'".*?<limit\s+)([^/]*?)(/>)',
            re.DOTALL,
        )

        def repl(mo):
            body = mo.group(2)
            body = re.sub(r'lower="[^"]*"', f'lower="{lo_w}"', body)
            body = re.sub(r'upper="[^"]*"', f'upper="{hi_w}"', body)
            return mo.group(1) + body + mo.group(3)

        text, n = pattern.subn(repl, text, count=1)
        print(f"  {joint:<8} -> lower={lo_w:<8} upper={hi_w:<8}  ({'已写入' if n else '未匹配!'})")

    if text != original:
        p.with_suffix(p.suffix + ".bak_before_limits").write_text(original, encoding="utf-8")
        p.write_text(text, encoding="utf-8")
        print(f"\n已写入 {p}（原文件备份为 .bak_before_limits）")
        print("记得重新 colcon build --packages-select rebotarm_bringup")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--mark", choices=["lower", "upper"])
    ap.add_argument("--joint", help="只标某一个关节，如 joint3")
    ap.add_argument("--report", action="store_true")
    ap.add_argument(
        "--urdf",
        default="/home/ubuntu-24-04/Desktop/gongchenDM7/ros2_ws_skeleton/"
        "src/rebotarm_bringup/description/urdf/ReBot_Arm_DM.urdf",
    )
    ap.add_argument("--write-urdf", action="store_true")
    args = ap.parse_args()

    if args.mark:
        print(f"=== 标记 {args.mark} ===")
        return cmd_mark(args)
    return cmd_report(args)


if __name__ == "__main__":
    sys.exit(main())
