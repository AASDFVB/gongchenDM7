#!/usr/bin/env python3
"""逐个读取达妙电机的关键寄存器，用来核对型号 / 信号方向 / ID 映射。

只读不写：全程不发任何使能或运动指令。

用法:
    python3 tools/dm_read_registers.py
    python3 tools/dm_read_registers.py --port /dev/ttyACM0 --baud 921600
    python3 tools/dm_read_registers.py --ids 1-7
"""

from __future__ import annotations

import argparse
import sys

from motorbridge import Controller
from motorbridge.cli.damiao import DAMIAO_MODEL_LIMITS, _suggest_damiao_models_by_limits

# 关节 -> (电机 ID, 反馈 ID)，与 arm.yaml / gripper.yaml 保持一致
JOINTS = [
    ("joint1", 0x01, 0x11),
    ("joint2", 0x02, 0x12),
    ("joint3", 0x03, 0x13),
    ("joint4", 0x04, 0x14),
    ("joint5", 0x05, 0x15),
    ("joint6", 0x06, 0x16),
    ("gripper", 0x07, 0x17),
]

CONFIGURED = {
    "joint1": "4310",
    "joint2": "8009",
    "joint3": "4340P",
    "joint4": "4340P",
    "joint5": "4340P",
    "joint6": "4310",
    "gripper": "4310",
}

REGS = [
    ("MST_ID", 7),
    ("ESC_ID", 8),
    ("TIMEOUT", 9),
    ("CTRL_MODE", 10),
    ("PMAX", 21),
    ("VMAX", 22),
    ("TMAX", 23),
]
F32_REGS = {"PMAX", "VMAX", "TMAX"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--timeout-ms", type=int, default=300)
    ap.add_argument("--ids", default="1-7", help="例如 1-7 或 1,2,3")
    args = ap.parse_args()

    wanted: set[int] = set()
    for chunk in args.ids.split(","):
        chunk = chunk.strip()
        if "-" in chunk:
            lo, hi = chunk.split("-", 1)
            wanted.update(range(int(lo, 0), int(hi, 0) + 1))
        elif chunk:
            wanted.add(int(chunk, 0))

    targets = [t for t in JOINTS if t[1] in wanted]

    print(f"端口={args.port} 波特率={args.baud} 超时={args.timeout_ms}ms")
    print(f"目标电机: {[hex(t[1]) for t in targets]}")
    print("=" * 78)

    ctrl = Controller.from_dm_serial(args.port, args.baud)
    alive = 0
    try:
        # 一个 Controller 里把所有电机都注册好（型号只影响编码表，读寄存器不受影响）
        motors = {}
        for name, motor_id, fb_id in targets:
            try:
                motors[name] = ctrl.add_damiao_motor(motor_id, fb_id, "4340")
            except Exception as exc:  # noqa: BLE001
                print(f"✗ {name} 注册失败: {exc}")

        for name, motor_id, fb_id in targets:
            mot = motors.get(name)
            captured = f"{name} (0x{motor_id:02X}/0x{fb_id:02X})"
            if mot is None:
                continue

            values: dict[str, object] = {}
            errors: dict[str, str] = {}
            for label, reg in REGS:
                try:
                    if label in F32_REGS:
                        values[label] = mot.get_register_f32(reg, args.timeout_ms)
                    else:
                        values[label] = mot.get_register_u32(reg, args.timeout_ms)
                except Exception as exc:  # noqa: BLE001
                    errors[label] = str(exc)

            if not values:
                first = next(iter(errors.values()), "no reply")
                print(f"\n✗ {captured} —— 无回复")
                continue

            alive += 1
            print(f"\n✓ {captured}")
            for label, _reg in REGS:
                if label in values:
                    v = values[label]
                    shown = f"{v:.4f}" if label in F32_REGS else f"{v}"
                    print(f"    {label:10s} = {shown}")
                else:
                    print(f"    {label:10s} = <{errors.get(label, 'error')[:45]}>")

            pm, vm, tm = values.get("PMAX"), values.get("VMAX"), values.get("TMAX")
            if None not in (pm, vm, tm):
                guess = _suggest_damiao_models_by_limits(
                    float(pm), float(vm), float(tm), top_n=3
                )
                cfg = CONFIGURED.get(name, "?")
                cfg_tmax = DAMIAO_MODEL_LIMITS.get(cfg, (0.0, 0.0, float("nan")))[2]
                ok = abs(cfg_tmax - float(tm)) < 0.5
                print(f"    → 实测 PMAX/VMAX/TMAX 匹配: {guess}")
                print(f"    → 配置 {cfg} (TMAX={cfg_tmax}) "
                      f"{'✅ 一致' if ok else '⚠️ TMAX 不一致!'}")
    finally:
        ctrl.close()

    print("\n" + "=" * 78)
    print(f"在线电机: {alive}/{len(targets)}")
    if alive == 0:
        print("全部无回复 → 检查机械臂主电源 / 串口 / 波特率")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
