#!/usr/bin/env python3
"""6 关节同时实时读数 —— 一次性把所有关节推到底，自动记录两端极限。

用法（先失能，让电机关掉、可以手推）：
    ros2 service call /rebotarm/disable std_srvs/srv/Trigger "{}"
    # Ctrl+C 停掉 bringup 释放串口，然后：

    cd ~/Desktop/gongchenDM7/ros2_ws_skeleton
    /usr/bin/python3 tools/joint_range_sweep.py

屏幕上 6 个关节同时刷新。你把某个关节推到一端硬限位，停住 1 秒，
按 [空格] 记一次；推到另一端，再按 [空格] 记一次。
每个关节只需各记一次，程序自动判断哪次是下限、哪次是上限。

快捷键：
    [空格] 记录当前 6 个关节为一次「限位点」（自动按大小排序去重）
    [u]    撤销上一次记录
    [s]    保存并生成 URDF 建议
    [q]    退出（不保存）

存档: ~/.config/rebotarm_joint_ranges.yaml
"""

from __future__ import annotations

import argparse
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path

from motorbridge import Controller

RAD2DEG = 57.29577951308232
STORE = Path.home() / ".config" / "rebotarm_joint_ranges.yaml"
SOFT_ZERO_FILE = Path.home() / ".config" / "rebotarm_soft_zero.yaml"

ARM_JOINTS = [
    ("joint1", 0x01, 0x11),
    ("joint2", 0x02, 0x12),
    ("joint3", 0x03, 0x13),
    ("joint4", 0x04, 0x14),
    ("joint5", 0x05, 0x15),
    ("joint6", 0x06, 0x16),
]
FLIP = {"joint1", "joint4"}  # 与 ros_publishers._FLIP_INDICES 一致


def load_yaml(path: Path) -> dict:
    import yaml

    return (yaml.safe_load(path.read_text()) or {}) if path.is_file() else {}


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
    raise RuntimeError(f"无法打开 {port}：先把 bringup 停掉（Ctrl+C）")


class Reader:
    """6 关节并发读取。逐电机 request_feedback + get_state。"""

    def __init__(self, ctrl: Controller):
        self.ctrl = ctrl
        self.motors = {}
        for name, mid, fid in ARM_JOINTS:
            try:
                self.motors[name] = ctrl.add_damiao_motor(mid, fid, "4340")
            except Exception as exc:  # noqa: BLE001
                print(f"  ✗ {name} 注册失败: {exc}")
        self.raw: dict[str, float] = {}
        self.last_ok = 0.0

    def poll(self) -> dict[str, float]:
        for name, _m, _f in ARM_JOINTS:
            mot = self.motors.get(name)
            if mot is None:
                continue
            try:
                mot.request_feedback()
            except Exception:  # noqa: BLE001
                continue
        time.sleep(0.012)  # 等回帧
        got = {}
        for name, _m, _f in ARM_JOINTS:
            mot = self.motors.get(name)
            if mot is None:
                continue
            try:
                st = mot.get_state()
            except Exception:  # noqa: BLE001
                st = None
            if st is not None:
                got[name] = float(st.pos)
        if got:
            self.raw.update(got)
            self.last_ok = time.time()
        return dict(self.raw)


def to_published(joint: str, raw: float, soft_zero: dict) -> float:
    val = raw - float(soft_zero.get(joint, 0.0))
    return -val if joint in FLIP else val


def read_key(timeout: float) -> str:
    """非阻塞读一个键，超时返回空串。"""
    if select.select([sys.stdin], [], [], timeout)[0]:
        return sys.stdin.read(1)
    return ""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--hz", type=float, default=20.0)
    ap.add_argument(
        "--urdf",
        default="/home/ubuntu-24-04/Desktop/gongchenDM7/ros2_ws_skeleton/"
        "src/rebotarm_bringup/description/urdf/ReBot_Arm_DM.urdf",
    )
    args = ap.parse_args()

    soft_zero = load_yaml(SOFT_ZERO_FILE)
    ctrl = open_controller(args.port, args.baud)
    reader = Reader(ctrl)

    # 每个关节累积一个"可能是一端限位"的样本列表
    marks: dict[str, list[float]] = {n: [] for n, _, _ in ARM_JOINTS}
    history: list[dict[str, float]] = []

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    period = 1.0 / max(1.0, args.hz)
    try:
        while True:
            loop_start = time.time()
            raw = reader.poll()
            age = time.time() - reader.last_ok if reader.last_ok else 99.0

            # ── 渲染 ──
            out = ["\033[2J\033[H"]  # 清屏
            out.append("═" * 78 + "\n")
            out.append("  6 关节同时读数     [空格]记录限位点  [u]撤销  [s]保存  [q]退出\n")
            out.append("═" * 78 + "\n")
            stale = "  ⚠️ 无数据" if age > 0.5 else ""
            out.append(f"  数据新鲜度 {age * 1000:5.0f} ms{stale}\n\n")
            out.append(f"  {'关节':<8}{'raw(rad)':<12}{'published(rad)':<16}{'°':<10}{'已记录'}\n")
            out.append("  " + "─" * 72 + "\n")
            for name, _m, _f in ARM_JOINTS:
                if name not in raw:
                    out.append(f"  {name:<8}{'—':<12}{'—':<16}{'—':<10}\n")
                    continue
                r = raw[name]
                p = to_published(name, r, soft_zero)
                rec = marks[name]
                rec_txt = ", ".join(f"{x:+.3f}" for x in sorted(set(rec))) if rec else ""
                out.append(
                    f"  {name:<8}{r:<12.4f}{p:<16.4f}{p * RAD2DEG:<10.1f}{rec_txt}\n"
                )
            out.append("\n")
            out.append("  提示: 推到一端硬限位后停住，按空格；另一端再按一次。\n")
            out.append("       6 个关节都记录 2 个点后按 s 保存。\n")
            sys.stdout.write("".join(out))
            sys.stdout.flush()

            # ── 按键 ──
            key = read_key(0.01)
            while key:  # 把缓冲区里的键都处理掉
                if key == " ":
                    snap = {}
                    for name, _m, _f in ARM_JOINTS:
                        if name in raw:
                            snap[name] = to_published(name, raw[name], soft_zero)
                    history.append(snap)
                    for name, val in snap.items():
                        marks[name].append(val)
                    print("\a", end="", flush=True)  # 响一声确认
                elif key == "u":
                    if history:
                        last = history.pop()
                        for name, val in last.items():
                            if val in marks[name]:
                                marks[name].remove(val)
                elif key == "s":
                    save(marks, args.urdf)
                    time.sleep(0.5)
                elif key in ("q", "\x03", "\x1b"):
                    return 0
                key = read_key(0.0)

            # ── 限速 ──
            spent = time.time() - loop_start
            if spent < period:
                time.sleep(period - spent)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        ctrl.close()


def save(marks: dict[str, list[float]], urdf: str) -> None:
    ranges = {}
    print("\n" + "=" * 78)
    print(f"{'关节':<9}{'lower':<12}{'upper':<12}{'行程(rad)':<12}{'行程(°)':<10}{'状态'}")
    print("-" * 78)
    ok = True
    for name, _m, _f in ARM_JOINTS:
        vals = sorted(set(round(v, 4) for v in marks[name]))
        if len(vals) < 2:
            print(f"{name:<9}{'-':<12}{'-':<12}{'-':<12}{'-':<10}点数不足")
            ok = False
            continue
        lo, hi = vals[0], vals[-1]
        rng = hi - lo
        warn = ""
        if rng < 0.15:
            warn = " ⚠️ 行程过小，疑似没推到头"
            ok = False
        ranges[name] = {"lower": lo, "upper": hi, "span": rng}
        print(f"{name:<9}{lo:<12.4f}{hi:<12.4f}{rng:<12.4f}{rng * RAD2DEG:<10.1f}{warn}")

    save_yaml(STORE, ranges)
    print(f"\n已保存 {STORE}")
    if not ok:
        print("⚠️ 有关节数据不完整，暂不写 URDF，继续按空格补记。")
        time.sleep(1.5)
        return
    write_urdf(urdf, ranges)
    time.sleep(1.5)


def write_urdf(urdf_path: str, ranges: dict) -> None:
    import re
    from pathlib import Path as P

    p = P(urdf_path)
    if not p.is_file():
        print(f"✗ 找不到 {p}")
        return
    text = p.read_text(encoding="utf-8")
    original = text
    for joint, rec in ranges.items():
        lo = round(rec["lower"] - 0.02, 2)  # 留 0.02 rad 余量
        hi = round(rec["upper"] + 0.02, 2)
        pat = re.compile(
            r'(<joint\s+name="' + re.escape(joint) + r'".*?<limit\s+)([^/]*?)(/>)', re.DOTALL
        )

        def repl(mo, lo=lo, hi=hi):
            body = re.sub(r'lower="[^"]*"', f'lower="{lo}"', mo.group(2))
            body = re.sub(r'upper="[^"]*"', f'upper="{hi}"', body)
            return mo.group(1) + body + mo.group(3)

        text, n = pat.subn(repl, text, count=1)
        print(f"  {joint:<8} -> {lo} ~ {hi}  ({'OK' if n else '未匹配'})")

    if text != original:
        p.with_suffix(p.suffix + ".bak_before_limits").write_text(original, encoding="utf-8")
        p.write_text(text, encoding="utf-8")
        print(f"\n✅ 已写入 {p}")
        print("   下一步: colcon build --packages-select rebotarm_bringup")


if __name__ == "__main__":
    sys.exit(main())
