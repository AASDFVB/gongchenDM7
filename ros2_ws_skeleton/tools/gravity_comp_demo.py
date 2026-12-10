#!/usr/bin/env python3
"""重力补偿计算过程演示（复刻 hardware_manager.py 的真实逻辑）

不依赖真机：直接从 arm.yaml 读参数，用 Pinocchio 算 tau_g，
并模拟 kp/kd 从 MIT 值到重力补偿值的过渡过程。

用法:
    cd ~/Desktop/gongchenDM7/ros2_ws_skeleton
    source /opt/ros/jazzy/setup.bash
    /usr/bin/python3 tools/gravity_comp_demo.py
"""
import os
import sys
import time
import yaml
import numpy as np

SDK = os.path.expanduser('~/Desktop/gongchenDM7/software')
sys.path.insert(0, SDK)
CFG = os.path.expanduser(
    '~/Desktop/gongchenDM7/ros2_ws_skeleton/src/rebotarm_bringup/config/arm.yaml')

import pinocchio
from reBotArm_control_py.dynamics import compute_generalized_gravity

# ── 1. 读配置 ──
cfg = yaml.safe_load(open(CFG))
gc = cfg['gravity_compensation']
joints = cfg['joints']
n = len(joints)

gc_kp = float(gc['kp'])
gc_kd = float(gc['kd'])
tau_scale = np.array(gc['tau_scale'], dtype=float)
joint_dir = np.array(gc['joint_direction'], dtype=float)
torque_limit = np.array(
    [gc['torque_limit']] * n if isinstance(gc['torque_limit'], (int, float))
    else gc['torque_limit'], dtype=float)
trans_dur = float(gc['transition_duration'])

mit_kp = np.array([j['MIT']['kp'] for j in joints], dtype=float)
mit_kd = np.array([j['MIT']['kd'] for j in joints], dtype=float)

print("=" * 78)
print("配置读入")
print("=" * 78)
print(f"重力补偿 kp={gc_kp}  kd={gc_kd}  transition={trans_dur}s")
print(f"tau_scale     : {tau_scale}")
print(f"joint_direction: {joint_dir}")
print(f"torque_limit  : {torque_limit}")
print(f"MIT kp (过渡起点): {mit_kp}")
print(f"MIT kd (过渡起点): {mit_kd}")

# ── 2. 加载模型 ──
os.chdir(SDK)
from reBotArm_control_py.kinematics import load_robot_model
model = load_robot_model()
data = model.createData()
print(f"\n模型: nq={model.nq} nv={model.nv}  末端帧={model.frames[-1].name}")

# ── 3. 复刻 _gravity_torque ──
def gravity_torque(q):
    q_for_model = q * joint_dir
    q_pad = np.zeros(model.nq)
    q_pad[:len(q)] = q_for_model
    tau_g = compute_generalized_gravity(model, q_pad, data)
    tau_motor = np.asarray(tau_g[:len(q)], dtype=float) * joint_dir * tau_scale
    limits = np.where(torque_limit > 0.0, torque_limit, np.inf)
    return np.clip(tau_motor, -limits, limits)


def blend_at(t):
    """复刻 _gravity_transition_blend：smoothstep"""
    if trans_dur <= 0:
        return 1.0
    r = min(max(t / trans_dur, 0.0), 1.0)
    return r * r * (3.0 - 2.0 * r)


print("\n" + "=" * 78)
print("测试姿态 1：零位")
print("=" * 78)
q = np.zeros(n)
tau = gravity_torque(q)
print(f"关节角(rad): {np.round(q, 3)}")
print(f"tau_g (N·m): {np.round(tau, 4)}")
print(f"  -> 力矩最大的是 joint{np.argmax(np.abs(tau))+1}: {tau[np.argmax(np.abs(tau))]:.3f} N·m")

print("\n" + "=" * 78)
print("测试姿态 2：肩肘弯曲（重力影响最大）")
print("=" * 78)
q2 = np.array([0.0, -1.2, -0.8, 0.0, 0.3, 0.0])
tau2 = gravity_torque(q2)
print(f"关节角(rad): {np.round(q2, 3)}")
print(f"tau_g (N·m): {np.round(tau2, 4)}")
print(f"  -> 力矩最大的是 joint{np.argmax(np.abs(tau2))+1}: {tau2[np.argmax(np.abs(tau2))]:.3f} N·m")

# ── 4. 复刻过渡过程 ──
print("\n" + "=" * 78)
print(f"过渡过程（{trans_dur}s 内：kp 从 MIT 值 → 重力补偿值）")
print("=" * 78)
print(f"姿态：{np.round(q2, 3)}   tau_g = {np.round(tau2, 3)}")
print()
print(f"{'t(s)':>6} {'blend':>7} | {'joint1':^17} {'joint2':^17} {'joint3':^17}")
print(f"{'':>6} {'':>7} | {'kp':>8} {'kd':>8} {'kp':>8} {'kd':>8} {'kp':>8} {'kd':>8}")
print("-" * 78)

steps = np.linspace(0, trans_dur, 11)
for t in steps:
    b = blend_at(t)
    kp_vec = mit_kp + b * (gc_kp - mit_kp)
    kd_vec = mit_kd + b * (gc_kd - mit_kd)
    print(f"{t:>6.2f} {b:>7.3f} | "
          f"{kp_vec[0]:>8.2f} {kd_vec[0]:>8.2f} "
          f"{kp_vec[1]:>8.2f} {kd_vec[1]:>8.2f} "
          f"{kp_vec[2]:>8.2f} {kd_vec[2]:>8.2f}")

# ── 5. 最终稳态完整指令 ──
print("\n" + "=" * 78)
print("稳态（过渡结束后）实际下发的 MIT 指令")
print("=" * 78)
b = 1.0
kp_final = mit_kp + b * (gc_kp - mit_kp)
kd_final = mit_kd + b * (gc_kd - mit_kd)
print(f"pos  = 当前实测角度（跟随，不拉回）: {np.round(q2, 3)}")
print(f"vel  = 0")
print(f"kp   = {np.round(kp_final, 3)}")
print(f"kd   = {np.round(kd_final, 3)}")
print(f"tau  = {np.round(tau2, 4)} N·m   ← Pinocchio g(q)")
print()
print("最终每关节力矩: tau = kp*(q_des-q) + kd*(0-qd) + tau_g")
print("  稳态时 q_des=q、qd≈0  =>  tau ≈ tau_g  （纯重力补偿）")
print()
print("=" * 78)
print("参数贡献总结")
print("=" * 78)
print(f"jit{'':<1}{'关节':<8}{'tau_g':>10}{'tau_scale':>11}{'最终力矩':>11}")
for i in range(n):
    print(f"     joint{i+1:<3}{tau2[i]:>10.3f}{tau_scale[i]:>11.1f}"
          f"{tau2[i]*tau_scale[i]:>11.3f}")
