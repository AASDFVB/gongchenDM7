#!/usr/bin/env python3
"""reBot MuJoCo 自动抓取脚本

按方块实时位置求解 IK，执行完整抓取流程（移到上方→下降→渐进夹紧→抬升）。
不依赖相机，物体位置直接读 MuJoCo 物理状态 data.qpos。

用法:
    cd ~/Desktop/gongchenDM7/ros2_ws_skeleton
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    /usr/bin/python3 tools/auto_grasp.py [对象名]

默认抓 red_cube，可指定 blue_block / yellow_cylinder。
"""
import rclpy, time, json, os, sys
import numpy as np
import mujoco
from scipy.optimize import minimize
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

TARGET_NAME = sys.argv[1] if len(sys.argv) > 1 else "red_cube"
SHARE = os.path.expanduser(
    '~/Desktop/gongchenDM7/ros2_ws_skeleton/install/rebotarm_mujoco/share/rebotarm_mujoco')
MODEL = 'models/rebotarm_b601_colored.xml'

# ── 构建 MuJoCo 模型用于 IK 求解 ──
os.chdir(SHARE)
m = mujoco.MjModel.from_xml_path(MODEL)
d = mujoco.MjData(m)
addr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'joint{i}')]
        for i in range(1, 7)]
fl = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'finger_left')]
fr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'finger_right')]
bl = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'finger_left_link')
br = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'finger_right_link')
BND = [(-2.8, 2.8), (-3.14, 0), (-3.14, 0), (-1.87, 1.57), (-1.57, 1.57), (-3.14, 3.14)]


def setq(q, o=0.045):
    for a, v in zip(addr, q):
        d.qpos[a] = v
    d.qpos[fl] = o
    d.qpos[fr] = -o
    mujoco.mj_kinematics(m, d)


def mid():
    """两指中点——真正的夹持中心（不是 TCP site）"""
    return (d.xpos[bl] + d.xpos[br]) / 2


def ik(target, q0, o=0.045):
    f = lambda q: (setq(q, o), float(np.linalg.norm(mid() - np.array(target))))[1]
    r = minimize(f, q0, bounds=BND, method='L-BFGS-B', options={'maxiter': 800})
    return r.x, r.fun


# ── ROS 接口 ──
rclpy.init()
n = Node('auto_grasp')
objs = []
n.create_subscription(String, '/rebotarm/mujoco/object_states',
                      lambda msg: objs.append(msg.data), 10)
pub = n.create_publisher(JointState, '/rebotarm/joint_states', 10)

t = time.time()
while not objs and time.time() - t < 10:
    rclpy.spin_once(n, timeout_sec=0.2)


def get_obj():
    return next(o['position'] for o in json.loads(objs[-1])['objects']
                if o['name'] == TARGET_NAME)


def send(q, o, w):
    j = JointState()
    j.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
    j.position = [float(x) for x in q]
    pub.publish(j)
    g = JointState()
    g.name = ['finger_left']
    g.position = [o]
    pub.publish(g)
    t = time.time()
    while time.time() - t < w:
        rclpy.spin_once(n, timeout_sec=0.1)


p0 = np.array(get_obj())
print(f"目标物体 {TARGET_NAME} 位置: ({p0[0]:+.4f}, {p0[1]:+.4f}, {p0[2]:.4f})")

qa, ea = ik([p0[0], p0[1], p0[2] + 0.05], np.array([0.0, -1.2, -0.6, 0.0, 0.2, 0.0]))
qg, eg = ik([p0[0], p0[1], p0[2] + 0.005], qa)
ql, el = ik([p0[0], p0[1], p0[2] + 0.15], qg)
print(f"IK 误差: 上方{ea*1000:.1f}mm 抓取{eg*1000:.1f}mm 抬起{el*1000:.1f}mm")

print("① 移到上方（张开夹爪 4.5cm）")
send(qa, 0.045, 6.0)
print("② 下降对准")
send(qg, 0.045, 5.0)
print("③ 渐进夹紧 4.5→2.0cm")
for o in (0.035, 0.028, 0.023, 0.020):
    send(qg, o, 1.6)
print("④ 抬升")
send(ql, 0.020, 7.0)

p = get_obj()
print(f"\n最终 z = {p[2]:.4f}（初始 {p0[2]:.4f}）")
print("✅ 抓取成功" if p[2] > p0[2] + 0.06 else "❌ 失败")

print("\n保持 20 秒供观察...")
t = time.time()
while time.time() - t < 20:
    rclpy.spin_once(n, timeout_sec=0.2)

n.destroy_node()
rclpy.shutdown()
