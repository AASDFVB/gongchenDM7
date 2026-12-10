from __future__ import annotations

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rebotarm_msgs.msg import ArmStatus, JointMotorState
from sensor_msgs.msg import JointState


_GRIPPER_COMMAND_OPEN_M = 0.10
_GRIPPER_VISUAL_OPEN_M = 0.10

# ── 关节方向反转（0-based 索引）：joint1/joint4 与 URDF 反向（实测）──
_FLIP_INDICES = {0, 3}

# ── 关节零点偏移：电机在 URDF 零位时的原始读数（2026-12-09 实测）──
# 发布值 = 电机读数 - offset，再按 _FLIP_INDICES 反号
# 运行时由 /rebotarm/set_zero 写入 ~/.config/rebotarm_soft_zero.yaml
# 此处仅作兜底默认值（空表示无偏移）
_ZERO_OFFSET: dict[str, float] = {}

# ── 夹爪电机角度 → URDF gripper 值标定（沿用之前比例：张开→0.04，闭合→0.00）──
# 电机已设零（零点在接近闭合处）：
#   物理张开 → 电机 +2.0144 rad
#   物理闭合 → 电机  0.0 rad
# 实测（2026-12-09）：全开 +1.9987 rad，全闭 -0.0235 rad
# URDF 的 gripper 关节范围是 0~0.04（prismatic），映射到该范围即可
# 实测：全开 +1.9987 rad，全闭 -0.0235 rad
# URDF 约定：gripper=0.00 为张开，0.04 为闭合（早前实测 0→37.6mm, 0.04→0.8mm）
_GRIPPER_MOTOR_OPEN = 1.9987
_GRIPPER_MOTOR_CLOSE = -0.0235
_GRIPPER_URDF_OPEN = 0.04
_GRIPPER_URDF_CLOSE = 0.00


def _gripper_motor_to_urdf(motor_rad: float) -> float:
    """夹爪电机角度(rad) → URDF gripper 值(0~0.04)"""
    span = _GRIPPER_MOTOR_OPEN - _GRIPPER_MOTOR_CLOSE
    if abs(span) < 1e-9:
        return _GRIPPER_URDF_OPEN
    t = (_GRIPPER_MOTOR_OPEN - motor_rad) / span
    t = max(0.0, min(1.0, t))
    return _GRIPPER_URDF_OPEN + t * (_GRIPPER_URDF_CLOSE - _GRIPPER_URDF_OPEN)


class JointStatePublisher:
    def __init__(self, node, hardware, namespace: str, rate_hz: float) -> None:
        self._node = node
        self._hardware = hardware
        self._publisher = node.create_publisher(
            JointState,
            f"/{namespace}/joint_states",
            node.sensor_qos,
            callback_group=node.reentrant_group,
        )
        self._joint_state_publishers = {
            name: node.create_publisher(
                JointMotorState,
                f"/{namespace}/joints/{name}/state",
                node.sensor_qos,
                callback_group=node.reentrant_group,
            )
            for name in hardware.joint_names
        }
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._status_publisher = node.create_publisher(
            ArmStatus,
            f"/{namespace}/arm_status",
            latched_qos,
            callback_group=node.reentrant_group,
        )
        self._gripper_state_publisher = None
        if hardware.has_gripper:
            self._gripper_state_publisher = node.create_publisher(
                JointMotorState,
                f"/{namespace}/gripper/state",
                node.sensor_qos,
                callback_group=node.reentrant_group,
            )
        period = 1.0 / max(float(rate_hz), 1.0)
        self._timer = node.create_timer(
            period,
            self.publish,
            callback_group=node.reentrant_group,
        )
        self.publish_status()

    def publish(self) -> None:
        try:
            pos, vel, effort = self._hardware.get_joint_state()
        except Exception as exc:
            self._node.get_logger().warn(f"joint state read failed: {exc}")
            return

        msg = JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()

        # 逐个关节转换：零点偏移（电机空间） → 减速比 → 方向反转
        #   电机角 --减 offset--> 仍算电机侧零点对齐 --除 gear_ratio--> 关节角 --翻转--> 发布值
        joint_names = list(self._hardware.joint_names)
        gears = getattr(self._hardware, "_gear_ratio", None)
        converted_pos = []
        for i, (name, v) in enumerate(zip(joint_names, pos)):
            p_val = float(v)
            # 优先取运行时软件零点（set_zero 记录），没有则回退硬编码表
            try:
                off = self._hardware.soft_zero_offset(name)
            except Exception:
                off = _ZERO_OFFSET.get(name, 0.0)
            p_val -= off                              # 零点偏移（电机空间）
            if gears is not None:
                p_val /= float(gears[i])              # 减速比 -> 关节角
            if i in _FLIP_INDICES:                     # 方向反转
                p_val = -p_val
            converted_pos.append(p_val)
        msg.name = joint_names
        msg.position = converted_pos
        msg.velocity = [float(v) for v in vel]
        msg.effort = [float(v) for v in effort]

        if self._hardware.has_gripper:
            # 夹爪：用电机原始角度做标定映射
            g_state = self._hardware.get_gripper_state()
            g_motor = float(g_state[0]) if g_state else 0.0
            msg.name = list(msg.name) + ["gripper"]
            msg.position = list(msg.position) + [_gripper_motor_to_urdf(g_motor)]
            msg.velocity = list(msg.velocity) + [0.0]
            msg.effort = list(msg.effort) + [0.0]
        self._publisher.publish(msg)

        status_codes = self._hardware.get_joint_status_codes()
        for i, name in enumerate(self._hardware.joint_names):
            motor_msg = JointMotorState()
            motor_msg.header = msg.header
            motor_msg.joint_name = name
            motor_msg.position = float(pos[i])
            motor_msg.velocity = float(vel[i])
            motor_msg.torque = float(effort[i])
            motor_msg.status_code = int(status_codes[i])
            self._joint_state_publishers[name].publish(motor_msg)

        if self._gripper_state_publisher is not None:
            _g_pos, _g_vel, g_torque, g_status = self._hardware.get_gripper_state()
            gripper_msg = JointMotorState()
            gripper_msg.header = msg.header
            gripper_msg.joint_name = "gripper"
            gripper_msg.position = float(self._hardware.gripper_position_m())
            gripper_msg.velocity = float(self._hardware.gripper_velocity_m())
            gripper_msg.torque = float(g_torque)
            gripper_msg.status_code = int(g_status)
            self._gripper_state_publisher.publish(gripper_msg)

    def publish_status(self) -> None:
        msg = ArmStatus()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.mode = self._hardware.mode
        msg.enabled = self._hardware.enabled
        msg.control_loop_active = self._hardware.control_loop_active
        msg.state_machine = self._hardware.state_machine
        msg.joint_names = self._hardware.joint_names
        msg.per_joint_status_code = self._hardware.get_joint_status_codes()
        msg.error_codes = self._hardware.error_codes
        self._status_publisher.publish(msg)
