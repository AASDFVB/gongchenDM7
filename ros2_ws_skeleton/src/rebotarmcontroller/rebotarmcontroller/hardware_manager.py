from __future__ import annotations

import threading
import time
import sys
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

from .conversions import fk_to_pose

# 夹爪实测标定（2026-12-09，电机侧物理事实）：
#   电机 +2.02 rad  ≈ 两指张开 80mm
#   电机  0.00 rad  ≈ 两指合拢 0mm
# 语义约定（2026-12-11 用户设定）：
#   position = 0.00 m  →  闭合（电机 2.02 rad，两指合拢）
#   position = 0.04 m  →  半开（电机 1.01 rad，两指间距 40mm）
#   position = 0.08 m  →  全开（电机 0 rad，两指张开 80mm）
# 即 position 表示「闭合量」：0 = 完全闭合，0.08 = 完全张开。
_G_MAX_DIST_M = 0.08          # 最大行程 80mm
_G_ANGLE_CLOSED = 2.02        # position=0（闭合）时的电机角度
_G_ANGLE_OPEN = 0.0           # position=0.08（全开）时的电机角度
_G_OPEN_SOFT_LIMIT = 0.0      # 全开软限位
_G_ARRIVE_TOL = 0.12
_G_TAU_MAX = 1.5
_G_DEFAULT_FORCE = 0.30
_G_CTRL_RATE = 50.0
_G_ASSIST_TORQUE_MAX = 0.08
_G_ASSIST_SPEED_MAX = 1.5
_G_ASSIST_LIMIT_MARGIN = 0.25
_GC_DEFAULT_KP = 1.5
_GC_DEFAULT_KD = 1.0
_GC_DEFAULT_TAU_SCALE = 1.0
_GC_DEFAULT_JOINT_DIRECTION = 1.0
_GEAR_DEFAULT_RATIO = 1.0
_GC_DEFAULT_TORQUE_LIMIT = 0.0
_GC_DEFAULT_TRANSITION_DURATION = 0.5


class HardwareManager:
    """Owns the single RobotArm instance used by the ROS driver."""

    def __init__(
        self,
        arm_cfg: Optional[str] = None,
        gripper_cfg: Optional[str] = None,
        channel: str = "",
        gripper_assist_torque: float = 0.04,
        gripper_assist_kd: float = 0.001,
        gripper_assist_velocity_threshold: float = 0.02,
        gripper_assist_velocity_full: float = 0.22,
        gripper_assist_speed_limit: float = 0.8,
        gripper_assist_breakaway_fraction: float = 0.30,
    ) -> None:
        self._sdk_root = self._ensure_rebot_sdk_in_syspath()

        from reBotArm_control_py.actuator import RebotArm
        from reBotArm_control_py.controllers import RebotArmEndPose
        from reBotArm_control_py.kinematics import load_robot_model
        from reBotArm_control_py.dynamics import compute_generalized_gravity

        requested_cfg_path = Path(arm_cfg).expanduser() if arm_cfg else None
        cfg_path = self._resolve_hw_cfg(
            requested_cfg_path if requested_cfg_path else self.default_arm_cfg(),
            channel,
        )
        self._arm = RebotArm(hw_yaml=str(cfg_path))
        self._gc_model = load_robot_model()
        self._gc_data = self._gc_model.createData()
        self._gc_compute_generalized_gravity = compute_generalized_gravity
        self._load_gravity_compensation_config(
            cfg_path,
            requested_cfg_path=requested_cfg_path,
        )

        self._gripper_cfg_path = (
            Path(gripper_cfg).expanduser() if gripper_cfg else self.default_gripper_cfg()
        )
        self._gripper_cfg = None
        self._gripper_mot = None
        self._gripper_ctrl = None
        self._gripper_target_angle = 0.0
        self._gripper_target_effort = _G_DEFAULT_FORCE
        self._gripper_active = False
        self._gripper_pos = 0.0
        self._gripper_vel = 0.0
        self._gripper_torque = 0.0
        # 软件零点偏移：关节名 -> 该关节在"用户零位"时的电机原始读数
        # set_zero() 会把当前读数记进来；发布时 pos = 原始 - offset
        self._soft_zero_offset: dict[str, float] = {}
        self._soft_zero_path = Path.home() / ".config" / "rebotarm_soft_zero.yaml"

        self._gripper_loop_stop = threading.Event()
        self._gripper_loop_thread: threading.Thread | None = None
        self._gripper_loop_running = False
        self._gripper_lock = threading.Lock()
        self._gripper_manual_free = False
        self._gripper_assist_active = False
        self._gripper_assist_velocity = 0.0
        self._gripper_assist_torque = float(np.clip(
            gripper_assist_torque, 0.0, _G_ASSIST_TORQUE_MAX
        ))
        self._gripper_assist_kd = float(np.clip(gripper_assist_kd, 0.0, 0.2))
        self._gripper_assist_velocity_threshold = float(np.clip(
            gripper_assist_velocity_threshold, 0.02, 0.5
        ))
        self._gripper_assist_velocity_full = float(max(
            self._gripper_assist_velocity_threshold + 0.02,
            min(gripper_assist_velocity_full, 1.0),
        ))
        self._gripper_assist_speed_limit = float(np.clip(
            gripper_assist_speed_limit,
            self._gripper_assist_velocity_full,
            _G_ASSIST_SPEED_MAX,
        ))
        self._gripper_assist_breakaway_fraction = float(np.clip(
            gripper_assist_breakaway_fraction,
            0.0,
            0.5,
        ))

        self._endpos_ctrl = RebotArmEndPose(self._arm, arm_control_mode="posvel")
        # 把减速比注入 SDK，让 IK 在关节空间求解、在电机空间写目标
        if np.any(self._gear_ratio != 1.0):
            self._endpos_ctrl._gear_ratio = self._gear_ratio.copy()
        # Wrapper manages gripper via its own safety loop; stop the SDK
        # control-loop callback from also sending gripper MIT commands.
        self._endpos_ctrl._has_gripper = False
        self._connected = False
        self._enabled = False
        self._state_machine = "IDLE"
        self._error_codes: list[str] = []
        self._gravity_comp_active = False
        self._gravity_comp_q_target: np.ndarray | None = None
        self._gravity_comp_q_last: np.ndarray | None = None
        self._gravity_comp_transition_q_hold: np.ndarray | None = None
        self._gravity_comp_transition_started_at: float | None = None
        self._gravity_comp_hold_kp: np.ndarray | None = None
        self._gravity_comp_hold_kd: np.ndarray | None = None
        self._gravity_comp_fault = ""

    def default_arm_cfg(self) -> Path:
        return self._sdk_root / "config" / "rebotarm_dm.yaml"

    def default_gripper_cfg(self) -> Path:
        return self.default_arm_cfg()

    @staticmethod
    def _workspace_root() -> Path:
        """定位工作区根目录。

        兼容两种布局：
          - 源码运行: .../ros2_ws_skeleton/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py
          - install 运行: .../install/rebotarmcontroller/lib/python3.X/site-packages/rebotarmcontroller/...
        策略：优先向上找含 third_party/reBotArm_control_py 的目录，
             其次找含 src/ 和 install/ 的 colcon 工作区根。
        """
        here = Path(__file__).resolve()
        # 1) 向上找含 third_party/reBotArm_control_py 的目录
        for parent in here.parents:
            if (parent / "third_party" / "reBotArm_control_py").exists():
                return parent
        # 2) 向上找 colcon 工作区根（同时含 src 和 install）
        for parent in here.parents:
            if (parent / "src").is_dir() and (parent / "install").is_dir():
                return parent
        # 3) 兜底：原逻辑
        return here.parents[3]

    @classmethod
    def _sdk_candidates(cls) -> list[Path]:
        workspace = cls._workspace_root()
        return [
            workspace / "third_party" / "reBotArm_control_py",
            workspace / "sdk" / "reBotArm_control_py",
            Path.home() / "reBotArm_control_py",
            Path.home() / "seeed" / "cameraws" / "sdk" / "reBotArm_control_py",
        ]

    @classmethod
    def _ensure_rebot_sdk_in_syspath(cls) -> Path:
        for root in cls._sdk_candidates():
            if (root / "reBotArm_control_py").is_dir():
                root_str = str(root)
                if root_str not in sys.path:
                    sys.path.insert(0, root_str)
                return root
        candidates = "\n".join(f"  - {path}" for path in cls._sdk_candidates())
        raise FileNotFoundError(
            "Cannot find reBotArm_control_py. Clone it into one of:\n"
            f"{candidates}"
        )

    @staticmethod
    def _resolve_hw_cfg(cfg_path: Path, channel: str) -> Path:
        """Resolve hw config; fall back to SDK DM config for legacy
        (group-less) files, and optionally override the channel."""
        data = None
        try:
            with open(cfg_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
        except (FileNotFoundError, OSError):
            pass
        if not data or "groups" not in data:
            for root in HardwareManager._sdk_candidates():
                dm = root / "config" / "rebotarm_dm.yaml"
                if dm.exists():
                    cfg_path = dm
                    with open(cfg_path, "r", encoding="utf-8") as f:
                        data = yaml.safe_load(f)
                    break
        if not channel:
            return cfg_path
        data["channel"] = channel
        tmp_dir = Path("/tmp") / "rebotarm_ros2"
        tmp_dir.mkdir(parents=True, exist_ok=True)
        tmp_path = tmp_dir / "hw_channel_override.yaml"
        with open(tmp_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(data, f, sort_keys=False)
        return tmp_path

    @staticmethod
    def _config_vector(value, size: int, label: str, default: float) -> np.ndarray:
        if value is None:
            return np.full(size, float(default), dtype=np.float64)
        if isinstance(value, (int, float)):
            return np.full(size, float(value), dtype=np.float64)
        values = np.asarray(value, dtype=np.float64).reshape(-1)
        if values.size == 1:
            return np.full(size, float(values[0]), dtype=np.float64)
        if values.size != size:
            raise ValueError(f"{label} must be a scalar or {size} values")
        return values.copy()

    @staticmethod
    def _read_gravity_config(path: Path | None) -> dict:
        if path is None or not path.is_file():
            return {}
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        gravity_config = data.get("gravity_compensation", {}) or {}
        if not isinstance(gravity_config, dict):
            raise ValueError("gravity_compensation must be a mapping")
        return gravity_config

    def _read_joint_gear_ratios(self, path: Path | None) -> list[float] | None:
        """从配置的 ``joints[].gear_ratio`` 读减速比（按 self.joint_names 顺序）。"""
        if path is None or not path.is_file():
            return None
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        joint_map = {
            str(j.get("name")): j for j in (data.get("joints") or [])
        }
        if not joint_map:
            return None
        names = list(getattr(self._arm.arm, "joint_names", []) or [])
        if not names:
            return None
        if not any("gear_ratio" in joint_map.get(nm, {}) for nm in names):
            return None
        return [float(joint_map.get(nm, {}).get("gear_ratio", 1.0)) for nm in names]

    @staticmethod
    def _read_control_runtime(path: Path | None) -> dict:
        """Read ``_runtime.control`` (contains gear_ratio) from resolved config."""
        if path is None or not path.is_file():
            return {}
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        runtime = data.get("_runtime", {}) or {}
        control = runtime.get("control", {}) or {}
        return control if isinstance(control, dict) else {}

    def _load_gravity_compensation_config(
        self,
        resolved_cfg_path: Path,
        *,
        requested_cfg_path: Path | None,
    ) -> None:
        """Load gravity settings, preferring the ROS-side config when present."""
        gravity_config = self._read_gravity_config(resolved_cfg_path)
        requested_config = self._read_gravity_config(requested_cfg_path)
        gravity_config.update(requested_config)
        control_runtime = self._read_control_runtime(resolved_cfg_path)
        joint_gears = self._read_joint_gear_ratios(resolved_cfg_path)

        n = self._arm.arm.num_joints
        self._gc_kp = self._config_vector(
            gravity_config.get("kp"),
            n,
            "gravity_compensation.kp",
            _GC_DEFAULT_KP,
        )
        self._gc_kd = self._config_vector(
            gravity_config.get("kd"),
            n,
            "gravity_compensation.kd",
            _GC_DEFAULT_KD,
        )
        self._gc_tau_scale = self._config_vector(
            gravity_config.get("tau_scale"),
            n,
            "gravity_compensation.tau_scale",
            _GC_DEFAULT_TAU_SCALE,
        )
        self._gc_joint_direction = self._config_vector(
            gravity_config.get("joint_direction"),
            n,
            "gravity_compensation.joint_direction",
            _GC_DEFAULT_JOINT_DIRECTION,
        )
        # 减速比：电机转 gear_ratio 圈 = 关节转 1 圈。
        # 优先 _runtime.control.gear_ratio，其次各关节自己的 gear_ratio。
        gear_value = (control_runtime or {}).get("gear_ratio")
        if gear_value is None:
            gear_value = joint_gears
        self._gear_ratio = self._config_vector(
            gear_value,
            n,
            "control.gear_ratio",
            _GEAR_DEFAULT_RATIO,
        )
        if np.any(self._gear_ratio <= 0.0):
            raise ValueError("control.gear_ratio values must be positive")
        self._gc_torque_limit = self._config_vector(
            gravity_config.get("torque_limit"),
            n,
            "gravity_compensation.torque_limit",
            _GC_DEFAULT_TORQUE_LIMIT,
        )
        self._gc_transition_duration = max(
            float(
                gravity_config.get(
                    "transition_duration",
                    _GC_DEFAULT_TRANSITION_DURATION,
                )
            ),
            0.0,
        )

        if np.any(self._gc_kp < 0.0) or np.any(self._gc_kd < 0.0):
            raise ValueError("gravity compensation kp/kd must be non-negative")
        if np.any(self._gc_tau_scale < 0.0):
            raise ValueError("gravity compensation tau_scale must be non-negative")
        if np.any(self._gc_torque_limit < 0.0):
            raise ValueError("gravity compensation torque_limit must be non-negative")
        if not np.all(np.isin(self._gc_joint_direction, (-1.0, 1.0))):
            raise ValueError("gravity compensation joint_direction values must be +1 or -1")

    @property
    def arm(self):
        return self._arm

    @property
    def endpos_ctrl(self):
        return self._endpos_ctrl

    @property
    def joint_names(self) -> list[str]:
        return list(self._arm.arm.joint_names)

    @property
    def mode(self) -> str:
        return str(self._arm.arm.mode)

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def control_loop_active(self) -> bool:
        return bool(self._arm.control_loop_active)

    @property
    def has_gripper(self) -> bool:
        return self._arm.has_gripper

    @property
    def state_machine(self) -> str:
        return self._state_machine

    @property
    def error_codes(self) -> list[str]:
        return list(self._error_codes)

    def set_state_machine(self, state: str) -> None:
        if state not in ("IDLE", "TRAJ_RUNNING", "LOWLEVEL_STREAMING", "GRAVITY_COMP"):
            raise ValueError(f"unsupported state machine value: {state}")
        self._state_machine = state

    def connect(self) -> None:
        """连接电机并使能，POS_VEL 目标取"上电时的实际角度"（不跳变）。

        与原版行为一致：上电即使能并锁住当前位置，机械臂不会因目标=0 而跳动。
        如需手动拖动，先 stop_gravity_compensation() 再 disable()。
        """
        if self._connected:
            return
        self._arm.connect()
        self._patch_arm_bus_lock()
        self._arm.arm.mode_pos_vel()
        self._arm.arm.enable()
        self._enabled = True
        self._connected = True
        # 加载上次保存的软件零点偏移
        self._load_soft_zero()
        # 把减速比 + 软零位一起注入 SDK（IK 需要在两个空间之间换算）
        self._sync_sdk_frames()
        # 关键：先把当前实际角度写为 POS_VEL 目标，再启动控制环
        self.hold_current_position()
        self._start_pos_vel_loop()
        self.init_gripper()

    def shutdown(self) -> None:
        if not self._connected:
            return
        try:
            self._stop_gripper_loop()
            gravity_comp_active = self._gravity_comp_active
            self.stop_gravity_compensation()
            if gravity_comp_active:
                self.ensure_pos_vel_control()
            if self._endpos_ctrl._running:
                self._endpos_ctrl.end()
            else:
                self._arm.disconnect()
        finally:
            self._connected = False
            self._enabled = False

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """返回**电机空间**的原始读数（减速器之前）。

        ⚠️ 这是软零位 offset 的基准坐标系：软零位是用电机读数标定的，
        所以这里**不能**做减速比换算，否则 offset 就对不上了。
        需要关节空间（URDF）值时用 :meth:`get_joint_state_urdf`。
        """
        pos, vel, torq = self._arm.get_state()
        n = self._arm.arm.num_joints
        return pos[:n], vel[:n], torq[:n]

    def get_joint_state_urdf(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """返回**关节空间**（减速器之后）位置/速度/力矩。

        joint = (motor - soft_zero) / gear_ratio（软零位也在电机空间）
        """
        pos, vel, torq = self.get_joint_state()
        g = getattr(self, "_gear_ratio", None)
        if g is None or not np.any(g != 1.0):
            return np.asarray(pos), np.asarray(vel), np.asarray(torq)
        offs = np.array(
            [self.soft_zero_offset(nm) for nm in self.joint_names],
            dtype=np.float64,
        )
        return (
            (np.asarray(pos, dtype=np.float64) - offs) / g,
            np.asarray(vel, dtype=np.float64) / g,
            np.asarray(torq, dtype=np.float64) * g,
        )

    def _sync_sdk_frames(self) -> None:
        """把减速比和软零位偏移同步给 SDK 的 endpos 控制器。"""
        ctrl = getattr(self, "_endpos_ctrl", None)
        if ctrl is None:
            return
        gear = getattr(self, "_gear_ratio", None)
        if gear is not None and np.any(gear != 1.0):
            ctrl._gear_ratio = np.asarray(gear, dtype=np.float64).copy()
        offsets = np.array(
            [self.soft_zero_offset(nm) for nm in self.joint_names],
            dtype=np.float64,
        )
        if np.any(offsets != 0.0):
            ctrl._soft_zero_offsets = offsets

    def joint_to_motor(self, q_joint: np.ndarray) -> np.ndarray:
        """URDF 关节角 -> 电机角（乘减速比）。"""
        q = np.asarray(q_joint, dtype=np.float64)
        g = getattr(self, "_gear_ratio", None)
        return q if g is None else q * g

    def motor_to_joint(self, q_motor: np.ndarray) -> np.ndarray:
        """电机角 -> URDF 关节角（除减速比）。"""
        q = np.asarray(q_motor, dtype=np.float64)
        g = getattr(self, "_gear_ratio", None)
        return q if g is None else q / g

    def hold_current_position(self) -> np.ndarray:
        """锁住当前位置：``_q_target`` 是**电机空间**，故直接取电机读数。"""
        pos, _, _ = self._arm.get_state()
        n = self._arm.arm.num_joints
        current = np.array(pos[:n], dtype=np.float64, copy=True)
        self._endpos_ctrl._q_target[:] = current
        return current

    def enable(self) -> None:
        from motorbridge import Mode

        self._arm.arm.enable()
        if self._gripper_mot is not None:
            self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        self._enabled = True
        if self.mode == "pos_vel" and not self.control_loop_active:
            self._start_pos_vel_loop()
        self.set_state_machine("IDLE")

    def disable(self) -> None:
        self.stop_gravity_compensation()
        self._stop_control_loop()
        self._arm.arm.disable()
        self._enabled = False
        self.set_state_machine("IDLE")

    def set_mode(self, mode: str) -> bool:
        mode = mode.strip().lower()
        if mode not in ("mit", "pos_vel", "vel"):
            raise ValueError(f"unsupported mode: {mode}")
        self.stop_gravity_compensation()

        if mode == self.mode:
            if mode == "pos_vel" and self._enabled:
                if self.control_loop_active:
                    self.hold_current_position()
                else:
                    self._start_pos_vel_loop()
            self.set_state_machine("IDLE")
            return True

        self._stop_control_loop()
        if mode == "mit":
            ok = self._arm.arm.mode_mit()
        elif mode == "pos_vel":
            ok = self._arm.arm.mode_pos_vel()
            if self._enabled:
                self._start_pos_vel_loop()
        else:
            ok = self._arm.arm.mode_vel()
        self.set_state_machine("IDLE")
        return bool(ok)

    def set_zero(self, joint_name: str = "") -> bool:
        """软件零点标定：记录当前电机读数作为 offset（不改电机 Flash）。

        发布时 pos = 电机原始读数 - offset，故该姿态在 RViz 中显示为 0。
        joint_name 为空表示全部关节。
        """
        try:
            q, _, _ = self.get_joint_state()
            names = self.joint_names
            targets = names if not joint_name else [joint_name]
            for name in targets:
                if name not in names:
                    raise KeyError(f"unknown joint: {joint_name}")
                idx = names.index(name)
                self._soft_zero_offset[name] = float(q[idx])
            self._save_soft_zero()
            self.set_state_machine("IDLE")
            return True
        except Exception:
            return False

    def soft_zero_offset(self, joint_name: str) -> float:
        """取该关节的软件零点偏移（无则 0）"""
        return float(self._soft_zero_offset.get(joint_name, 0.0))

    def _load_soft_zero(self) -> None:
        try:
            import yaml as _yaml
            if self._soft_zero_path.is_file():
                data = _yaml.safe_load(self._soft_zero_path.read_text()) or {}
                self._soft_zero_offset = {
                    str(k): float(v) for k, v in data.items()
                }
        except Exception:
            self._soft_zero_offset = {}

    def _save_soft_zero(self) -> None:
        try:
            import yaml as _yaml
            self._soft_zero_path.parent.mkdir(parents=True, exist_ok=True)
            self._soft_zero_path.write_text(
                _yaml.safe_dump(self._soft_zero_offset, sort_keys=True)
            )
        except Exception:
            pass

    def ensure_pos_vel_control(self) -> None:
        if self.mode != "pos_vel":
            self._stop_control_loop()
            self._arm.arm.mode_pos_vel()
        if not self._enabled:
            self._arm.arm.enable()
            self._enabled = True
        if not self.control_loop_active:
            self._start_pos_vel_loop()
        else:
            self.hold_current_position()

    def safe_home(self, max_vel: float = 0.5) -> None:
        """Home the arm joints while preserving the current gripper target.

        The gripper has an independent control loop. Callers that want it
        closed must issue an explicit gripper command after the arm is home.

        归零目标是「软件零点」，不是电机原始零点：
        SDK 的 safe_home 工作在电机原始坐标，若直接把目标设为 0，
        会忽略通过 set_zero 标定的软零点，落点偏差 = -offset。
        因此这里把软零点换算成原始坐标作为目标传送给 SDK。
        """
        # 软零位 offset 本身就是电机空间的读数，SDK 的 home_pos 也是电机空间，
        # 两者同一坐标，不需要乘减速比。
        raw_home = np.array(
            [self.soft_zero_offset(name) for name in self.joint_names],
            dtype=np.float64,
        )
        q_now = self.get_joint_state()[0]
        print(
            "[safe_home] raw_now=" + np.array2string(np.asarray(q_now), precision=4)
            + " raw_home=" + np.array2string(raw_home, precision=4),
            flush=True,
        )
        self._endpos_ctrl.safe_home(max_vel=max_vel, home_pos=raw_home)
        self.set_state_machine("IDLE")

    def send_joint_motor_cmd(self, joint_name: str, cmd) -> None:
        if joint_name not in self._arm._motor_map:
            raise KeyError(f"unknown joint: {joint_name}")

        mot = self._arm._motor_map[joint_name]
        jc = next(j for j in self._arm._all_joints if j.name == joint_name)
        state = mot.get_state()

        pos = float(cmd.pos) if cmd.use_pos else float(state.pos if state is not None else 0.0)
        vel = float(cmd.vel) if cmd.use_vel else float(state.vel if state is not None else 0.0)
        kp = float(cmd.kp) if cmd.use_kp else float(jc.kp)
        kd = float(cmd.kd) if cmd.use_kd else float(jc.kd)
        tau = float(cmd.tau) if cmd.use_tau else 0.0
        vlim = float(cmd.vlim) if cmd.use_vlim else float(jc.vlim)

        arm_joints = self._arm.arm.joint_names
        if joint_name in arm_joints:
            idx = arm_joints.index(joint_name)
            self._endpos_ctrl._q_target[idx] = pos
            if cmd.use_vlim:
                if self._endpos_ctrl._vlim_override is None:
                    self._endpos_ctrl._vlim_override = np.full(
                        self._endpos_ctrl._n, float(jc.vlim), dtype=np.float64
                    )
                self._endpos_ctrl._vlim_override[idx] = vlim

        if int(cmd.mode) == 0:
            mot.send_mit(pos, vel, kp, kd, tau)
        elif int(cmd.mode) == 1:
            mot.send_pos_vel(pos, vlim)
        elif int(cmd.mode) == 2:
            if not hasattr(mot, "send_vel"):
                raise RuntimeError(f"{joint_name} does not support send_vel")
            mot.send_vel(vel)
        else:
            raise ValueError(f"unsupported JointMotorCmd mode: {cmd.mode}")
        self.set_state_machine("LOWLEVEL_STREAMING")

    def start_gravity_compensation(self) -> None:
        if self._gravity_comp_active:
            return
        self.stop_gravity_compensation()
        if not self._enabled:
            self._arm.arm.enable()
            self._enabled = True
        self._stop_control_loop()
        self._endpos_ctrl._stop_send.set()
        self._endpos_ctrl._moving = False
        q_hold = self._arm.arm.get_positions(request_feedback=True).copy()
        self._gravity_comp_q_target = q_hold.copy()
        self._gravity_comp_q_last = q_hold.copy()
        self._gravity_comp_transition_q_hold = q_hold.copy()
        self._gravity_comp_hold_kp = self._arm.arm._mit_kp.copy()
        self._gravity_comp_hold_kd = self._arm.arm._mit_kd.copy()
        self._gravity_comp_fault = ""
        self._error_codes = [
            code for code in self._error_codes if not code.startswith("GRAVITY_COMP_FAULT:")
        ]

        entered_mit = False
        try:
            initial_tau_g = self._gravity_torque(q_hold)
            self._enter_gravity_compensation_mode(
                q_hold,
                initial_tau_g,
                self._gravity_comp_hold_kp,
                self._gravity_comp_hold_kd,
            )
            entered_mit = True
            self._gravity_comp_active = True
            self._gravity_comp_transition_started_at = time.perf_counter()

            # Validate one complete iteration before handing control to the
            # background thread. Any model/configuration error is rolled back
            # to POS_VEL instead of leaving the motors stranded in MIT mode.
            self._gravity_comp_tick(self._arm, 1.0 / float(self._arm._rate))
            self._arm.start_control_loop(
                self._gravity_comp_tick_guarded,
                rate=self._arm._rate,
            )
            # Hardware teaching should include the gripper.  Start the
            # conservative low-resistance assist by default so the fingers are
            # easier to position by hand while the six arm joints remain under
            # gravity compensation.  Assist failures roll back through the
            # startup exception path instead of leaving an ambiguous mode.
            self.start_gripper_assist()
            self.set_state_machine("GRAVITY_COMP")
        except Exception as exc:
            self._gravity_comp_fault = f"{type(exc).__name__}: {exc}"
            self._gravity_comp_active = False
            self._clear_gravity_compensation_state(keep_fault=True)
            if self._enabled:
                if entered_mit:
                    self._arm.arm.mode_pos_vel()
                self._start_pos_vel_loop(target=q_hold)
            self.set_state_machine("IDLE")
            raise RuntimeError(
                f"gravity compensation startup failed; restored POS_VEL: {exc}"
            ) from exc

    def stop_gravity_compensation(self) -> None:
        if not self._gravity_comp_active:
            self.hold_gripper_current()
            return
        hold_target = (
            self._gravity_comp_q_last.copy()
            if self._gravity_comp_q_last is not None
            else None
        )
        self._arm.stop_control_loop()
        self._gravity_comp_active = False
        self._clear_gravity_compensation_state()
        self._error_codes = [
            code for code in self._error_codes if not code.startswith("GRAVITY_COMP_FAULT:")
        ]
        if self._enabled:
            self._arm.arm.mode_pos_vel()
            self._start_pos_vel_loop(target=hold_target)
        # Capture the hand-adjusted gripper position before re-enabling its
        # position loop.  This prevents a jump back to the pre-teach target.
        self.hold_gripper_current()
        self.set_state_machine("IDLE")

    def _clear_gravity_compensation_state(self, *, keep_fault: bool = False) -> None:
        self._gravity_comp_q_target = None
        self._gravity_comp_q_last = None
        self._gravity_comp_transition_q_hold = None
        self._gravity_comp_transition_started_at = None
        self._gravity_comp_hold_kp = None
        self._gravity_comp_hold_kd = None
        if not keep_fault:
            self._gravity_comp_fault = ""

    def gravity_compensation_active(self) -> bool:
        return self._gravity_comp_active

    def gravity_compensation_target(self) -> np.ndarray | None:
        if self._gravity_comp_q_target is None:
            return None
        return self._gravity_comp_q_target.copy()

    def gravity_compensation_fault(self) -> str:
        return self._gravity_comp_fault

    @staticmethod
    def _angles_near_reference(values: np.ndarray, reference: np.ndarray) -> np.ndarray:
        delta = values - reference
        delta = (delta + np.pi) % (2.0 * np.pi) - np.pi
        return reference + delta

    def _read_gravity_comp_positions(
        self,
        *,
        request: bool = False,
        reference: np.ndarray | None = None,
    ) -> np.ndarray:
        # 返回电机原始读数：该 q 同时用于 MIT 的 pos 目标，必须是原始值
        q = self._arm.arm.get_positions(request_feedback=request)
        ref = reference if reference is not None else self._gravity_comp_q_last
        if ref is not None:
            q = self._angles_near_reference(q, ref)
        self._gravity_comp_q_last = np.array(q, dtype=np.float64, copy=True)
        return self._gravity_comp_q_last.copy()

    def _gravity_torque(self, q_motor: np.ndarray) -> np.ndarray:
        """电机角 -> 关节空间 -> Pinocchio 重力力矩 -> 电机力矩空间。

        模型用的是 URDF 关节角，所以要两步换算：
          joint = (motor - soft_zero_offset) / gear_ratio
        算出的关节力矩再乘减速比变回电机侧力矩。
        """
        from reBotArm_control_py.kinematics import pad_q_for_model

        raw = np.asarray(q_motor, dtype=np.float64)
        offs = np.array(
            [self.soft_zero_offset(nm) for nm in self.joint_names],
            dtype=np.float64,
        )
        q_joint = self.motor_to_joint(raw - offs)
        q_for_model = q_joint * self._gc_joint_direction
        q_padded = pad_q_for_model(self._gc_model, q_for_model, len(q_motor))
        tau_g = self._gc_compute_generalized_gravity(
            self._gc_model,
            q_padded,
            self._gc_data,
        )
        tau_joint = (
            np.asarray(tau_g[: len(q_motor)], dtype=np.float64)
            * self._gc_joint_direction
            * self._gc_tau_scale
        )
        # 关节力矩 -> 电机力矩（减速器放大）
        g = getattr(self, "_gear_ratio", None)
        tau_motor = tau_joint if g is None else tau_joint * g
        limits = np.where(self._gc_torque_limit > 0.0, self._gc_torque_limit, np.inf)
        return np.clip(tau_motor, -limits, limits)

    def _enter_gravity_compensation_mode(
        self,
        q_hold: np.ndarray,
        tau_g: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
    ) -> None:
        """Enter MIT one joint at a time while holding the measured pose.

        ``JointGroup.mode_mit`` switches every motor before the first MIT
        command is sent. During that gap a newly switched motor can briefly
        use its default zero target. Send a hold command immediately after
        switching each motor so the arm never sees that uncommanded window.
        """
        from motorbridge import Mode

        group = self._arm.arm
        for index, joint_name in enumerate(group.joint_names):
            motor = self._arm._motor_map[joint_name]
            motor.ensure_mode(Mode.MIT, 1000)
            motor.send_mit(
                float(q_hold[index]),
                0.0,
                float(kp[index]),
                float(kd[index]),
                float(tau_g[index]),
            )
        group._mode = "mit"

    def _gravity_transition_blend(self) -> float:
        if self._gc_transition_duration <= 0.0:
            return 1.0
        started_at = self._gravity_comp_transition_started_at
        if started_at is None:
            return 0.0
        ratio = float(
            np.clip(
                (time.perf_counter() - started_at) / self._gc_transition_duration,
                0.0,
                1.0,
            )
        )
        return ratio * ratio * (3.0 - 2.0 * ratio)

    def _gravity_comp_tick(self, arm, dt: float) -> None:
        del dt
        if not self._gravity_comp_active or self._gravity_comp_q_target is None:
            return

        q = self._read_gravity_comp_positions()
        tau_g = self._gravity_torque(q)

        blend = self._gravity_transition_blend()
        q_hold = self._gravity_comp_transition_q_hold
        hold_kp = self._gravity_comp_hold_kp
        hold_kd = self._gravity_comp_hold_kd
        if q_hold is None or hold_kp is None or hold_kd is None:
            q_target = q.copy()
            kp = self._gc_kp
            kd = self._gc_kd
        else:
            q_target = q_hold + blend * (q - q_hold)
            kp = hold_kp + blend * (self._gc_kp - hold_kp)
            kd = hold_kd + blend * (self._gc_kd - hold_kd)
            if blend >= 1.0:
                self._gravity_comp_transition_q_hold = None

        # In gravity-compensation mode the position target follows the measured
        # pose. The low MIT gains provide damping/compliance without pulling the
        # arm back toward a stale lock target.
        self._gravity_comp_q_target = q_target.copy()

        arm.arm.send_mit(
            pos=q_target,
            vel=np.zeros(arm.arm.num_joints),
            kp=kp,
            kd=kd,
            tau=tau_g,
        )

    def _gravity_comp_tick_guarded(self, arm, dt: float) -> None:
        try:
            self._gravity_comp_tick(arm, dt)
        except Exception as exc:
            fault = f"{type(exc).__name__}: {exc}"
            self._gravity_comp_fault = fault
            self._error_codes = [f"GRAVITY_COMP_FAULT: {fault}"]
            self._gravity_comp_active = False
            recovery_target = (
                self._gravity_comp_q_last.copy()
                if self._gravity_comp_q_last is not None
                else None
            )
            # The SDK loop cannot join itself. Ask it to exit, then recover the
            # motor mode from a separate thread after the callback returns.
            arm._running = False
            threading.Thread(
                target=self._recover_from_gravity_compensation_fault,
                args=(recovery_target,),
                name="rebotarm-gravity-recovery",
                daemon=True,
            ).start()

    def _recover_from_gravity_compensation_fault(
        self,
        target: np.ndarray | None,
    ) -> None:
        control_thread = getattr(self._arm, "_ctrl_thread", None)
        if control_thread is not None and control_thread is not threading.current_thread():
            control_thread.join(timeout=1.0)
        self._clear_gravity_compensation_state(keep_fault=True)
        try:
            if self._enabled:
                self._arm.arm.mode_pos_vel()
                self._start_pos_vel_loop(target=target)
        except Exception as exc:
            self._gravity_comp_fault += (
                f"; POS_VEL recovery failed: {type(exc).__name__}: {exc}"
            )
            self._error_codes = [f"GRAVITY_COMP_FAULT: {self._gravity_comp_fault}"]
        finally:
            try:
                self.hold_gripper_current()
            except Exception:
                pass
            self.set_state_machine("IDLE")

    def current_pose(self):
        from reBotArm_control_py.kinematics import compute_fk, pad_q_for_model

        # FK 模型用关节空间（URDF）角
        q, _, _ = self.get_joint_state_urdf()
        q = pad_q_for_model(self._endpos_ctrl._model, q, len(q))
        position, rotation, _ = compute_fk(self._endpos_ctrl._model, q)
        return fk_to_pose(position, rotation)

    def get_joint_status_codes(self) -> list[int]:
        codes: list[int] = []
        for name in self.joint_names:
            try:
                st = self._arm._motor_map[name].get_state()
                codes.append(int(st.status_code if st is not None else 0))
            except Exception:
                codes.append(0)
        return codes

    def init_gripper(self, cfg_path: str = "") -> None:
        from motorbridge import CallError, Mode

        gripper_jc = next(
            (j for j in self._arm._all_joints if j.name == "gripper"), None
        )
        if gripper_jc is None:
            return
        self._gripper_cfg = gripper_jc
        self._gripper_mot = self._arm._motor_map.get("gripper")
        self._gripper_ctrl = self._arm._ctrl_map.get(gripper_jc.vendor)
        if self._gripper_mot is None or self._gripper_ctrl is None:
            return

        self._patch_controller_bus(self._gripper_ctrl)
        self._wrap_motor_bus(self._gripper_mot, self._gripper_ctrl._bus_lock)

        # 不使能夹爪：保持失能可手动拨动，仅启动反馈读取环。
        # 需要夹爪动作时（set_gripper_target / assist）会自行 enable + 切模式。
        self._start_gripper_loop()

    def set_gripper_target(self, position_m: float, max_effort: float = 0.0) -> None:
        if self._gripper_mot is None:
            raise RuntimeError("gripper is not initialized")
        # 始终确保夹爪已使能并处于 POS_VEL（上电默认失能）
        from motorbridge import Mode

        self._gripper_mot.enable()
        self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        self._gripper_manual_free = False
        self._gripper_assist_active = False
        distance = float(np.clip(position_m, 0.0, _G_MAX_DIST_M))
        # 映射：position=0.00 → 闭合(_G_ANGLE_CLOSED=2.02)，position=0.08 → 全开(0)
        # 与改动前数值完全相同，只是「闭合/全开」的命名按用户设定对调
        target = _G_ANGLE_CLOSED * (1.0 - distance / _G_MAX_DIST_M)
        effort = _G_DEFAULT_FORCE if max_effort <= 0.0 else float(max_effort)
        with self._gripper_lock:
            self._gripper_target_angle = target
            self._gripper_target_effort = float(np.clip(effort, 0.05, _G_TAU_MAX))
            self._gripper_active = True
        vlim = float(self._gripper_cfg.vlim) if self._gripper_cfg is not None else 3.0
        try:
            self._gripper_mot.send_pos_vel(target, vlim)
        except Exception:
            pass

    def wait_gripper_target(self, timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._gripper_lock:
                target = self._gripper_target_angle
            if abs(self._gripper_pos - target) < _G_ARRIVE_TOL:
                return True
            time.sleep(0.02)
        return False

    def set_gripper_position(self, position_m: float, max_effort: float = 0.0) -> tuple[bool, float]:
        self.set_gripper_target(position_m, max_effort)
        reached = self.wait_gripper_target()
        return reached, self.gripper_position_m()

    def get_gripper_state(self) -> tuple[float, float, float, int]:
        status = 0
        if self._gripper_mot is not None:
            try:
                st = self._gripper_mot.get_state()
                if st is not None:
                    status = int(st.status_code)
            except Exception:
                status = 0
        return self._gripper_pos, self._gripper_vel, self._gripper_torque, status

    def gripper_position_m(self) -> float:
        # 电机 2.02 rad（_G_ANGLE_CLOSED）→ position 0.00 m（闭合）
        # 电机 0 rad（_G_ANGLE_OPEN）     → position 0.08 m（全开）
        if abs(_G_ANGLE_CLOSED) < 1e-9:
            return 0.0
        ratio = float(np.clip(self._gripper_pos / _G_ANGLE_CLOSED, 0.0, 1.0))
        return float((1.0 - ratio) * _G_MAX_DIST_M)

    def gripper_velocity_m(self) -> float:
        # 满行程对应 |_G_ANGLE_CLOSED - _G_ANGLE_OPEN| = 2.02 rad
        return float(self._gripper_vel * (_G_MAX_DIST_M / _G_ANGLE_CLOSED))

    def gripper_reached_target(self) -> bool:
        with self._gripper_lock:
            if not self._gripper_active:
                return True
            target = self._gripper_target_angle
        return abs(self._gripper_pos - target) < _G_ARRIVE_TOL

    def release_gripper_for_manual(self) -> None:
        """Disable only the gripper motor so the fingers can be moved by hand."""
        if getattr(self, "_gripper_mot", None) is None:
            return
        if (
            getattr(self, "_gripper_manual_free", False)
            and not getattr(self, "_gripper_assist_active", False)
        ):
            return
        self._gripper_tick()
        with self._gripper_lock:
            self._gripper_active = False
            self._gripper_assist_active = False
            self._gripper_assist_velocity = 0.0
        self._gripper_mot.disable()
        self._gripper_manual_free = True

    def hold_gripper_current(self) -> None:
        """Re-enable the gripper and hold its measured position without a jump."""
        if getattr(self, "_gripper_mot", None) is None:
            return
        if not (
            getattr(self, "_gripper_manual_free", False)
            or getattr(self, "_gripper_assist_active", False)
        ):
            return
        from motorbridge import Mode

        self._gripper_tick()
        # 电机行程 0(全开) ~ 2.02(闭合)，两端口都要覆盖
        current = float(np.clip(
            self._gripper_pos,
            min(_G_ANGLE_OPEN, _G_ANGLE_CLOSED),
            max(_G_ANGLE_OPEN, _G_ANGLE_CLOSED),
        ))
        self._gripper_mot.enable()
        self._gripper_mot.ensure_mode(Mode.POS_VEL, 1000)
        vlim = float(self._gripper_cfg.vlim) if self._gripper_cfg is not None else 3.0
        self._gripper_mot.send_pos_vel(current, vlim)
        with self._gripper_lock:
            self._gripper_target_angle = current
            self._gripper_active = True
            self._gripper_assist_active = False
            self._gripper_assist_velocity = 0.0
        self._gripper_manual_free = False

    def gripper_manual_free(self) -> bool:
        return bool(getattr(self, "_gripper_manual_free", False))

    def start_gripper_assist(self) -> None:
        """Enable conservative motion-following torque assistance.

        Assistance is zero at rest, ramps up only after the user has already
        moved the gripper, and is removed near travel limits or at high speed.
        """
        if self._gripper_mot is None:
            raise RuntimeError("gripper is not initialized")
        from motorbridge import Mode

        self._gripper_tick()
        self._gripper_mot.enable()
        self._gripper_mot.ensure_mode(Mode.MIT, 1000)
        with self._gripper_lock:
            self._gripper_active = False
            self._gripper_manual_free = False
            self._gripper_assist_velocity = 0.0
            self._gripper_assist_active = True

    def gripper_assist_active(self) -> bool:
        return bool(getattr(self, "_gripper_assist_active", False))

    def _gripper_assist_feedforward(self, position: float, velocity: float) -> float:
        speed = abs(float(velocity))
        if speed <= self._gripper_assist_velocity_threshold:
            return 0.0
        if speed >= self._gripper_assist_speed_limit:
            return 0.0

        direction = 1.0 if velocity > 0.0 else -1.0
        if position >= _G_ANGLE_CLOSED - _G_ASSIST_LIMIT_MARGIN and direction > 0.0:
            return 0.0  # 已到闭合侧（2.02 rad），不再往里夹
        if position <= _G_ANGLE_OPEN + _G_ASSIST_LIMIT_MARGIN and direction < 0.0:
            return 0.0  # 已到全开侧（0 rad），不再往外推

        ramp_span = max(
            self._gripper_assist_velocity_full
            - self._gripper_assist_velocity_threshold,
            1e-6,
        )
        ramp = float(np.clip(
            (speed - self._gripper_assist_velocity_threshold) / ramp_span,
            0.0,
            1.0,
        ))
        ramp = max(ramp, self._gripper_assist_breakaway_fraction)
        return direction * self._gripper_assist_torque * ramp

    def send_gripper_motor_cmd(self, cmd) -> None:
        if self._gripper_mot is None or self._gripper_cfg is None:
            raise RuntimeError("gripper is not initialized")
        state = self._gripper_mot.get_state()
        pos = float(cmd.pos) if cmd.use_pos else float(state.pos if state is not None else 0.0)
        vel = float(cmd.vel) if cmd.use_vel else float(state.vel if state is not None else 0.0)
        kp = float(cmd.kp) if cmd.use_kp else float(self._gripper_cfg.kp)
        kd = float(cmd.kd) if cmd.use_kd else float(self._gripper_cfg.kd)
        tau = float(cmd.tau) if cmd.use_tau else 0.0
        vlim = float(cmd.vlim) if cmd.use_vlim else float(self._gripper_cfg.vlim)

        if int(cmd.mode) == 0:
            if self._gripper_manual_free or self._gripper_assist_active:
                from motorbridge import Mode

                self._gripper_mot.enable()
                self._gripper_mot.ensure_mode(Mode.MIT, 1000)
                self._gripper_manual_free = False
                self._gripper_assist_active = False
            self._gripper_mot.send_mit(pos, vel, kp, kd, tau)
            with self._gripper_lock:
                self._gripper_active = False
        elif int(cmd.mode) == 1:
            self.set_gripper_target(pos, tau)
        elif int(cmd.mode) == 2:
            if not hasattr(self._gripper_mot, "send_vel"):
                raise RuntimeError("gripper does not support send_vel")
            if self._gripper_manual_free or self._gripper_assist_active:
                from motorbridge import Mode

                self._gripper_mot.enable()
                self._gripper_mot.ensure_mode(Mode.VEL, 1000)
                self._gripper_manual_free = False
                self._gripper_assist_active = False
            self._gripper_mot.send_vel(vel)
            with self._gripper_lock:
                self._gripper_active = False
        else:
            raise ValueError(f"unsupported JointMotorCmd mode: {cmd.mode}")

    def _patch_arm_bus_lock(self) -> None:
        for ctrl in self._arm._ctrl_map.values():
            self._patch_controller_bus(ctrl)

        if not hasattr(self._arm, "_bus_lock_patched"):
            for jc in self._arm._all_joints:
                mot = self._arm._motor_map[jc.name]
                ctrl = self._arm._ctrl_map[jc.vendor]
                self._wrap_motor_bus(mot, ctrl._bus_lock)
            self._arm._bus_lock_patched = True

    @staticmethod
    def _patch_controller_bus(ctrl) -> None:
        if not hasattr(ctrl, "_bus_lock"):
            ctrl._bus_lock = threading.RLock()
        if hasattr(ctrl, "_bus_lock_patched"):
            return
        lock = ctrl._bus_lock

        def _wrap(fn, _lock=lock):
            def _locked(*args, **kwargs):
                with _lock:
                    return fn(*args, **kwargs)

            return _locked

        for attr in ("poll_feedback_once", "enable_all", "disable_all"):
            if hasattr(ctrl, attr):
                wrapped = _wrap(getattr(ctrl, attr))
                wrapped._rebotarm_locked = True
                setattr(ctrl, attr, wrapped)
        ctrl._bus_lock_patched = True

    @staticmethod
    def _wrap_motor_bus(mot, lock) -> None:
        def _wrap(fn, _lock=lock):
            def _locked(*args, **kwargs):
                with _lock:
                    return fn(*args, **kwargs)

            return _locked

        for attr in (
            "enable",
            "disable",
            "send_pos_vel",
            "send_mit",
            "send_vel",
            "request_feedback",
            "ensure_mode",
            "write_register_f32",
            "set_zero_position",
        ):
            if hasattr(mot, attr) and not hasattr(getattr(mot, attr), "_rebotarm_locked"):
                wrapped = _wrap(getattr(mot, attr))
                wrapped._rebotarm_locked = True
                setattr(mot, attr, wrapped)

    def _start_pos_vel_loop(self, target: np.ndarray | None = None) -> None:
        if self.control_loop_active:
            return
        if target is None:
            self.hold_current_position()
        else:
            self._endpos_ctrl._q_target[:] = np.array(target, dtype=np.float64)
        self._arm.start_control_loop(self._endpos_ctrl._loop_cb)
        self._endpos_ctrl._running = True

    def _stop_control_loop(self) -> None:
        self._arm.stop_control_loop()
        self._endpos_ctrl._running = False

    def _gripper_tick(self) -> None:
        if self._gripper_mot is None or self._gripper_ctrl is None:
            return
        try:
            self._gripper_mot.request_feedback()
            self._gripper_ctrl.poll_feedback_once()
        except Exception:
            pass
        try:
            st = self._gripper_mot.get_state()
            if st is not None:
                self._gripper_pos = float(st.pos)
                self._gripper_vel = float(st.vel)
                self._gripper_torque = float(st.torq)
        except Exception:
            pass

        with self._gripper_lock:
            assist_active = self._gripper_assist_active
            manual_free = self._gripper_manual_free
            active = self._gripper_active
            target_angle = self._gripper_target_angle
            if assist_active:
                # Low-pass velocity before deciding the assist direction so
                # encoder noise cannot chatter the feed-forward torque.
                self._gripper_assist_velocity = (
                    0.70 * self._gripper_assist_velocity
                    + 0.30 * self._gripper_vel
                )
                assist_velocity = self._gripper_assist_velocity
            else:
                assist_velocity = 0.0

        # 普通位置控制：必须**每帧**下发 POS_VEL，否则电机只在收到一帧后
        # 就失去跟随目标（表现为 gripper/set 发一次后夹爪不动）。
        if not assist_active and active and not manual_free:
            vlim = (
                float(self._gripper_cfg.vlim)
                if self._gripper_cfg is not None
                else 3.0
            )
            try:
                self._gripper_mot.send_pos_vel(target_angle, vlim)
            except Exception:
                pass
            return

        if not assist_active:
            return

        feedforward = self._gripper_assist_feedforward(
            self._gripper_pos,
            assist_velocity,
        )
        try:
            self._gripper_mot.send_mit(
                self._gripper_pos,
                0.0,
                0.0,
                self._gripper_assist_kd,
                feedforward,
            )
        except Exception:
            # Fail passive: if active assistance cannot be refreshed, remove
            # torque and disable only the gripper motor.
            with self._gripper_lock:
                self._gripper_assist_active = False
                self._gripper_assist_velocity = 0.0
                self._gripper_manual_free = True
            try:
                self._gripper_mot.disable()
            except Exception:
                pass

    def _gripper_loop(self) -> None:
        dt = 1.0 / _G_CTRL_RATE
        last = time.perf_counter()
        while not self._gripper_loop_stop.is_set():
            now = time.perf_counter()
            if now - last >= dt:
                last += dt
                self._gripper_tick()
            else:
                time.sleep(1e-4)

    def _start_gripper_loop(self) -> None:
        if self._gripper_loop_running:
            return
        self._gripper_loop_stop.clear()
        self._gripper_loop_thread = threading.Thread(
            target=self._gripper_loop,
            name="rebotarm-gripper-loop",
            daemon=True,
        )
        self._gripper_loop_thread.start()
        self._gripper_loop_running = True

    def _stop_gripper_loop(self) -> None:
        if not self._gripper_loop_running:
            return
        self._gripper_loop_stop.set()
        if self._gripper_loop_thread is not None:
            self._gripper_loop_thread.join(timeout=1.0)
            self._gripper_loop_thread = None
        self._gripper_loop_running = False
