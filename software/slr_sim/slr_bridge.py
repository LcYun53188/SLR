"""
Python ctypes bridge to the pure-C11 slr_control.dll.

Strictly enforces AGENTS.md Rule 5:
- Only hardware-equivalent sensor data (IMU quat/gyro/acc + 8 driven joint encoders)
  are passed into SlrSensorFrame.
- Supports configurable control frequency (default 1000 Hz) and communication delay
  (default 0 ms, configurable 1~3 ms for Sim2Real robustness stress tests).
"""

from __future__ import annotations

import ctypes
from collections import deque
from pathlib import Path

import numpy as np

SLR_ACT_COUNT = 8

SLR_MODE_SAFE_STOP = 0
SLR_MODE_DAMPING = 1
SLR_MODE_BENCH_VMC = 2
SLR_MODE_STAND = 3
SLR_MODE_MOVE = 4
SLR_MODE_RECOVERY = 5

SLR_CHASSIS_INDEPENDENT = 0
SLR_CHASSIS_FOLLOW_GIMBAL = 1
SLR_CHASSIS_SPIN = 2

CHASSIS_MODE_NAMES = {
    SLR_CHASSIS_INDEPENDENT: "INDEPENDENT",
    SLR_CHASSIS_FOLLOW_GIMBAL: "FOLLOW_GIMBAL",
    SLR_CHASSIS_SPIN: "SPIN",
}

SLR_JUMP_IDLE = 0
SLR_JUMP_CROUCH = 1
SLR_JUMP_THRUST = 2
SLR_JUMP_AIRBORNE = 3
SLR_JUMP_LANDING = 4

JUMP_PHASE_NAMES = {
    SLR_JUMP_IDLE: "IDLE",
    SLR_JUMP_CROUCH: "CROUCH",
    SLR_JUMP_THRUST: "THRUST",
    SLR_JUMP_AIRBORNE: "AIRBORNE",
    SLR_JUMP_LANDING: "LANDING",
}

SLR_CLIMB_IDLE = 0
SLR_CLIMB_MOUNT = 1
SLR_CLIMB_RETRACT = 2
SLR_CLIMB_STAND = 3

CLIMB_PHASE_NAMES = {
    SLR_CLIMB_IDLE: "IDLE",
    SLR_CLIMB_MOUNT: "MOUNT (Hold B)",
    SLR_CLIMB_RETRACT: "RETRACT (Tuck->Under)",
    SLR_CLIMB_STAND: "STAND (Blend LQR)",
}

SLR_REC_IDLE = 0
SLR_REC_ALIGN_TUCK = 1
SLR_REC_SWING_OVER = 2
SLR_REC_BRACE_LIFT = 3
SLR_REC_LQR_SETTLE = 4
SLR_REC_FLIP_UPRIGHT = 5

RECOVERY_PHASE_NAMES = {
    SLR_REC_IDLE: "IDLE",
    SLR_REC_ALIGN_TUCK: "ALIGN_TUCK",
    SLR_REC_SWING_OVER: "SWING_OVER",
    SLR_REC_BRACE_LIFT: "BRACE_LIFT",
    SLR_REC_LQR_SETTLE: "LQR_SETTLE",
    SLR_REC_FLIP_UPRIGHT: "FLIP_UPRIGHT",
}

ACTUATOR_NAMES = (
    "left_hip_motor",
    "left_crank_motor",
    "left_wheel_motor",
    "right_hip_motor",
    "right_crank_motor",
    "right_wheel_motor",
    "yaw_motor",
    "pitch_motor",
)

JOINT_NAMES = (
    "left_hip_joint",
    "left_crank_joint",
    "left_wheel_joint",
    "right_hip_joint",
    "right_crank_joint",
    "right_wheel_joint",
    "yaw_joint",
    "pitch_joint",
)

TORQUE_LIMITS_NM = np.array([7.0, 7.0, 3.0, 7.0, 7.0, 3.0, 0.8, 0.3], dtype=np.float64)


class SlrSensorFrame(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("imu_quat", ctypes.c_double * 4),
        ("imu_gyro", ctypes.c_double * 3),
        ("imu_acc", ctypes.c_double * 3),
        ("joint_pos", ctypes.c_double * SLR_ACT_COUNT),
        ("joint_vel", ctypes.c_double * SLR_ACT_COUNT),
        ("valid", ctypes.c_uint8),
        ("gimbal_imu_quat", ctypes.c_double * 4),
        ("gimbal_imu_gyro", ctypes.c_double * 3),
        ("gimbal_imu_valid", ctypes.c_uint8),
    ]


class SlrUserCommand(ctypes.Structure):
    _fields_ = [
        ("target_mode", ctypes.c_int),
        ("target_vx_mps", ctypes.c_double),
        ("target_yaw_rate_radps", ctypes.c_double),
        ("target_leg_length_m", ctypes.c_double),
        ("target_leg_phi_rad", ctypes.c_double),
        ("target_roll_rad", ctypes.c_double),
        ("target_gimbal_yaw_rad", ctypes.c_double),
        ("target_gimbal_pitch_rad", ctypes.c_double),
        ("gimbal_world_frame", ctypes.c_uint8),
        ("chassis_mode", ctypes.c_int),
        ("jump_trigger", ctypes.c_uint8),
        ("chassis_follow_offset_rad", ctypes.c_double),
        ("climb_trigger", ctypes.c_uint8),
    ]


class SlrControlCmd(ctypes.Structure):
    _fields_ = [
        ("torque_nm", ctypes.c_double * SLR_ACT_COUNT),
        ("active_mode", ctypes.c_int),
        ("fault_flags", ctypes.c_uint32),
    ]


class SlrEstimatorState(ctypes.Structure):
    _fields_ = [
        ("vx_est_mps", ctypes.c_double),
        ("ax_horiz_mps2", ctypes.c_double),
        ("az_world_mps2", ctypes.c_double),
        ("fn_left_n", ctypes.c_double),
        ("fn_right_n", ctypes.c_double),
        ("grounded_left", ctypes.c_uint8),
        ("grounded_right", ctypes.c_uint8),
        ("airborne", ctypes.c_uint8),
        ("initialized", ctypes.c_uint8),
        ("off_cnt_left", ctypes.c_uint16),
        ("on_cnt_left", ctypes.c_uint16),
        ("off_cnt_right", ctypes.c_uint16),
        ("on_cnt_right", ctypes.c_uint16),
    ]


class SlrControllerState(ctypes.Structure):
    _fields_ = [
        ("dt_s", ctypes.c_double),
        ("mode", ctypes.c_int),
        ("initialized", ctypes.c_uint8),
        ("stand_ref_latched", ctypes.c_uint8),
        ("x0_m", ctypes.c_double),
        ("yaw0_rad", ctypes.c_double),
        ("l0_cmd_m", ctypes.c_double),
        ("theta_trim_rad", ctypes.c_double),
        ("vx_cmd_mps", ctypes.c_double),
        ("yaw_rate_cmd_radps", ctypes.c_double),
        ("prev_f0_l_n", ctypes.c_double),
        ("prev_tp_l_nm", ctypes.c_double),
        ("prev_f0_r_n", ctypes.c_double),
        ("prev_tp_r_nm", ctypes.c_double),
        ("was_airborne", ctypes.c_uint8),
        ("est", SlrEstimatorState),
        ("rec_phase", ctypes.c_int),
        ("rec_phase_time_s", ctypes.c_double),
        ("rec_hip_ref_rad", ctypes.c_double),
        ("rec_hip_vel_radps", ctypes.c_double),
        ("rec_hip_target_rad", ctypes.c_double),
        ("rec_delta_ref_rad", ctypes.c_double),
        ("rec_wheel_l0_rad", ctypes.c_double),
        ("rec_wheel_r0_rad", ctypes.c_double),
        ("rec_ready_ticks", ctypes.c_uint16),
        ("rec_flip_side", ctypes.c_int),
        ("rec_upright_ticks", ctypes.c_uint16),
        ("rec_blend_tau", ctypes.c_double * SLR_ACT_COUNT),
        ("rec_l0_override_active", ctypes.c_uint8),
        ("rec_auto_takeover", ctypes.c_uint8),
        ("rec_auto_stable_ticks", ctypes.c_uint16),
        ("last_user_l0_m", ctypes.c_double),
        ("last_user_l0_valid", ctypes.c_uint8),
        ("jump_phase", ctypes.c_int),
        ("jump_phase_time_s", ctypes.c_double),
        ("jump_cooldown_s", ctypes.c_double),
        ("jump_prev_trigger", ctypes.c_uint8),
        ("jump_pre_l0_m", ctypes.c_double),
        ("roll_bank_filt_rad", ctypes.c_double),
        ("slope_tau_ff_nm", ctypes.c_double),
        ("climb_phase", ctypes.c_int),
        ("climb_phase_time_s", ctypes.c_double),
        ("climb_tuck_done", ctypes.c_uint8),
        ("climb_hip_ref_rad", ctypes.c_double),
        ("climb_hip_target_rad", ctypes.c_double),
        ("climb_delta_ref_rad", ctypes.c_double),
        ("climb_blend_tau", ctypes.c_double * SLR_ACT_COUNT),
        ("climb_ready_ticks", ctypes.c_uint16),
    ]


class SlrLegKinematics(ctypes.Structure):
    _fields_ = [
        ("wheel_x_m", ctypes.c_double),
        ("wheel_z_m", ctypes.c_double),
        ("l0_m", ctypes.c_double),
        ("phi0_rad", ctypes.c_double),
        ("dl0_mps", ctypes.c_double),
        ("dphi0_radps", ctypes.c_double),
        ("q_knee_rad", ctypes.c_double),
        ("jac", (ctypes.c_double * 2) * 2),
        ("valid", ctypes.c_uint8),
    ]


DEFAULT_DLL_PATH = Path(__file__).resolve().parent.parent / "slr_control" / "build" / "slr_control.dll"


class SlrControlBridge:
    """Deterministic bridge between MuJoCo simulation and C11 slr_control."""

    def __init__(
        self,
        dll_path: Path = DEFAULT_DLL_PATH,
        control_hz: float = 1000.0,
        sim_dt_s: float = 0.001,
        delay_steps: int = 0,
    ) -> None:
        if not dll_path.exists():
            raise FileNotFoundError(f"slr_control.dll not found at {dll_path}. Run slr_control/build_dll.bat first.")

        self.lib = ctypes.CDLL(str(dll_path))
        self._bind_signatures()

        self.control_dt_s = 1.0 / control_hz
        self.sim_dt_s = sim_dt_s
        self.decimation = max(1, int(round(self.control_dt_s / self.sim_dt_s)))
        self.delay_steps = max(0, int(delay_steps))

        self.state = SlrControllerState()
        self.lib.slr_controller_init(ctypes.byref(self.state), ctypes.c_double(self.control_dt_s))

        self._step_counter = 0
        self._last_cmd = SlrControlCmd()
        self._delay_queue: deque[np.ndarray] = deque(
            [np.zeros(SLR_ACT_COUNT, dtype=np.float64) for _ in range(self.delay_steps + 1)],
            maxlen=self.delay_steps + 1,
        )

    def _bind_signatures(self) -> None:
        self.lib.slr_controller_init.argtypes = [ctypes.POINTER(SlrControllerState), ctypes.c_double]
        self.lib.slr_controller_init.restype = None

        self.lib.slr_controller_reset.argtypes = [ctypes.POINTER(SlrControllerState)]
        self.lib.slr_controller_reset.restype = None

        self.lib.slr_controller_step.argtypes = [
            ctypes.POINTER(SlrControllerState),
            ctypes.POINTER(SlrSensorFrame),
            ctypes.POINTER(SlrUserCommand),
            ctypes.POINTER(SlrControlCmd),
        ]
        self.lib.slr_controller_step.restype = None

        self.lib.slr_leg_fk.argtypes = [
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.POINTER(SlrLegKinematics),
        ]
        self.lib.slr_leg_fk.restype = None

        self.lib.slr_leg_vmc.argtypes = [
            ctypes.POINTER(SlrLegKinematics),
            ctypes.c_double,
            ctypes.c_double,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.slr_leg_vmc.restype = None

    def reset(self) -> None:
        self.lib.slr_controller_reset(ctypes.byref(self.state))
        self._step_counter = 0
        self._last_cmd = SlrControlCmd()
        self._delay_queue.clear()
        for _ in range(self.delay_steps + 1):
            self._delay_queue.append(np.zeros(SLR_ACT_COUNT, dtype=np.float64))

    def set_delay_steps(self, delay_steps: int) -> None:
        """Dynamically adjust simulated CAN delay buffer length [steps]."""
        delay_steps = max(0, int(delay_steps))
        if delay_steps == self.delay_steps:
            return
        cur_tau = self._delay_queue[-1].copy() if self._delay_queue else np.zeros(SLR_ACT_COUNT, dtype=np.float64)
        self.delay_steps = delay_steps
        self._delay_queue = deque(
            [cur_tau.copy() for _ in range(self.delay_steps + 1)],
            maxlen=self.delay_steps + 1,
        )

    def leg_fk(self, th_hip: float, th_crank: float, dth_hip: float = 0.0, dth_crank: float = 0.0) -> SlrLegKinematics:
        kin = SlrLegKinematics()
        self.lib.slr_leg_fk(th_hip, th_crank, dth_hip, dth_crank, ctypes.byref(kin))
        return kin

    def leg_vmc(self, kin: SlrLegKinematics, f0_n: float, tp_nm: float) -> tuple[float, float]:
        tau_hip = ctypes.c_double(0.0)
        tau_crank = ctypes.c_double(0.0)
        self.lib.slr_leg_vmc(ctypes.byref(kin), f0_n, tp_nm, ctypes.byref(tau_hip), ctypes.byref(tau_crank))
        return tau_hip.value, tau_crank.value

    @staticmethod
    def pack_sensor_frame(model, data) -> SlrSensorFrame:
        """Read ONLY hardware-equivalent MuJoCo sensors into SlrSensorFrame."""
        import mujoco

        frame = SlrSensorFrame()
        frame.timestamp_s = float(data.time)

        def read_sensor(name: str, dim: int):
            sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
            adr = int(model.sensor_adr[sid])
            return data.sensordata[adr : adr + dim]

        q = read_sensor("imu_quat", 4)
        g = read_sensor("imu_gyro", 3)
        a = read_sensor("imu_acc", 3)
        for i in range(4):
            frame.imu_quat[i] = float(q[i])
        for i in range(3):
            frame.imu_gyro[i] = float(g[i])
            frame.imu_acc[i] = float(a[i])

        for i, jname in enumerate(JOINT_NAMES):
            frame.joint_pos[i] = float(read_sensor(f"{jname}_pos", 1)[0])
            frame.joint_vel[i] = float(read_sensor(f"{jname}_vel", 1)[0])

        gq = read_sensor("gimbal_imu_quat", 4)
        gg = read_sensor("gimbal_imu_gyro", 3)
        for i in range(4):
            frame.gimbal_imu_quat[i] = float(gq[i])
        for i in range(3):
            frame.gimbal_imu_gyro[i] = float(gg[i])
        frame.gimbal_imu_valid = 1

        frame.valid = 1
        return frame

    def step(self, sensor: SlrSensorFrame, user_cmd: SlrUserCommand) -> tuple[np.ndarray, SlrControlCmd]:
        """Step controller at configured decimation & apply delay ring buffer."""
        if self._step_counter % self.decimation == 0:
            out_cmd = SlrControlCmd()
            self.lib.slr_controller_step(
                ctypes.byref(self.state),
                ctypes.byref(sensor),
                ctypes.byref(user_cmd),
                ctypes.byref(out_cmd),
            )
            self._last_cmd = out_cmd

        self._step_counter += 1
        latest_tau = np.array([self._last_cmd.torque_nm[i] for i in range(SLR_ACT_COUNT)], dtype=np.float64)
        self._delay_queue.append(latest_tau)
        applied_tau = self._delay_queue[0]
        return applied_tau, self._last_cmd
