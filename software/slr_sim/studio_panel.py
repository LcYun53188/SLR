"""
Custom MuJoCo Studio 4.2.0 ViewerPlugin Side Panel for SLR Closed-Loop Control.

Provides real-time interactive sliders for STAND / MOVE / RECOVERY modes,
one-click prone-to-stand recovery animation presets, push-impulse buttons,
CAN delay injection, and live telemetry hosted directly inside MuJoCo Studio.
"""

from __future__ import annotations

import dataclasses
import math
import threading
import time

import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as imgui

from slr_bridge import (
    CHASSIS_MODE_NAMES,
    CLIMB_PHASE_NAMES,
    JUMP_PHASE_NAMES,
    RECOVERY_PHASE_NAMES,
    SLR_CHASSIS_FOLLOW_GIMBAL,
    SLR_CHASSIS_INDEPENDENT,
    SLR_CHASSIS_SPIN,
    SLR_CLIMB_IDLE,
    SLR_JUMP_IDLE,
    SLR_MODE_DAMPING,
    SLR_MODE_MOVE,
    SLR_MODE_RECOVERY,
    SLR_MODE_SAFE_STOP,
    SLR_MODE_STAND,
    SLR_REC_IDLE,
    SLR_REC_LQR_SETTLE,
)


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _wrap_deg(deg: float) -> float:
    return ((deg + 180.0) % 360.0) - 180.0


CAM_MODE_FREE = 0
CAM_MODE_FPV = 1
CAM_MODE_TP_NEAR = 2
CAM_MODE_TP_MID = 3
CAM_MODE_TP_FAR = 4
CAM_MODE_COUNT = 5

CAM_MODE_LABELS = {
    CAM_MODE_FREE: "Free",
    CAM_MODE_FPV: "FPV (Gimbal IMU)",
    CAM_MODE_TP_NEAR: "3rd Near",
    CAM_MODE_TP_MID: "3rd Mid",
    CAM_MODE_TP_FAR: "3rd Far",
}

# Third-person presets: (default_dist_m, min_dist_m, max_dist_m, default_elevation_deg)
CAM_TP_PRESETS: dict[int, tuple[float, float, float, float]] = {
    CAM_MODE_TP_NEAR: (0.65, 0.35, 1.00, -16.0),
    CAM_MODE_TP_MID: (1.25, 0.75, 2.00, -22.0),
    CAM_MODE_TP_FAR: (2.40, 1.50, 4.50, -28.0),
}
CAM_TP_LOOKAT_Z_OFFSET = 0.14
CAM_FPV_LOOKAHEAD_M = 0.05
# FPV eye offset in gimbal_imu local frame (+X forward along barrel, +Z above barrel) to clear pitch_link & yaw_link
CAM_FPV_OFFSET_FWD_M = 0.055
CAM_FPV_OFFSET_UP_M = 0.055


@dataclasses.dataclass
class SlrPanelState:
    """Thread-safe shared state between the 1000 Hz sim loop and Studio UI thread."""

    lock: threading.Lock = dataclasses.field(default_factory=threading.Lock)

    # User controls (UI -> Sim)
    target_mode: int = SLR_MODE_STAND
    chassis_mode: int = SLR_CHASSIS_FOLLOW_GIMBAL
    target_vx_mps: float = 0.0
    target_vy_mps: float = 0.0
    target_yaw_rate_radps: float = 0.0
    spin_rate_radps: float = 3.50
    target_l0_m: float = 0.175
    target_roll_rad: float = 0.0
    target_gimbal_yaw_rad: float = 0.0
    target_gimbal_pitch_rad: float = 0.0
    target_gimbal_yaw_rate_radps: float = 0.0
    target_gimbal_pitch_rate_radps: float = 0.0
    chassis_follow_offset_rad: float = 0.0
    gimbal_world_frame: bool = True
    jump_trigger: bool = False
    climb_trigger: bool = False
    power_limit_w: float = 0.0  # <= 0 disables power limiting
    keyboard_enabled: bool = True
    numpad_camera_enabled: bool = True
    kb_vx_mps: float = 1.20
    kb_yaw_rate_radps: float = 2.40
    kb_gpitch_rate_radps: float = 1.20
    kb_l0_rate_mps: float = 0.12
    kb_roll_rate_radps: float = 0.35
    cam_move_speed_mps: float = 1.20
    cam_rot_speed_degps: float = 75.0
    cam_zoom_rate: float = 1.20
    cam_mode: int = CAM_MODE_FREE
    kb_active_summary: str = ""
    cam_active_summary: str = ""
    demo_cycle: bool = False
    delay_ms: int = 0
    push_force_n: float = 15.0
    push_steps_remaining: int = 0
    push_sign: float = 1.0
    reset_requested: bool = False
    reset_pose: str = "home"  # "home" | "prone_rear" | "prone_front" | "supine" | "spawn_slope" | "spawn_washboard" | "spawn_steps"
    terrain_scene: bool = False

    # Live telemetry (Sim -> UI)
    sim_time_s: float = 0.0
    active_mode: int = SLR_MODE_SAFE_STOP
    rec_phase: int = SLR_REC_IDLE
    jump_phase: int = SLR_JUMP_IDLE
    climb_phase: int = SLR_CLIMB_IDLE
    roll_bank_rad: float = 0.0
    est_chassis_power_w: float = 0.0
    power_scale: float = 1.0
    slope_tau_ff_nm: float = 0.0
    fault_flags: int = 0
    pitch_rad: float = 0.0
    roll_rad: float = 0.0
    yaw_rad: float = 0.0
    gimbal_yaw_world_rad: float = 0.0
    gimbal_pitch_world_rad: float = 0.0
    gimbal_rel_yaw_rad: float = 0.0
    base_pos: tuple[float, float, float] = (0.0, 0.0, 0.14)
    gimbal_imu_pos: tuple[float, float, float] = (0.01, 0.0, 0.33)
    gimbal_imu_fwd: tuple[float, float, float] = (1.0, 0.0, 0.0)
    gimbal_imu_up: tuple[float, float, float] = (0.0, 0.0, 1.0)
    dx_start_mm: float = 0.0
    vx_est_mps: float = 0.0
    fn_left_n: float = 20.0
    fn_right_n: float = 20.0
    airborne: bool = False
    l0_left_mm: float = 180.0
    l0_right_mm: float = 180.0
    hip_crank_sat: float = 0.0
    wheel_sat: float = 0.0
    max_loop_res_mm: float = 0.0

    # 1000 Hz CSV data recording (UI <-> Sim)
    recording: bool = False
    rec_samples: int = 0
    rec_last_file: str = ""


class SlrControlPanelPlugin(plugin.ViewerPlugin):
    """Hosted Dear ImGui side panel inside MuJoCo Studio 4.2.0."""

    def __init__(self, panel_state: SlrPanelState) -> None:
        self._state = panel_state
        self._last_kb_time = time.perf_counter()
        self._kb_was_driving_vx = False
        self._kb_was_driving_vy = False
        # Chord-release asynchrony filter states for opposing arrow pairs (Up/Down, Left/Right)
        self._pitch_chord_latched = False
        self._pitch_both_up_s = 0.0
        self._yaw_chord_latched = False
        self._yaw_both_up_s = 0.0
        self._chord_release_debounce_s = 0.12
        # Hold-R dead-man's switch for recovery (release before upright -> back to limp SAFE_STOP)
        self._r_holding_recovery = False
        self._r_settled_s = 0.0
        # Third-person user adjustments (reset whenever switching camera mode with Num *)
        self._tp_lookat_offset = [0.0, 0.0]
        self._tp_az_offset_deg = 0.0
        self._tp_el_deg = CAM_TP_PRESETS[CAM_MODE_TP_FAR][3]
        self._tp_distance = CAM_TP_PRESETS[CAM_MODE_TP_FAR][0]
        # Flip-safe smoothed 3rd-person anchor & yaw (prevents camera whip/shake during falls/flips)
        self._tp_smooth_initialized = False
        self._tp_smooth_pos = list(panel_state.base_pos)
        self._tp_smooth_yaw_rad = 0.0
        self._fpv_last_az_deg = 0.0

    def _ensure_free_cam_type(self, cam: mujoco.MjvCamera) -> None:
        if cam.type != int(mujoco.mjtCamera.mjCAMERA_FREE):
            cam.type = int(mujoco.mjtCamera.mjCAMERA_FREE)
            cam.fixedcamid = -1
            cam.trackbodyid = -1
            if self._viewer is not None:
                self._viewer.camera_index = viewer_protocol.ux.TUMBLE_CAMERA_IDX

    def _update_tp_anchor(self, st: SlrPanelState, dt_ui: float, snap: bool = False) -> None:
        """Update flip-safe smoothed 3rd-person anchor position and reference yaw."""
        fx, fy, _ = st.gimbal_imu_fwd
        _, _, uz = st.gimbal_imu_up
        fwd_xy = math.hypot(fx, fy)
        upright = (uz > 0.65) and (fwd_xy > 0.25)

        if snap or not self._tp_smooth_initialized:
            self._tp_smooth_pos = [st.base_pos[0], st.base_pos[1], st.base_pos[2]]
            if upright:
                self._tp_smooth_yaw_rad = math.atan2(fy, fx)
            elif not self._tp_smooth_initialized:
                self._tp_smooth_yaw_rad = st.gimbal_yaw_world_rad
            self._tp_smooth_initialized = True
            return

        # Smooth XY (fast) and Z (damped against fall/bounce jolts)
        alpha_xy = 1.0 - math.exp(-dt_ui / 0.04) if dt_ui > 0.0 else 1.0
        alpha_z = 1.0 - math.exp(-dt_ui / 0.14) if dt_ui > 0.0 else 1.0
        self._tp_smooth_pos[0] += alpha_xy * (st.base_pos[0] - self._tp_smooth_pos[0])
        self._tp_smooth_pos[1] += alpha_xy * (st.base_pos[1] - self._tp_smooth_pos[1])
        self._tp_smooth_pos[2] += alpha_z * (st.base_pos[2] - self._tp_smooth_pos[2])

        # Only track gimbal yaw when upright; freeze yaw during flips/tumbles to avoid wild spinning
        if upright:
            target_yaw = math.atan2(fy, fx)
            alpha_yaw = 1.0 - math.exp(-dt_ui / 0.08) if dt_ui > 0.0 else 1.0
            self._tp_smooth_yaw_rad = _wrap_pi(
                self._tp_smooth_yaw_rad + alpha_yaw * _wrap_pi(target_yaw - self._tp_smooth_yaw_rad)
            )

    def _apply_tp_far_to_camera(self, st: SlrPanelState, cam: mujoco.MjvCamera) -> None:
        dist, _, _, elev = CAM_TP_PRESETS[CAM_MODE_TP_FAR]
        self._update_tp_anchor(st, 0.0, snap=True)
        self._ensure_free_cam_type(cam)
        cam.lookat[0] = self._tp_smooth_pos[0]
        cam.lookat[1] = self._tp_smooth_pos[1]
        cam.lookat[2] = self._tp_smooth_pos[2] + CAM_TP_LOOKAT_Z_OFFSET
        cam.distance = dist
        cam.azimuth = _wrap_deg(math.degrees(self._tp_smooth_yaw_rad))
        cam.elevation = elev

    def _set_cam_mode(self, st: SlrPanelState, new_mode: int) -> None:
        st.cam_mode = new_mode % CAM_MODE_COUNT
        self._tp_lookat_offset = [0.0, 0.0]
        self._tp_az_offset_deg = 0.0
        self._update_tp_anchor(st, 0.0, snap=True)
        if st.cam_mode in CAM_TP_PRESETS:
            dist, _, _, elev = CAM_TP_PRESETS[st.cam_mode]
            self._tp_distance = dist
            self._tp_el_deg = elev
        elif st.cam_mode == CAM_MODE_FREE and self._viewer is not None:
            # Free view initializes from the 3rd-person Far pose
            self._apply_tp_far_to_camera(st, self.viewer.camera)

    def _poll_numpad_camera(self, st: SlrPanelState, dt_ui: float) -> None:
        if self._viewer is None:
            st.cam_active_summary = ""
            return

        cam = self.viewer.camera
        can_read_keys = st.numpad_camera_enabled and not imgui.IsAnyItemActive()

        kp_mul = imgui.IsKeyPressed(imgui.Key.KeypadMultiply, False) if can_read_keys else False
        if kp_mul:
            imgui.SetNextFrameWantCaptureKeyboard(True)
            self._set_cam_mode(st, (st.cam_mode + 1) % CAM_MODE_COUNT)

        kp8 = imgui.IsKeyDown(imgui.Key.Keypad8) if can_read_keys else False
        kp5 = imgui.IsKeyDown(imgui.Key.Keypad5) if can_read_keys else False
        kp4 = imgui.IsKeyDown(imgui.Key.Keypad4) if can_read_keys else False
        kp6 = imgui.IsKeyDown(imgui.Key.Keypad6) if can_read_keys else False
        kp_add = imgui.IsKeyDown(imgui.Key.KeypadAdd) if can_read_keys else False
        kp_sub = imgui.IsKeyDown(imgui.Key.KeypadSubtract) if can_read_keys else False
        kp1 = imgui.IsKeyDown(imgui.Key.Keypad1) if can_read_keys else False
        kp3 = imgui.IsKeyDown(imgui.Key.Keypad3) if can_read_keys else False
        kp2 = imgui.IsKeyDown(imgui.Key.Keypad2) if can_read_keys else False
        kp0 = imgui.IsKeyDown(imgui.Key.Keypad0) if can_read_keys else False

        active: list[str] = []
        if kp_mul:
            active.append(f"Num*[{CAM_MODE_LABELS[st.cam_mode]}]")
        if kp8:
            active.append("Num8[Fwd]")
        if kp5:
            active.append("Num5[Back]")
        if kp4:
            active.append("Num4[Left]")
        if kp6:
            active.append("Num6[Right]")
        if kp_add:
            active.append("Num+[ZoomIn]")
        if kp_sub:
            active.append("Num-[ZoomOut]")
        if kp1:
            active.append("Num1[YawL]")
        if kp3:
            active.append("Num3[YawR]")
        if kp2:
            active.append("Num2[Up]")
        if kp0:
            active.append("Num0[Down]")
        st.cam_active_summary = " + ".join(active)

        any_cam_key = kp8 or kp5 or kp4 or kp6 or kp_add or kp_sub or kp1 or kp3 or kp2 or kp0
        if any_cam_key:
            imgui.SetNextFrameWantCaptureKeyboard(True)

        # Always keep flip-safe anchor updated in background so mode switches have valid upright yaw
        self._update_tp_anchor(st, dt_ui, snap=False)

        # --- Mode 1: FPV (mounted above the barrel at gimbal_imu + fwd/up offset) ---
        if st.cam_mode == CAM_MODE_FPV:
            self._ensure_free_cam_type(cam)
            px, py, pz = st.gimbal_imu_pos
            fx, fy, fz = st.gimbal_imu_fwd
            ux, uy, uz = st.gimbal_imu_up
            fnorm = math.sqrt(fx * fx + fy * fy + fz * fz)
            if fnorm > 1e-6:
                fx, fy, fz = fx / fnorm, fy / fnorm, fz / fnorm
            else:
                fx, fy, fz = 1.0, 0.0, 0.0
            unorm = math.sqrt(ux * ux + uy * uy + uz * uz)
            if unorm > 1e-6:
                ux, uy, uz = ux / unorm, uy / unorm, uz / unorm
            else:
                ux, uy, uz = 0.0, 0.0, 1.0

            eye_x = px + CAM_FPV_OFFSET_FWD_M * fx + CAM_FPV_OFFSET_UP_M * ux
            eye_y = py + CAM_FPV_OFFSET_FWD_M * fy + CAM_FPV_OFFSET_UP_M * uy
            eye_z = pz + CAM_FPV_OFFSET_FWD_M * fz + CAM_FPV_OFFSET_UP_M * uz

            # Guard azimuth against pole singularity when barrel points nearly vertical during a flip
            if math.hypot(fx, fy) > 0.15:
                self._fpv_last_az_deg = math.degrees(math.atan2(fy, fx))
            el_deg = _clamp(math.degrees(math.asin(_clamp(fz, -0.999, 0.999))), -85.0, 85.0)
            az_rad = math.radians(self._fpv_last_az_deg)
            el_rad = math.radians(el_deg)
            look_fx = math.cos(el_rad) * math.cos(az_rad)
            look_fy = math.cos(el_rad) * math.sin(az_rad)
            look_fz = math.sin(el_rad)

            cam.lookat[0] = eye_x + CAM_FPV_LOOKAHEAD_M * look_fx
            cam.lookat[1] = eye_y + CAM_FPV_LOOKAHEAD_M * look_fy
            cam.lookat[2] = eye_z + CAM_FPV_LOOKAHEAD_M * look_fz
            cam.distance = CAM_FPV_LOOKAHEAD_M
            cam.azimuth = self._fpv_last_az_deg
            cam.elevation = el_deg
            return

        # --- Mode 2/3/4: Third-person (Near / Mid / Far) with bounded zoom & flip-safe heading ---
        if st.cam_mode in CAM_TP_PRESETS:
            _, min_d, max_d, _ = CAM_TP_PRESETS[st.cam_mode]
            cur_az_deg = _wrap_deg(math.degrees(self._tp_smooth_yaw_rad) + self._tp_az_offset_deg)

            if kp8 or kp5 or kp4 or kp6:
                az_rad = math.radians(cur_az_deg)
                fwd_x, fwd_y = math.cos(az_rad), math.sin(az_rad)
                right_x, right_y = math.sin(az_rad), -math.cos(az_rad)
                fwd_dir = (1.0 if kp8 else 0.0) - (1.0 if kp5 else 0.0)
                right_dir = (1.0 if kp6 else 0.0) - (1.0 if kp4 else 0.0)
                dist_scale = max(0.45, self._tp_distance * 0.65)
                step = st.cam_move_speed_mps * dist_scale * dt_ui
                self._tp_lookat_offset[0] = _clamp(
                    self._tp_lookat_offset[0] + (fwd_dir * fwd_x + right_dir * right_x) * step, -2.5, 2.5
                )
                self._tp_lookat_offset[1] = _clamp(
                    self._tp_lookat_offset[1] + (fwd_dir * fwd_y + right_dir * right_y) * step, -2.5, 2.5
                )

            if kp_add or kp_sub:
                zoom_dir = (1.0 if kp_sub else 0.0) - (1.0 if kp_add else 0.0)
                self._tp_distance = _clamp(
                    self._tp_distance * math.exp(zoom_dir * st.cam_zoom_rate * dt_ui), min_d, max_d
                )

            if kp1 or kp3:
                yaw_dir = (1.0 if kp1 else 0.0) - (1.0 if kp3 else 0.0)
                self._tp_az_offset_deg = _wrap_deg(self._tp_az_offset_deg + yaw_dir * st.cam_rot_speed_degps * dt_ui)
                cur_az_deg = _wrap_deg(math.degrees(self._tp_smooth_yaw_rad) + self._tp_az_offset_deg)

            if kp2 or kp0:
                pitch_dir = (1.0 if kp2 else 0.0) - (1.0 if kp0 else 0.0)
                self._tp_el_deg = _clamp(self._tp_el_deg + pitch_dir * st.cam_rot_speed_degps * dt_ui, -85.0, 45.0)

            self._ensure_free_cam_type(cam)
            cam.lookat[0] = self._tp_smooth_pos[0] + self._tp_lookat_offset[0]
            cam.lookat[1] = self._tp_smooth_pos[1] + self._tp_lookat_offset[1]
            cam.lookat[2] = self._tp_smooth_pos[2] + CAM_TP_LOOKAT_Z_OFFSET
            cam.distance = self._tp_distance
            cam.azimuth = cur_az_deg
            cam.elevation = self._tp_el_deg
            return

        # --- Mode 0: Free camera (manual numpad + native mouse) ---
        if not any_cam_key:
            return

        # Moving lookat (8/4/5/6) requires FREE camera mode; release fixed/tracking lock if active.
        moving_pos = kp8 or kp5 or kp4 or kp6
        if moving_pos or cam.type == int(mujoco.mjtCamera.mjCAMERA_FIXED):
            self._ensure_free_cam_type(cam)

        # 8/5/4/6: Horizontal pan relative to current camera heading (azimuth)
        if moving_pos:
            az_rad = math.radians(float(cam.azimuth))
            fwd_x = math.cos(az_rad)
            fwd_y = math.sin(az_rad)
            right_x = math.sin(az_rad)
            right_y = -math.cos(az_rad)

            fwd_dir = (1.0 if kp8 else 0.0) - (1.0 if kp5 else 0.0)
            right_dir = (1.0 if kp6 else 0.0) - (1.0 if kp4 else 0.0)
            dist_scale = max(0.45, float(cam.distance) * 0.65)
            step = st.cam_move_speed_mps * dist_scale * dt_ui
            cam.lookat[0] += (fwd_dir * fwd_x + right_dir * right_x) * step
            cam.lookat[1] += (fwd_dir * fwd_y + right_dir * right_y) * step

        # +/-: Exponential zoom (distance)
        if kp_add or kp_sub:
            zoom_dir = (1.0 if kp_sub else 0.0) - (1.0 if kp_add else 0.0)
            cam.distance = _clamp(float(cam.distance) * math.exp(zoom_dir * st.cam_zoom_rate * dt_ui), 0.15, 25.0)

        # 1/3: Yaw left/right (azimuth); 2/0: Pitch up/down (elevation)
        if kp1 or kp3:
            yaw_dir = (1.0 if kp1 else 0.0) - (1.0 if kp3 else 0.0)
            cam.azimuth = _wrap_deg(float(cam.azimuth) + yaw_dir * st.cam_rot_speed_degps * dt_ui)
        if kp2 or kp0:
            pitch_dir = (1.0 if kp2 else 0.0) - (1.0 if kp0 else 0.0)
            cam.elevation = _clamp(float(cam.elevation) + pitch_dir * st.cam_rot_speed_degps * dt_ui, -89.0, 89.0)

    def _poll_keyboard(self, st: SlrPanelState) -> None:
        now = time.perf_counter()
        dt_ui = _clamp(now - self._last_kb_time, 0.0, 0.05)
        self._last_kb_time = now

        self._poll_numpad_camera(st, dt_ui)

        if not st.keyboard_enabled or imgui.IsAnyItemActive():
            st.jump_trigger = False
            st.climb_trigger = False
            st.kb_active_summary = ""
            return

        # Capture keyboard when Keyboard Drive is active so MuJoCo Studio single-key
        # visualization shortcuts (e.g. D=mjVIS_STATIC hiding floor/terrain, C=contacts, E=constraints)
        # do not collide with driving keys.
        imgui.SetNextFrameWantCaptureKeyboard(True)

        w = imgui.IsKeyDown(imgui.Key.W)
        s = imgui.IsKeyDown(imgui.Key.S)
        a = imgui.IsKeyDown(imgui.Key.A)
        d = imgui.IsKeyDown(imgui.Key.D)
        q = imgui.IsKeyDown(imgui.Key.Q)
        e = imgui.IsKeyDown(imgui.Key.E)
        v_pressed = imgui.IsKeyPressed(imgui.Key.V, False)
        shift = imgui.IsKeyDown(imgui.Key.LeftShift) or imgui.IsKeyDown(imgui.Key.RightShift)
        ctrl = imgui.IsKeyDown(imgui.Key.LeftCtrl) or imgui.IsKeyDown(imgui.Key.RightCtrl)
        space = imgui.IsKeyDown(imgui.Key.Space)
        c_pressed = imgui.IsKeyPressed(imgui.Key.C, False)
        r_down = imgui.IsKeyDown(imgui.Key.R)
        b_down = imgui.IsKeyDown(imgui.Key.B)
        up = imgui.IsKeyDown(imgui.Key.UpArrow)
        down = imgui.IsKeyDown(imgui.Key.DownArrow)
        left = imgui.IsKeyDown(imgui.Key.LeftArrow)
        right = imgui.IsKeyDown(imgui.Key.RightArrow)

        active_keys: list[str] = []
        if w:
            active_keys.append("W")
        if s:
            active_keys.append("S")
        if a:
            active_keys.append("A")
        if d:
            active_keys.append("D")
        if q:
            active_keys.append("Q")
        if e:
            active_keys.append("E")
        if v_pressed:
            active_keys.append("V[Roll=0]")
        if shift:
            active_keys.append("Shift")
        if ctrl:
            active_keys.append("Ctrl")
        if space:
            active_keys.append("Space[JUMP]")
        if r_down:
            active_keys.append("R[Hold Recover]")
        if b_down:
            active_keys.append("B[Mount Step]")
        if up and down:
            active_keys.append("Up+Down[Pitch=0]")
        elif up:
            active_keys.append("Up")
        elif down:
            active_keys.append("Down")
        if left and right:
            active_keys.append("Left+Right[Yaw=0]")
        elif left:
            active_keys.append("Left")
        elif right:
            active_keys.append("Right")
        st.kb_active_summary = " + ".join(active_keys)

        # Hold R to stand up from limp SAFE_STOP / DAMPING; releasing before upright returns to SAFE_STOP.
        # Allow wider roll margin (0.35 rad ~= 20 deg) so standing up with left/right wheels at
        # different terrain heights (e.g. one wheel on a curb) still hands off cleanly to STAND.
        if self._r_holding_recovery:
            if (
                st.active_mode == SLR_MODE_RECOVERY
                and st.rec_phase == SLR_REC_LQR_SETTLE
                and abs(st.pitch_rad) < 0.14
                and abs(st.roll_rad) < 0.35
            ):
                self._r_settled_s += dt_ui
            else:
                self._r_settled_s = 0.0

            if self._r_settled_s >= 0.25:
                st.target_mode = SLR_MODE_STAND
                st.chassis_follow_offset_rad = 0.0
                self._r_holding_recovery = False
                self._r_settled_s = 0.0
            elif not r_down:
                st.target_mode = SLR_MODE_SAFE_STOP
                self._r_holding_recovery = False
                self._r_settled_s = 0.0
        elif r_down and st.target_mode in (SLR_MODE_SAFE_STOP, SLR_MODE_DAMPING):
            st.demo_cycle = False
            st.target_vx_mps = 0.0
            st.target_yaw_rate_radps = 0.0
            st.target_l0_m = 0.135
            st.target_mode = SLR_MODE_RECOVERY
            self._r_holding_recovery = True
            self._r_settled_s = 0.0

        drivable = st.target_mode in (SLR_MODE_STAND, SLR_MODE_MOVE)
        st.jump_trigger = bool(space) if drivable else False
        st.climb_trigger = bool(b_down) if drivable else False
        if drivable and b_down and st.target_mode == SLR_MODE_STAND:
            st.demo_cycle = False
            st.target_mode = SLR_MODE_MOVE

        if not drivable:
            if self._kb_was_driving_vx:
                st.target_vx_mps = 0.0
                self._kb_was_driving_vx = False
            if self._kb_was_driving_vy:
                st.target_vy_mps = 0.0
                self._kb_was_driving_vy = False
            st.target_gimbal_yaw_rate_radps = 0.0
            st.target_gimbal_pitch_rate_radps = 0.0
            return

        # C: Toggle Spin (supports omnidirectional moving spin with W/S/A/D, gimbal world heading unchanged)
        if c_pressed:
            st.demo_cycle = False
            if st.chassis_mode == SLR_CHASSIS_SPIN:
                st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            else:
                st.chassis_mode = SLR_CHASSIS_SPIN
                st.gimbal_world_frame = True
                if st.target_mode == SLR_MODE_STAND:
                    st.target_mode = SLR_MODE_MOVE

        # W / S: Forward / Backward velocity along gimbal +X / -X
        if w or s:
            st.demo_cycle = False
            if st.target_mode == SLR_MODE_STAND:
                st.target_mode = SLR_MODE_MOVE
            vx_dir = (1.0 if w else 0.0) - (1.0 if s else 0.0)
            st.target_vx_mps = vx_dir * st.kb_vx_mps
            self._kb_was_driving_vx = True
        elif self._kb_was_driving_vx:
            st.target_vx_mps = 0.0
            self._kb_was_driving_vx = False

        # A / D: Left (+Y) / Right (-Y) strafing in gimbal horizontal frame (RM open-source WASD convention)
        if a or d:
            st.demo_cycle = False
            if st.target_mode == SLR_MODE_STAND:
                st.target_mode = SLR_MODE_MOVE
            vy_dir = (1.0 if a else 0.0) - (1.0 if d else 0.0)
            st.target_vy_mps = vy_dir * st.kb_vx_mps
            self._kb_was_driving_vy = True
        elif self._kb_was_driving_vy:
            st.target_vy_mps = 0.0
            self._kb_was_driving_vy = False

        # Shift / Ctrl: Increase / Decrease leg length L0 (holds on release)
        if shift or ctrl:
            st.demo_cycle = False
            l0_dir = (1.0 if shift else 0.0) - (1.0 if ctrl else 0.0)
            st.target_l0_m = _clamp(st.target_l0_m + l0_dir * st.kb_l0_rate_mps * dt_ui, 0.135, 0.200)

        # Q / E: Roll left (-X) / right (+X) (holds current roll angle on release); V: Reset Roll to 0
        if v_pressed:
            st.demo_cycle = False
            st.target_roll_rad = 0.0
        elif q or e:
            st.demo_cycle = False
            roll_dir = (1.0 if e else 0.0) - (1.0 if q else 0.0)
            st.target_roll_rad = _clamp(st.target_roll_rad + roll_dir * st.kb_roll_rate_radps * dt_ui, -0.15, 0.15)

        # Arrow Up / Down: Gimbal Pitch control + rate feedforward + chord recenter
        st.target_gimbal_pitch_rate_radps = 0.0
        if up and down:
            st.demo_cycle = False
            st.gimbal_world_frame = True
            st.target_gimbal_pitch_rad = 0.0
            self._pitch_chord_latched = True
            self._pitch_both_up_s = 0.0
        elif self._pitch_chord_latched:
            if not up and not down:
                self._pitch_both_up_s += dt_ui
                if self._pitch_both_up_s >= self._chord_release_debounce_s:
                    self._pitch_chord_latched = False
                    self._pitch_both_up_s = 0.0
            else:
                self._pitch_both_up_s = 0.0
        elif up or down:
            st.demo_cycle = False
            st.gimbal_world_frame = True
            # conventions.md: pitch negative = barrel UP, pitch positive = barrel DOWN
            pitch_dir = (1.0 if down else 0.0) - (1.0 if up else 0.0)
            st.target_gimbal_pitch_rate_radps = pitch_dir * st.kb_gpitch_rate_radps
            st.target_gimbal_pitch_rad = _clamp(
                st.target_gimbal_pitch_rad + pitch_dir * st.kb_gpitch_rate_radps * dt_ui, -0.50, 0.20
            )

        # Arrow Left / Right: Turn Gimbal Yaw (+Z left / -Z right) + rate feedforward; chassis follows gimbal
        st.target_gimbal_yaw_rate_radps = 0.0
        if left and right:
            st.demo_cycle = False
            st.gimbal_world_frame = True
            st.chassis_follow_offset_rad = 0.0
            st.target_gimbal_yaw_rad = _wrap_pi(st.yaw_rad)
            self._yaw_chord_latched = True
            self._yaw_both_up_s = 0.0
        elif self._yaw_chord_latched:
            if not left and not right:
                self._yaw_both_up_s += dt_ui
                if self._yaw_both_up_s >= self._chord_release_debounce_s:
                    self._yaw_chord_latched = False
                    self._yaw_both_up_s = 0.0
            else:
                self._yaw_both_up_s = 0.0
        elif left or right:
            st.demo_cycle = False
            st.gimbal_world_frame = True
            if st.target_mode == SLR_MODE_STAND:
                st.target_mode = SLR_MODE_MOVE
            yaw_dir = (1.0 if left else 0.0) - (1.0 if right else 0.0)
            st.target_gimbal_yaw_rate_radps = yaw_dir * st.kb_yaw_rate_radps
            st.target_gimbal_yaw_rad = _wrap_pi(st.target_gimbal_yaw_rad + yaw_dir * st.kb_yaw_rate_radps * dt_ui)

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:  # noqa: ARG002
        self.submit_hosted_gui(
            "SLR Control",
            self._build_panel,
            default_open=True,
            description="SLR closed-loop LQR/VMC/MOVE/RECOVERY controls and live telemetry",
            shape_hint=plugin.GuiShapeHint.TALL,
        )

    def _set_mode(self, st: SlrPanelState, new_mode: int) -> None:
        if st.target_mode != new_mode:
            if new_mode == SLR_MODE_MOVE or st.target_mode == SLR_MODE_MOVE:
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0
            if new_mode == SLR_MODE_RECOVERY:
                st.target_l0_m = 0.135
            st.target_mode = new_mode

    def _build_panel(self) -> None:
        st = self._state
        with st.lock:
            self._poll_keyboard(st)

            # --- 1. Mode & Safety ---
            imgui.Text("Control Mode (slr_control.dll @ 1000 Hz)")
            if imgui.RadioButton("STAND", st.target_mode == SLR_MODE_STAND):
                self._set_mode(st, SLR_MODE_STAND)
            imgui.SameLine()
            if imgui.RadioButton("MOVE", st.target_mode == SLR_MODE_MOVE):
                self._set_mode(st, SLR_MODE_MOVE)
            imgui.SameLine()
            if imgui.RadioButton("RECOVERY", st.target_mode == SLR_MODE_RECOVERY):
                self._set_mode(st, SLR_MODE_RECOVERY)

            if imgui.RadioButton("DAMPING", st.target_mode == SLR_MODE_DAMPING):
                self._set_mode(st, SLR_MODE_DAMPING)
            imgui.SameLine()
            if imgui.RadioButton("SAFE_STOP", st.target_mode == SLR_MODE_SAFE_STOP):
                self._set_mode(st, SLR_MODE_SAFE_STOP)

            if imgui.Button("Reset Home"):
                st.reset_pose = "home"
                st.reset_requested = True
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0
                st.target_roll_rad = 0.0
                st.target_gimbal_yaw_rad = 0.0
                st.target_gimbal_pitch_rad = 0.0
                st.chassis_follow_offset_rad = 0.0
                st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
                st.target_mode = SLR_MODE_STAND
            imgui.SameLine()
            _, st.demo_cycle = imgui.Checkbox("Auto Demo", st.demo_cycle)

            if st.terrain_scene:
                if imgui.Button("Spawn: Slope"):
                    st.demo_cycle = False
                    st.reset_pose = "spawn_slope"
                    st.reset_requested = True
                    st.target_vx_mps = 0.0
                    st.target_yaw_rate_radps = 0.0
                    st.target_roll_rad = 0.0
                    st.target_gimbal_yaw_rad = 0.0
                    st.target_gimbal_pitch_rad = 0.0
                    st.chassis_follow_offset_rad = 0.0
                    st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
                    st.target_mode = SLR_MODE_STAND
                imgui.SameLine()
                if imgui.Button("Spawn: Washboard"):
                    st.demo_cycle = False
                    st.reset_pose = "spawn_washboard"
                    st.reset_requested = True
                    st.target_vx_mps = 0.0
                    st.target_yaw_rate_radps = 0.0
                    st.target_roll_rad = 0.0
                    st.target_gimbal_yaw_rad = 0.0
                    st.target_gimbal_pitch_rad = 0.0
                    st.chassis_follow_offset_rad = 0.0
                    st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
                    st.target_mode = SLR_MODE_STAND
                imgui.SameLine()
                if imgui.Button("Spawn: Steps"):
                    st.demo_cycle = False
                    st.reset_pose = "spawn_steps"
                    st.reset_requested = True
                    st.target_vx_mps = 0.0
                    st.target_yaw_rate_radps = 0.0
                    st.target_roll_rad = 0.0
                    st.target_gimbal_yaw_rad = 0.0
                    st.target_gimbal_pitch_rad = 0.0
                    st.chassis_follow_offset_rad = 0.0
                    st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
                    st.target_mode = SLR_MODE_STAND

            # One-click Ground Stand-Up / Recovery Animation Triggers
            if imgui.Button("Prone Rear -> Recovery"):
                st.demo_cycle = False
                st.reset_pose = "prone_rear"
                st.reset_requested = True
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0
                st.target_l0_m = 0.135
                st.target_mode = SLR_MODE_RECOVERY
            imgui.SameLine()
            if imgui.Button("Prone Front -> Recovery"):
                st.demo_cycle = False
                st.reset_pose = "prone_front"
                st.reset_requested = True
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0
                st.target_l0_m = 0.135
                st.target_mode = SLR_MODE_RECOVERY
            if imgui.Button("Supine (Upside-Down) -> Recovery"):
                st.demo_cycle = False
                st.reset_pose = "supine"
                st.reset_requested = True
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0
                st.target_l0_m = 0.135
                st.target_mode = SLR_MODE_RECOVERY

            if st.active_mode == SLR_MODE_SAFE_STOP:
                imgui.TextColored(
                    imgui.Vec4(1.0, 0.55, 0.2, 1.0),
                    f"Limp (SAFE_STOP, fault=0x{st.fault_flags:X}) — Hold [R] to Stand Up",
                )
            elif st.fault_flags == 0:
                imgui.TextColored(imgui.Vec4(0.3, 0.9, 0.4, 1.0), f"Status: OK  (t={st.sim_time_s:.2f} s)")
            else:
                imgui.TextColored(
                    imgui.Vec4(1.0, 0.3, 0.3, 1.0),
                    f"Status: FAULT 0x{st.fault_flags:X}  (Hold [R] or Reset)",
                )

            imgui.Separator()

            # --- 2. Chassis Coordination & Keyboard Control ---
            imgui.Text("Chassis Mode & Keyboard Drive")
            if imgui.RadioButton("Follow Gimbal", st.chassis_mode == SLR_CHASSIS_FOLLOW_GIMBAL):
                st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
                st.gimbal_world_frame = True
            imgui.SameLine()
            if imgui.RadioButton("Spin (C)", st.chassis_mode == SLR_CHASSIS_SPIN):
                st.chassis_mode = SLR_CHASSIS_SPIN
                st.gimbal_world_frame = True
                if st.target_mode == SLR_MODE_STAND:
                    st.target_mode = SLR_MODE_MOVE
            imgui.SameLine()
            if imgui.RadioButton("Independent", st.chassis_mode == SLR_CHASSIS_INDEPENDENT):
                st.chassis_mode = SLR_CHASSIS_INDEPENDENT

            _, st.keyboard_enabled = imgui.Checkbox("Keyboard Drive (WASD/C/Space/Arrows)", st.keyboard_enabled)
            if st.keyboard_enabled:
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "WASD: Move/Strafe | Arrows: Turn/Pitch | C: Spin | Space: Jump",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Shift/Ctrl: L0 +/- | Q/E: Roll | V: Roll=0",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Up+Down / Left+Right: Recenter Pitch / Gimbal Yaw",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Hold R: Stand Up | Hold B + W: Climb Step (Release -> Cancel)",
                )
                if st.kb_active_summary:
                    imgui.TextColored(imgui.Vec4(1.0, 0.85, 0.3, 1.0), f"Keys: {st.kb_active_summary}")
                _, st.kb_vx_mps = imgui.SliderFloat("KB Speed [m/s]", st.kb_vx_mps, 0.40, 2.20, "%.2f")
                _, st.kb_yaw_rate_radps = imgui.SliderFloat("KB Yaw [rad/s]", st.kb_yaw_rate_radps, 0.50, 4.00, "%.2f")

            _, st.numpad_camera_enabled = imgui.Checkbox("Numpad Camera (* / 8456 / +- / 1230)", st.numpad_camera_enabled)
            if st.numpad_camera_enabled:
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    f"View [Num *]: {CAM_MODE_LABELS[st.cam_mode]}",
                )
                if imgui.RadioButton("Free", st.cam_mode == CAM_MODE_FREE):
                    self._set_cam_mode(st, CAM_MODE_FREE)
                imgui.SameLine()
                if imgui.RadioButton("FPV", st.cam_mode == CAM_MODE_FPV):
                    self._set_cam_mode(st, CAM_MODE_FPV)
                imgui.SameLine()
                if imgui.RadioButton("3rd-N", st.cam_mode == CAM_MODE_TP_NEAR):
                    self._set_cam_mode(st, CAM_MODE_TP_NEAR)
                imgui.SameLine()
                if imgui.RadioButton("3rd-M", st.cam_mode == CAM_MODE_TP_MID):
                    self._set_cam_mode(st, CAM_MODE_TP_MID)
                imgui.SameLine()
                if imgui.RadioButton("3rd-F", st.cam_mode == CAM_MODE_TP_FAR):
                    self._set_cam_mode(st, CAM_MODE_TP_FAR)
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Num *: Cycle/Reset | 8/5/4/6: Move | +/-: Zoom | 1/3/2/0: Dir",
                )
                if st.cam_active_summary:
                    imgui.TextColored(imgui.Vec4(1.0, 0.85, 0.3, 1.0), f"Cam: {st.cam_active_summary}")

            _, st.target_vx_mps = imgui.SliderFloat("Vx [m/s]", st.target_vx_mps, -2.20, 2.20, "%+.2f")
            _, st.target_vy_mps = imgui.SliderFloat("Vy [m/s]", st.target_vy_mps, -2.20, 2.20, "%+.2f")
            if st.chassis_mode == SLR_CHASSIS_SPIN:
                _, st.spin_rate_radps = imgui.SliderFloat(
                    "Spin Rate [rad/s]", st.spin_rate_radps, -5.00, 5.00, "%+.2f"
                )
            elif st.chassis_mode == SLR_CHASSIS_INDEPENDENT:
                _, st.target_yaw_rate_radps = imgui.SliderFloat(
                    "Yaw Rate [rad/s]", st.target_yaw_rate_radps, -4.50, 4.50, "%+.2f"
                )
            if imgui.Button("Stop (Vx=0, Vy=0, Wz=0)"):
                st.target_vx_mps = 0.0
                st.target_vy_mps = 0.0
                st.target_yaw_rate_radps = 0.0
                if st.chassis_mode == SLR_CHASSIS_SPIN:
                    st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL

            imgui.Separator()

            # --- 3. Posture & Gimbal Targets (SI units) ---
            imgui.Text("Posture & Gimbal Targets (SI)")
            _, st.target_l0_m = imgui.SliderFloat("Leg L0 [m]", st.target_l0_m, 0.135, 0.200, "%.3f")
            if imgui.Button("Low 0.145"):
                st.demo_cycle = False
                st.target_l0_m = 0.145
            imgui.SameLine()
            if imgui.Button("Mid 0.175"):
                st.demo_cycle = False
                st.target_l0_m = 0.175
            imgui.SameLine()
            if imgui.Button("High 0.195"):
                st.demo_cycle = False
                st.target_l0_m = 0.195

            _, st.target_roll_rad = imgui.SliderFloat("Roll [rad]", st.target_roll_rad, -0.15, 0.15, "%+.3f")
            if imgui.Button("Zero Roll"):
                st.target_roll_rad = 0.0

            _, st.gimbal_world_frame = imgui.Checkbox("World-Frame Gimbal Stab", st.gimbal_world_frame)
            _, st.target_gimbal_yaw_rad = imgui.SliderFloat(
                "Gimbal Yaw [rad]", st.target_gimbal_yaw_rad, -3.14, 3.14, "%+.2f"
            )
            _, st.target_gimbal_pitch_rad = imgui.SliderFloat(
                "Gimbal Pitch [rad]", st.target_gimbal_pitch_rad, -0.50, 0.20, "%+.2f"
            )

            imgui.Separator()

            # --- 4. Disturbance & Sim2Real Delay ---
            imgui.Text("Disturbance & Sim2Real")
            _, st.push_force_n = imgui.SliderFloat("Push Force [N]", st.push_force_n, 5.0, 30.0, "%.1f")
            if imgui.Button("Push +X (0.1s)"):
                st.push_sign = 1.0
                st.push_steps_remaining = 100
            imgui.SameLine()
            if imgui.Button("Push -X (0.1s)"):
                st.push_sign = -1.0
                st.push_steps_remaining = 100

            _, st.delay_ms = imgui.SliderInt("CAN Delay [ms]", st.delay_ms, 0, 5, "%d")
            _, st.power_limit_w = imgui.SliderFloat(
                "Power Limit [W] (0=Off)", st.power_limit_w, 0.0, 150.0, "%.0f"
            )

            imgui.Separator()

            # --- 5. Live Telemetry ---
            imgui.Text("Live Telemetry")
            if st.active_mode == SLR_MODE_RECOVERY:
                phase_str = RECOVERY_PHASE_NAMES.get(st.rec_phase, "UNKNOWN")
                imgui.TextColored(imgui.Vec4(0.3, 0.8, 1.0, 1.0), f"Recovery Phase: {phase_str}")
            if st.jump_phase != SLR_JUMP_IDLE:
                j_str = JUMP_PHASE_NAMES.get(st.jump_phase, "UNKNOWN")
                imgui.TextColored(imgui.Vec4(1.0, 0.75, 0.2, 1.0), f"Jump Phase: {j_str}")
            if st.climb_phase != SLR_CLIMB_IDLE:
                c_str = CLIMB_PHASE_NAMES.get(st.climb_phase, "UNKNOWN")
                imgui.TextColored(imgui.Vec4(0.4, 0.95, 0.75, 1.0), f"Climb Phase: {c_str}")
            imgui.Text(f"Pitch: {st.pitch_rad:+.4f} rad   Roll: {st.roll_rad:+.4f} (Bank {st.roll_bank_rad:+.3f})")
            imgui.Text(f"Yaw  : {st.yaw_rad:+.4f} rad   dX: {st.dx_start_mm:+.1f} mm")
            imgui.Text(f"Chassis: {CHASSIS_MODE_NAMES.get(st.chassis_mode, '?')}  RelYaw: {st.gimbal_rel_yaw_rad:+.3f} rad")
            imgui.Text(f"Gimbal World Y/P: {st.gimbal_yaw_world_rad:+.3f} / {st.gimbal_pitch_world_rad:+.3f} rad")
            imgui.Text(f"Vx_est: {st.vx_est_mps:+.3f} m/s   SlopeFF: {st.slope_tau_ff_nm:+.3f} Nm")
            if st.power_limit_w > 0.0:
                p_ratio = min(1.0, max(0.0, st.est_chassis_power_w / st.power_limit_w))
                imgui.ProgressBar(
                    p_ratio,
                    overlay=f"Power {st.est_chassis_power_w:.1f}/{st.power_limit_w:.0f} W (s={st.power_scale:.2f})",
                )
            else:
                imgui.Text(f"Est Power: {st.est_chassis_power_w:.1f} W (Unlimited)")
            imgui.Text(f"Airborne: {'YES' if st.airborne else 'NO'}   Fn L/R: {st.fn_left_n:.1f} / {st.fn_right_n:.1f} N")
            imgui.Text(f"L0 L/R: {st.l0_left_mm:.1f} / {st.l0_right_mm:.1f} mm")

            res_col = (
                imgui.Vec4(0.3, 0.9, 0.4, 1.0) if st.max_loop_res_mm < 0.5 else imgui.Vec4(1.0, 0.3, 0.3, 1.0)
            )
            imgui.TextColored(res_col, f"Max Loop Residual: {st.max_loop_res_mm:.3f} mm")

            imgui.ProgressBar(min(1.0, max(0.0, st.hip_crank_sat)), overlay=f"Hip/Crank {st.hip_crank_sat*100:.0f}%")
            imgui.ProgressBar(min(1.0, max(0.0, st.wheel_sat)), overlay=f"Wheel {st.wheel_sat*100:.0f}%")

            imgui.Separator()

            # --- 6. 1000 Hz CSV Data Recording ---
            imgui.Text("Data Recording (1000 Hz CSV)")
            if not st.recording:
                if imgui.Button("Start Recording"):
                    st.recording = True
                    st.rec_samples = 0
            else:
                if imgui.Button("Stop & Save CSV"):
                    st.recording = False
                imgui.SameLine()
                imgui.TextColored(
                    imgui.Vec4(1.0, 0.35, 0.25, 1.0),
                    f"REC ({st.rec_samples / 1000.0:.2f} s, {st.rec_samples} pts)",
                )
            if st.rec_last_file:
                imgui.Text(f"Saved: {st.rec_last_file}")
