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

from mujoco.studio import messages
from mujoco.studio import plugin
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


@dataclasses.dataclass
class SlrPanelState:
    """Thread-safe shared state between the 1000 Hz sim loop and Studio UI thread."""

    lock: threading.Lock = dataclasses.field(default_factory=threading.Lock)

    # User controls (UI -> Sim)
    target_mode: int = SLR_MODE_STAND
    chassis_mode: int = SLR_CHASSIS_FOLLOW_GIMBAL
    target_vx_mps: float = 0.0
    target_yaw_rate_radps: float = 0.0
    spin_rate_radps: float = 3.50
    target_l0_m: float = 0.175
    target_roll_rad: float = 0.0
    target_gimbal_yaw_rad: float = 0.0
    target_gimbal_pitch_rad: float = 0.0
    chassis_follow_offset_rad: float = 0.0
    gimbal_world_frame: bool = True
    jump_trigger: bool = False
    climb_trigger: bool = False
    keyboard_enabled: bool = True
    kb_vx_mps: float = 1.20
    kb_yaw_rate_radps: float = 2.40
    kb_gpitch_rate_radps: float = 1.20
    kb_l0_rate_mps: float = 0.12
    kb_roll_rate_radps: float = 0.35
    kb_active_summary: str = ""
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
    slope_tau_ff_nm: float = 0.0
    fault_flags: int = 0
    pitch_rad: float = 0.0
    roll_rad: float = 0.0
    yaw_rad: float = 0.0
    gimbal_yaw_world_rad: float = 0.0
    gimbal_pitch_world_rad: float = 0.0
    gimbal_rel_yaw_rad: float = 0.0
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
        # Chord-release asynchrony filter states for opposing arrow pairs (Up/Down, Left/Right)
        self._pitch_chord_latched = False
        self._pitch_both_up_s = 0.0
        self._yaw_chord_latched = False
        self._yaw_both_up_s = 0.0
        self._chord_release_debounce_s = 0.12
        # Hold-R dead-man's switch for recovery (release before upright -> back to limp SAFE_STOP)
        self._r_holding_recovery = False
        self._r_settled_s = 0.0

    def _poll_keyboard(self, st: SlrPanelState) -> None:
        now = time.perf_counter()
        dt_ui = _clamp(now - self._last_kb_time, 0.0, 0.05)
        self._last_kb_time = now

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

        # Hold R to stand up from limp SAFE_STOP / DAMPING; releasing before upright returns to SAFE_STOP
        if self._r_holding_recovery:
            if (
                st.active_mode == SLR_MODE_RECOVERY
                and st.rec_phase == SLR_REC_LQR_SETTLE
                and abs(st.pitch_rad) < 0.08
                and abs(st.roll_rad) < 0.08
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
            return

        # C: Toggle Spin (supports moving spin with W/S, gimbal world heading unchanged)
        if c_pressed:
            st.demo_cycle = False
            if st.chassis_mode == SLR_CHASSIS_SPIN:
                st.chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            else:
                st.chassis_mode = SLR_CHASSIS_SPIN
                st.gimbal_world_frame = True
                if st.target_mode == SLR_MODE_STAND:
                    st.target_mode = SLR_MODE_MOVE

        # W / S: Forward / Backward velocity along gimbal/driving heading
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

        # A / D: Turn gimbal first in world frame (+Z left / -Z right); chassis follows gimbal
        if a or d:
            st.demo_cycle = False
            st.gimbal_world_frame = True
            if st.target_mode == SLR_MODE_STAND:
                st.target_mode = SLR_MODE_MOVE
            turn_dir = (1.0 if a else 0.0) - (1.0 if d else 0.0)
            st.target_gimbal_yaw_rad = _wrap_pi(st.target_gimbal_yaw_rad + turn_dir * st.kb_yaw_rate_radps * dt_ui)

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

        # Arrow Up / Down: Gimbal Pitch control + simultaneous chord recenter + release asynchrony filter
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
            st.target_gimbal_pitch_rad = _clamp(
                st.target_gimbal_pitch_rad + pitch_dir * st.kb_gpitch_rate_radps * dt_ui, -0.50, 0.20
            )

        # Arrow Left / Right: Free-look Gimbal Yaw (chassis does NOT follow) + chord recenter + release filter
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
            yaw_delta = ((1.0 if left else 0.0) - (1.0 if right else 0.0)) * st.kb_yaw_rate_radps * dt_ui
            st.target_gimbal_yaw_rad = _wrap_pi(st.target_gimbal_yaw_rad + yaw_delta)
            st.chassis_follow_offset_rad = _wrap_pi(st.chassis_follow_offset_rad + yaw_delta)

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
                    "W/S: Move | A/D: Turn Gimbal | C: Spin | Space: Jump",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Shift/Ctrl: L0 +/- | Q/E: Roll | V: Roll=0",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Arrows: Free Gimbal | Up+Down / Left+Right: Recenter",
                )
                imgui.TextColored(
                    imgui.Vec4(0.65, 0.85, 1.0, 1.0),
                    "Hold R: Stand Up | Hold B + W: Mount Step (Release -> Stand)",
                )
                if st.kb_active_summary:
                    imgui.TextColored(imgui.Vec4(1.0, 0.85, 0.3, 1.0), f"Keys: {st.kb_active_summary}")
                _, st.kb_vx_mps = imgui.SliderFloat("KB Speed [m/s]", st.kb_vx_mps, 0.40, 2.20, "%.2f")
                _, st.kb_yaw_rate_radps = imgui.SliderFloat("KB Yaw [rad/s]", st.kb_yaw_rate_radps, 0.50, 4.00, "%.2f")

            _, st.target_vx_mps = imgui.SliderFloat("Vx [m/s]", st.target_vx_mps, -2.20, 2.20, "%+.2f")
            if st.chassis_mode == SLR_CHASSIS_SPIN:
                _, st.spin_rate_radps = imgui.SliderFloat(
                    "Spin Rate [rad/s]", st.spin_rate_radps, -5.00, 5.00, "%+.2f"
                )
            elif st.chassis_mode == SLR_CHASSIS_INDEPENDENT:
                _, st.target_yaw_rate_radps = imgui.SliderFloat(
                    "Yaw Rate [rad/s]", st.target_yaw_rate_radps, -4.50, 4.50, "%+.2f"
                )
            if imgui.Button("Stop (Vx=0, Wz=0)"):
                st.target_vx_mps = 0.0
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
