"""
Custom MuJoCo Studio 4.2.0 ViewerPlugin Side Panel for SLR Closed-Loop Control.

Provides real-time interactive sliders for STAND / MOVE / RECOVERY modes,
one-click prone-to-stand recovery animation presets, push-impulse buttons,
CAN delay injection, and live telemetry hosted directly inside MuJoCo Studio.
"""

from __future__ import annotations

import dataclasses
import threading

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.dear_imgui import dear_imgui as imgui

from slr_bridge import (
    RECOVERY_PHASE_NAMES,
    SLR_MODE_DAMPING,
    SLR_MODE_MOVE,
    SLR_MODE_RECOVERY,
    SLR_MODE_SAFE_STOP,
    SLR_MODE_STAND,
    SLR_REC_IDLE,
)


@dataclasses.dataclass
class SlrPanelState:
    """Thread-safe shared state between the 1000 Hz sim loop and Studio UI thread."""

    lock: threading.Lock = dataclasses.field(default_factory=threading.Lock)

    # User controls (UI -> Sim)
    target_mode: int = SLR_MODE_STAND
    target_vx_mps: float = 0.0
    target_yaw_rate_radps: float = 0.0
    target_l0_m: float = 0.175
    target_roll_rad: float = 0.0
    target_gimbal_yaw_rad: float = 0.0
    target_gimbal_pitch_rad: float = 0.0
    gimbal_world_frame: bool = True
    demo_cycle: bool = False
    delay_ms: int = 0
    push_force_n: float = 15.0
    push_steps_remaining: int = 0
    push_sign: float = 1.0
    reset_requested: bool = False
    reset_pose: str = "home"  # "home" | "prone_rear" | "prone_front" | "supine"

    # Live telemetry (Sim -> UI)
    sim_time_s: float = 0.0
    active_mode: int = SLR_MODE_SAFE_STOP
    rec_phase: int = SLR_REC_IDLE
    fault_flags: int = 0
    pitch_rad: float = 0.0
    roll_rad: float = 0.0
    yaw_rad: float = 0.0
    gimbal_yaw_world_rad: float = 0.0
    gimbal_pitch_world_rad: float = 0.0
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
                st.target_mode = SLR_MODE_STAND
            imgui.SameLine()
            _, st.demo_cycle = imgui.Checkbox("Auto Demo", st.demo_cycle)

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

            if st.fault_flags == 0:
                imgui.TextColored(imgui.Vec4(0.3, 0.9, 0.4, 1.0), f"Status: OK  (t={st.sim_time_s:.2f} s)")
            else:
                imgui.TextColored(
                    imgui.Vec4(1.0, 0.3, 0.3, 1.0),
                    f"Status: FAULT 0x{st.fault_flags:X}  (click Reset)",
                )

            imgui.Separator()

            # --- 2. Locomotion Targets (SLR_MODE_MOVE) ---
            imgui.Text("Locomotion Targets (SI)")
            _, st.target_vx_mps = imgui.SliderFloat("Vx [m/s]", st.target_vx_mps, -1.50, 1.50, "%+.2f")
            _, st.target_yaw_rate_radps = imgui.SliderFloat(
                "Yaw Rate [rad/s]", st.target_yaw_rate_radps, -3.00, 3.00, "%+.2f"
            )
            if imgui.Button("Stop (Vx=0, Wz=0)"):
                st.target_vx_mps = 0.0
                st.target_yaw_rate_radps = 0.0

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
            imgui.Text(f"Pitch: {st.pitch_rad:+.4f} rad   Roll: {st.roll_rad:+.4f} rad")
            imgui.Text(f"Yaw  : {st.yaw_rad:+.4f} rad   dX: {st.dx_start_mm:+.1f} mm")
            imgui.Text(f"Gimbal World Y/P: {st.gimbal_yaw_world_rad:+.3f} / {st.gimbal_pitch_world_rad:+.3f} rad")
            imgui.Text(f"Vx_est: {st.vx_est_mps:+.3f} m/s   Airborne: {'YES' if st.airborne else 'NO'}")
            imgui.Text(f"Fn L/R: {st.fn_left_n:.1f} / {st.fn_right_n:.1f} N")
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
