"""
Visual Full Test Suite Runner — MuJoCo Studio 4.2.0 (3rd-Person Mid Camera).

Opens the MuJoCo Studio 4.2.0 UI locked in Third-Person Mid camera (`3rd Mid`) and
immediately runs the complete 34-scenario SLR verification suite sequentially in real time.

Usage:
  python software/slr_sim/run_visual_test_suite.py
  python software/slr_sim/run_visual_test_suite.py --speed 2.0
  python software/slr_sim/run_visual_test_suite.py --scenario terrain
  python software/slr_sim/run_visual_test_suite.py --scenario stand,jump_forward,terrain_curb_120mm
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
from mujoco.studio import app as studio_app
from mujoco.studio import launch_passive
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import viewer_protocol as vp
from mujoco.studio.dear_imgui import dear_imgui as imgui

from run_viewer import _find_free_port, _open_app_when_ready
from slr_bridge import (
    CLIMB_PHASE_NAMES,
    JUMP_PHASE_NAMES,
    RECOVERY_PHASE_NAMES,
    SLR_CLIMB_IDLE,
    SLR_JUMP_IDLE,
    SLR_MODE_BENCH_VMC,
    SLR_MODE_DAMPING,
    SLR_MODE_MOVE,
    SLR_MODE_RECOVERY,
    SLR_MODE_SAFE_STOP,
    SLR_MODE_STAND,
    TORQUE_LIMITS_NM,
)

MODE_NAMES = {
    SLR_MODE_SAFE_STOP: "SAFE_STOP",
    SLR_MODE_DAMPING: "DAMPING",
    SLR_MODE_BENCH_VMC: "BENCH_VMC",
    SLR_MODE_STAND: "STAND",
    SLR_MODE_MOVE: "MOVE",
    SLR_MODE_RECOVERY: "RECOVERY",
}
from studio_panel import (
    CAM_MODE_FREE,
    CAM_MODE_LABELS,
    CAM_MODE_TP_FAR,
    CAM_MODE_TP_MID,
    CAM_MODE_TP_NEAR,
    CAM_TP_LOOKAT_Z_OFFSET,
    CAM_TP_PRESETS,
    _clamp,
    _wrap_deg,
    _wrap_pi,
)
from verify_headless import (
    ALL_SCENARIOS,
    RESULTS_DIR,
    SCENE_XML,
    TERRAIN_SCENE_XML,
    load_bump_model,
    run_scenario,
)


@dataclasses.dataclass
class SuiteUIState:
    """Thread-safe shared state between the sequential test runner and Studio UI plugin."""

    lock: threading.Lock = dataclasses.field(default_factory=threading.Lock)

    # Suite progress
    total_scenarios: int = 0
    current_index: int = 0
    current_scenario: str = "Initializing..."
    current_t_s: float = 0.0
    current_duration_s: float = 1.0
    suite_finished: bool = False
    pass_count: int = 0
    fail_count: int = 0
    skip_count: int = 0
    results: list[tuple[str, str, str]] = dataclasses.field(default_factory=list)

    # Playback controls (UI -> Runner)
    paused: bool = False
    speed_scale: float = 1.0  # 0.0 = Max (unthrottled)
    skip_requested: bool = False
    replay_requested: bool = False
    restart_suite_requested: bool = False

    # Camera controls — default locked to 3rd-Person Mid ("3rd Mid")
    cam_mode: int = CAM_MODE_TP_MID
    cam_snap_requested: bool = True

    # Live robot pose & telemetry (Runner -> UI)
    base_pos: tuple[float, float, float] = (0.0, 0.0, 0.25)
    yaw_rad: float = 0.0
    pitch_rad: float = 0.0
    roll_rad: float = 0.0
    active_mode: int = 0
    rec_phase: int = 0
    jump_phase: int = 0
    climb_phase: int = 0
    fault_flags: int = 0
    vx_est_mps: float = 0.0
    l0_left_mm: float = 175.0
    l0_right_mm: float = 175.0
    max_loop_res_mm: float = 0.0
    hip_crank_sat: float = 0.0
    wheel_sat: float = 0.0
    est_power_w: float = 0.0
    power_scale: float = 1.0
    airborne: bool = False


class SlrVisualSuitePlugin(plugin.ViewerPlugin):
    """MuJoCo Studio 4.2.0 plugin with default 3rd-Person Mid camera & live test dashboard."""

    def __init__(self, state: SuiteUIState) -> None:
        self._state = state
        self._tp_smooth_pos = [0.0, 0.0, 0.25]
        self._tp_smooth_yaw_rad = 0.0
        self._tp_az_offset_deg = 25.0  # Slight 3/4 rear-side angle for clearest leg/wheel view
        self._tp_el_deg = CAM_TP_PRESETS[CAM_MODE_TP_MID][3]
        self._tp_dist_m = CAM_TP_PRESETS[CAM_MODE_TP_MID][0]
        self._last_ui_time = time.perf_counter()

    def _ensure_free_cam_type(self, cam: mujoco.MjvCamera) -> None:
        if cam.type != int(mujoco.mjtCamera.mjCAMERA_FREE):
            cam.type = int(mujoco.mjtCamera.mjCAMERA_FREE)
            cam.fixedcamid = -1
            cam.trackbodyid = -1
            if self._viewer is not None:
                self._viewer.camera_index = vp.ux.TUMBLE_CAMERA_IDX

    def _apply_cam_preset(self, mode: int, snap: bool = False) -> None:
        self._state.cam_mode = mode
        if mode in CAM_TP_PRESETS:
            dist, _, _, el_deg = CAM_TP_PRESETS[mode]
            self._tp_dist_m = dist
            self._tp_el_deg = el_deg
            if snap:
                self._state.cam_snap_requested = True

    def _update_camera(self, st: SuiteUIState, dt_ui: float) -> None:
        if self._viewer is None:
            return
        cam = self.viewer.camera
        if cam is None:
            return

        if st.cam_snap_requested:
            self._tp_smooth_pos = [st.base_pos[0], st.base_pos[1], st.base_pos[2]]
            if abs(st.pitch_rad) < 0.70 and abs(st.roll_rad) < 0.70:
                self._tp_smooth_yaw_rad = st.yaw_rad
            else:
                self._tp_smooth_yaw_rad = 0.0
            st.cam_snap_requested = False

        if st.cam_mode == CAM_MODE_FREE:
            return

        # Flip-safe exponential smoothing for position & yaw
        alpha_p = 1.0 - math.exp(-dt_ui / 0.06) if dt_ui > 0.0 else 1.0
        for idx in range(3):
            self._tp_smooth_pos[idx] += alpha_p * (st.base_pos[idx] - self._tp_smooth_pos[idx])

        # Only track yaw when chassis is roughly upright (prevents spinning camera during supine flips)
        if abs(st.pitch_rad) < 0.70 and abs(st.roll_rad) < 0.70:
            alpha_y = 1.0 - math.exp(-dt_ui / 0.25) if dt_ui > 0.0 else 1.0
            dy = _wrap_pi(st.yaw_rad - self._tp_smooth_yaw_rad)
            self._tp_smooth_yaw_rad = _wrap_pi(self._tp_smooth_yaw_rad + alpha_y * dy)

        if st.cam_mode in CAM_TP_PRESETS:
            _, min_d, max_d, _ = CAM_TP_PRESETS[st.cam_mode]
            self._tp_dist_m = _clamp(self._tp_dist_m, min_d, max_d)
            self._ensure_free_cam_type(cam)
            cam.lookat[0] = self._tp_smooth_pos[0]
            cam.lookat[1] = self._tp_smooth_pos[1]
            cam.lookat[2] = self._tp_smooth_pos[2] + CAM_TP_LOOKAT_Z_OFFSET
            cam.distance = self._tp_dist_m
            cam.azimuth = _wrap_deg(math.degrees(self._tp_smooth_yaw_rad) + self._tp_az_offset_deg)
            cam.elevation = self._tp_el_deg

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:  # noqa: ARG002
        self.submit_hosted_gui(
            "SLR Full Test Suite",
            self._draw_panel,
            default_open=True,
            description="Automated 34-scenario SLR test suite in 3rd-Person Mid camera",
            shape_hint=plugin.GuiShapeHint.TALL,
        )

    def _draw_panel(self) -> None:
        now = time.perf_counter()
        dt_ui = _clamp(now - self._last_ui_time, 0.0, 0.05)
        self._last_ui_time = now

        with self._state.lock:
            st = self._state
            self._update_camera(st, dt_ui)

            # --- Header & Suite Progress ---
            if st.suite_finished:
                header_col = (
                    imgui.Vec4(0.3, 0.95, 0.45, 1.0)
                    if st.fail_count == 0
                    else imgui.Vec4(1.0, 0.35, 0.35, 1.0)
                )
                imgui.TextColored(
                    header_col,
                    f"SUITE FINISHED: {st.pass_count} PASS / {st.fail_count} FAIL / {st.skip_count} SKIP",
                )
            else:
                imgui.TextColored(
                    imgui.Vec4(0.35, 0.85, 1.0, 1.0),
                    f"Running [{st.current_index}/{st.total_scenarios}]: {st.current_scenario}",
                )

            overall_frac = (
                (st.pass_count + st.fail_count + st.skip_count) / max(1, st.total_scenarios)
            )
            imgui.ProgressBar(
                overall_frac,
                overlay=f"Suite {st.pass_count + st.fail_count + st.skip_count}/{st.total_scenarios} "
                f"(P:{st.pass_count} F:{st.fail_count})",
            )

            scen_frac = _clamp(st.current_t_s / max(0.01, st.current_duration_s), 0.0, 1.0)
            imgui.ProgressBar(
                scen_frac,
                overlay=f"Scenario {st.current_t_s:.2f} / {st.current_duration_s:.2f} s",
            )

            imgui.Separator()

            # --- Playback Controls ---
            if imgui.Button("Resume" if st.paused else "Pause"):
                st.paused = not st.paused
            imgui.SameLine()
            if imgui.Button("Skip"):
                st.skip_requested = True
            imgui.SameLine()
            if imgui.Button("Replay"):
                st.replay_requested = True
            imgui.SameLine()
            if imgui.Button("Restart All"):
                st.restart_suite_requested = True
                st.skip_requested = True

            imgui.Text("Playback Speed:")
            for label, spd in (("0.5x", 0.5), ("1x", 1.0), ("2x", 2.0), ("4x", 4.0), ("Max", 0.0)):
                if imgui.RadioButton(label, abs(st.speed_scale - spd) < 1e-6):
                    st.speed_scale = spd
                imgui.SameLine()
            imgui.NewLine()

            imgui.Separator()

            # --- Camera Controls (Default: 3rd Mid) ---
            imgui.Text(f"Camera View: {CAM_MODE_LABELS.get(st.cam_mode, 'Custom')}")
            for mode_id, lbl in (
                (CAM_MODE_TP_NEAR, "3rd Near"),
                (CAM_MODE_TP_MID, "3rd Mid"),
                (CAM_MODE_TP_FAR, "3rd Far"),
                (CAM_MODE_FREE, "Free"),
            ):
                if imgui.RadioButton(lbl, st.cam_mode == mode_id):
                    self._apply_cam_preset(mode_id, snap=True)
                imgui.SameLine()
            imgui.NewLine()

            if st.cam_mode in CAM_TP_PRESETS:
                _, self._tp_az_offset_deg = imgui.SliderFloat(
                    "Cam Az Offset [deg]", self._tp_az_offset_deg, -180.0, 180.0, "%+.0f"
                )
                _, self._tp_el_deg = imgui.SliderFloat(
                    "Cam Elevation [deg]", self._tp_el_deg, -65.0, -5.0, "%+.0f"
                )
                _, min_d, max_d, _ = CAM_TP_PRESETS[st.cam_mode]
                _, self._tp_dist_m = imgui.SliderFloat(
                    "Cam Distance [m]", self._tp_dist_m, min_d, max_d, "%.2f"
                )

            imgui.Separator()

            # --- Live Telemetry ---
            mode_str = MODE_NAMES.get(st.active_mode, str(st.active_mode))
            imgui.Text(f"Mode: {mode_str}   Fault: 0x{st.fault_flags:X}")
            if st.active_mode == SLR_MODE_RECOVERY:
                imgui.TextColored(
                    imgui.Vec4(0.3, 0.85, 1.0, 1.0),
                    f"Recovery: {RECOVERY_PHASE_NAMES.get(st.rec_phase, '?')}",
                )
            if st.jump_phase != SLR_JUMP_IDLE:
                imgui.TextColored(
                    imgui.Vec4(1.0, 0.78, 0.2, 1.0),
                    f"Jump: {JUMP_PHASE_NAMES.get(st.jump_phase, '?')}",
                )
            if st.climb_phase != SLR_CLIMB_IDLE:
                imgui.TextColored(
                    imgui.Vec4(0.4, 0.95, 0.75, 1.0),
                    f"Climb: {CLIMB_PHASE_NAMES.get(st.climb_phase, '?')}",
                )

            imgui.Text(f"Pitch: {st.pitch_rad:+.3f} rad   Roll: {st.roll_rad:+.3f} rad")
            imgui.Text(f"Vx_est: {st.vx_est_mps:+.2f} m/s   Airborne: {'YES' if st.airborne else 'NO'}")
            imgui.Text(f"L0 L/R: {st.l0_left_mm:.1f} / {st.l0_right_mm:.1f} mm")
            imgui.Text(f"Power: {st.est_power_w:.1f} W (scale={st.power_scale:.2f})")

            res_col = (
                imgui.Vec4(0.3, 0.9, 0.4, 1.0)
                if st.max_loop_res_mm < 0.8
                else imgui.Vec4(1.0, 0.45, 0.25, 1.0)
            )
            imgui.TextColored(res_col, f"Loop Residual: {st.max_loop_res_mm:.3f} mm")
            imgui.ProgressBar(_clamp(st.hip_crank_sat, 0.0, 1.0), overlay=f"Hip/Crank {st.hip_crank_sat*100:.0f}%")
            imgui.ProgressBar(_clamp(st.wheel_sat, 0.0, 1.0), overlay=f"Wheel {st.wheel_sat*100:.0f}%")

            imgui.Separator()

            # --- Completed Scenario Results ---
            imgui.Text("Completed Scenarios:")
            for name, status, summary in reversed(st.results):
                if status == "PASS":
                    col = imgui.Vec4(0.3, 0.92, 0.42, 1.0)
                elif status == "SKIP":
                    col = imgui.Vec4(0.75, 0.75, 0.75, 1.0)
                else:
                    col = imgui.Vec4(1.0, 0.35, 0.35, 1.0)
                imgui.TextColored(col, f"[{status}] {name}")
                if summary:
                    imgui.SameLine()
                    imgui.Text(summary)


def resolve_scenarios(arg_str: str) -> list[str]:
    key = arg_str.strip()
    if key == "all":
        return list(ALL_SCENARIOS)
    if key == "terrain":
        return [s for s in ALL_SCENARIOS if s.startswith("terrain_")]
    if key == "recovery":
        return [s for s in ALL_SCENARIOS if s.startswith("recovery_") or s == "fallen_limp_hold_r"]
    if key == "flat":
        return [s for s in ALL_SCENARIOS if not s.startswith("terrain_")]
    names = [part.strip() for part in key.split(",") if part.strip()]
    unknown = [n for n in names if n not in ALL_SCENARIOS]
    if unknown:
        raise ValueError(f"Unknown scenario(s): {unknown}. Valid: {ALL_SCENARIOS}")
    return names


def main() -> int:
    parser = argparse.ArgumentParser(
        description="SLR Visual Full Test Suite in MuJoCo Studio 4.2.0 (default 3rd-Person Mid camera)"
    )
    parser.add_argument(
        "--scenario",
        default="all",
        help="all | terrain | recovery | flat | comma-separated scenario names (default: all)",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=1.0,
        help="Playback speed multiplier (1.0=real-time, 2.0=2x, 0.0=max unthrottled)",
    )
    parser.add_argument(
        "--save-plots",
        action="store_true",
        help="Also save 4-panel PNG plots for each scenario into software/slr_sim/results/",
    )
    parser.add_argument(
        "--gfx",
        choices=["web", "webgl", "native"],
        default="web",
        help="MuJoCo Studio graphics backend (default: web)",
    )
    parser.add_argument(
        "--browser-mode",
        choices=["app", "default", "none"],
        default="app",
        help="Browser launch mode for web backend (default: app)",
    )
    parser.add_argument(
        "--control-hz",
        type=float,
        default=1000.0,
        help="Control loop frequency [Hz] (default: 1000.0)",
    )
    args = parser.parse_args()

    scenarios = resolve_scenarios(args.scenario)
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)

    base_model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    terrain_model = mujoco.MjModel.from_xml_path(str(TERRAIN_SCENE_XML))

    ui_state = SuiteUIState(
        total_scenarios=len(scenarios),
        speed_scale=float(args.speed),
        cam_mode=CAM_MODE_TP_MID,
        cam_snap_requested=True,
    )
    suite_plugin = SlrVisualSuitePlugin(ui_state)

    print("=" * 72)
    print(" SLR Visual Full Test Suite — MuJoCo Studio 4.2.0 (3rd-Person Mid View)")
    print("=" * 72)
    print(f" Scenarios : {len(scenarios)} ({args.scenario})")
    print(f" Camera    : 3rd-Person Mid (CAM_MODE_TP_MID, auto-follow)")
    print(f" Speed     : {'MAX' if args.speed <= 0 else f'{args.speed:.1f}x'}")
    print("=" * 72)

    is_web_gfx = args.gfx in ("web", "webgl")
    use_clean_app = is_web_gfx and args.browser_mode == "app"
    http_port = _find_free_port(8080, 8180) if use_clean_app else 0

    cfg = vp.ViewerConfig(
        title="SLR Full Test Suite — 3rd-Person Mid View (MuJoCo Studio 4.2.0)",
        width=1360,
        height=840,
        gfx=args.gfx,
        http_port=http_port,
        private=True,
        open_browser=(is_web_gfx and args.browser_mode == "default"),
    )

    if use_clean_app:
        threading.Thread(
            target=_open_app_when_ready,
            args=(http_port, cfg.width, cfg.height),
            daemon=True,
        ).start()

    reports: dict[str, dict] = {}
    all_pass = True

    with launch_passive.launch(cfg, plugins=[studio_app.App(), suite_plugin]) as handle:
        # Load initial model immediately so the browser window renders right away
        first_is_terrain = scenarios[0].startswith("terrain_")
        init_model = terrain_model if first_is_terrain else base_model
        init_xml = TERRAIN_SCENE_XML if first_is_terrain else SCENE_XML
        init_data = mujoco.MjData(init_model)
        mujoco.mj_resetDataKeyframe(init_model, init_data, 0)
        mujoco.mj_forward(init_model, init_data)
        handle.set_model(init_model, path=str(init_xml), data=init_data)

        # Brief settle pause so browser window opens before scenario 1 begins moving
        t_wait = time.perf_counter() + 1.5
        while handle.is_running() and time.perf_counter() < t_wait:
            handle.sync()
            time.sleep(0.02)

        while handle.is_running():
            reports = {}
            all_pass = True
            with ui_state.lock:
                ui_state.suite_finished = False
                ui_state.pass_count = 0
                ui_state.fail_count = 0
                ui_state.skip_count = 0
                ui_state.results.clear()
                ui_state.restart_suite_requested = False

            idx = 0
            while idx < len(scenarios) and handle.is_running():
                name = scenarios[idx]
                delay_ms = 2 if name in ("delay_2ms", "move_delay_2ms") else 0

                if name == "bump_liftoff":
                    model = load_bump_model()
                    xml_path = SCENE_XML
                elif name.startswith("terrain_"):
                    model = terrain_model
                    xml_path = TERRAIN_SCENE_XML
                else:
                    model = base_model
                    xml_path = SCENE_XML

                base_id = model.body("base_link").id
                dt = float(model.opt.timestep)
                next_wall = [time.perf_counter()]

                with ui_state.lock:
                    ui_state.current_index = idx + 1
                    ui_state.current_scenario = name
                    ui_state.current_t_s = 0.0
                    ui_state.skip_requested = False
                    ui_state.replay_requested = False

                def on_init(m, d):
                    handle.set_model(m, path=str(xml_path), data=d)
                    with ui_state.lock:
                        ui_state.base_pos = (
                            float(d.xpos[base_id, 0]),
                            float(d.xpos[base_id, 1]),
                            float(d.xpos[base_id, 2]),
                        )
                        ui_state.yaw_rad = 0.0
                        ui_state.pitch_rad = 0.0
                        ui_state.roll_rad = 0.0
                        ui_state.cam_snap_requested = True
                    handle.sync()
                    next_wall[0] = time.perf_counter()

                def on_step(
                    k, t, dur_s, m, d, bridge, raw_cmd,
                    applied_tau, kin_l, kin_r, yaw, pitch, roll, step_max,
                ):
                    if not handle.is_running():
                        return "stop"

                    # Handle pause loop cleanly without freezing UI
                    while True:
                        with ui_state.lock:
                            paused = ui_state.paused
                            skip_req = ui_state.skip_requested
                            replay_req = ui_state.replay_requested
                            spd = ui_state.speed_scale
                        if not handle.is_running():
                            return "stop"
                        if replay_req:
                            return "replay"
                        if skip_req:
                            return "skip"
                        if not paused:
                            break
                        handle.sync()
                        time.sleep(0.02)
                        next_wall[0] = time.perf_counter()

                    # Sync Studio UI at ~60 Hz (every 16 ms of sim time)
                    if k % 16 == 0:
                        hip_sat = float(
                            np.max(np.abs(applied_tau[[0, 1, 3, 4]]) / TORQUE_LIMITS_NM[[0, 1, 3, 4]])
                        )
                        whl_sat = float(
                            np.max(np.abs(applied_tau[[2, 5]]) / TORQUE_LIMITS_NM[[2, 5]])
                        )
                        with ui_state.lock:
                            ui_state.current_t_s = t
                            ui_state.current_duration_s = dur_s
                            ui_state.base_pos = (
                                float(d.xpos[base_id, 0]),
                                float(d.xpos[base_id, 1]),
                                float(d.xpos[base_id, 2]),
                            )
                            ui_state.yaw_rad = yaw
                            ui_state.pitch_rad = pitch
                            ui_state.roll_rad = roll
                            ui_state.active_mode = int(raw_cmd.active_mode)
                            ui_state.rec_phase = int(bridge.state.rec_phase)
                            ui_state.jump_phase = int(bridge.state.jump_phase)
                            ui_state.climb_phase = int(bridge.state.climb_phase)
                            ui_state.fault_flags = int(raw_cmd.fault_flags)
                            ui_state.vx_est_mps = float(bridge.state.est.vx_est_mps)
                            ui_state.l0_left_mm = kin_l.l0_m * 1000.0
                            ui_state.l0_right_mm = kin_r.l0_m * 1000.0
                            ui_state.max_loop_res_mm = step_max
                            ui_state.hip_crank_sat = hip_sat
                            ui_state.wheel_sat = whl_sat
                            ui_state.est_power_w = float(bridge.state.est_chassis_power_w)
                            ui_state.power_scale = float(bridge.state.power_scale)
                            ui_state.airborne = bool(bridge.state.est.airborne)
                        handle.sync()

                    # Real-time pacing according to speed_scale
                    if spd > 0.0:
                        next_wall[0] += dt / spd
                        sleep_s = next_wall[0] - time.perf_counter()
                        if sleep_s > 0.0:
                            time.sleep(sleep_s)
                        elif sleep_s < -0.05:
                            next_wall[0] = time.perf_counter()
                    return None

                rep = run_scenario(
                    model,
                    name,
                    control_hz=args.control_hz,
                    delay_ms=delay_ms,
                    on_init=on_init,
                    on_step=on_step,
                    save_plot=args.save_plots,
                )

                act = rep.get("user_action")
                if act == "stop" or not handle.is_running():
                    break
                if act == "replay":
                    continue
                if act == "skip":
                    with ui_state.lock:
                        if ui_state.restart_suite_requested:
                            break
                        ui_state.skip_count += 1
                        ui_state.results.append((name, "SKIP", "skipped"))
                    print(f"[SKIP] {name}")
                    idx += 1
                    continue

                reports[name] = rep
                status = "PASS" if rep["pass"] else "FAIL"
                all_pass = all_pass and rep["pass"]
                summary = (
                    f"{rep['survived_s']:.2f}s | p={rep['pitch_rms_rad']:.3f} | "
                    f"loop={max(rep['max_loop_residual_mm'].values()):.2f}mm"
                )
                with ui_state.lock:
                    if rep["pass"]:
                        ui_state.pass_count += 1
                    else:
                        ui_state.fail_count += 1
                    ui_state.results.append((name, status, summary))
                print(
                    f"[{status}] ({idx + 1:2d}/{len(scenarios)}) {name:28s} | "
                    f"survived={rep['survived_s']:4.2f}s | pitch_rms={rep['pitch_rms_rad']:.4f} | "
                    f"loop={max(rep['max_loop_residual_mm'].values()):.3f}mm"
                )
                idx += 1

            with ui_state.lock:
                restart = ui_state.restart_suite_requested
            if restart:
                continue

            if reports:
                out_json = RESULTS_DIR / "visual_suite_report.json"
                out_json.write_text(json.dumps(reports, indent=2, ensure_ascii=False), encoding="utf-8")
                print(f"\nVisual suite report saved to: {out_json}")

            with ui_state.lock:
                ui_state.suite_finished = True

            # Keep Studio window open after suite completes so user can inspect or click Restart All
            while handle.is_running():
                with ui_state.lock:
                    if ui_state.restart_suite_requested:
                        break
                handle.sync()
                time.sleep(0.05)

            with ui_state.lock:
                if not ui_state.restart_suite_requested:
                    break

    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
