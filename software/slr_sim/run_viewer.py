"""
Interactive Real-Time MuJoCo Studio 4.2.0 Viewer for SLR Closed-Loop Control (slr_control.dll).

Default backend: New MuJoCo Studio 4.2.0 (`mujoco.studio.launch_passive`) with custom
`SlrControlPanelPlugin` side panel for real-time posture/gimbal targets, push impulses,
CAN delay injection, and live telemetry.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import math
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from pathlib import Path

import mujoco
import numpy as np

from slr_bridge import (
    SLR_CHASSIS_FOLLOW_GIMBAL,
    SLR_CHASSIS_SPIN,
    SLR_MODE_MOVE,
    SLR_MODE_RECOVERY,
    SLR_MODE_SAFE_STOP,
    SLR_MODE_STAND,
    TORQUE_LIMITS_NM,
    SlrControlBridge,
    SlrUserCommand,
)
from studio_panel import SlrControlPanelPlugin, SlrPanelState
from verify_headless import init_prone_pose, init_supine_pose

ROOT_DIR = Path(__file__).resolve().parent.parent
SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene.xml"
TERRAIN_SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene_terrain.xml"
LOOP_NAMES = ("left_loop1", "left_loop2", "right_loop1", "right_loop2")


def quat_wxyz_to_euler_zyx(q) -> tuple[float, float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return yaw, pitch, roll


def max_loop_residual_mm(model, data) -> float:
    max_mm = 0.0
    for eq_id in range(model.neq):
        name = model.equality(eq_id).name
        if name not in LOOP_NAMES:
            continue
        b1 = int(model.eq_obj1id[eq_id])
        b2 = int(model.eq_obj2id[eq_id])
        p1 = data.xpos[b1] + data.xmat[b1].reshape(3, 3) @ model.eq_data[eq_id, 0:3]
        p2 = data.xpos[b2] + data.xmat[b2].reshape(3, 3) @ model.eq_data[eq_id, 3:6]
        val_mm = float(np.linalg.norm(p1 - p2)) * 1000.0
        if val_mm > max_mm:
            max_mm = val_mm
    return max_mm


def _find_free_port(start_port: int = 8080, end_port: int = 8180) -> int:
    """Find an available loopback TCP port for the MuJoCo Studio web server."""
    for port in range(start_port, end_port + 1):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            try:
                sock.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _find_chromium_browser() -> tuple[str, str] | None:
    """Locate Chrome (preferred, no built-in mouse gestures) or Edge."""
    local_app_data = os.environ.get("LOCALAPPDATA", "")
    candidates: list[tuple[str, str]] = [
        ("chrome", r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
        ("chrome", r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe"),
    ]
    if local_app_data:
        candidates.append(("chrome", str(Path(local_app_data) / r"Google\Chrome\Application\chrome.exe")))
    for cmd in ("chrome", "google-chrome", "chromium"):
        found = shutil.which(cmd)
        if found:
            candidates.append(("chrome", found))

    candidates.extend([
        ("edge", r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
        ("edge", r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"),
    ])
    for cmd in ("msedge", "microsoft-edge"):
        found = shutil.which(cmd)
        if found:
            candidates.append(("edge", found))

    for kind, exe in candidates:
        if exe and Path(exe).is_file():
            return kind, exe
    return None


def _launch_clean_app_window(url: str, width: int, height: int) -> bool:
    """Launch an isolated Chrome/Edge --app window without extensions or browser gestures."""
    browser = _find_chromium_browser()
    if browser is None:
        return False
    kind, exe = browser
    profile_dir = Path(tempfile.gettempdir()) / f"slr_mujoco_studio_{kind}_profile"
    cmd = [
        exe,
        f"--app={url}",
        f"--user-data-dir={profile_dir}",
        f"--window-size={width},{height}",
        "--disable-extensions",
        "--no-first-run",
        "--no-default-browser-check",
    ]
    if kind == "edge":
        cmd.append("--disable-features=msEdgeMouseGestureEnabled")
    try:
        subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        print(f" Opened clean {kind.capitalize()} app window (extensions & browser gestures disabled): {url}")
        return True
    except OSError as exc:
        print(f" [WARN] Failed to launch {kind} app window ({exc}); falling back to default browser.")
        return False


def _open_app_when_ready(port: int, width: int, height: int, timeout_s: float = 8.0) -> None:
    """Wait until the local MuJoCo Studio web server accepts connections, then open the app window."""
    url = f"http://127.0.0.1:{port}/"
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.25):
                break
        except OSError:
            time.sleep(0.1)
    if not _launch_clean_app_window(url, width, height):
        webbrowser.open(url)


def run_studio(model, data, bridge: SlrControlBridge, args) -> int:
    """Run live 1000 Hz C11 slr_control.dll inside MuJoCo Studio 4.2.0 with custom side panel."""
    from mujoco.studio import app as studio_app
    from mujoco.studio import launch_passive
    from mujoco.studio import viewer_protocol as vp

    dt = float(model.opt.timestep)
    base_id = model.body("base_link").id

    init_mode = SLR_MODE_RECOVERY if (args.init_pose.startswith("prone_") or args.init_pose == "supine") else SLR_MODE_STAND
    init_l0 = 0.135 if init_mode == SLR_MODE_RECOVERY else float(np.clip(args.leg_length, 0.135, 0.200))
    panel_state = SlrPanelState(
        target_mode=init_mode,
        target_l0_m=init_l0,
        demo_cycle=bool(args.demo_cycle),
        delay_ms=int(args.delay_ms),
        reset_pose=args.init_pose,
        terrain_scene=(args.scene == "terrain"),
    )
    panel_plugin = SlrControlPanelPlugin(panel_state)

    print("=" * 68)
    print(" SLR Closed-Loop Live Preview — MuJoCo Studio 4.2.0 + SLR Control Panel")
    print("=" * 68)
    print(f" Control: {args.control_hz:.0f} Hz | Delay: {args.delay_ms} ms | Init Pose: {args.init_pose}")
    print(" Side panel 'SLR Control' provides STAND/MOVE/RECOVERY & Prone Recovery presets.")
    print("=" * 68)

    is_web_gfx = args.gfx in ("web", "webgl")
    use_clean_app = is_web_gfx and args.browser_mode == "app"
    http_port = _find_free_port(8080, 8180) if use_clean_app else 0

    cfg = vp.ViewerConfig(
        title="SLR Closed-Loop Control (MuJoCo Studio 4.2.0 + slr_control.dll)",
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

    scene_xml_path = TERRAIN_SCENE_XML if args.scene == "terrain" else SCENE_XML
    with launch_passive.launch(cfg, plugins=[studio_app.App(), panel_plugin]) as handle:
        handle.set_model(model, path=str(scene_xml_path), data=data)

        x_start = float(data.qpos[0])
        step_idx = 0
        prev_time = float(data.time)
        next_sync = time.perf_counter()

        rec_fh = None
        rec_writer = None
        rec_path: Path | None = None
        rec_count = 0
        results_dir = Path(__file__).resolve().parent / "results"
        csv_header = [
            "t_s", "target_mode", "active_mode", "rec_phase", "fault_flags",
            "base_x", "base_y", "base_z", "yaw", "pitch", "roll", "r33", "r32",
            "gx", "gy", "gz", "ax", "ay", "az",
            "l0_l", "l0_r", "phi0_l", "phi0_r",
            "q_lh", "q_lc", "q_lw", "q_rh", "q_rc", "q_rw", "q_yaw", "q_pit",
            "dq_lh", "dq_lc", "dq_lw", "dq_rh", "dq_rc", "dq_rw", "dq_yaw", "dq_pit",
            "tau_lh", "tau_lc", "tau_lw", "tau_rh", "tau_rc", "tau_rw", "tau_yaw", "tau_pit",
            "ncon",
        ]

        try:
            while handle.is_running():
                # Read user commands from custom side panel
                with panel_state.lock:
                    reset_req = panel_state.reset_requested
                    reset_pose = panel_state.reset_pose
                    panel_state.reset_requested = False
                    target_mode = panel_state.target_mode
                    chassis_mode = panel_state.chassis_mode
                    target_vx = panel_state.target_vx_mps
                    target_wz = (
                        panel_state.spin_rate_radps
                        if chassis_mode == SLR_CHASSIS_SPIN
                        else panel_state.target_yaw_rate_radps
                    )
                    target_l0 = panel_state.target_l0_m
                    target_roll = panel_state.target_roll_rad
                    target_gyaw = panel_state.target_gimbal_yaw_rad
                    target_gpitch = panel_state.target_gimbal_pitch_rad
                    follow_offset = panel_state.chassis_follow_offset_rad
                    gimbal_world_frame = panel_state.gimbal_world_frame
                    jump_trigger = panel_state.jump_trigger
                    climb_trigger = panel_state.climb_trigger
                    demo_cycle = panel_state.demo_cycle
                    delay_ms = panel_state.delay_ms
                    push_force = panel_state.push_force_n
                    push_sign = panel_state.push_sign
                    want_rec = panel_state.recording
                    if panel_state.push_steps_remaining > 0:
                        panel_state.push_steps_remaining -= 1
                        apply_push = True
                    else:
                        apply_push = False

                # Handle CSV recording start / stop transitions
                if want_rec and rec_fh is None:
                    results_dir.mkdir(parents=True, exist_ok=True)
                    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                    rec_path = results_dir / f"telemetry_{ts}.csv"
                    rec_fh = open(rec_path, "w", newline="", encoding="utf-8")
                    rec_writer = csv.writer(rec_fh)
                    rec_writer.writerow(csv_header)
                    rec_count = 0
                    print(f" [REC] Started recording 1000 Hz telemetry -> {rec_path}")
                elif not want_rec and rec_fh is not None:
                    rec_fh.flush()
                    rec_fh.close()
                    rec_fh = None
                    rec_writer = None
                    saved_name = rec_path.name if rec_path is not None else ""
                    print(f" [REC] Saved {rec_count} samples -> {rec_path}")
                    with panel_state.lock:
                        panel_state.rec_last_file = saved_name

                # Detect reset triggered from either our panel or MuJoCo Studio toolbar
                if reset_req or float(data.time) < prev_time - 1e-6:
                    if reset_pose == "prone_rear":
                        init_prone_pose(model, data, hip_angle_rad=1.45, settle_s=0.25)
                    elif reset_pose == "prone_front":
                        init_prone_pose(model, data, hip_angle_rad=-1.25, settle_s=0.25)
                    elif reset_pose == "supine":
                        init_supine_pose(model, data, roll_rad=math.pi - 0.12, settle_s=0.35)
                    elif reset_pose == "spawn_slope":
                        mujoco.mj_resetDataKeyframe(model, data, 0)
                        data.qpos[0] = 0.0
                        data.qpos[1] = 0.0
                        mujoco.mj_forward(model, data)
                    elif reset_pose == "spawn_washboard":
                        mujoco.mj_resetDataKeyframe(model, data, 0)
                        data.qpos[0] = 0.0
                        data.qpos[1] = 2.20
                        mujoco.mj_forward(model, data)
                    elif reset_pose == "spawn_steps":
                        mujoco.mj_resetDataKeyframe(model, data, 0)
                        data.qpos[0] = 0.0
                        data.qpos[1] = -2.20
                        mujoco.mj_forward(model, data)
                    else:
                        mujoco.mj_resetDataKeyframe(model, data, 0)
                        mujoco.mj_forward(model, data)
                    bridge.reset()
                    x_start = float(data.qpos[0])
                    step_idx = 0
                prev_time = float(data.time)

                bridge.set_delay_steps(delay_ms)

                t = float(data.time)
                cur_l0 = target_l0
                data.xfrc_applied[base_id, :] = 0.0
                if demo_cycle:
                    phase = t % 9.0
                    if phase < 3.0:
                        cur_l0 = 0.175
                    elif phase < 6.0:
                        cur_l0 = 0.145
                    else:
                        cur_l0 = 0.195
                    if 2.0 <= phase < 2.1:
                        data.xfrc_applied[base_id, 0] = push_force
                elif apply_push:
                    data.xfrc_applied[base_id, 0] = push_sign * push_force

                sensor = bridge.pack_sensor_frame(model, data)
                ucmd = SlrUserCommand()
                ucmd.target_mode = target_mode
                ucmd.target_vx_mps = target_vx
                ucmd.target_yaw_rate_radps = target_wz
                ucmd.target_leg_length_m = cur_l0
                ucmd.target_roll_rad = target_roll
                ucmd.target_gimbal_yaw_rad = target_gyaw
                ucmd.target_gimbal_pitch_rad = target_gpitch
                ucmd.gimbal_world_frame = 1 if gimbal_world_frame else 0
                ucmd.chassis_mode = chassis_mode
                ucmd.jump_trigger = 1 if jump_trigger else 0
                ucmd.chassis_follow_offset_rad = follow_offset
                ucmd.climb_trigger = 1 if climb_trigger else 0

                applied_tau, raw_cmd = bridge.step(sensor, ucmd)
                data.ctrl[:] = applied_tau
                mujoco.mj_step(model, data)
                step_idx += 1

                if rec_writer is not None:
                    yaw_r, pitch_r, roll_r = quat_wxyz_to_euler_zyx(data.qpos[3:7])
                    qw, qx, qy, qz = (
                        float(data.qpos[3]),
                        float(data.qpos[4]),
                        float(data.qpos[5]),
                        float(data.qpos[6]),
                    )
                    r33 = 1.0 - 2.0 * (qx * qx + qy * qy)
                    r32 = 2.0 * (qy * qz + qw * qx)
                    kl_r = bridge.leg_fk(sensor.joint_pos[0], sensor.joint_pos[1])
                    kr_r = bridge.leg_fk(sensor.joint_pos[3], sensor.joint_pos[4])
                    rec_writer.writerow([
                        f"{float(data.time):.6f}",
                        int(target_mode),
                        int(raw_cmd.active_mode),
                        int(bridge.state.rec_phase),
                        int(raw_cmd.fault_flags),
                        f"{float(data.qpos[0]):.6f}",
                        f"{float(data.qpos[1]):.6f}",
                        f"{float(data.qpos[2]):.6f}",
                        f"{yaw_r:.6f}",
                        f"{pitch_r:.6f}",
                        f"{roll_r:.6f}",
                        f"{r33:.6f}",
                        f"{r32:.6f}",
                        f"{float(sensor.imu_gyro[0]):.6f}",
                        f"{float(sensor.imu_gyro[1]):.6f}",
                        f"{float(sensor.imu_gyro[2]):.6f}",
                        f"{float(sensor.imu_acc[0]):.6f}",
                        f"{float(sensor.imu_acc[1]):.6f}",
                        f"{float(sensor.imu_acc[2]):.6f}",
                        f"{kl_r.l0_m:.6f}",
                        f"{kr_r.l0_m:.6f}",
                        f"{kl_r.phi0_rad:.6f}",
                        f"{kr_r.phi0_rad:.6f}",
                        *[f"{float(sensor.joint_pos[j]):.6f}" for j in range(8)],
                        *[f"{float(sensor.joint_vel[j]):.6f}" for j in range(8)],
                        *[f"{float(applied_tau[j]):.6f}" for j in range(8)],
                        int(data.ncon),
                    ])
                    rec_count += 1

                # Sync state & telemetry to MuJoCo Studio at ~60 Hz
                if step_idx % 16 == 0:
                    yaw, pitch, roll = quat_wxyz_to_euler_zyx(data.qpos[3:7])
                    kin_l = bridge.leg_fk(sensor.joint_pos[0], sensor.joint_pos[1])
                    kin_r = bridge.leg_fk(sensor.joint_pos[3], sensor.joint_pos[4])
                    hip_crank_sat = float(np.max(np.abs(applied_tau[[0, 1, 3, 4]]) / TORQUE_LIMITS_NM[[0, 1, 3, 4]]))
                    wheel_sat = float(np.max(np.abs(applied_tau[[2, 5]]) / TORQUE_LIMITS_NM[[2, 5]]))
                    loop_res = max_loop_residual_mm(model, data)

                    with panel_state.lock:
                        panel_state.sim_time_s = float(data.time)
                        panel_state.active_mode = int(raw_cmd.active_mode)
                        # Fallen safety sync: if controller dropped to limp SAFE_STOP during STAND/MOVE, sync UI target_mode
                        if (
                            panel_state.active_mode == SLR_MODE_SAFE_STOP
                            and panel_state.target_mode in (SLR_MODE_STAND, SLR_MODE_MOVE)
                        ):
                            panel_state.target_mode = SLR_MODE_SAFE_STOP
                            panel_state.target_vx_mps = 0.0
                            panel_state.target_yaw_rate_radps = 0.0
                        panel_state.rec_phase = int(bridge.state.rec_phase)
                        panel_state.jump_phase = int(bridge.state.jump_phase)
                        panel_state.climb_phase = int(bridge.state.climb_phase)
                        panel_state.roll_bank_rad = float(bridge.state.roll_bank_filt_rad)
                        panel_state.slope_tau_ff_nm = float(bridge.state.slope_tau_ff_nm)
                        gy_w, gp_w, _ = quat_wxyz_to_euler_zyx(sensor.gimbal_imu_quat)
                        if panel_state.active_mode == SLR_MODE_RECOVERY:
                            panel_state.target_l0_m = 0.135
                            if panel_state.gimbal_world_frame:
                                panel_state.target_gimbal_yaw_rad = yaw
                                panel_state.target_gimbal_pitch_rad = 0.0
                            else:
                                panel_state.target_gimbal_yaw_rad = 0.0
                                panel_state.target_gimbal_pitch_rad = 0.0
                        panel_state.fault_flags = int(raw_cmd.fault_flags)
                        panel_state.pitch_rad = pitch
                        panel_state.roll_rad = roll
                        panel_state.yaw_rad = yaw
                        panel_state.gimbal_yaw_world_rad = gy_w
                        panel_state.gimbal_pitch_world_rad = gp_w
                        panel_state.gimbal_rel_yaw_rad = math.atan2(
                            math.sin(float(sensor.joint_pos[6])), math.cos(float(sensor.joint_pos[6]))
                        )
                        panel_state.dx_start_mm = (float(data.qpos[0]) - x_start) * 1000.0
                        panel_state.vx_est_mps = float(bridge.state.est.vx_est_mps)
                        panel_state.fn_left_n = float(bridge.state.est.fn_left_n)
                        panel_state.fn_right_n = float(bridge.state.est.fn_right_n)
                        panel_state.airborne = bool(bridge.state.est.airborne)
                        panel_state.l0_left_mm = kin_l.l0_m * 1000.0
                        panel_state.l0_right_mm = kin_r.l0_m * 1000.0
                        panel_state.hip_crank_sat = hip_crank_sat
                        panel_state.wheel_sat = wheel_sat
                        panel_state.max_loop_res_mm = loop_res
                        panel_state.rec_samples = rec_count

                    handle.sync()

                next_sync += dt
                sleep_s = next_sync - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                elif sleep_s < -0.05:
                    next_sync = time.perf_counter()
        finally:
            if rec_fh is not None:
                rec_fh.flush()
                rec_fh.close()
                print(f" [REC] Auto-saved {rec_count} samples -> {rec_path}")

    return 0


def run_classic(model, data, bridge: SlrControlBridge, args) -> int:
    """Explicit fallback classic mujoco.viewer (only when --backend classic is requested)."""
    import mujoco.viewer

    dt = float(model.opt.timestep)
    base_id = model.body("base_link").id
    state = {
        "mode": SLR_MODE_STAND,
        "l0_ref": float(np.clip(args.leg_length, 0.135, 0.200)),
        "roll_ref": 0.0,
        "push_steps": 0,
        "reset_req": False,
    }

    def key_callback(keycode: int) -> None:
        ch = chr(keycode).upper() if 32 <= keycode < 127 else ""
        if ch == "W" or keycode == 265:
            state["l0_ref"] = float(np.clip(state["l0_ref"] + 0.010, 0.135, 0.200))
        elif ch == "S" or keycode == 264:
            state["l0_ref"] = float(np.clip(state["l0_ref"] - 0.010, 0.135, 0.200))
        elif ch == "A" or keycode == 263:
            state["roll_ref"] = float(np.clip(state["roll_ref"] - 0.03, -0.15, 0.15))
        elif ch == "D" or keycode == 262:
            state["roll_ref"] = float(np.clip(state["roll_ref"] + 0.03, -0.15, 0.15))
        elif ch == "P":
            state["push_steps"] = 100
        elif ch == "X":
            state["mode"] = SLR_MODE_SAFE_STOP if state["mode"] == SLR_MODE_STAND else SLR_MODE_STAND
        elif ch == "R":
            state["reset_req"] = True

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -20.0
        viewer.cam.distance = 0.85
        viewer.cam.lookat[:] = [0.0, 0.0, 0.18]
        step_idx = 0
        next_sync = time.perf_counter()
        while viewer.is_running():
            if state["reset_req"]:
                mujoco.mj_resetDataKeyframe(model, data, 0)
                mujoco.mj_forward(model, data)
                bridge.reset()
                state["reset_req"] = False
            data.xfrc_applied[base_id, :] = 0.0
            if state["push_steps"] > 0:
                data.xfrc_applied[base_id, 0] = 15.0
                state["push_steps"] -= 1
            sensor = bridge.pack_sensor_frame(model, data)
            ucmd = SlrUserCommand()
            ucmd.target_mode = state["mode"]
            ucmd.target_leg_length_m = state["l0_ref"]
            ucmd.target_roll_rad = state["roll_ref"]
            applied_tau, _ = bridge.step(sensor, ucmd)
            data.ctrl[:] = applied_tau
            mujoco.mj_step(model, data)
            step_idx += 1
            if step_idx % 16 == 0:
                viewer.cam.lookat[0] = data.qpos[0]
                viewer.cam.lookat[1] = data.qpos[1]
                viewer.sync()
            next_sync += dt
            sleep_s = next_sync - time.perf_counter()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            elif sleep_s < -0.05:
                next_sync = time.perf_counter()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Real-time MuJoCo Studio 4.2.0 viewer for SLR slr_control.dll")
    parser.add_argument("--backend", choices=("studio", "classic"), default="studio", help="Viewer backend (default: studio)")
    parser.add_argument(
        "--gfx",
        choices=("web", "opengl_headless", "opengl_software", "opengl", "vulkan"),
        default="web",
        help="MuJoCo Studio graphics mode (default: web — full PBR 3D + SLR Control panel in browser, avoids Windows Intel OpenGL black-viewport bug)",
    )
    parser.add_argument(
        "--browser-mode",
        choices=("app", "default", "none"),
        default="app",
        help="Browser launch mode for --gfx=web: 'app' (default, clean isolated Chrome/Edge window without extensions/gestures), 'default' (system browser), or 'none'",
    )
    parser.add_argument("--control-hz", type=float, default=1000.0, help="Control loop frequency [Hz]")
    parser.add_argument("--delay-ms", type=int, default=0, help="Initial simulated CAN delay [ms]")
    parser.add_argument("--leg-length", type=float, default=0.175, help="Initial target leg length L0 [m]")
    parser.add_argument(
        "--init-pose",
        choices=("home", "prone_rear", "prone_front", "supine"),
        default="home",
        help="Initial robot pose (prone_rear, prone_front, or supine for self-righting recovery)",
    )
    parser.add_argument(
        "--scene",
        choices=("flat", "terrain"),
        default="flat",
        help="Scene to load: 'flat' (scene.xml) or 'terrain' (scene_terrain.xml with slope, washboard, stairs)",
    )
    parser.add_argument("--demo-cycle", action="store_true", help="Auto-cycle leg length + periodic push")
    parser.add_argument("--smoke-test", action="store_true", help="Run headless dry-run verifying plugin + 200 steps")
    args = parser.parse_args()

    scene_path = TERRAIN_SCENE_XML if args.scene == "terrain" else SCENE_XML
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    if args.init_pose == "prone_rear":
        init_prone_pose(model, data, hip_angle_rad=1.45, settle_s=0.25)
    elif args.init_pose == "prone_front":
        init_prone_pose(model, data, hip_angle_rad=-1.25, settle_s=0.25)
    elif args.init_pose == "supine":
        init_supine_pose(model, data, roll_rad=math.pi - 0.12, settle_s=0.35)
    else:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)

    dt = float(model.opt.timestep)
    bridge = SlrControlBridge(control_hz=args.control_hz, sim_dt_s=dt, delay_steps=args.delay_ms)

    if args.smoke_test:
        from mujoco.studio import app as _studio_app, plugin as _plugin

        panel_state = SlrPanelState(target_l0_m=float(np.clip(args.leg_length, 0.135, 0.200)), delay_ms=args.delay_ms)
        panel_plugin = SlrControlPanelPlugin(panel_state)
        v_plugins, s_plugins = _plugin.split_plugins([_studio_app.App(), panel_plugin])
        assert len(v_plugins) == 2 and len(s_plugins) == 0

        bridge.set_delay_steps(2)
        ucmd = SlrUserCommand()
        ucmd.target_mode = SLR_MODE_STAND
        ucmd.target_leg_length_m = panel_state.target_l0_m
        for _ in range(200):
            sensor = bridge.pack_sensor_frame(model, data)
            tau, _ = bridge.step(sensor, ucmd)
            data.ctrl[:] = tau
            mujoco.mj_step(model, data)
        print(
            f"[SMOKE OK] ViewerPlugin registered ({len(v_plugins)} viewer plugins), "
            f"200 steps @ 2ms delay ok, base_z={data.qpos[2]:.4f} m, loop_res={max_loop_residual_mm(model, data):.3f} mm"
        )
        return 0

    if args.backend == "studio":
        return run_studio(model, data, bridge, args)
    return run_classic(model, data, bridge, args)


if __name__ == "__main__":
    sys.exit(main())
