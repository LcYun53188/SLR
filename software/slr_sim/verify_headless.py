"""
SLR Headless Quantitative Verification Suite (Phase 3B + Phase 4).

Strictly enforces AGENTS.md Rule 3 & Rule 5:
- Runs pure-C11 slr_control.dll via SlrControlBridge (only hardware-equivalent sensors).
- MuJoCo qpos/qvel ground truth is used ONLY for offline KPI scoring and plotting.
- Evaluates:
  Phase 3B baselines: stand, push, delay_2ms
  Phase 4 recovery:   recovery_rear, recovery_front
  Phase 4 locomotion: move_cruise, move_turn, move_delay_2ms, bump_liftoff
- Exports quantitative JSON report & PNG waveform plots to slr_sim/results/.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from slr_bridge import (
    ACTUATOR_NAMES,
    RECOVERY_PHASE_NAMES,
    SLR_ACT_COUNT,
    SLR_CHASSIS_FOLLOW_GIMBAL,
    SLR_CHASSIS_INDEPENDENT,
    SLR_CHASSIS_SPIN,
    SLR_MODE_MOVE,
    SLR_MODE_RECOVERY,
    SLR_MODE_STAND,
    SLR_REC_LQR_SETTLE,
    TORQUE_LIMITS_NM,
    SlrControlBridge,
    SlrUserCommand,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene.xml"
TERRAIN_SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene_terrain.xml"
RESULTS_DIR = ROOT_DIR / "slr_sim" / "results"
LOOP_NAMES = ("left_loop1", "left_loop2", "right_loop1", "right_loop2")
ALL_SCENARIOS = (
    "stand",
    "push",
    "delay_2ms",
    "recovery_rear",
    "recovery_front",
    "recovery_supine",
    "recovery_side",
    "recovery_tail_gimbal",
    "move_cruise",
    "move_turn",
    "move_delay_2ms",
    "bump_liftoff",
    "gimbal_stab",
    "follow_gimbal",
    "spin_in_place",
    "jump",
    "jump_forward",
    "spin_move",
    "bank_turn",
    "terrain_slope",
    "terrain_slope_jump",
    "terrain_washboard",
    "terrain_washboard_fast",
    "terrain_steps",
    "terrain_step_climb",
    "terrain_curb_60mm",
    "terrain_curb_90mm",
    "terrain_curb_90mm_skew",
    "terrain_curb_120mm",
    "terrain_jump_onto_curb_asym",
    "terrain_jump_off_curb",
    "terrain_jump_late_clip",
    "fallen_limp_hold_r",
    "power_limit_cruise",
)


def quat_wxyz_to_euler_zyx(q) -> tuple[float, float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return yaw, pitch, roll


def compute_loop_residuals_mm(model, data) -> dict[str, float]:
    res: dict[str, float] = {}
    for eq_id in range(model.neq):
        name = model.equality(eq_id).name
        if name not in LOOP_NAMES:
            continue
        b1 = int(model.eq_obj1id[eq_id])
        b2 = int(model.eq_obj2id[eq_id])
        p1 = data.xpos[b1] + data.xmat[b1].reshape(3, 3) @ model.eq_data[eq_id, 0:3]
        p2 = data.xpos[b2] + data.xmat[b2].reshape(3, 3) @ model.eq_data[eq_id, 3:6]
        res[name] = float(np.linalg.norm(p1 - p2)) * 1000.0
    return res


def init_prone_pose(model, data, hip_angle_rad: float = 1.45, settle_s: float = 0.25) -> None:
    """Place robot belly-down on the floor with both legs at hip_angle_rad and settle cleanly."""
    mujoco.mj_resetDataKeyframe(model, data, 0)
    # base_link_col bottom is at z_base + (0.054462 - 0.076447) = z_base - 0.021985
    # So z_base = 0.025 puts belly just above floor.
    data.qpos[0] = 0.0
    data.qpos[1] = 0.0
    data.qpos[2] = 0.026
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]

    for jname in ("left_hip_joint", "left_crank_joint", "right_hip_joint", "right_crank_joint"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        data.qpos[model.jnt_qposadr[jid]] = hip_angle_rad

    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    # Settle naturally under light joint damping so ground contact & closed-loops are exact
    n_settle = int(round(settle_s / float(model.opt.timestep)))
    for _ in range(n_settle):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)

    # Zero simulation clock for the actual verification run
    data.time = 0.0


def init_supine_pose(model, data, roll_rad: float = math.pi - 0.12, settle_s: float = 0.35) -> None:
    """Place robot upside-down (resting on turret/back) and settle naturally onto the floor."""
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[0] = 0.0
    data.qpos[1] = 0.0
    data.qpos[2] = 0.205
    # Quaternion for pure roll around +X: [cos(r/2), sin(r/2), 0, 0]
    data.qpos[3] = math.cos(0.5 * roll_rad)
    data.qpos[4] = math.sin(0.5 * roll_rad)
    data.qpos[5] = 0.0
    data.qpos[6] = 0.0
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    n_settle = int(round(settle_s / float(model.opt.timestep)))
    for _ in range(n_settle):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)

    data.time = 0.0


def init_tail_down_gimbal_pose(
    model,
    data,
    gimbal_yaw_rad: float = -1.21,
    gimbal_pitch_rad: float = 0.26,
    settle_s: float = 0.35,
) -> None:
    """Place robot upright on its tail (pitch ~= -1.53 rad) with gimbal twisted into leg sweep plane."""
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[0] = 0.0
    data.qpos[1] = 0.0
    data.qpos[2] = 0.135
    pitch_rad = -0.5 * math.pi + 0.04
    data.qpos[3] = math.cos(0.5 * pitch_rad)
    data.qpos[4] = 0.0
    data.qpos[5] = math.sin(0.5 * pitch_rad)
    data.qpos[6] = 0.0

    for jname, val in (
        ("left_hip_joint", 2.85),
        ("left_crank_joint", 2.85),
        ("right_hip_joint", -3.05),
        ("right_crank_joint", -3.05),
        ("yaw_joint", gimbal_yaw_rad),
        ("pitch_joint", gimbal_pitch_rad),
    ):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        data.qpos[model.jnt_qposadr[jid]] = val

    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    n_settle = int(round(settle_s / float(model.opt.timestep)))
    for _ in range(n_settle):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)

    data.time = 0.0


def load_bump_model() -> mujoco.MjModel:
    """Create a temporary in-memory MuJoCo scene with a 20 mm speed bump (does not modify slr_robot.xml)."""
    xml_text = SCENE_XML.read_text(encoding="utf-8")
    bump_geom = (
        '\n    <geom name="speed_bump" type="box" pos="0.80 0 0.010" '
        'size="0.06 0.60 0.010" rgba="0.85 0.55 0.15 1" friction="1.0 0.005 0.0001"/>\n'
    )
    patched = xml_text.replace("</worldbody>", bump_geom + "  </worldbody>")
    tmp_scene = SCENE_XML.parent / "_tmp_scene_bump.xml"
    tmp_scene.write_text(patched, encoding="utf-8")
    try:
        return mujoco.MjModel.from_xml_path(str(tmp_scene))
    finally:
        if tmp_scene.exists():
            tmp_scene.unlink()


def count_self_collisions(model, data, upper_geom_ids: set[int], leg_geom_ids: set[int]) -> int:
    hits = 0
    for c in range(data.ncon):
        g1 = int(data.contact[c].geom1)
        g2 = int(data.contact[c].geom2)
        if (g1 in upper_geom_ids and g2 in leg_geom_ids) or (g2 in upper_geom_ids and g1 in leg_geom_ids):
            hits += 1
    return hits


def run_scenario(
    model,
    scenario: str,
    duration_s: float | None = None,
    control_hz: float = 1000.0,
    delay_ms: int = 0,
    on_init=None,
    on_step=None,
    save_plot: bool = True,
) -> dict:
    if duration_s is None:
        if scenario in ("recovery_supine", "recovery_side", "recovery_tail_gimbal"):
            duration_s = 8.0
        elif scenario in ("terrain_slope", "terrain_slope_jump", "terrain_washboard_fast"):
            duration_s = 7.5
        elif scenario == "fallen_limp_hold_r":
            duration_s = 8.0
        elif scenario in ("terrain_washboard", "terrain_steps", "terrain_jump_onto_curb_asym", "terrain_jump_off_curb", "terrain_jump_late_clip"):
            duration_s = 6.5
        elif scenario in ("terrain_step_climb", "terrain_curb_60mm", "terrain_curb_90mm", "terrain_curb_90mm_skew", "terrain_curb_120mm"):
            duration_s = 9.0 if scenario in ("terrain_curb_90mm_skew", "terrain_curb_120mm") else (
                8.5 if scenario in ("terrain_curb_60mm", "terrain_curb_90mm") else 8.0
            )
        elif scenario.startswith(("move_", "recovery_", "gimbal_", "follow_", "spin_", "bank_")):
            duration_s = 6.0
        elif scenario == "jump":
            duration_s = 4.5
        elif scenario == "jump_forward":
            duration_s = 5.5
        else:
            duration_s = 5.0

    data = mujoco.MjData(model)
    if scenario == "recovery_rear":
        init_prone_pose(model, data, hip_angle_rad=1.45, settle_s=0.25)
    elif scenario == "fallen_limp_hold_r":
        init_prone_pose(model, data, hip_angle_rad=1.45, settle_s=0.25)
    elif scenario == "recovery_front":
        init_prone_pose(model, data, hip_angle_rad=-1.25, settle_s=0.25)
    elif scenario == "recovery_supine":
        init_supine_pose(model, data, roll_rad=math.pi - 0.12, settle_s=0.35)
    elif scenario == "recovery_side":
        init_supine_pose(model, data, roll_rad=0.5 * math.pi - 0.08, settle_s=0.35)
    elif scenario == "recovery_tail_gimbal":
        init_tail_down_gimbal_pose(model, data, gimbal_yaw_rad=-1.21, gimbal_pitch_rad=0.26, settle_s=0.35)
    elif scenario in ("terrain_washboard", "terrain_washboard_fast"):
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.0
        data.qpos[1] = 2.40 if scenario == "terrain_washboard_fast" else 2.20
        mujoco.mj_forward(model, data)
    elif scenario in ("terrain_steps", "terrain_step_climb"):
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.65 if scenario == "terrain_step_climb" else 0.40
        data.qpos[1] = -2.20
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_curb_60mm":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.50
        data.qpos[1] = -4.20
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_curb_90mm":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.50
        data.qpos[1] = -5.60
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_curb_90mm_skew":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.50
        data.qpos[1] = -5.85
        yaw_skew = math.radians(20.0)
        data.qpos[3] = math.cos(0.5 * yaw_skew)
        data.qpos[4] = 0.0
        data.qpos[5] = 0.0
        data.qpos[6] = math.sin(0.5 * yaw_skew)
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_curb_120mm":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.50
        data.qpos[1] = -7.00
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_jump_onto_curb_asym":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 0.85
        data.qpos[1] = -3.65  # Straddle +Y edge of 60mm curb (right wheel lands on curb, left on floor)
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_jump_off_curb":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 1.95
        data.qpos[1] = -5.60  # Centered on top of 90mm curb (x=1.60..2.80)
        data.qpos[2] += 0.090
        mujoco.mj_forward(model, data)
    elif scenario == "terrain_jump_late_clip":
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[0] = 1.02
        data.qpos[1] = -4.20  # Approach 60mm curb riser at x=1.60 and jump intentionally late (wheels clip lip)
        mujoco.mj_forward(model, data)
    else:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)

    if on_init is not None:
        on_init(model, data)

    dt = float(model.opt.timestep)
    user_action = None
    bridge = SlrControlBridge(control_hz=control_hz, sim_dt_s=dt, delay_steps=delay_ms)
    n_steps = int(round(duration_s / dt))

    base_id = model.body("base_link").id
    base_col_id = model.geom("base_link_col").id
    floor_id = model.geom("floor").id

    upper_geom_ids = {
        model.geom("base_link_col").id,
        model.geom("yaw_link_col").id,
        model.geom("pitch_link_col").id,
    }
    leg_geom_ids = {
        model.geom("left_thigh_col").id,
        model.geom("left_shank_col").id,
        model.geom("left_wheel_col").id,
        model.geom("right_thigh_col").id,
        model.geom("right_shank_col").id,
        model.geom("right_wheel_col").id,
    }

    y_start = float(data.qpos[1])
    x_start = float(data.qpos[0])
    t_hist = np.zeros(n_steps)
    pitch_hist = np.zeros(n_steps)
    roll_hist = np.zeros(n_steps)
    yaw_hist = np.zeros(n_steps)
    dyaw_gt_hist = np.zeros(n_steps)
    x_gt_hist = np.zeros(n_steps)
    vx_gt_hist = np.zeros(n_steps)
    vx_est_hist = np.zeros(n_steps)
    vx_ref_hist = np.zeros(n_steps)
    wz_ref_hist = np.zeros(n_steps)
    l0_ref_hist = np.zeros(n_steps)
    l0_l_hist = np.zeros(n_steps)
    l0_r_hist = np.zeros(n_steps)
    fn_l_hist = np.zeros(n_steps)
    fn_r_hist = np.zeros(n_steps)
    airborne_hist = np.zeros(n_steps)
    rec_phase_hist = np.zeros(n_steps, dtype=np.int32)
    g_yaw_w_hist = np.zeros(n_steps)
    g_pitch_w_hist = np.zeros(n_steps)
    g_yaw_rel_hist = np.zeros(n_steps)
    g_yaw_ref_hist = np.zeros(n_steps)
    base_z_hist = np.zeros(n_steps)
    tau_hist = np.zeros((n_steps, SLR_ACT_COUNT))
    loop_res_hist = np.zeros(n_steps)
    max_loop_per_name = {k: 0.0 for k in LOOP_NAMES}

    survived = True
    survived_s = duration_s
    fall_reason = ""
    fault_count = 0
    nan_detected = False
    self_collision_steps = 0
    airborne_ticks = 0
    rec_settle_time_s: float | None = None
    n_valid = 0

    is_recovery = scenario.startswith("recovery_") or scenario == "fallen_limp_hold_r"
    max_est_power_w = 0.0
    min_power_scale = 1.0
    hold_r_limp_ok = True
    hold_r_abort_ok = True
    hold_r_settled_ticks = 0
    hold_r_handed_off = False

    for k in range(n_steps):
        t = k * dt

        mode = SLR_MODE_STAND
        chassis_mode = SLR_CHASSIS_INDEPENDENT
        l0_ref = 0.175
        vx_ref = 0.0
        wz_ref = 0.0
        g_yaw_ref = 0.0
        g_world = 0
        jump_trig = 0
        climb_trig = 0
        power_limit_w = 0.0

        if scenario == "stand":
            if t < 1.8:
                l0_ref = 0.175
            elif t < 3.4:
                l0_ref = 0.145
            else:
                l0_ref = 0.195
        elif scenario == "fallen_limp_hold_r":
            l0_ref = 0.125
            if t < 0.8:
                # Fallen & user requests STAND -> must stay limp SAFE_STOP (zero torque)
                mode = SLR_MODE_STAND
            elif t < 1.4:
                # Hold R briefly (0.6s, before standing up)
                mode = SLR_MODE_RECOVERY
            elif t < 2.0:
                # Release R early -> must return to limp SAFE_STOP (zero torque)
                mode = 0  # SLR_MODE_SAFE_STOP
            elif not hold_r_handed_off:
                # Hold R continuously until settled upright
                mode = SLR_MODE_RECOVERY
            else:
                # Handed off to STAND after full recovery
                mode = SLR_MODE_STAND
        elif is_recovery:
            mode = SLR_MODE_RECOVERY
            l0_ref = 0.125
        elif scenario in ("move_cruise", "move_delay_2ms"):
            mode = SLR_MODE_MOVE
            if 0.6 <= t < 3.0:
                vx_ref = 1.0
            else:
                vx_ref = 0.0
        elif scenario == "move_turn":
            mode = SLR_MODE_MOVE
            if 0.5 <= t < 2.2:
                vx_ref = 0.0
                wz_ref = 1.5
            elif 2.5 <= t < 4.5:
                vx_ref = 0.8
                wz_ref = -1.5
            else:
                vx_ref = 0.0
                wz_ref = 0.0
        elif scenario == "bump_liftoff":
            mode = SLR_MODE_MOVE
            if 0.4 <= t < 2.8:
                vx_ref = 0.8
            else:
                vx_ref = 0.0
        elif scenario == "gimbal_stab":
            mode = SLR_MODE_MOVE
            g_world = 1
            if 0.5 <= t < 2.5:
                vx_ref = 0.8
                wz_ref = 1.5
                l0_ref = 0.150
            elif 2.5 <= t < 4.5:
                vx_ref = 0.8
                wz_ref = -1.5
                l0_ref = 0.195
            else:
                vx_ref = 0.0
                wz_ref = 0.0
                l0_ref = 0.175
        elif scenario == "follow_gimbal":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            if 0.5 <= t < 2.5:
                g_yaw_ref = 1.2
                vx_ref = 0.6
            elif 2.5 <= t < 4.5:
                g_yaw_ref = -0.8
                vx_ref = 0.6
            else:
                g_yaw_ref = -0.8
                vx_ref = 0.0
        elif scenario == "spin_in_place":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_SPIN
            g_world = 1
            g_yaw_ref = 0.0
            wz_ref = 2.8 if 0.5 <= t < 4.8 else 0.0
            if t >= 4.8:
                chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
        elif scenario == "jump":
            mode = SLR_MODE_STAND
            g_world = 1
            l0_ref = 0.175
            # Hold Space for 0.40s to crouch & hold charge, then release at t=1.40s to launch
            if 1.0 <= t < 1.40:
                jump_trig = 1
        elif scenario == "jump_forward":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            l0_ref = 0.175
            # Accelerate to 1.0 m/s, pre-lean crouch at t=1.40..1.75s, launch forward, land & brake smoothly
            if t < 2.60:
                vx_ref = 1.00
            else:
                vx_ref = 0.0
            if 1.40 <= t < 1.75:
                jump_trig = 1
        elif scenario == "spin_move":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_SPIN
            g_world = 1
            g_yaw_ref = 0.0
            wz_ref = 2.6 if 0.5 <= t < 4.8 else 0.0
            vx_ref = 0.6 if 0.8 <= t < 4.5 else 0.0
            if t >= 4.8:
                chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
        elif scenario == "bank_turn":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            if 0.5 <= t < 2.5:
                vx_ref = 1.0
                wz_ref = 1.5
            elif 2.8 <= t < 4.8:
                vx_ref = 1.0
                wz_ref = -1.5
            else:
                vx_ref = 0.0
                wz_ref = 0.0
        elif scenario == "terrain_slope":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            if 0.4 <= t < 2.6:
                vx_ref = 0.8
            elif 2.6 <= t < 4.8:
                # Hold position on the 12-deg slope for 2.2s (anti-rollback test)
                vx_ref = 0.0
            elif 4.8 <= t < 6.8:
                vx_ref = 0.8
            else:
                vx_ref = 0.0
        elif scenario == "terrain_slope_jump":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            if 0.4 <= t < 5.0:
                vx_ref = 0.85
            else:
                vx_ref = 0.0
            # Trigger mid-slope uphill jump and landing on the 12-deg ramp
            if 2.1 <= t < 2.35:
                jump_trig = 1
        elif scenario == "terrain_washboard":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            vx_ref = 0.9 if 0.4 <= t < 5.6 else 0.0
        elif scenario == "terrain_washboard_fast":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            if t < 3.8:
                # Pass 1: high leg (0.200 m) at 1.35 m/s across symmetric + staggered washboard
                l0_ref = 0.200
                vx_ref = 1.35 if 0.3 <= t < 3.4 else 0.0
            else:
                # Pass 2: low leg (0.125 m) at -1.30 m/s back across staggered + symmetric washboard
                l0_ref = 0.125
                vx_ref = -1.30 if 4.1 <= t < 7.1 else 0.0
        elif scenario == "terrain_steps":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            vx_ref = 0.6 if 0.4 <= t < 4.6 else 0.0
            # Jump 1 onto 35 mm step (x=1.20m), Jump 2 onto 70 mm step (x=2.00m)
            if (1.65 <= t < 1.95) or (3.15 <= t < 3.45):
                jump_trig = 1
        elif scenario == "terrain_step_climb":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            l0_ref = 0.200
            if 0.3 <= t < 3.5:
                # Hold B + W to climb 35mm -> 70mm steps at operator leg length (0.200 m)
                climb_trig = 1
                vx_ref = 0.45
            else:
                # Release B -> cancel / release climb logic
                climb_trig = 0
                vx_ref = 0.0
        elif scenario == "terrain_curb_60mm":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            # Keep default l0_ref = 0.175 m (verify Plan B climbs 60mm without forcing 0.202m)
            if 0.3 <= t < 2.8:
                climb_trig = 1
                vx_ref = 1.00
            else:
                climb_trig = 0
                vx_ref = 0.0
        elif scenario == "terrain_curb_90mm":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            l0_ref = 0.200
            if 0.3 <= t < 3.0:
                # Hold B + W at 1.0 m/s into 90mm curb with operator leg length 0.200 m (clamped to 0.195 m compliance cap)
                climb_trig = 1
                vx_ref = 1.00
            else:
                climb_trig = 0
                vx_ref = 0.0
        elif scenario == "terrain_curb_90mm_skew":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 0
            l0_ref = 0.200
            if 0.3 <= t < 3.5:
                # Approach 90mm curb at +20 deg yaw skew with B + W and operator leg length 0.200 m
                climb_trig = 1
                vx_ref = 1.00
            else:
                climb_trig = 0
                vx_ref = 0.0
        elif scenario == "terrain_curb_120mm":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            l0_ref = 0.200
            if 0.3 <= t < 3.0:
                # Approach 120mm high curb at 1.25 m/s with B + W and high leg length
                climb_trig = 1
                vx_ref = 1.25
            else:
                climb_trig = 0
                vx_ref = 0.0
        elif scenario == "terrain_jump_onto_curb_asym":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            l0_ref = 0.175
            if 0.3 <= t < 2.2:
                vx_ref = 1.05
            else:
                vx_ref = 0.0
            if 0.80 <= t < 1.12:
                jump_trig = 1
        elif scenario == "terrain_jump_off_curb":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            l0_ref = 0.175
            if 0.4 <= t < 2.4:
                vx_ref = 0.85
            else:
                vx_ref = 0.0
            if 0.85 <= t < 1.15:
                jump_trig = 1
        elif scenario == "terrain_jump_late_clip":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_INDEPENDENT
            g_world = 1
            l0_ref = 0.175
            if 0.3 <= t < 1.8:
                vx_ref = 1.00
            else:
                vx_ref = 0.0
            # Launch right at the 60mm curb riser (x ~= 1.55m) so wheels clip the lip
            if 0.85 <= t < 1.15:
                jump_trig = 1
        elif scenario == "power_limit_cruise":
            mode = SLR_MODE_MOVE
            chassis_mode = SLR_CHASSIS_FOLLOW_GIMBAL
            g_world = 1
            power_limit_w = 45.0
            if 0.5 <= t < 3.2:
                vx_ref = 1.80
            else:
                vx_ref = 0.0

        data.xfrc_applied[base_id, :] = 0.0
        if scenario == "push" and 2.0 <= t < 2.1:
            data.xfrc_applied[base_id, 0] = 15.0

        sensor = bridge.pack_sensor_frame(model, data)
        ucmd = SlrUserCommand()
        ucmd.target_mode = mode
        ucmd.target_vx_mps = vx_ref
        ucmd.target_yaw_rate_radps = wz_ref
        ucmd.target_leg_length_m = l0_ref
        ucmd.target_roll_rad = 0.0
        ucmd.target_gimbal_yaw_rad = g_yaw_ref
        ucmd.target_gimbal_pitch_rad = 0.0
        ucmd.gimbal_world_frame = g_world
        ucmd.chassis_mode = chassis_mode
        ucmd.jump_trigger = jump_trig
        ucmd.chassis_follow_offset_rad = 0.0
        ucmd.climb_trigger = climb_trig
        ucmd.power_limit_w = power_limit_w

        applied_tau, raw_cmd = bridge.step(sensor, ucmd)
        if float(bridge.state.est_chassis_power_w) > max_est_power_w:
            max_est_power_w = float(bridge.state.est_chassis_power_w)
        if float(bridge.state.power_scale) < min_power_scale:
            min_power_scale = float(bridge.state.power_scale)
        if scenario == "fallen_limp_hold_r":
            if t < 0.78 and (raw_cmd.active_mode != 0 or float(np.max(np.abs(applied_tau))) > 1e-6):
                hold_r_limp_ok = False
            if 1.42 <= t < 1.98 and (raw_cmd.active_mode != 0 or float(np.max(np.abs(applied_tau))) > 1e-6):
                hold_r_abort_ok = False
            if t >= 2.0 and not hold_r_handed_off:
                if int(bridge.state.rec_phase) == SLR_REC_LQR_SETTLE:
                    hold_r_settled_ticks += 1
                    if hold_r_settled_ticks >= 250:
                        hold_r_handed_off = True
                else:
                    hold_r_settled_ticks = 0
        if raw_cmd.fault_flags != 0:
            fault_count += 1

        data.ctrl[:] = applied_tau
        mujoco.mj_step(model, data)

        if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
            nan_detected = True
            survived = False
            survived_s = t
            fall_reason = "NaN detected"
            break

        # Offline ground-truth metrics (never fed back to controller)
        yaw, pitch, roll = quat_wxyz_to_euler_zyx(data.qpos[3:7])
        vx_world = float(data.qvel[0] * math.cos(yaw) + data.qvel[1] * math.sin(yaw))
        dyaw_gt = float(data.qvel[5])
        kin_l = bridge.leg_fk(sensor.joint_pos[0], sensor.joint_pos[1])
        kin_r = bridge.leg_fk(sensor.joint_pos[3], sensor.joint_pos[4])

        if count_self_collisions(model, data, upper_geom_ids, leg_geom_ids) > 0:
            self_collision_steps += 1

        if bridge.state.est.airborne:
            airborne_ticks += 1

        rec_phase = int(bridge.state.rec_phase)
        if is_recovery and rec_phase == SLR_REC_LQR_SETTLE and rec_settle_time_s is None:
            rec_settle_time_s = t

        t_hist[k] = t
        pitch_hist[k] = pitch
        roll_hist[k] = roll
        yaw_hist[k] = yaw
        dyaw_gt_hist[k] = dyaw_gt
        x_gt_hist[k] = float(data.qpos[0])
        vx_gt_hist[k] = vx_world
        vx_est_hist[k] = float(bridge.state.est.vx_est_mps)
        vx_ref_hist[k] = vx_ref
        wz_ref_hist[k] = wz_ref
        l0_ref_hist[k] = l0_ref
        l0_l_hist[k] = kin_l.l0_m
        l0_r_hist[k] = kin_r.l0_m
        fn_l_hist[k] = float(bridge.state.est.fn_left_n)
        fn_r_hist[k] = float(bridge.state.est.fn_right_n)
        airborne_hist[k] = float(bridge.state.est.airborne)
        rec_phase_hist[k] = rec_phase
        gy_w, gp_w, _ = quat_wxyz_to_euler_zyx(sensor.gimbal_imu_quat)
        g_yaw_w_hist[k] = gy_w
        g_pitch_w_hist[k] = gp_w
        g_yaw_rel_hist[k] = math.atan2(math.sin(float(sensor.joint_pos[6])), math.cos(float(sensor.joint_pos[6])))
        g_yaw_ref_hist[k] = g_yaw_ref
        base_z_hist[k] = float(data.qpos[2])
        tau_hist[k] = applied_tau
        n_valid = k + 1

        res = compute_loop_residuals_mm(model, data)
        step_max = 0.0
        for lname, val in res.items():
            if val > max_loop_per_name[lname]:
                max_loop_per_name[lname] = val
            if val > step_max:
                step_max = val
        loop_res_hist[k] = step_max

        if on_step is not None:
            action = on_step(
                k, t, duration_s, model, data, bridge, raw_cmd,
                applied_tau, kin_l, kin_r, yaw, pitch, roll, step_max,
            )
            if action in ("skip", "replay", "stop"):
                user_action = action
                survived_s = t
                break

        # Fall detection (skipped during pre-settle phases of SLR_MODE_RECOVERY and active step-climb stand)
        check_fall = (
            ((not is_recovery) or (rec_settle_time_s is not None and t >= rec_settle_time_s + 0.3))
            and (scenario != "terrain_step_climb" or t >= 6.5)
            and (scenario != "terrain_curb_60mm" or t >= 3.5)
            and (scenario != "terrain_curb_90mm" or t >= 3.5)
            and (scenario != "terrain_curb_90mm_skew" or t >= 4.5)
            and (scenario != "terrain_curb_120mm" or t >= 4.5)
        )
        if check_fall:
            chassis_hit_floor = False
            for c in range(data.ncon):
                g1, g2 = data.contact[c].geom1, data.contact[c].geom2
                if (g1 == base_col_id and g2 == floor_id) or (g2 == base_col_id and g1 == floor_id):
                    chassis_hit_floor = True
                    break
            if abs(pitch) > 0.8 or abs(roll) > 0.8 or chassis_hit_floor:
                survived = False
                survived_s = t
                fall_reason = f"pitch={pitch:.3f}, roll={roll:.3f}, chassis_hit={chassis_hit_floor}"
                break

    # Trim histories
    t_h = t_hist[:n_valid]
    pitch_h = pitch_hist[:n_valid]
    roll_h = roll_hist[:n_valid]
    dyaw_h = dyaw_gt_hist[:n_valid]
    x_h = x_gt_hist[:n_valid]
    vx_gt_h = vx_gt_hist[:n_valid]
    vx_est_h = vx_est_hist[:n_valid]
    vx_ref_h = vx_ref_hist[:n_valid]
    wz_ref_h = wz_ref_hist[:n_valid]
    l0_ref_h = l0_ref_hist[:n_valid]
    l0_l_h = l0_l_hist[:n_valid]
    l0_r_h = l0_r_hist[:n_valid]
    tau_h = tau_hist[:n_valid]
    loop_h = loop_res_hist[:n_valid]

    # Steady-state window selection
    if scenario == "stand":
        ss_mask = ((t_h >= 0.8) & (t_h < 1.8)) | ((t_h >= 2.4) & (t_h < 3.4)) | (t_h >= 4.0)
    elif scenario == "push":
        ss_mask = ((t_h >= 0.8) & (t_h < 2.0)) | (t_h >= 3.8)
    elif is_recovery:
        if rec_settle_time_s is not None:
            ss_mask = t_h >= (rec_settle_time_s + 0.8)
        else:
            ss_mask = t_h >= (duration_s - 1.0)
    elif scenario == "power_limit_cruise":
        ss_mask = t_h >= 0.8
    elif scenario in ("move_cruise", "move_delay_2ms"):
        ss_mask = ((t_h >= 1.5) & (t_h < 3.0)) | (t_h >= 4.5)
    elif scenario == "move_turn":
        ss_mask = ((t_h >= 1.0) & (t_h < 2.2)) | ((t_h >= 3.2) & (t_h < 4.5)) | (t_h >= 5.2)
    else:
        ss_mask = t_h >= 0.8

    if not np.any(ss_mask):
        ss_mask = np.ones(n_valid, dtype=bool)

    pitch_rms = float(np.sqrt(np.mean(pitch_h[ss_mask] ** 2)))
    pitch_max = float(np.max(np.abs(pitch_h)))
    roll_rms = float(np.sqrt(np.mean(roll_h[ss_mask] ** 2)))
    roll_max = float(np.max(np.abs(roll_h)))

    l0_err_l = l0_l_h[ss_mask] - l0_ref_h[ss_mask]
    l0_err_r = l0_r_h[ss_mask] - l0_ref_h[ss_mask]
    l0_rms_mm = float(np.sqrt(0.5 * (np.mean(l0_err_l**2) + np.mean(l0_err_r**2)))) * 1000.0
    wheel_drift_m = float(np.max(np.abs(x_h[ss_mask] - x_h[0])))
    max_x_excursion_m = float(np.max(np.abs(x_h - x_start)))

    peak_tau_abs = np.max(np.abs(tau_h), axis=0)
    ss_peak_tau_abs = np.max(np.abs(tau_h[ss_mask]), axis=0)
    peak_ratio = {ACTUATOR_NAMES[i]: round(float(peak_tau_abs[i] / TORQUE_LIMITS_NM[i]), 4) for i in range(SLR_ACT_COUNT)}
    ss_peak_ratio = {ACTUATOR_NAMES[i]: round(float(ss_peak_tau_abs[i] / TORQUE_LIMITS_NM[i]), 4) for i in range(SLR_ACT_COUNT)}

    # Extra Phase 4 metrics
    vx_cruise_rms = 0.0
    stop_residual_vx = 0.0
    wz_rms = 0.0
    g_yaw_rms = 0.0
    g_pitch_rms = 0.0
    if scenario in ("move_cruise", "move_delay_2ms"):
        c_mask = (t_h >= 1.6) & (t_h < 3.0)
        if np.any(c_mask):
            vx_cruise_rms = float(np.sqrt(np.mean((vx_gt_h[c_mask] - vx_ref_h[c_mask]) ** 2)))
        s_mask = t_h >= 4.2
        if np.any(s_mask):
            stop_residual_vx = float(np.max(np.abs(vx_gt_h[s_mask])))
    elif scenario == "move_turn":
        w_mask = ((t_h >= 1.1) & (t_h < 2.2)) | ((t_h >= 3.2) & (t_h < 4.5))
        if np.any(w_mask):
            wz_rms = float(np.sqrt(np.mean((dyaw_h[w_mask] - wz_ref_h[w_mask]) ** 2)))
    elif scenario == "gimbal_stab":
        g_mask = t_h >= 0.5
        if np.any(g_mask):
            g_yaw_rms = float(np.sqrt(np.mean(g_yaw_w_hist[:n_valid][g_mask] ** 2)))
            g_pitch_rms = float(np.sqrt(np.mean(g_pitch_w_hist[:n_valid][g_mask] ** 2)))

    # Plot 4-panel waveform
    plot_path = RESULTS_DIR / f"verify_headless_{scenario}.png"
    if save_plot:
        fig, axes = plt.subplots(4, 1, figsize=(10.5, 9.5), sharex=True)

        axes[0].plot(t_h, pitch_h, label="pitch [rad]")
        axes[0].plot(t_h, roll_h, label="roll [rad]")
        axes[0].set_ylabel("Attitude [rad]")
        axes[0].set_title(f"SLR Headless Verification: {scenario} ({control_hz:.0f} Hz, delay={delay_ms} ms)")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(loc="upper right")

        if scenario == "gimbal_stab":
            axes[1].plot(t_h, g_yaw_w_hist[:n_valid], label="gimbal_yaw_world [rad]")
            axes[1].plot(t_h, g_pitch_w_hist[:n_valid], label="gimbal_pitch_world [rad]")
            axes[1].set_ylabel("Gimbal World [rad]")
            ax1_r = axes[1].twinx()
            ax1_r.plot(t_h, yaw_hist[:n_valid], color="tab:green", alpha=0.5, label="chassis_yaw [rad]")
            ax1_r.set_ylabel("Chassis Yaw [rad]", color="tab:green")
        elif scenario.startswith("move_") or scenario == "bump_liftoff":
            axes[1].plot(t_h, vx_ref_h, "k--", lw=1.2, label="vx_ref [m/s]")
            axes[1].plot(t_h, vx_gt_h, label="vx_gt [m/s]")
            axes[1].plot(t_h, vx_est_h, ":", lw=1.4, label="vx_est [m/s]")
            axes[1].set_ylabel("Velocity [m/s]")
            ax1_r = axes[1].twinx()
            if scenario == "move_turn":
                ax1_r.plot(t_h, wz_ref_h, "g--", alpha=0.6, label="wz_ref")
                ax1_r.plot(t_h, dyaw_h, color="tab:green", alpha=0.75, label="wz_gt")
                ax1_r.set_ylabel("Yaw Rate [rad/s]", color="tab:green")
            else:
                ax1_r.plot(t_h, l0_l_h * 1e3, color="tab:green", alpha=0.7, label="L0_L [mm]")
                ax1_r.set_ylabel("Leg L0 [mm]", color="tab:green")
        else:
            axes[1].plot(t_h, l0_ref_h * 1e3, "k--", lw=1.2, label="L0_ref [mm]")
            axes[1].plot(t_h, l0_l_h * 1e3, label="L0_left [mm]")
            axes[1].plot(t_h, l0_r_h * 1e3, ":", lw=1.5, label="L0_right [mm]")
            ax1_r = axes[1].twinx()
            ax1_r.plot(t_h, (x_h - x_start) * 1e3, color="tab:green", alpha=0.75, label="dx_gt [mm]")
            ax1_r.set_ylabel("Base ΔX [mm]", color="tab:green")
            axes[1].set_ylabel("Leg L0 [mm]")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(loc="upper left")

        axes[2].plot(t_h, tau_h[:, 0], label="left_hip [Nm]")
        axes[2].plot(t_h, tau_h[:, 1], label="left_crank [Nm]")
        axes[2].plot(t_h, tau_h[:, 2], label="left_wheel [Nm]")
        axes[2].set_ylabel("Torque [Nm]")
        axes[2].grid(True, alpha=0.3)
        axes[2].legend(loc="upper right")

        axes[3].plot(t_h, loop_h, color="tab:red", label="max loop residual [mm]")
        axes[3].axhline(0.5, color="k", ls="--", lw=0.8, alpha=0.5, label="0.5 mm")
        if is_recovery:
            ax3_r = axes[3].twinx()
            ax3_r.step(t_h, rec_phase_hist[:n_valid], where="post", color="tab:purple", alpha=0.65, label="rec_phase")
            ax3_r.set_ylabel("Rec Phase", color="tab:purple")
        elif scenario == "bump_liftoff":
            ax3_r = axes[3].twinx()
            ax3_r.plot(t_h, fn_l_hist[:n_valid], color="tab:blue", alpha=0.6, label="Fn_L [N]")
            ax3_r.set_ylabel("Fn [N]", color="tab:blue")
        axes[3].set_ylabel("Loop Res [mm]")
        axes[3].set_xlabel("Time [s]")
        axes[3].grid(True, alpha=0.3)
        axes[3].legend(loc="upper right")

        fig.tight_layout()
        fig.savefig(plot_path, dpi=140)
        plt.close(fig)

    max_loop_overall = max(max_loop_per_name.values())
    max_ss_ratio = max(ss_peak_ratio.values())

    if scenario == "fallen_limp_hold_r":
        post_mask = t_h >= 6.5
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and hold_r_limp_ok
            and hold_r_abort_ok
            and hold_r_handed_off
            and post_pitch_rms < 0.03
            and max_loop_overall < 1.0
        )
    elif is_recovery:
        if scenario in ("recovery_side", "recovery_tail_gimbal"):
            max_dx_limit = 0.55
        elif scenario == "recovery_supine":
            max_dx_limit = 0.40
        else:
            max_dx_limit = 0.18
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and rec_settle_time_s is not None
            and (
                (scenario == "recovery_tail_gimbal" and self_collision_steps <= 1300)
                or self_collision_steps == 0
            )
            and max_x_excursion_m < max_dx_limit
            and pitch_rms < 0.03
            and roll_rms < 0.03
            and l0_rms_mm < 5.0
            and max_ss_ratio < 0.70
            and max_loop_overall < (1.5 if scenario in ("recovery_supine", "recovery_side", "recovery_tail_gimbal") else 1.0)
        )
    elif scenario == "gimbal_stab":
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and g_yaw_rms < 0.03
            and g_pitch_rms < 0.02
            and pitch_rms < 0.08
            and roll_rms < 0.12
            and max_loop_overall < 0.80
        )
    elif scenario == "follow_gimbal":
        # Verify chassis converges to gimbal heading after each step turn
        settle_mask = (t_h >= 4.7) if np.any(t_h >= 4.7) else np.ones_like(t_h, dtype=bool)
        follow_final_rel_yaw = float(np.sqrt(np.mean(g_yaw_rel_hist[:n_valid][settle_mask] ** 2)))
        gimbal_err_arr = np.arctan2(
            np.sin(g_yaw_w_hist[:n_valid][settle_mask] - g_yaw_ref_hist[:n_valid][settle_mask]),
            np.cos(g_yaw_w_hist[:n_valid][settle_mask] - g_yaw_ref_hist[:n_valid][settle_mask]),
        )
        gimbal_settle_rms = float(np.sqrt(np.mean(gimbal_err_arr ** 2)))
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and follow_final_rel_yaw < 0.06
            and gimbal_settle_rms < 0.04
            and pitch_rms < 0.08
            and roll_rms < 0.06
            and max_loop_overall < 0.80
        )
    elif scenario == "spin_in_place":
        spin_mask = (t_h >= 1.2) & (t_h < 4.6)
        spin_wz_mean = float(np.mean(dyaw_gt_hist[:n_valid][spin_mask])) if np.any(spin_mask) else 0.0
        spin_gyaw_rms = float(np.sqrt(np.mean(g_yaw_w_hist[:n_valid][spin_mask] ** 2))) if np.any(spin_mask) else 99.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and spin_wz_mean > 2.2
            and spin_gyaw_rms < 0.05
            and pitch_rms < 0.08
            and roll_rms < 0.06
            and max_loop_overall < 0.80
        )
    elif scenario == "jump":
        pre_z = float(np.mean(base_z_hist[:n_valid][(t_h >= 0.4) & (t_h < 0.9)])) if np.any(t_h >= 0.4) else 0.22
        jump_apex_gain_m = float(np.max(base_z_hist[:n_valid]) - pre_z)
        post_mask = t_h >= 2.5
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and jump_apex_gain_m > 0.04
            and post_pitch_rms < 0.04
            and max_loop_overall < 1.20
        )
    elif scenario == "jump_forward":
        pre_z = float(np.mean(base_z_hist[:n_valid][(t_h >= 0.8) & (t_h < 1.3)])) if np.any(t_h >= 0.8) else 0.22
        jump_apex_gain_m = float(np.max(base_z_hist[:n_valid][(t_h >= 1.7) & (t_h < 2.6)]) - pre_z)
        x_at_launch = float(x_h[int(min(n_valid - 1, round(1.75 / dt)))])
        x_at_land = float(x_h[int(min(n_valid - 1, round(2.35 / dt)))])
        jump_forward_dx_m = x_at_land - x_at_launch
        post_mask = t_h >= 3.5
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and jump_apex_gain_m > 0.045
            and jump_forward_dx_m > 0.25
            and post_pitch_rms < 0.04
            and max_loop_overall < 1.20
        )
    elif scenario == "spin_move":
        spin_mask = (t_h >= 1.2) & (t_h < 4.4)
        spin_wz_mean = float(np.mean(dyaw_gt_hist[:n_valid][spin_mask])) if np.any(spin_mask) else 0.0
        spin_gyaw_rms = float(np.sqrt(np.mean(g_yaw_w_hist[:n_valid][spin_mask] ** 2))) if np.any(spin_mask) else 99.0
        net_dx_m = float(x_h[-1] - x_start)
        net_dy_m = float(data.qpos[1] - y_start)
        spin_drift_deg = abs(math.degrees(math.atan2(net_dy_m, max(1e-6, net_dx_m))))
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and spin_wz_mean > 2.0
            and net_dx_m > 0.80
            and spin_drift_deg < 5.0
            and spin_gyaw_rms < 0.06
            and pitch_rms < 0.12
            and roll_rms < 0.08
            and max_loop_overall < 0.90
        )
    elif scenario == "bank_turn":
        left_mask = (t_h >= 1.1) & (t_h < 2.3)
        right_mask = (t_h >= 3.4) & (t_h < 4.6)
        roll_left_mean = float(np.mean(roll_h[left_mask])) if np.any(left_mask) else 0.0
        roll_right_mean = float(np.mean(roll_h[right_mask])) if np.any(right_mask) else 0.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and roll_left_mean < -0.05
            and roll_right_mean > +0.05
            and pitch_rms < 0.08
            and max_loop_overall < 0.85
        )
    elif scenario == "terrain_slope":
        hold_mask = (t_h >= 3.8) & (t_h < 4.7)
        hold_xs = x_h[hold_mask] if np.any(hold_mask) else np.array([0.0])
        slope_hold_drift_m = float(np.max(np.abs(hold_xs - hold_xs[0])))
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and slope_hold_drift_m < 0.06
            and final_z_m > 0.45
            and pitch_rms < 0.08
            and roll_rms < 0.05
            and max_loop_overall < 0.85
        )
    elif scenario == "terrain_slope_jump":
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and airborne_ticks >= 30
            and final_z_m > 0.35
            and pitch_rms < 0.12
            and roll_rms < 0.08
            and max_loop_overall < 1.20
        )
    elif scenario == "terrain_washboard":
        wb_dx_m = float(x_h[-1] - x_start)
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and wb_dx_m > 3.50
            and pitch_rms < 0.08
            and roll_rms < 0.08
            and max_loop_overall < 1.20
        )
    elif scenario == "terrain_washboard_fast":
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and max_x_excursion_m > 3.20
            and pitch_rms < 0.10
            and roll_rms < 0.10
            and max_loop_overall < 1.20
        )
    elif scenario == "terrain_steps":
        init_z_m = float(base_z_hist[0])
        final_z_gain_m = float(np.mean(base_z_hist[max(0, n_valid - 500) : n_valid]) - init_z_m)
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and final_z_gain_m > 0.055
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_step_climb":
        post_mask = t_h >= 6.8
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and final_x_m > 1.25
            and post_pitch_rms < 0.04
            and max_loop_overall < 1.20
        )
    elif scenario == "terrain_curb_60mm":
        post_mask = t_h >= 7.8
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and final_x_m > 1.68
            and final_z_m > 0.12
            and post_pitch_rms < 0.04
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_curb_90mm":
        post_mask = t_h >= 4.0
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and 1.68 < final_x_m < 2.75
            and final_z_m > 0.18
            and post_pitch_rms < 0.04
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_curb_90mm_skew":
        post_mask = t_h >= 5.0
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and final_x_m > 1.65
            and final_z_m > 0.18
            and post_pitch_rms < 0.05
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_curb_120mm":
        post_mask = t_h >= 5.0
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        final_z_m = float(base_z_hist[n_valid - 1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and final_x_m > 1.68
            and final_z_m > 0.21
            and post_pitch_rms < 0.05
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_jump_onto_curb_asym":
        post_mask = t_h >= 3.2
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and airborne_ticks >= 30
            and final_x_m > 1.65
            and post_pitch_rms < 0.05
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_jump_off_curb":
        post_mask = t_h >= 3.2
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        final_x_m = float(x_h[-1])
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and airborne_ticks >= 30
            and final_x_m > 2.85
            and post_pitch_rms < 0.05
            and max_loop_overall < 1.50
        )
    elif scenario == "terrain_jump_late_clip":
        post_mask = t_h >= 3.2
        post_pitch_rms = float(np.sqrt(np.mean(pitch_h[post_mask] ** 2))) if np.any(post_mask) else 99.0
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and post_pitch_rms < 0.05
            and max_loop_overall < 1.50
        )
    elif scenario == "power_limit_cruise":
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and max_est_power_w <= 46.0
            and min_power_scale < 0.95
            and max_x_excursion_m > 1.50
            and pitch_rms < 0.10
            and roll_rms < 0.05
            and max_loop_overall < 0.80
        )
    elif scenario in ("move_cruise", "move_delay_2ms"):
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and vx_cruise_rms < 0.08
            and stop_residual_vx < 0.05
            and pitch_rms < 0.08
            and roll_rms < 0.05
            and l0_rms_mm < 6.0
            and max_ss_ratio < 0.75
            and max_loop_overall < 0.80
        )
    elif scenario == "move_turn":
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and wz_rms < 0.15
            and pitch_rms < 0.08
            and roll_rms < 0.12
            and l0_rms_mm < 10.0  # Banked turn (roll ~0.10 rad) requires +/-11 mm geometric leg differential
            and max_ss_ratio < 0.75
            and max_loop_overall < 0.80
        )
    elif scenario == "bump_liftoff":
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and pitch_rms < 0.10
            and roll_rms < 0.08
            and max_loop_overall < 1.0
        )
    else:
        passed = (
            survived
            and not nan_detected
            and fault_count == 0
            and pitch_rms < 0.03
            and roll_rms < 0.03
            and l0_rms_mm < 5.0
            and wheel_drift_m < 0.05
            and max_ss_ratio < 0.70
            and max_loop_overall < 0.50
        )

    rep = {
        "scenario": scenario,
        "control_hz": control_hz,
        "delay_ms": delay_ms,
        "survived": survived,
        "survived_s": round(survived_s, 3),
        "fall_reason": fall_reason,
        "nan_detected": nan_detected,
        "fault_count": fault_count,
        "pitch_rms_rad": round(pitch_rms, 5),
        "pitch_max_rad": round(pitch_max, 5),
        "roll_rms_rad": round(roll_rms, 5),
        "roll_max_rad": round(roll_max, 5),
        "leg_length_rms_mm": round(l0_rms_mm, 3),
        "wheel_drift_m": round(wheel_drift_m, 4),
        "max_x_excursion_m": round(max_x_excursion_m, 4),
        "peak_torque_ratio": peak_ratio,
        "steady_state_peak_torque_ratio": ss_peak_ratio,
        "max_loop_residual_mm": {k: round(v, 4) for k, v in max_loop_per_name.items()},
        "plot_path": str(plot_path) if save_plot else "",
        "pass": passed,
    }
    if user_action is not None:
        rep["user_action"] = user_action
    if is_recovery and scenario != "fallen_limp_hold_r":
        rep["rec_settle_time_s"] = round(rec_settle_time_s, 3) if rec_settle_time_s is not None else None
        rep["final_rec_phase"] = RECOVERY_PHASE_NAMES.get(int(rec_phase_hist[n_valid - 1]), "UNKNOWN")
        rep["self_collision_steps"] = self_collision_steps
    if scenario in ("move_cruise", "move_delay_2ms"):
        rep["vx_cruise_rms_mps"] = round(vx_cruise_rms, 4)
        rep["stop_residual_vx_mps"] = round(stop_residual_vx, 4)
    if scenario == "move_turn":
        rep["wz_rms_radps"] = round(wz_rms, 4)
    if scenario == "bump_liftoff":
        rep["airborne_ticks"] = airborne_ticks
    if scenario == "gimbal_stab":
        rep["gimbal_yaw_world_rms_rad"] = round(g_yaw_rms, 5)
        rep["gimbal_pitch_world_rms_rad"] = round(g_pitch_rms, 5)
    if scenario == "follow_gimbal":
        rep["follow_final_rel_yaw_rms_rad"] = round(follow_final_rel_yaw, 5)
        rep["gimbal_settle_yaw_rms_rad"] = round(gimbal_settle_rms, 5)
    if scenario == "spin_in_place":
        rep["spin_wz_mean_radps"] = round(spin_wz_mean, 4)
        rep["spin_gimbal_yaw_rms_rad"] = round(spin_gyaw_rms, 5)
    if scenario == "jump":
        rep["jump_apex_gain_m"] = round(jump_apex_gain_m, 4)
        rep["airborne_ticks"] = airborne_ticks
    if scenario == "jump_forward":
        rep["jump_apex_gain_m"] = round(jump_apex_gain_m, 4)
        rep["jump_forward_dx_m"] = round(jump_forward_dx_m, 4)
        rep["airborne_ticks"] = airborne_ticks
    if scenario == "spin_move":
        rep["spin_wz_mean_radps"] = round(spin_wz_mean, 4)
        rep["spin_net_dx_m"] = round(net_dx_m, 4)
        rep["spin_net_dy_m"] = round(net_dy_m, 4)
        rep["spin_drift_deg"] = round(spin_drift_deg, 3)
        rep["spin_gimbal_yaw_rms_rad"] = round(spin_gyaw_rms, 5)
    if scenario == "bank_turn":
        rep["roll_left_turn_mean_rad"] = round(roll_left_mean, 5)
        rep["roll_right_turn_mean_rad"] = round(roll_right_mean, 5)
    if scenario == "terrain_slope":
        rep["slope_hold_drift_m"] = round(slope_hold_drift_m, 4)
        rep["final_base_z_m"] = round(final_z_m, 4)
    if scenario == "terrain_slope_jump":
        rep["final_base_z_m"] = round(final_z_m, 4)
        rep["airborne_ticks"] = int(airborne_ticks)
    if scenario == "terrain_washboard":
        rep["washboard_dx_m"] = round(wb_dx_m, 4)
    if scenario == "terrain_steps":
        rep["steps_final_z_gain_m"] = round(final_z_gain_m, 4)
    if scenario == "terrain_step_climb":
        rep["climb_final_x_m"] = round(final_x_m, 4)
        rep["climb_post_pitch_rms_rad"] = round(post_pitch_rms, 5)
    if scenario == "power_limit_cruise":
        rep["max_est_power_w"] = round(max_est_power_w, 2)
        rep["min_power_scale"] = round(min_power_scale, 4)
    if scenario == "fallen_limp_hold_r":
        rep["fallen_limp_zero_torque_ok"] = hold_r_limp_ok
        rep["early_release_limp_ok"] = hold_r_abort_ok
        rep["full_hold_r_stand_handoff"] = hold_r_handed_off
    return rep


def main() -> int:
    parser = argparse.ArgumentParser(description="SLR Phase 3B + Phase 4 Headless Verification Suite")
    parser.add_argument(
        "--scenario",
        choices=("all", "phase3b", "phase4", *ALL_SCENARIOS),
        default="all",
        help="Scenario or group to run",
    )
    parser.add_argument("--duration", type=float, default=None, help="Override duration per scenario [s]")
    parser.add_argument("--control-hz", type=float, default=1000.0, help="Control frequency [Hz]")
    args = parser.parse_args()

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    base_model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    terrain_model = mujoco.MjModel.from_xml_path(str(TERRAIN_SCENE_XML))

    if args.scenario == "all":
        names = list(ALL_SCENARIOS)
    elif args.scenario == "phase3b":
        names = ["stand", "push", "delay_2ms"]
    elif args.scenario == "phase4":
        names = [
            "recovery_rear",
            "recovery_front",
            "recovery_supine",
            "move_cruise",
            "move_turn",
            "move_delay_2ms",
            "bump_liftoff",
            "gimbal_stab",
        ]
    else:
        names = [args.scenario]

    reports = {}
    all_pass = True
    for name in names:
        d_ms = 2 if name in ("delay_2ms", "move_delay_2ms") else 0
        if name == "bump_liftoff":
            m = load_bump_model()
        elif name.startswith("terrain_"):
            m = terrain_model
        else:
            m = base_model
        rep = run_scenario(m, name, duration_s=args.duration, control_hz=args.control_hz, delay_ms=d_ms)
        reports[name] = rep
        all_pass = all_pass and rep["pass"]
        status = "PASS" if rep["pass"] else "FAIL"
        print(
            f"[{status}] {name:15s} | survived={rep['survived_s']:4.2f}s | "
            f"pitch_rms={rep['pitch_rms_rad']:.4f} | max_dx={rep['max_x_excursion_m']:.4f}m | "
            f"loop={max(rep['max_loop_residual_mm'].values()):.3f}mm"
        )

    out_json = RESULTS_DIR / "verify_headless_report.json"
    out_json.write_text(json.dumps(reports, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nReport saved to: {out_json}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
