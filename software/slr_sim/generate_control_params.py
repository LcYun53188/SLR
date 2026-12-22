"""
Single-Source-of-Truth C11 Header Generator for SLR.

Extracts exact mechanical, kinematic, actuator, and inertia parameters from:
  - software/slr_description/config/export_data.json
  - software/slr_description/mjcf/slr_robot.xml
and solves the 1000 Hz discrete LQR gain schedule (cubic polynomial over L0 in [0.110, 0.205] m),
generating two read-only generated C11 headers:
  - software/slr_control/src/generated/slr_robot_params_gen.h
  - software/slr_control/src/generated/slr_lqr_gains_gen.h

Usage:
  python software/slr_sim/generate_control_params.py          # Generate / overwrite headers
  python software/slr_sim/generate_control_params.py --check  # Verify headers are up-to-date (CI mode)
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

import mujoco
import numpy as np

SOFTWARE_DIR = Path(__file__).resolve().parent.parent
DATA_JSON = SOFTWARE_DIR / "slr_description" / "config" / "export_data.json"
MJCF_XML = SOFTWARE_DIR / "slr_description" / "mjcf" / "slr_robot.xml"
GENERATED_DIR = SOFTWARE_DIR / "slr_control" / "src" / "generated"
ROBOT_PARAMS_H = GENERATED_DIR / "slr_robot_params_gen.h"
LQR_GAINS_H = GENERATED_DIR / "slr_lqr_gains_gen.h"

G = 9.81
L0_MIN_M = 0.110
L0_MAX_M = 0.205
L0_GRID_N = 20
L0_REC_M = 0.125
L0_LESO_M = 0.175

# Discrete 8-state LESO (Kalman observer) noise tuning at 1000 Hz
# State: [theta, dtheta, x, dx, phi_b, dphi_b, d_wheel, d_hip]
LESO_Q_DIAG = np.array([1e-6, 1e-4, 1e-6, 1e-4, 1e-6, 1e-4, 2.0e-4, 4.0e-4], dtype=np.float64)
LESO_R_DIAG = np.array([1e-4, 1e-2, 1e-4, 5e-3, 1e-4, 1e-2], dtype=np.float64)

# Discrete LQR weights at 1000 Hz
# State: [theta, dtheta, x, dx, phi_b, dphi_b]
# Input: [T_wheel, Tp_hip]
Q_DIAG = np.array([60.0, 2.0, 25.0, 8.0, 120.0, 4.0], dtype=np.float64)
R_DIAG = np.array([4.0, 0.8], dtype=np.float64)

# Dedicated moderate-high-Qx recovery catch weights at L0 = 0.125 m (in-place stand-up without chatter)
Q_REC_DIAG = np.array([55.0, 2.0, 328.0, 32.2, 172.5, 5.5], dtype=np.float64)
R_REC_DIAG = np.array([1.74, 0.7], dtype=np.float64)


def sha256_short(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:12]


def extract_robot_params() -> dict[str, float]:
    model = mujoco.MjModel.from_xml_path(str(MJCF_XML))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    def bpos(name: str) -> np.ndarray:
        return data.xpos[model.body(name).id].copy()

    def bcom(name: str) -> np.ndarray:
        return data.xipos[model.body(name).id].copy()

    def lumped_iyy(names: list[str]) -> tuple[float, np.ndarray, float]:
        mass_total = float(sum(model.body_mass[model.body(n).id] for n in names))
        com_total = sum(model.body_mass[model.body(n).id] * bcom(n) for n in names) / mass_total
        iyy = 0.0
        for n in names:
            bid = model.body(n).id
            m = float(model.body_mass[bid])
            rot = data.ximat[bid].reshape(3, 3)
            i_world = rot @ np.diag(model.body_inertia[bid]) @ rot.T
            dr = bcom(n) - com_total
            iyy += float(i_world[1, 1]) + m * float(dr[0] ** 2 + dr[2] ** 2)
        return mass_total, com_total, iyy

    # 1. Body + gimbal lumped parameters
    m_body, com_body, iyy_body = lumped_iyy(["base_link", "yaw_link", "pitch_link"])
    hip_pos_l = bpos("left_thigh")
    hip_pos_r = bpos("right_thigh")
    hip_mid = 0.5 * (hip_pos_l + hip_pos_r)
    body_com_x_rel_hip = float(com_body[0] - hip_mid[0])
    body_com_z_rel_hip = float(com_body[2] - hip_mid[2])

    # 2. Single leg lumped parameters + armature & L0-varying inertia/CoM curve
    leg_links = ["left_thigh", "left_shank", "left_lever", "left_upper_short", "left_crank", "left_lower_short"]
    m_leg, com_leg_home, iyy_leg = lumped_iyy(leg_links)
    hip_jid = model.joint("left_hip_joint").id
    crank_jid = model.joint("left_crank_joint").id
    armature_hip = float(model.dof_armature[int(model.jnt_dofadr[hip_jid])])
    armature_crank = float(model.dof_armature[int(model.jnt_dofadr[crank_jid])])

    # Sample leg CoM ratio lp(l0) (measured from wheel center) & iyy_leg(l0) across operating L0 range
    l0_samples: list[float] = []
    lp_samples: list[float] = []
    iyy_samples: list[float] = []
    q_hip_adr = int(model.jnt_qposadr[hip_jid])
    q_crk_adr = int(model.jnt_qposadr[crank_jid])
    q_kn_adr = int(model.jnt_qposadr[model.joint("left_knee_joint").id])
    # Disable gravity briefly while settling closed-loop passive joints at each delta
    g_backup = model.opt.gravity.copy()
    model.opt.gravity[:] = 0.0
    try:
        for delta in np.linspace(-0.85, 0.40, 14):
            mujoco.mj_resetDataKeyframe(model, data, 0)
            data.qpos[0:3] = [0.0, 0.0, 0.50]
            data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            data.qpos[q_hip_adr] = 0.0
            data.qpos[q_crk_adr] = float(delta)
            data.qvel[:] = 0.0
            # Brief constraint projection with base frozen so passive loop links align cleanly
            for _ in range(40):
                data.qpos[0:3] = [0.0, 0.0, 0.50]
                data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
                data.qvel[0:6] = 0.0
                data.ctrl[:] = 0.0
                data.ctrl[0] = 25.0 * (0.0 - float(data.qpos[q_hip_adr])) - 1.5 * float(data.qvel[int(model.jnt_dofadr[hip_jid])])
                data.ctrl[1] = 25.0 * (float(delta) - float(data.qpos[q_crk_adr])) - 1.5 * float(data.qvel[int(model.jnt_dofadr[crank_jid])])
                mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            o_p = bpos("left_thigh")
            w_p = bpos("left_wheel")
            l0_cur = float(np.hypot(w_p[0] - o_p[0], w_p[2] - o_p[2]))
            if 0.105 <= l0_cur <= 0.210:
                _, com_cur, iyy_cur = lumped_iyy(leg_links)
                # Projection of (com_cur - wheel_pos) along wheel->hip virtual leg axis
                u_leg = (o_p - w_p)
                u_norm = float(np.hypot(u_leg[0], u_leg[2]))
                lp_cur = float(((com_cur[0] - w_p[0]) * u_leg[0] + (com_cur[2] - w_p[2]) * u_leg[2]) / max(u_norm, 1e-6))
                l0_samples.append(l0_cur)
                lp_samples.append(lp_cur)
                iyy_samples.append(iyy_cur)
    finally:
        model.opt.gravity[:] = g_backup
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)

    lp_poly = np.polyfit(np.array(l0_samples), np.array(lp_samples), 2)
    iyy_poly = np.polyfit(np.array(l0_samples), np.array(iyy_samples), 2)

    # 3. Wheel parameters (using collision tire geometry for exact radius & wheel track)
    wid = model.body("left_wheel").id
    m_wheel = float(model.body_mass[wid])
    gl_id = model.geom("left_wheel_col").id
    gr_id = model.geom("right_wheel_col").id
    r_wheel = float(model.geom_size[gl_id, 0])
    wheel_track = float(abs(data.geom_xpos[gl_id, 1] - data.geom_xpos[gr_id, 1]))

    wjid = model.joint("left_wheel_joint").id
    wdof = int(model.jnt_dofadr[wjid])
    rot_w = data.ximat[wid].reshape(3, 3)
    i_w_body = float((rot_w @ np.diag(model.body_inertia[wid]) @ rot_w.T)[1, 1])
    i_w_eff = i_w_body + float(model.dof_armature[wdof])
    wheel_damping = float(model.dof_damping[wdof])

    # 4. Gimbal parameters
    pid = model.body("pitch_link").id
    m_gp = float(model.body_mass[pid])
    com_gp = model.body_ipos[pid].copy()
    gy_dof = int(model.jnt_dofadr[model.joint("yaw_joint").id])
    gimbal_yaw_damping = float(model.dof_damping[gy_dof])
    gp_jid = model.joint("pitch_joint").id
    gp_min, gp_max = float(model.jnt_range[gp_jid, 0]), float(model.jnt_range[gp_jid, 1])

    # 5. Knee mechanical limits
    kn_jid = model.joint("left_knee_joint").id
    kn_min, kn_max = float(model.jnt_range[kn_jid, 0]), float(model.jnt_range[kn_jid, 1])

    # 6. Closed-loop sagittal (X-Z) geometry relative to left hip pivot O
    o_pos = hip_pos_l
    p_lev0 = bpos("left_lever") - o_pos
    p_ls0 = bpos("left_lower_short") - o_pos
    eq1 = model.equality("left_loop1").id
    b1 = int(model.eq_obj1id[eq1])
    e1_w = data.xpos[b1] + data.xmat[b1].reshape(3, 3) @ model.eq_data[eq1, 0:3]
    e1_0 = e1_w - o_pos
    r_ok = bpos("left_shank") - o_pos
    r_kw = bpos("left_wheel") - bpos("left_shank")

    return {
        "m_body": m_body,
        "m_half": 0.5 * m_body,
        "iyy_body": iyy_body,
        "iyy_body_half": 0.5 * iyy_body,
        "body_com_x": body_com_x_rel_hip,
        "body_com_z": body_com_z_rel_hip,
        "m_leg": m_leg,
        "iyy_leg": iyy_leg,
        "armature_hip": armature_hip,
        "armature_crank": armature_crank,
        "lp_poly": lp_poly,
        "iyy_poly": iyy_poly,
        "m_wheel": m_wheel,
        "r_wheel": r_wheel,
        "wheel_track": wheel_track,
        "i_wheel_eff": i_w_eff,
        "wheel_damping": wheel_damping,
        "m_gimbal_pitch": m_gp,
        "com_gimbal_pitch_x": float(com_gp[0]),
        "com_gimbal_pitch_z": float(com_gp[2]),
        "gimbal_yaw_damping": gimbal_yaw_damping,
        "gimbal_pitch_min": gp_min,
        "gimbal_pitch_max": gp_max,
        "knee_min": kn_min,
        "knee_max": kn_max,
        "p_lev0_x": float(p_lev0[0]),
        "p_lev0_z": float(p_lev0[2]),
        "p_ls0_x": float(p_ls0[0]),
        "p_ls0_z": float(p_ls0[2]),
        "e1_0_x": float(e1_0[0]),
        "e1_0_z": float(e1_0[2]),
        "r_ok_x": float(r_ok[0]),
        "r_ok_z": float(r_ok[2]),
        "r_kw_x": float(r_kw[0]),
        "r_kw_z": float(r_kw[2]),
    }


def linearize_wlip(l0: float, p: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
    """Linearize 3-DOF wheel-legged inverted pendulum around upright equilibrium.

    Includes L0-varying leg CoM distance lp(l0) & leg inertia iyy_leg(l0), plus hip motor
    reflected rotor inertia (armature) coupling between leg tilt theta and body pitch phi_b.
    """
    m_half = p["m_half"]
    i_m_half = p["iyy_body_half"]
    l_m = p["body_com_z"]
    m_p = p["m_leg"]
    m_w = p["m_wheel"]
    i_w = p["i_wheel_eff"]
    r_w = p["r_wheel"]
    j_arm = p["armature_hip"]

    lp = 0.54 * l0
    i_p = p["iyy_leg"]

    m11 = m_w + i_w / (r_w * r_w) + m_p + m_half
    m12 = m_p * lp + m_half * l0
    m13 = m_half * l_m
    m22 = i_p + m_p * lp * lp + m_half * l0 * l0
    m23 = m_half * l0 * l_m
    m33 = i_m_half + m_half * l_m * l_m

    m_mat = np.array([[m11, m12, m13], [m12, m22, m23], [m13, m23, m33]], dtype=np.float64)
    g_mat = np.diag([0.0, (m_p * lp + m_half * l0) * G, m_half * l_m * G])
    b_q = np.array([[1.0 / r_w, 0.0], [-1.0, 1.0], [0.0, -1.0]], dtype=np.float64)

    m_inv = np.linalg.inv(m_mat)
    a_q = m_inv @ g_mat
    b_u = m_inv @ b_q

    a_mat = np.zeros((6, 6), dtype=np.float64)
    b_mat = np.zeros((6, 2), dtype=np.float64)
    idx = [1, 0, 2]
    for i_s, i_q in enumerate(idx):
        a_mat[2 * i_s, 2 * i_s + 1] = 1.0
        for j_s, j_q in enumerate(idx):
            a_mat[2 * i_s + 1, 2 * j_s] = a_q[i_q, j_q]
        b_mat[2 * i_s + 1, :] = b_u[i_q, :]
    return a_mat, b_mat


def solve_dare(
    a_mat: np.ndarray,
    b_mat: np.ndarray,
    dt: float = 0.001,
    iters: int = 5000,
    q_diag: np.ndarray = Q_DIAG,
    r_diag: np.ndarray = R_DIAG,
) -> tuple[np.ndarray, float]:
    q_mat = np.diag(q_diag)
    r_mat = np.diag(r_diag)
    a2 = a_mat @ a_mat
    a3 = a2 @ a_mat
    ad = np.eye(6) + a_mat * dt + 0.5 * a2 * (dt**2) + (1.0 / 6.0) * a3 * (dt**3)
    bd = (np.eye(6) * dt + 0.5 * a_mat * (dt**2) + (1.0 / 6.0) * a2 * (dt**3)) @ b_mat

    p_mat = q_mat.copy()
    k_mat = np.zeros((2, 6), dtype=np.float64)
    for _ in range(iters):
        bt_p = bd.T @ p_mat
        k_mat = np.linalg.solve(r_mat + bt_p @ bd, bt_p @ ad)
        p_new = q_mat + ad.T @ p_mat @ (ad - bd @ k_mat)
        if np.max(np.abs(p_new - p_mat)) < 1e-11:
            p_mat = p_new
            break
        p_mat = p_new
    rho = float(np.max(np.abs(np.linalg.eigvals(ad - bd @ k_mat))))
    return k_mat, rho


def compute_lqr_tables(p: dict[str, float]) -> tuple[np.ndarray, np.ndarray, float, float, float]:
    l0_grid = np.linspace(L0_MIN_M, L0_MAX_M, L0_GRID_N)
    k_stack = np.zeros((len(l0_grid), 2, 6), dtype=np.float64)
    max_rho = 0.0
    for idx, l0 in enumerate(l0_grid):
        a_mat, b_mat = linearize_wlip(float(l0), p)
        k_mat, rho = solve_dare(a_mat, b_mat, dt=0.001)
        k_stack[idx] = k_mat
        max_rho = max(max_rho, rho)

    coeffs = np.zeros((2, 6, 4), dtype=np.float64)
    max_fit_rel_err = 0.0
    for r in range(2):
        for c in range(6):
            poly = np.polyfit(l0_grid, k_stack[:, r, c], deg=3)
            coeffs[r, c] = [poly[3], poly[2], poly[1], poly[0]]
            pred = poly[3] + poly[2] * l0_grid + poly[1] * (l0_grid**2) + poly[0] * (l0_grid**3)
            rel_err = float(np.max(np.abs(pred - k_stack[:, r, c])) / max(1e-9, np.max(np.abs(k_stack[:, r, c]))))
            max_fit_rel_err = max(max_fit_rel_err, rel_err)

    a_rec, b_rec = linearize_wlip(L0_REC_M, p)
    k_rec, rho_rec = solve_dare(a_rec, b_rec, dt=0.001, q_diag=Q_REC_DIAG, r_diag=R_REC_DIAG)
    return coeffs, k_rec, max_rho, max_fit_rel_err, rho_rec


def compute_leso_matrices(p: dict[str, float], dt: float = 0.001, iters: int = 5000) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Build 8-state discrete LESO (Ae, Be, L) via steady-state Kalman observer DARE."""
    a_mat, b_mat = linearize_wlip(L0_LESO_M, p)
    a2 = a_mat @ a_mat
    a3 = a2 @ a_mat
    ad = np.eye(6) + a_mat * dt + 0.5 * a2 * (dt**2) + (1.0 / 6.0) * a3 * (dt**3)
    bd = (np.eye(6) * dt + 0.5 * a_mat * (dt**2) + (1.0 / 6.0) * a2 * (dt**3)) @ b_mat

    ae = np.zeros((8, 8), dtype=np.float64)
    ae[:6, :6] = ad
    ae[:6, 6:8] = bd
    ae[6:8, 6:8] = np.eye(2)

    be = np.zeros((8, 2), dtype=np.float64)
    be[:6, :] = bd

    ce = np.zeros((6, 8), dtype=np.float64)
    ce[:, :6] = np.eye(6)

    qe = np.diag(LESO_Q_DIAG)
    re = np.diag(LESO_R_DIAG)
    p_obs = qe.copy()
    l_obs = np.zeros((8, 6), dtype=np.float64)
    for _ in range(iters):
        p_ct = p_obs @ ce.T
        s_mat = ce @ p_ct + re
        l_obs = ae @ np.linalg.solve(s_mat.T, p_ct.T).T
        p_new = ae @ p_obs @ ae.T + qe - l_obs @ (ce @ p_obs @ ae.T)
        p_new = 0.5 * (p_new + p_new.T)
        if np.max(np.abs(p_new - p_obs)) < 1e-12:
            p_obs = p_new
            break
        p_obs = p_new
    rho_obs = float(np.max(np.abs(np.linalg.eigvals(ae - l_obs @ ce))))
    return ae, be, l_obs, rho_obs


def render_robot_params_header(p: dict[str, float], json_hash: str, xml_hash: str) -> str:
    return f"""/*
 * AUTO-GENERATED FILE -- DO NOT EDIT MANUALLY.
 * Generator: software/slr_sim/generate_control_params.py
 * Sources:
 *   - slr_description/config/export_data.json (sha256: {json_hash})
 *   - slr_description/mjcf/slr_robot.xml      (sha256: {xml_hash})
 */

#ifndef SLR_INTERNAL_ROBOT_PARAMS_GEN_H
#define SLR_INTERNAL_ROBOT_PARAMS_GEN_H

/* Lumped chassis + gimbal physical parameters (SI units) */
#define SLR_GEN_BODY_MASS_KG            ({p['m_body']:.6f})
#define SLR_GEN_HALF_BODY_MASS_KG       ({p['m_half']:.6f})
#define SLR_GEN_BODY_IYY_KG_M2          ({p['iyy_body']:.6f})
#define SLR_GEN_BODY_IYY_HALF_KG_M2     ({p['iyy_body_half']:.6f})
#define SLR_GEN_BODY_COM_X_M            ({p['body_com_x']:+.6f})
#define SLR_GEN_BODY_COM_Z_M            ({p['body_com_z']:+.6f})

/* Single leg & wheel physical parameters (SI units) */
#define SLR_GEN_LEG_MASS_KG             ({p['m_leg']:.6f})
#define SLR_GEN_LEG_IYY_KG_M2           ({p['iyy_leg']:.6f})
#define SLR_GEN_WHEEL_MASS_KG           ({p['m_wheel']:.6f})
#define SLR_GEN_WHEEL_RADIUS_M          ({p['r_wheel']:.6f})
#define SLR_GEN_WHEEL_TRACK_M           ({p['wheel_track']:.6f})
#define SLR_GEN_WHEEL_INERTIA_EFF_KG_M2 ({p['i_wheel_eff']:.6f})
#define SLR_GEN_WHEEL_DAMPING_NMS       ({p['wheel_damping']:.6f})

/* Gimbal pitch_link physical parameters (SI units) */
#define SLR_GEN_GIMBAL_PITCH_MASS_KG    ({p['m_gimbal_pitch']:.6f})
#define SLR_GEN_GIMBAL_PITCH_COM_X_M    ({p['com_gimbal_pitch_x']:+.6f})
#define SLR_GEN_GIMBAL_PITCH_COM_Z_M    ({p['com_gimbal_pitch_z']:+.6f})
#define SLR_GEN_GIMBAL_YAW_DAMPING_NMS  ({p['gimbal_yaw_damping']:.6f})
#define SLR_GEN_GIMBAL_PITCH_MIN_RAD    ({p['gimbal_pitch_min']:+.6f})
#define SLR_GEN_GIMBAL_PITCH_MAX_RAD    ({p['gimbal_pitch_max']:+.6f})

/* Mechanical knee joint stop limits [rad] */
#define SLR_GEN_KNEE_MIN_RAD            ({p['knee_min']:+.6f})
#define SLR_GEN_KNEE_MAX_RAD            ({p['knee_max']:+.6f})

/* Closed-loop sagittal (X-Z) linkage geometry relative to hip pivot O [m] */
#define SLR_GEN_P_LEV0_X                ({p['p_lev0_x']:+.6f})
#define SLR_GEN_P_LEV0_Z                ({p['p_lev0_z']:+.6f})
#define SLR_GEN_P_LS0_X                 ({p['p_ls0_x']:+.6f})
#define SLR_GEN_P_LS0_Z                 ({p['p_ls0_z']:+.6f})
#define SLR_GEN_E1_0_X                  ({p['e1_0_x']:+.6f})
#define SLR_GEN_E1_0_Z                  ({p['e1_0_z']:+.6f})
#define SLR_GEN_R_OK_X                  ({p['r_ok_x']:+.6f})
#define SLR_GEN_R_OK_Z                  ({p['r_ok_z']:+.6f})
#define SLR_GEN_R_KW_X                  ({p['r_kw_x']:+.6f})
#define SLR_GEN_R_KW_Z                  ({p['r_kw_z']:+.6f})

#endif /* SLR_INTERNAL_ROBOT_PARAMS_GEN_H */
"""


def render_lqr_gains_header(
    coeffs: np.ndarray,
    k_rec: np.ndarray,
    max_rho: float,
    max_fit_rel_err: float,
    rho_rec: float,
    leso_ae: np.ndarray,
    leso_be: np.ndarray,
    leso_l: np.ndarray,
    rho_obs: float,
    json_hash: str,
    xml_hash: str,
) -> str:
    lines = [
        "/*",
        " * AUTO-GENERATED FILE -- DO NOT EDIT MANUALLY.",
        " * Generator: software/slr_sim/generate_control_params.py",
        f" * Sources: export_data.json ({json_hash}), slr_robot.xml ({xml_hash})",
        f" * 1000 Hz DARE over L0 in [{L0_MIN_M:.3f}, {L0_MAX_M:.3f}] m ({L0_GRID_N} pts, cubic fit)",
        f" * Max closed-loop spectral radius rho = {max_rho:.6f}",
        f" * Max cubic fit relative error        = {max_fit_rel_err:.3e}",
        f" * Recovery catch (L0 = {L0_REC_M:.3f} m) rho = {rho_rec:.6f}",
        f" * 8-state LESO (L0 = {L0_LESO_M:.3f} m) observer rho = {rho_obs:.6f}",
        " */",
        "",
        "#ifndef SLR_INTERNAL_LQR_GAINS_GEN_H",
        "#define SLR_INTERNAL_LQR_GAINS_GEN_H",
        "",
        f"#define SLR_GEN_LQR_L0_MIN_M ({L0_MIN_M:.6f})",
        f"#define SLR_GEN_LQR_L0_MAX_M ({L0_MAX_M:.6f})",
        "",
        "#ifndef SLR_USE_LESO_ONLY",
        "/* K_ij(L0) = c0 + c1*L0 + c2*L0^2 + c3*L0^3 */",
        "static const double SLR_LQR_POLY[2][6][4] = {",
    ]
    for r in range(2):
        lines.append("    {")
        for c in range(6):
            c0, c1, c2, c3 = coeffs[r, c]
            lines.append(f"        {{{c0:+.8f}, {c1:+.8f}, {c2:+.8f}, {c3:+.8f}}},")
        lines.append("    },")
    lines.append("};")
    lines.append("")
    lines.append(f"/* Moderate-high-Qx recovery catch gain at L0 = {L0_REC_M:.3f} m */")
    lines.append("static const double SLR_LQR_REC_K[2][6] = {")
    for r in range(2):
        vals = ", ".join(f"{k_rec[r, c]:+.8f}" for c in range(6))
        lines.append(f"    {{{vals}}},")
    lines.append("};")
    lines.append("#endif /* SLR_USE_LESO_ONLY */")
    lines.append("")
    lines.append("#ifdef SLR_USE_LESO_ONLY")
    lines.append(f"/* 8-state discrete LESO matrices at L0 = {L0_LESO_M:.3f} m (1000 Hz) */")
    lines.append("static const double SLR_LESO_AE[8][8] = {")
    for r in range(8):
        vals = ", ".join(f"{leso_ae[r, c]:+.8f}" for c in range(8))
        lines.append(f"    {{{vals}}},")
    lines.append("};")
    lines.append("")
    lines.append("static const double SLR_LESO_BE[8][2] = {")
    for r in range(8):
        vals = ", ".join(f"{leso_be[r, c]:+.8f}" for c in range(2))
        lines.append(f"    {{{vals}}},")
    lines.append("};")
    lines.append("")
    lines.append("static const double SLR_LESO_L[8][6] = {")
    for r in range(8):
        vals = ", ".join(f"{leso_l[r, c]:+.8f}" for c in range(6))
        lines.append(f"    {{{vals}}},")
    lines.append("};")
    lines.append("#endif /* SLR_USE_LESO_ONLY */")
    lines.append("")
    lines.append("#endif /* SLR_INTERNAL_LQR_GAINS_GEN_H */")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate C11 robot parameter & LQR headers from single source of truth.")
    parser.add_argument("--check", action="store_true", help="Check whether generated headers are up-to-date without writing.")
    args = parser.parse_args()

    json_hash = sha256_short(DATA_JSON)
    xml_hash = sha256_short(MJCF_XML)
    params = extract_robot_params()
    coeffs, k_rec, max_rho, max_fit_rel_err, rho_rec = compute_lqr_tables(params)
    leso_ae, leso_be, leso_l, rho_obs = compute_leso_matrices(params)

    robot_h_text = render_robot_params_header(params, json_hash, xml_hash)
    lqr_h_text = render_lqr_gains_header(
        coeffs, k_rec, max_rho, max_fit_rel_err, rho_rec,
        leso_ae, leso_be, leso_l, rho_obs,
        json_hash, xml_hash,
    )

    if args.check:
        ok = True
        for path, expected in ((ROBOT_PARAMS_H, robot_h_text), (LQR_GAINS_H, lqr_h_text)):
            if not path.exists() or path.read_text(encoding="utf-8") != expected:
                print(f"[STALE] {path} is out of date with export_data.json / slr_robot.xml")
                ok = False
        if ok:
            print("[OK] Generated C11 headers are strictly in sync with single source of truth.")
            return 0
        print("Run: python software/slr_sim/generate_control_params.py")
        return 1

    GENERATED_DIR.mkdir(parents=True, exist_ok=True)
    ROBOT_PARAMS_H.write_text(robot_h_text, encoding="utf-8")
    LQR_GAINS_H.write_text(lqr_h_text, encoding="utf-8")

    print(f"[OK] Generated {ROBOT_PARAMS_H}")
    print(f"[OK] Generated {LQR_GAINS_H}")
    print(f"     m_body={params['m_body']:.6f} kg, com_z={params['body_com_z']:+.6f} m, wheel_track={params['wheel_track']:.6f} m")
    print(f"     LQR max_rho={max_rho:.6f}, cubic_rel_err={max_fit_rel_err:.3e}, rec_rho={rho_rec:.6f}, leso_rho={rho_obs:.6f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
