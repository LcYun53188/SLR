"""
Headless Quantitative Verification for Phase 2 & 3A:
1. Closed-chain C11 FK & analytical Jacobian accuracy vs MuJoCo physics ground truth.
2. Suspended-body VMC leg-length (L0) & leg-angle (phi0) step tracking at 1000 Hz.
Outputs quantitative JSON metrics + PNG waveform plots to slr_sim/results/.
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
    SLR_ACT_COUNT,
    SLR_MODE_BENCH_VMC,
    TORQUE_LIMITS_NM,
    SlrControlBridge,
    SlrUserCommand,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene.xml"
RESULTS_DIR = ROOT_DIR / "slr_sim" / "results"
LOOP_NAMES = ("left_loop1", "left_loop2", "right_loop1", "right_loop2")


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


def test_fk_and_jacobian(model, bridge: SlrControlBridge) -> dict:
    """Test C11 analytical FK vs MuJoCo & analytical Jacobian vs central finite difference."""
    data = mujoco.MjData(model)
    j_hip = model.joint("left_hip_joint").qposadr[0]
    j_crank = model.joint("left_crank_joint").qposadr[0]
    j_knee = model.joint("left_knee_joint").qposadr[0]
    d_hip = model.joint("left_hip_joint").dofadr[0]
    d_crank = model.joint("left_crank_joint").dofadr[0]
    b_thigh = model.body("left_thigh").id
    b_wheel = model.body("left_wheel").id

    # Grid of safe workspace poses (hip, crank) inside physical thigh stop lug (q_knee <= 0.44 rad)
    test_poses = [
        (0.0, 0.0),
        (0.30, -0.30),
        (-0.25, 0.15),
        (0.45, 0.45),
        (-0.40, -0.40),
        (-0.15, 0.25),
        (0.25, -0.15),
        (0.10, -0.45),
    ]

    max_pos_err_mm = 0.0
    max_knee_err_rad = 0.0
    max_jac_rel_err = 0.0
    eps = 1e-6

    for th1_t, th2_t in test_poses:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        for _ in range(400):
            data.qpos[0:7] = model.key_qpos[0, 0:7]
            data.qpos[2] = 0.50  # suspend in air
            data.qvel[0:6] = 0.0
            data.ctrl[:] = 0.0
            data.ctrl[0] = np.clip(45.0 * (th1_t - data.qpos[j_hip]) - 2.2 * data.qvel[d_hip], -7.0, 7.0)
            data.ctrl[1] = np.clip(45.0 * (th2_t - data.qpos[j_crank]) - 2.2 * data.qvel[d_crank], -7.0, 7.0)
            mujoco.mj_step(model, data)

        th1 = float(data.qpos[j_hip])
        th2 = float(data.qpos[j_crank])
        kin = bridge.leg_fk(th1, th2)
        assert kin.valid == 1, f"FK returned invalid at ({th1:.3f}, {th2:.3f})"

        w_mj = (data.xpos[b_wheel] - data.xpos[b_thigh])[[0, 2]]
        w_c = np.array([kin.wheel_x_m, kin.wheel_z_m])
        pos_err_mm = float(np.linalg.norm(w_mj - w_c)) * 1000.0
        knee_err = abs(float(data.qpos[j_knee]) - kin.q_knee_rad)
        max_pos_err_mm = max(max_pos_err_mm, pos_err_mm)
        max_knee_err_rad = max(max_knee_err_rad, knee_err)

        # Central finite-difference check of Jacobian
        j_an = np.array([[kin.jac[0][0], kin.jac[0][1]], [kin.jac[1][0], kin.jac[1][1]]])
        kp1 = bridge.leg_fk(th1 + eps, th2)
        km1 = bridge.leg_fk(th1 - eps, th2)
        kp2 = bridge.leg_fk(th1, th2 + eps)
        km2 = bridge.leg_fk(th1, th2 - eps)
        j_fd = np.array(
            [
                [(kp1.l0_m - km1.l0_m) / (2 * eps), (kp2.l0_m - km2.l0_m) / (2 * eps)],
                [(kp1.phi0_rad - km1.phi0_rad) / (2 * eps), (kp2.phi0_rad - km2.phi0_rad) / (2 * eps)],
            ]
        )
        rel_err = float(np.linalg.norm(j_an - j_fd) / max(1e-9, np.linalg.norm(j_fd)))
        max_jac_rel_err = max(max_jac_rel_err, rel_err)

    return {
        "n_poses": len(test_poses),
        "max_wheel_pos_err_mm": round(max_pos_err_mm, 5),
        "max_knee_angle_err_rad": round(max_knee_err_rad, 6),
        "max_jacobian_rel_err": float(f"{max_jac_rel_err:.3e}"),
        "pass": max_pos_err_mm < 0.10 and max_jac_rel_err < 1e-4,
    }


def test_suspended_vmc(model, bridge: SlrControlBridge, duration_s: float = 4.0) -> dict:
    """Suspended-body VMC leg-length and leg-angle step tracking verification."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] = 0.50
    mujoco.mj_forward(model, data)
    bridge.reset()

    dt = float(model.opt.timestep)
    n_steps = int(round(duration_s / dt))

    t_hist = np.zeros(n_steps)
    l0_ref_hist = np.zeros(n_steps)
    phi_ref_hist = np.zeros(n_steps)
    l0_l_hist = np.zeros(n_steps)
    l0_r_hist = np.zeros(n_steps)
    phi_l_hist = np.zeros(n_steps)
    phi_r_hist = np.zeros(n_steps)
    tau_hist = np.zeros((n_steps, SLR_ACT_COUNT))
    loop_res_hist = np.zeros(n_steps)
    max_loop_per_name = {k: 0.0 for k in LOOP_NAMES}
    fault_count = 0
    nan_detected = False

    for k in range(n_steps):
        t = k * dt
        # Step profile: L0 steps (0.15 -> 0.205 -> 0.17 m), phi0 steps (0 -> +0.25 -> -0.25 rad)
        if t < 1.0:
            l0_ref, phi_ref = 0.150, 0.0
        elif t < 2.0:
            l0_ref, phi_ref = 0.205, 0.0
        elif t < 3.0:
            l0_ref, phi_ref = 0.170, 0.25
        else:
            l0_ref, phi_ref = 0.170, -0.25

        # Hold base_link on a realistic 1g bench-stand fixture via 6-DOF virtual wrench
        # (avoids teleporting qpos so legs experience real 1g gravity and IMU reads +9.81 m/s^2)
        base_id = model.body("base_link").id
        pos_err = np.array([0.0, 0.0, 0.50]) - data.qpos[0:3]
        vel_lin = data.qvel[0:3]
        # Orientation error from identity quaternion [1, 0, 0, 0]: 2 * q_vec * sign(q_w)
        q_cur = data.qpos[3:7]
        rot_err = -2.0 * (q_cur[1:4] if q_cur[0] >= 0.0 else -q_cur[1:4])
        vel_ang = data.qvel[3:6]
        total_mass = float(np.sum(model.body_mass))
        data.xfrc_applied[base_id, 0:3] = 8000.0 * pos_err - 250.0 * vel_lin + np.array([0.0, 0.0, total_mass * 9.81])
        data.xfrc_applied[base_id, 3:6] = 400.0 * rot_err - 12.0 * vel_ang

        sensor = bridge.pack_sensor_frame(model, data)
        ucmd = SlrUserCommand()
        ucmd.target_mode = SLR_MODE_BENCH_VMC
        ucmd.target_leg_length_m = l0_ref
        ucmd.target_leg_phi_rad = phi_ref

        applied_tau, raw_cmd = bridge.step(sensor, ucmd)
        if raw_cmd.fault_flags != 0:
            fault_count += 1

        data.ctrl[:] = applied_tau
        mujoco.mj_step(model, data)

        if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
            nan_detected = True
            break

        kin_l = bridge.leg_fk(sensor.joint_pos[0], sensor.joint_pos[1])
        kin_r = bridge.leg_fk(sensor.joint_pos[3], sensor.joint_pos[4])

        t_hist[k] = t
        l0_ref_hist[k] = l0_ref
        phi_ref_hist[k] = phi_ref
        l0_l_hist[k] = kin_l.l0_m
        l0_r_hist[k] = kin_r.l0_m
        phi_l_hist[k] = kin_l.phi0_rad
        phi_r_hist[k] = kin_r.phi0_rad
        tau_hist[k] = applied_tau

        res = compute_loop_residuals_mm(model, data)
        step_max = 0.0
        for lname, val in res.items():
            if val > max_loop_per_name[lname]:
                max_loop_per_name[lname] = val
            if val > step_max:
                step_max = val
        loop_res_hist[k] = step_max

    # Steady-state windows: last 0.4 s of each 1.0 s step segment
    ss_mask = np.zeros(n_steps, dtype=bool)
    for seg_start in (0.6, 1.6, 2.6, 3.6):
        ss_mask |= (t_hist >= seg_start) & (t_hist < seg_start + 0.4)

    l0_err_l = l0_l_hist[ss_mask] - l0_ref_hist[ss_mask]
    l0_err_r = l0_r_hist[ss_mask] - l0_ref_hist[ss_mask]
    phi_err_l = phi_l_hist[ss_mask] - phi_ref_hist[ss_mask]
    phi_err_r = phi_r_hist[ss_mask] - phi_ref_hist[ss_mask]

    l0_rms_mm = float(np.sqrt(0.5 * (np.mean(l0_err_l**2) + np.mean(l0_err_r**2)))) * 1000.0
    phi_rms_rad = float(np.sqrt(0.5 * (np.mean(phi_err_l**2) + np.mean(phi_err_r**2))))

    peak_tau_abs = np.max(np.abs(tau_hist), axis=0)
    ss_peak_tau_abs = np.max(np.abs(tau_hist[ss_mask]), axis=0)
    peak_ratio = {ACTUATOR_NAMES[i]: round(float(peak_tau_abs[i] / TORQUE_LIMITS_NM[i]), 4) for i in range(SLR_ACT_COUNT)}
    ss_peak_ratio = {ACTUATOR_NAMES[i]: round(float(ss_peak_tau_abs[i] / TORQUE_LIMITS_NM[i]), 4) for i in range(SLR_ACT_COUNT)}

    # Export PNG waveform plot
    plot_path = RESULTS_DIR / "verify_kinematics_vmc.png"
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)

    axes[0].plot(t_hist, l0_ref_hist * 1000.0, "k--", lw=1.2, label="L0_ref [mm]")
    axes[0].plot(t_hist, l0_l_hist * 1000.0, label="L0_left [mm]")
    axes[0].plot(t_hist, l0_r_hist * 1000.0, ":", lw=1.5, label="L0_right [mm]")
    axes[0].set_ylabel("Leg L0 [mm]")
    axes[0].set_title(f"SLR Phase 3A Suspended VMC Verification ({1.0/bridge.control_dt_s:.0f} Hz, delay={bridge.delay_steps} ms)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right")

    axes[1].plot(t_hist, phi_ref_hist, "k--", lw=1.2, label="phi0_ref [rad]")
    axes[1].plot(t_hist, phi_l_hist, label="phi0_left [rad]")
    axes[1].plot(t_hist, phi_r_hist, ":", lw=1.5, label="phi0_right [rad]")
    axes[1].set_ylabel("Leg phi0 [rad]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right")

    axes[2].plot(t_hist, tau_hist[:, 0], label="left_hip [Nm]")
    axes[2].plot(t_hist, tau_hist[:, 1], label="left_crank [Nm]")
    axes[2].axhline(7.0, color="r", ls="--", lw=0.8, alpha=0.5)
    axes[2].axhline(-7.0, color="r", ls="--", lw=0.8, alpha=0.5)
    axes[2].set_ylabel("Torque [Nm]")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="upper right")

    axes[3].plot(t_hist, loop_res_hist, color="tab:red", label="max loop residual [mm]")
    axes[3].axhline(0.5, color="k", ls="--", lw=0.8, alpha=0.5, label="0.5 mm limit")
    axes[3].set_ylabel("Loop Res [mm]")
    axes[3].set_xlabel("Time [s]")
    axes[3].grid(True, alpha=0.3)
    axes[3].legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(plot_path, dpi=140)
    plt.close(fig)

    max_loop_overall = max(max_loop_per_name.values())
    max_ss_ratio = max(ss_peak_ratio.values())
    passed = (
        not nan_detected
        and fault_count == 0
        and l0_rms_mm < 3.0
        and phi_rms_rad < 0.02
        and max_ss_ratio < 0.50
        and max_loop_overall < 0.50
    )

    return {
        "control_hz": round(1.0 / bridge.control_dt_s, 1),
        "delay_steps_ms": bridge.delay_steps,
        "duration_s": duration_s,
        "nan_detected": nan_detected,
        "fault_count": fault_count,
        "steady_state_l0_rms_mm": round(l0_rms_mm, 4),
        "steady_state_phi0_rms_rad": round(phi_rms_rad, 5),
        "peak_torque_ratio": peak_ratio,
        "steady_state_peak_torque_ratio": ss_peak_ratio,
        "max_loop_residual_mm": {k: round(v, 4) for k, v in max_loop_per_name.items()},
        "plot_path": str(plot_path),
        "pass": passed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="SLR Phase 2 & 3A headless kinematics + VMC verification")
    parser.add_argument("--control-hz", type=float, default=1000.0, help="Control loop frequency [Hz]")
    parser.add_argument("--delay-ms", type=int, default=0, help="Simulated communication delay [ms]")
    args = parser.parse_args()

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    bridge = SlrControlBridge(control_hz=args.control_hz, sim_dt_s=float(model.opt.timestep), delay_steps=args.delay_ms)

    report = {
        "fk_and_jacobian": test_fk_and_jacobian(model, bridge),
        "suspended_vmc": test_suspended_vmc(model, bridge, duration_s=4.0),
    }

    out_json = RESULTS_DIR / "verify_kinematics_vmc.json"
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"\nReport saved to: {out_json}")

    all_pass = report["fk_and_jacobian"]["pass"] and report["suspended_vmc"]["pass"]
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
