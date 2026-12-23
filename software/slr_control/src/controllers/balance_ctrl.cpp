#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"
#include "slr_control/kinematics.h"
#include "slr_control/lqr.h"

#include <math.h>

/* Shared LQR + VMC balance step used by SLR_MODE_STAND, SLR_MODE_MOVE, and SLR_MODE_RECOVERY.
 * Returns 1 on normal execution, 0 if attitude/kinematics guard triggered. */
int slr_balance_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd,
    int allow_move,
    int use_recovery_lqr,
    int in_recovery
) {
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    double droll = sensor->imu_gyro[0];
    double dpitch = sensor->imu_gyro[1];
    double dyaw = sensor->imu_gyro[2];
    SlrLegKinematics kin_l, kin_r;

    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw, &pitch, &roll);

    double att_limit = (in_recovery || state->climb.phase != SLR_CLIMB_IDLE) ? 0.85 : SLR_ATTITUDE_MAX_RAD;
    double max_att = (fabs(pitch) > fabs(roll)) ? fabs(pitch) : fabs(roll);
    if (max_att > att_limit) {
        state->att_fault_time_s += state->dt_s;
        if (max_att > SLR_ATTITUDE_INSTANT_RAD || state->att_fault_time_s >= SLR_ATTITUDE_DEBOUNCE_S) {
            state->stand_ref_latched = 0u;
            if (!in_recovery) {
                state->mode = SLR_MODE_SAFE_STOP;
                out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
            }
            return 0;
        }
    } else {
        state->att_fault_time_s = 0.0;
    }

    slr_leg_fk(
        sensor->joint_pos[SLR_ACT_LEFT_HIP],
        sensor->joint_pos[SLR_ACT_LEFT_CRANK],
        sensor->joint_vel[SLR_ACT_LEFT_HIP],
        sensor->joint_vel[SLR_ACT_LEFT_CRANK],
        &kin_l
    );
    slr_leg_fk(
        sensor->joint_pos[SLR_ACT_RIGHT_HIP],
        sensor->joint_pos[SLR_ACT_RIGHT_CRANK],
        sensor->joint_vel[SLR_ACT_RIGHT_HIP],
        sensor->joint_vel[SLR_ACT_RIGHT_CRANK],
        &kin_r
    );

    if (!kin_l.valid || !kin_r.valid) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->stand_ref_latched = 0u;
        out_cmd->fault_flags |= SLR_FAULT_KINEMATICS_SING;
        return 0;
    }

    /* Hard virtual-leg angle guard: prevent 180-deg overhead leg windmilling / atan2 wrap */
    double max_abs_phi0 = (fabs(kin_l.phi0_rad) > fabs(kin_r.phi0_rad))
                              ? fabs(kin_l.phi0_rad)
                              : fabs(kin_r.phi0_rad);
    if (max_abs_phi0 > 1.35 && state->climb.phase == SLR_CLIMB_IDLE) {
        state->stand_ref_latched = 0u;
        if (!in_recovery) {
            state->mode = SLR_MODE_SAFE_STOP;
            out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
        }
        return 0;
    }

    /* Update hardware-only state estimator (2-state KF + DLS measured-torque Fn) */
    slr_estimator_update(
        &state->est,
        state->dt_s,
        pitch,
        roll,
        dpitch,
        sensor,
        &kin_l,
        &kin_r,
        state->prev_f0_l_n,
        state->prev_tp_l_nm,
        state->prev_f0_r_n,
        state->prev_tp_r_nm
    );

    /* Reconstruct world-frame wheel displacement via KF velocity fusion + gentle encoder anchor
     * (prevents wheel-slip encoder spikes from corrupting x_est during impacts or single-wheel hops) */
    double psi_wl = sensor->joint_pos[SLR_ACT_LEFT_WHEEL] + pitch +
                    sensor->joint_pos[SLR_ACT_LEFT_HIP] + kin_l.q_knee_rad;
    double psi_wr = sensor->joint_pos[SLR_ACT_RIGHT_WHEEL] + pitch +
                    sensor->joint_pos[SLR_ACT_RIGHT_HIP] + kin_r.q_knee_rad;
    double x_enc = SLR_WHEEL_RADIUS_M * 0.5 * (psi_wl + psi_wr);
    double dx_est = state->est.vx_est_mps;

    if (!state->stand_ref_latched) {
        state->x_kf_m = x_enc;
        state->prev_x_enc_m = x_enc;
        state->x0_m = x_enc;
        state->yaw0_rad = yaw;
        state->l0_cmd_m = slr_clamp(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.115, 0.200);
        state->theta_trim_rad = 0.024;
        state->vx_cmd_mps = 0.0;
        state->yaw_rate_cmd_radps = 0.0;
        state->roll_int_n = 0.0;
        state->stand_ref_latched = 1u;
    } else if (state->climb.phase != SLR_CLIMB_IDLE ||
               (state->est.grounded_left && state->est.grounded_right && !state->est.slip_detected)) {
        /* Bumpless incremental fusion: track encoder delta on clean contact (and climb), KF velocity on slip */
        state->x_kf_m += (x_enc - state->prev_x_enc_m);
    } else {
        state->x_kf_m += dx_est * state->dt_s;
    }
    state->prev_x_enc_m = x_enc;
    double x_est = state->x_kf_m;

    /* Re-latch position/yaw cleanly on touchdown after airborne phase */
    if (state->was_airborne && !state->est.airborne) {
        state->x0_m = x_est;
        state->yaw0_rad = yaw;
    }
    state->was_airborne = state->est.airborne;

    /* Velocity & yaw-rate command ramps (chassis coordination: INDEPENDENT / FOLLOW_GIMBAL / SPIN) */
    double q_yaw_rel = slr_wrap_pi(sensor->joint_pos[SLR_ACT_GIMBAL_YAW]);
    double base_follow_err = slr_wrap_pi(q_yaw_rel - user_cmd->chassis_follow_offset_rad);
    double follow_err = base_follow_err;
    SlrChassisMode c_mode = allow_move ? user_cmd->chassis_mode : SLR_CHASSIS_INDEPENDENT;

    double target_vx = 0.0;
    double target_wz = 0.0;
    int spin_moving = 0;
    if (allow_move) {
        double vx_raw = slr_clamp(user_cmd->target_vx_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS);
        double vy_raw = slr_clamp(user_cmd->target_vy_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS);
        if (c_mode == SLR_CHASSIS_FOLLOW_GIMBAL) {
            if (state->climb.phase == SLR_CLIMB_MOUNT) {
                vx_raw = slr_clamp(vx_raw, -1.20, 1.20);
                vy_raw = 0.0;
            }
            /* Strict right-handed projection from gimbal horizontal frame (+X fwd, +Y left) onto chassis +X */
            target_vx = vx_raw * cos(base_follow_err) - vy_raw * sin(base_follow_err);
            if (fabs(vy_raw) > 0.05) {
                /* First-pressed direction latch:
                 * - When centered (latch == 0), lock chassis +X to whichever side (A:+1 / D:-1) is pressed first.
                 * - Before returning to center (|base_follow_err| <= 0.15 rad), reversing A<->D keeps the locked
                 *   chassis heading (reversing wheel direction instead of flipping 180 deg). */
                if (state->strafe_dir_latch == 0) {
                    state->strafe_dir_latch = (vy_raw > 0.0) ? 1 : -1;
                }
                double v_dir = atan2(vy_raw, vx_raw);
                if ((state->strafe_dir_latch > 0 && v_dir < 0.0) ||
                    (state->strafe_dir_latch < 0 && v_dir > 0.0)) {
                    v_dir = slr_wrap_pi(v_dir + SLR_PI);
                }
                follow_err = slr_wrap_pi(base_follow_err + v_dir);
            } else if (fabs(base_follow_err) <= 0.15) {
                /* Centered with no lateral key pressed -> unlock for next A/D choice */
                state->strafe_dir_latch = 0;
            }
            target_wz = 0.0;
        } else if (c_mode == SLR_CHASSIS_SPIN) {
            state->strafe_dir_latch = 0;
            if (fabs(user_cmd->target_yaw_rate_radps) > 0.1) {
                target_wz = slr_clamp(user_cmd->target_yaw_rate_radps, -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS);
            } else {
                target_wz = SLR_DEFAULT_SPIN_RADPS;
            }
            double v_mag = hypot(vx_raw, vy_raw);
            if (v_mag > 0.02) {
                /* Omnidirectional moving spin with leg-length-adaptive 1st-order LQR phase lead */
                double l0_spin = 0.5 * (kin_l.l0_m + kin_r.l0_m);
                double tau_spin = SLR_SPIN_PHASE_TAU_S * slr_clamp(l0_spin / 0.175, 0.70, 1.25);
                double phase_lead = atan2(dyaw * tau_spin, 1.0);
                double v_dir = atan2(vy_raw, vx_raw);
                double lead_ang = slr_wrap_pi(q_yaw_rel + v_dir - phase_lead);
                target_vx = slr_clamp(1.4 * v_mag * cos(lead_ang), -1.20, 1.20);
                spin_moving = 1;
            } else {
                target_vx = 0.0;
            }
        } else {
            state->strafe_dir_latch = 0;
            target_vx = vx_raw;
            target_wz = slr_clamp(user_cmd->target_yaw_rate_radps, -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS);
        }
        /* Enforce safe curb-approach speed across all chassis modes (closed-loop enforced) */
        if (state->climb.phase == SLR_CLIMB_MOUNT) {
            target_vx = slr_clamp(target_vx, -1.20, 1.20);
        }
    } else {
        state->strafe_dir_latch = 0;
    }

    double max_ax = spin_moving ? SLR_SPIN_MAX_AX_MPS2 : SLR_MAX_AX_MPS2;
    if (allow_move && user_cmd->power_limit_w > 0.0) {
        /*
         * Physics-based cruise speed ceiling + predictive accel taper:
         * P_cruise(v) ~= 7.5 + 13.5 * v^2 [W]. Reserve ~22% power headroom for inverted-pendulum balance.
         */
        double p_avail = 0.78 * user_cmd->power_limit_w - 7.5;
        double v_pwr_max = (p_avail > 0.0) ? sqrt(p_avail / 13.5) : 0.0;
        target_vx = slr_clamp(target_vx, -v_pwr_max, v_pwr_max);

        double p_ratio = state->est_chassis_power_w / user_cmd->power_limit_w;
        if (p_ratio > 0.65 && target_vx * state->vx_cmd_mps >= 0.0 &&
            fabs(target_vx) > fabs(state->vx_cmd_mps)) {
            double accel_scale = slr_clamp((0.92 - p_ratio) / 0.27, 0.15, 1.0);
            max_ax *= accel_scale;
        }
    }
    double max_dvx = max_ax * state->dt_s;
    double max_dwz = SLR_MAX_YAW_ACC_RADPS2 * state->dt_s;
    double vx_cmd_prev = state->vx_cmd_mps;
    state->vx_cmd_mps += slr_clamp(target_vx - state->vx_cmd_mps, -max_dvx, max_dvx);
    state->yaw_rate_cmd_radps += slr_clamp(target_wz - state->yaw_rate_cmd_radps, -max_dwz, max_dwz);

    /* Low-pass filtered commanded longitudinal acceleration for leg-swing feedforward */
    double ax_cmd_raw = (state->vx_cmd_mps - vx_cmd_prev) / state->dt_s;
    double alpha_ax = state->dt_s / (0.040 + state->dt_s);
    state->ax_cmd_filt_mps2 += alpha_ax * (ax_cmd_raw - state->ax_cmd_filt_mps2);

    /* Virtual leg tilt angle in world frame: theta = phi0 + pitch */
    double l0_avg = 0.5 * (kin_l.l0_m + kin_r.l0_m);
    double dl0_avg = 0.5 * (kin_l.dl0_mps + kin_r.dl0_mps);
    double theta_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch;
    double dtheta_avg = 0.5 * (kin_l.dphi0_radps + kin_r.dphi0_radps) + dpitch;

    /* Position reference evolution with ZJU-style braking pos_authority release & reanchor */
    int slope_land_yield = (state->jump.phase == SLR_JUMP_LANDING &&
                            state->jump.phase_time_s < 0.18 &&
                            (fabs(state->slope_tau_ff_nm) > 0.10 || fabs(state->jump.takeoff_vx_mps) > 0.20)) ? 1 : 0;
    int is_moving_vx = (allow_move && (spin_moving || slope_land_yield ||
                        fabs(state->vx_cmd_mps) > 0.02 || fabs(dx_est) > 0.06)) ? 1 : 0;
    if (!allow_move || state->climb.phase != SLR_CLIMB_IDLE) {
        state->pos_authority = 1.0;
    } else if (fabs(dx_est) > 0.35) {
        /* Release position hold only during high-speed cruising/braking to prevent brake-stop kickback */
        state->pos_authority = slr_clamp(state->pos_authority - 5.0 * state->dt_s, 0.0, 1.0);
        if (state->pos_authority < 0.05) {
            state->x0_m = x_est;
        }
    } else if (fabs(dx_est) < 0.15) {
        state->pos_authority = slr_clamp(state->pos_authority + 4.0 * state->dt_s, 0.0, 1.0);
    }

    double x_err;
    if (is_moving_vx) {
        state->x0_m = x_est;
        x_err = 0.0;
    } else {
        double raw_x_err = x_est - state->x0_m;
        if (fabs(raw_x_err) > 0.40) {
            /* Gently yield parking origin under large external shoves to prevent violent snap-back */
            state->x0_m += (raw_x_err > 0.0) ? (raw_x_err - 0.40) : (raw_x_err + 0.40);
            raw_x_err = slr_clamp(raw_x_err, -0.40, 0.40);
        }
        x_err = state->pos_authority * slr_clamp(raw_x_err, -0.35, 0.35);
    }

    /* Gentle quasi-static CoM balance trim (frozen during locomotion, yaw rotation, jump, or push transients) */
    if (!is_moving_vx && !state->est.airborne && state->jump.phase == SLR_JUMP_IDLE &&
        fabs(dx_est) < 0.05 && fabs(state->yaw_rate_cmd_radps) < 0.05 && fabs(dyaw) < 0.10) {
        const double k_trim = 0.10; /* rad / (m * s) */
        state->theta_trim_rad = slr_clamp(
            state->theta_trim_rad - k_trim * slr_clamp(x_err, -0.10, 0.10) * state->dt_s,
            -0.06,
            0.06
        );
    }

    /* Forward speed reference for ballistic forward jump (zero during stationary STAND jump) */
    double jump_v_fwd = 0.0;
    if (allow_move && c_mode != SLR_CHASSIS_SPIN) {
        jump_v_fwd = (fabs(state->vx_cmd_mps) >= fabs(dx_est)) ? state->vx_cmd_mps : dx_est;
    }

    double dl0_air_ref = 0.0;
    slr_jump_update_fsm(
        state, user_cmd, in_recovery, allow_move,
        kin_l.l0_m, kin_r.l0_m, kin_l.dl0_mps, kin_r.dl0_mps,
        pitch, dpitch, roll, droll, yaw, x_est, dx_est, jump_v_fwd,
        &dl0_air_ref
    );
    /*
     * Height-preserving leg-length compensation (ZJU HelloWorld ffd concept):
     * During grounded balance/locomotion, command along-leg length l_ref = h_cmd / cos(theta)
     * so hip vertical height stays level without squatting during aggressive acceleration/braking.
     */
    double l0_ref = state->l0_cmd_m;
    if (!in_recovery && !state->est.airborne &&
        state->jump.phase == SLR_JUMP_IDLE && state->climb.phase == SLR_CLIMB_IDLE) {
        double cos_th = cos(theta_avg);
        if (cos_th < 0.85) cos_th = 0.85;
        l0_ref = slr_clamp(state->l0_cmd_m / cos_th, 0.115, 0.203);
    }

    /* Smooth roll-only reference ramp during recovery lift (keep pitch_ref = 0 to prevent wheel rollout) */
    double roll_ref_rec = 0.0;
    if (in_recovery && state->rec.phase == SLR_REC_BRACE_LIFT) {
        double max_dref = SLR_REC_REF_SYNC_RATE * state->dt_s;
        state->rec.roll_ref_rad += slr_clamp(0.0 - state->rec.roll_ref_rad, -max_dref, max_dref);
        roll_ref_rec = state->rec.roll_ref_rad;
    } else {
        state->rec.roll_ref_rad = 0.0;
    }

    /* Banked-turn automatic Roll feedforward (lean into turn: phi_bank = -k * atan(vx * dyaw / g)) */
    double roll_bank_raw = 0.0;
    int bank_active = (allow_move && !state->est.airborne &&
                       state->jump.phase == SLR_JUMP_IDLE && c_mode != SLR_CHASSIS_SPIN) ? 1 : 0;
    if (bank_active) {
        roll_bank_raw = slr_clamp(
            -SLR_BANK_ROLL_GAIN * atan2(dx_est * dyaw, SLR_GRAVITY_MPS2),
            -SLR_BANK_ROLL_MAX_RAD,
            SLR_BANK_ROLL_MAX_RAD
        );
    }
    double alpha_bank = (50.0 * state->dt_s) / (1.0 + 50.0 * state->dt_s);
    state->roll_bank_filt_rad += alpha_bank * (roll_bank_raw - state->roll_bank_filt_rad);

    const double roll_ref = slr_clamp(user_cmd->target_roll_rad + state->roll_bank_filt_rad + roll_ref_rec, -0.35, 0.35);

    double kp_l0 = 550.0;
    double kd_l0 = 32.0;
    if (state->jump.phase == SLR_JUMP_LANDING) {
        /* Keep crisp 260/46 on flat/step jumps (no bottom-out); soften further only on steep slopes */
        double slope_s = slr_clamp((fabs(state->slope_tau_ff_nm) - 0.15) / 0.20, 0.0, 1.0);
        double kp_start = 260.0 - 40.0 * slope_s;
        double kd_start = 46.0 + 6.0 * slope_s;
        double u_land = slr_clamp((state->jump.phase_time_s - 0.15) / 0.20, 0.0, 1.0);
        kp_l0 = kp_start + u_land * (550.0 - kp_start);
        kd_l0 = kd_start + u_land * (32.0 - kd_start);
    }
    const double kp_roll = 180.0;
    const double kd_roll = 12.0;

    /* Residual centripetal roll feedforward (disabled in SPIN to prevent periodic dx_est roll ripple) */
    double h_com = l0_avg + SLR_BODY_COM_Z_M;
    double df_cent = 0.0;
    if (allow_move && !state->est.airborne && h_com > 0.05 && c_mode != SLR_CHASSIS_SPIN) {
        double cent_scale = bank_active ? (1.0 - SLR_BANK_ROLL_GAIN) : 1.0;
        df_cent = slr_clamp(
            cent_scale * (SLR_BODY_MASS_KG * dx_est * dyaw * h_com) / SLR_WHEEL_TRACK_M,
            -SLR_CENT_FORCE_CLAMP_N,
            SLR_CENT_FORCE_CLAMP_N
        );
    }

    /* Smoothly detect skewed single-side curb contact during CLIMB_MOUNT for compliant yaw self-alignment */
    double climb_split_abs = fabs(kin_l.phi0_rad - kin_r.phi0_rad);
    double wheel_vel_diff = fabs(sensor->joint_vel[SLR_ACT_LEFT_WHEEL] - sensor->joint_vel[SLR_ACT_RIGHT_WHEEL]);
    double s_align_phi = slr_clamp((climb_split_abs - 0.03) / 0.06, 0.0, 1.0);
    double s_align_w = (state->vx_cmd_mps > 0.30 && dx_est < 0.50 * state->vx_cmd_mps)
                           ? slr_clamp((wheel_vel_diff - 2.0) / 4.0, 0.0, 1.0)
                           : 0.0;
    double climb_align_s = (state->climb.phase == SLR_CLIMB_MOUNT)
                               ? ((s_align_phi > s_align_w) ? s_align_phi : s_align_w)
                               : 0.0;

    /* Anti-split coordination between left and right virtual leg angles (clamped to preserve LQR balance) */
    const double kp_split = 25.0;
    const double kd_split = 1.5;
    double split_lim = 2.5 - 1.0 * climb_align_s;
    double t_split = slr_clamp(
        kp_split * (kin_r.phi0_rad - kin_l.phi0_rad) +
        kd_split * (kin_r.dphi0_radps - kin_l.dphi0_radps),
        -split_lim,
        split_lim
    );

    double f0_l, f0_r, tp_l, tp_r;

    int in_air_ctrl = (state->jump.phase == SLR_JUMP_AIRBORNE ||
                       (state->est.airborne &&
                        state->jump.phase != SLR_JUMP_CROUCH &&
                        state->jump.phase != SLR_JUMP_THRUST)) ? 1 : 0;
    if (in_air_ctrl) {
        slr_leso_decay(&state->leso);
        /* Retain ~70% of pre-takeoff slope feedforward across brief airborne flight */
        state->slope_tau_ff_nm *= 0.9985;
        slr_jump_compute_airborne(
            state, sensor, &kin_l, &kin_r,
            l0_ref, dl0_air_ref, theta_avg, dtheta_avg,
            pitch, dpitch, t_split, kp_l0, kd_l0,
            &f0_l, &f0_r, &tp_l, &tp_r,
            &out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL],
            &out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL]
        );
    } else {
        /* 8-state discrete LESO disturbance observer (active during grounded balance/cruise) */
        double tau_leso_w = 0.0;
        double tau_leso_p = 0.0;
        int leso_active = (!in_recovery && !state->est.airborne &&
                           state->jump.phase == SLR_JUMP_IDLE &&
                           state->climb.phase == SLR_CLIMB_IDLE &&
                           c_mode != SLR_CHASSIS_SPIN) ? 1 : 0;
        if (leso_active) {
            double y_leso[6];
            y_leso[0] = theta_avg;
            y_leso[1] = dtheta_avg;
            y_leso[2] = x_est;
            y_leso[3] = dx_est;
            y_leso[4] = pitch;
            y_leso[5] = dpitch;
            slr_leso_update(&state->leso, state->dt_s, l0_avg, y_leso, state->leso.u_prev[0], state->leso.u_prev[1]);
        } else {
            slr_leso_decay(&state->leso);
        }
        /* Always apply decayed LESO feedforward so mode exits fade out smoothly without a torque step */
        tau_leso_w = -0.25 * state->leso.d_wheel_filt_nm;
        tau_leso_p = -0.45 * state->leso.d_hip_filt_nm;

        /* Hardware-only slope gravity feedforward / anti-rollback observer */
        double theta_slope_ff = 0.0;
        if (!in_recovery && c_mode != SLR_CHASSIS_SPIN) {
            if (state->jump.phase == SLR_JUMP_IDLE) {
                int quasi_steady = (fabs(target_vx - state->vx_cmd_mps) < 0.05 &&
                                    fabs(state->est.ax_horiz_mps2) < 0.50) ? 1 : 0;
                double d_tau = 0.0;
                if (quasi_steady) {
                    if (fabs(state->vx_cmd_mps) > 0.02) {
                        d_tau = 0.45 * slr_clamp(state->vx_cmd_mps - dx_est, -0.50, 0.50);
                    } else if (fabs(dx_est) < 0.25) {
                        d_tau = -2.00 * slr_clamp(x_err, -0.15, 0.15) - 1.05 * slr_clamp(dx_est, -0.25, 0.25);
                    }
                }
                state->slope_tau_ff_nm = slr_clamp(
                    state->slope_tau_ff_nm + d_tau * state->dt_s,
                    -SLR_SLOPE_TAU_MAX_NM,
                    SLR_SLOPE_TAU_MAX_NM
                );
            }
            /* On real slopes (|slope_tau| > 0.15 Nm), hold frozen slope compensation across jump phases */
            if (state->jump.phase == SLR_JUMP_IDLE || fabs(state->slope_tau_ff_nm) > 0.15) {
                theta_slope_ff = slr_clamp(
                    state->slope_tau_ff_nm /
                    (SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2 * (l0_avg > 0.12 ? l0_avg : 0.12)),
                    -0.18,
                    0.18
                );
            }
        } else {
            state->slope_tau_ff_nm *= 0.995;
        }

        /* Pre-lean angle for forward ballistic jump, belly-shove during climb mount, or accel feedforward */
        double theta_jump_lean = 0.0;
        if (state->jump.phase == SLR_JUMP_CROUCH || state->jump.phase == SLR_JUMP_THRUST) {
            theta_jump_lean = slr_clamp(0.10 * jump_v_fwd, -0.14, 0.14);
        } else if (state->climb.phase == SLR_CLIMB_MOUNT && state->climb.mount_confirm_time_s >= 0.010 &&
                   state->vx_cmd_mps > 0.10 && pitch < 0.45 && dpitch < 3.0) {
            /* Once belly contacts curb, lean chassis forward to shove CoM solidly past curb edge */
            theta_jump_lean = 0.30;
        } else if (allow_move && !in_recovery && state->jump.phase == SLR_JUMP_IDLE &&
                   state->climb.phase == SLR_CLIMB_IDLE && c_mode != SLR_CHASSIS_SPIN) {
            /* Geometrically bounded acceleration leg-swing feedforward (ZJU ffd concept) */
            double ratio = slr_clamp(state->l0_cmd_m / 0.203, 0.0, 1.0);
            double theta_geom_max = acos(ratio);
            double theta_lim = (theta_geom_max < 0.16) ? theta_geom_max : 0.16;
            theta_jump_lean = slr_clamp(
                0.45 * atan2(state->ax_cmd_filt_mps2, SLR_GRAVITY_MPS2),
                -theta_lim,
                theta_lim
            );
        }

        double dx_for_lqr = dx_est;
        if (state->climb.phase == SLR_CLIMB_STAND) {
            /* Prevent wheel slip on step riser from injecting phantom high-speed LQR kicks */
            dx_for_lqr = slr_clamp(dx_est, -0.80, 0.80);
        } else if (state->climb.phase == SLR_CLIMB_MOUNT) {
            /* Keep riser-slip clamp when slipping/contacting or low-speed; cap runaway on long flat runs */
            double abs_dx = fabs(dx_est);
            if (fabs(state->vx_cmd_mps) <= 0.80 || state->est.slip_detected ||
                state->climb.mount_confirm_time_s > 0.0 || abs_dx <= 1.25) {
                dx_for_lqr = slr_clamp(dx_est, -0.80, 0.80);
            } else {
                double s_cap = slr_clamp((abs_dx - 1.25) / 0.15, 0.0, 1.0);
                double dx_clamped = (dx_est >= 0.0) ? 0.80 : -0.80;
                dx_for_lqr = dx_clamped + s_cap * (dx_est - dx_clamped);
            }
        }

        /* Large leg-tilt smoothstep authority taper (ZJU concept): prioritize balance over speed/pos */
        double auth_theta = 1.0;
        if (allow_move && !in_recovery && state->jump.phase == SLR_JUMP_IDLE &&
            state->climb.phase == SLR_CLIMB_IDLE) {
            double u_th = slr_clamp((fabs(theta_avg) - 0.22) / 0.20, 0.0, 1.0);
            auth_theta = 1.0 - (3.0 * u_th * u_th - 2.0 * u_th * u_th * u_th);
        }

        /* Yaw error & relaxation (smoothly relaxed during skewed curb alignment and early asymmetric jump landings) */
        double yaw_relax_s = climb_align_s;
        if (state->jump.phase == SLR_JUMP_LANDING && state->jump.phase_time_s < 0.22) {
            double l0_split_land = fabs(kin_l.l0_m - kin_r.l0_m);
            double fn_min_land = (state->est.fn_left_n < state->est.fn_right_n)
                                     ? state->est.fn_left_n : state->est.fn_right_n;
            double s_l0_land = slr_clamp((l0_split_land - 0.025) / 0.030, 0.0, 1.0);
            double s_air_land = slr_clamp((8.0 - fn_min_land) / 6.0, 0.0, 1.0);
            double s_land_yaw = (s_l0_land > s_air_land) ? s_l0_land : s_air_land;
            if (s_land_yaw > yaw_relax_s) {
                yaw_relax_s = s_land_yaw;
            }
        }
        if (state->jump.phase == SLR_JUMP_THRUST) {
            /* Prioritize symmetric vertical thrust during 60-90 ms launch (avoid VMC single-leg f0 clipping) */
            yaw_relax_s = 1.0;
        }
        if (yaw_relax_s > 0.01) {
            /* Smoothly shed yaw stiffness so asymmetric contact never snaps the chassis into a spin */
            state->yaw0_rad = slr_wrap_pi(state->yaw0_rad + yaw_relax_s * slr_wrap_pi(yaw - state->yaw0_rad));
        }
        double yaw_err = 0.0;
        double yaw_rate_ref = 0.0;
        if (allow_move && c_mode == SLR_CHASSIS_FOLLOW_GIMBAL) {
            /* Wider follow clamp (0.90 rad) + gimbal yaw-rate feedforward for crisp chassis tracking;
             * downstream balance-prioritized wheel allocation still protects longitudinal balance. */
            const double follow_err_clamp = 0.90;
            yaw_err = slr_clamp(follow_err, -follow_err_clamp, follow_err_clamp);
            state->yaw0_rad = slr_wrap_pi(yaw + yaw_err);
            double g_wz_ff = (fabs(user_cmd->target_vy_mps) <= 0.05)
                                 ? slr_clamp(user_cmd->target_gimbal_yaw_rate_radps,
                                             -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS)
                                 : 0.0;
            yaw_rate_ref = (1.0 - yaw_relax_s) * g_wz_ff;
        } else {
            if (allow_move && fabs(state->yaw_rate_cmd_radps) > 1e-3) {
                state->yaw0_rad = slr_wrap_pi(state->yaw0_rad + state->yaw_rate_cmd_radps * state->dt_s);
            }
            yaw_err = slr_wrap_pi(state->yaw0_rad - yaw);
            if (allow_move) {
                double yaw_err_clamped = slr_clamp(yaw_err, -SLR_MOVE_YAW_ERR_CLAMP, SLR_MOVE_YAW_ERR_CLAMP);
                state->yaw0_rad = slr_wrap_pi(yaw + yaw_err_clamped);
                yaw_err = yaw_err_clamped;
            }
            yaw_rate_ref = state->yaw_rate_cmd_radps;
        }

        double theta_ref = state->theta_trim_rad + theta_slope_ff + theta_jump_lean;
        double t_wheel_lqr = 0.0;
        double tp_hip_lqr = 0.0;
        double t_yaw = 0.0;

        if (use_recovery_lqr) {
            double state_err[6];
            state_err[0] = theta_avg - theta_ref;
            state_err[1] = dtheta_avg;
            state_err[2] = x_err * auth_theta;
            state_err[3] = dx_for_lqr - state->vx_cmd_mps * auth_theta;
            state_err[4] = pitch;
            state_err[5] = dpitch;
            slr_lqr_compute_recovery(state_err, &t_wheel_lqr, &tp_hip_lqr);
            tp_l = tp_hip_lqr + tau_leso_p + t_split;
            tp_r = tp_hip_lqr + tau_leso_p - t_split;

            const double kp_yaw = 1.6 * (1.0 - yaw_relax_s);
            const double kd_yaw = 0.28;
            t_yaw = kp_yaw * yaw_err + kd_yaw * (yaw_rate_ref - dyaw);
        } else {
            /* 10-state dual-leg independent (l_l, l_r) coupled LQR (x, dx, psi, dpsi, theta_l/r, dtheta_l/r, pitch, dpitch) */
            double theta_l = kin_l.phi0_rad + pitch;
            double dtheta_l = kin_l.dphi0_radps + dpitch;
            double theta_r = kin_r.phi0_rad + pitch;
            double dtheta_r = kin_r.dphi0_radps + dpitch;

            double state_err_10[10];
            state_err_10[0] = x_err * auth_theta;
            state_err_10[1] = dx_for_lqr - state->vx_cmd_mps * auth_theta;
            state_err_10[2] = -(1.0 - yaw_relax_s) * yaw_err;
            state_err_10[3] = (1.0 - 0.20 * yaw_relax_s) * (dyaw - yaw_rate_ref);
            state_err_10[4] = theta_l - theta_ref;
            state_err_10[5] = dtheta_l;
            state_err_10[6] = theta_r - theta_ref;
            state_err_10[7] = dtheta_r;
            state_err_10[8] = pitch;
            state_err_10[9] = dpitch;

            double u4[4];
            slr_lqr10_compute(kin_l.l0_m, kin_r.l0_m, state_err_10, u4);
            t_wheel_lqr = 0.5 * (u4[0] + u4[1]);
            t_yaw = 0.5 * (u4[1] - u4[0]);
            tp_l = u4[2] + tau_leso_p;
            tp_r = u4[3] + tau_leso_p;
            if (state->climb.phase != SLR_CLIMB_IDLE) {
                /* Pure-hip anti-split assist during step-climb mount/stand to keep legs aligned over step lip */
                tp_l += 0.6 * t_split;
                tp_r -= 0.6 * t_split;
            }
            tp_hip_lqr = 0.5 * (u4[2] + u4[3]);
        }

        /* Viscous damping feedforward on wheel joint (b_w = 0.01 N*m*s/rad) during cruise */
        if (allow_move) {
            t_wheel_lqr += 0.010 * (state->vx_cmd_mps / SLR_WHEEL_RADIUS_M);
        }
        if (state->jump.phase == SLR_JUMP_THRUST) {
            /* Forward push assist (attenuated if slipping on slope) + takeoff pitch-rate momentum damping */
            double push_scale = state->est.slip_detected ? 0.50 : 1.0;
            double tp_damp = (state->est.slip_detected ? 2.0 : 1.5) * dpitch;
            t_wheel_lqr += push_scale * slr_clamp(0.55 * jump_v_fwd, -0.70, 0.70);
            tp_hip_lqr += tp_damp;
            tp_l += tp_damp;
            tp_r += tp_damp;
        } else if (state->climb.phase == SLR_CLIMB_MOUNT && state->climb.mount_confirm_time_s >= 0.010 &&
                   state->vx_cmd_mps > 0.10 && pitch < 0.45 && dpitch < 3.0) {
            /* Keep wheels pressing into curb riser while shoving belly onto platform */
            t_wheel_lqr += 0.55;
        }
        t_wheel_lqr += state->slope_tau_ff_nm + tau_leso_w;
        tp_hip_lqr += tau_leso_p;

        /* Record nominal LQR hip torque; final post-clamp/post-power-limit u_prev is latched in controller.cpp */
        state->last_tp_hip_lqr_nm = slr_clamp(
            tp_hip_lqr, -SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_HIP], SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_HIP]
        );
        state->leso.u_prev[0] = slr_clamp(t_wheel_lqr, -SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_WHEEL], SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_WHEEL]);
        state->leso.u_prev[1] = state->last_tp_hip_lqr_nm;

        /* Gravity feedforward: body weight projected by cos(pitch), plus single-leg CoM weight
         * compensation during stationary STAND to eliminate L0 static sag */
        double f_leg_ff = 0.0;
        if (!allow_move && !in_recovery && state->jump.phase == SLR_JUMP_IDLE && state->climb.phase == SLR_CLIMB_IDLE) {
            f_leg_ff = 0.50 * SLR_GEN_LEG_MASS_KG * SLR_GRAVITY_MPS2 * cos(pitch);
        }
        const double f_ff = SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2 * cos(pitch) + f_leg_ff;

        /* Conditional anti-windup roll integral: active on firm dual-wheel contact when both legs
         * are clear of mechanical stops (handles both level ground and uneven-height steps) */
        double l0_min_leg = (kin_l.l0_m < kin_r.l0_m) ? kin_l.l0_m : kin_r.l0_m;
        double l0_max_leg = (kin_l.l0_m > kin_r.l0_m) ? kin_l.l0_m : kin_r.l0_m;
        double fn_min_roll = (state->est.fn_left_n < state->est.fn_right_n)
                                 ? state->est.fn_left_n : state->est.fn_right_n;
        if (state->est.grounded_left && state->est.grounded_right && fn_min_roll > 6.0 &&
            !in_recovery && state->jump.phase == SLR_JUMP_IDLE && state->climb.phase == SLR_CLIMB_IDLE &&
            fabs(roll_ref - roll) < 0.10 && fabs(droll) < 0.25 &&
            l0_min_leg > 0.121 && l0_max_leg < 0.199) {
            state->roll_int_n = slr_clamp(
                state->roll_int_n + 14.0 * (roll_ref - roll) * state->dt_s, -6.0, 6.0
            );
        } else {
            state->roll_int_n *= 0.98;
        }
        double df_roll = kp_roll * (roll_ref - roll) - kd_roll * droll + state->roll_int_n - df_cent;
        if (state->jump.phase == SLR_JUMP_THRUST) {
            /* Symmetric-impulse smooth boost roll-off centered at SLR_JUMP_CUT_L0_M (0.195 m -> [0.191, 0.199] m)
             * + dual-leg extension synchronization (position sync on level ground, velocity sync everywhere) */
            double boost_l = SLR_JUMP_THRUST_BOOST_N * slr_clamp((0.199 - kin_l.l0_m) / 0.008, 0.0, 1.0);
            double boost_r = SLR_JUMP_THRUST_BOOST_N * slr_clamp((0.199 - kin_r.l0_m) / 0.008, 0.0, 1.0);
            double l0_diff_j = kin_l.l0_m - kin_r.l0_m;
            double dl0_diff_j = kin_l.dl0_mps - kin_r.dl0_mps;
            double s_level_j = 1.0 - slr_clamp((fabs(l0_diff_j) - 0.015) / 0.015, 0.0, 1.0);
            double f_sync = slr_clamp(
                -350.0 * s_level_j * l0_diff_j - 25.0 * dl0_diff_j,
                -18.0, 18.0
            );
            double f_thrust_avg = f_ff + 700.0 * (0.215 - l0_avg) - 10.0 * dl0_avg;
            double df_roll_thrust = df_roll - 4.0 * droll;
            f0_l = f_thrust_avg + boost_l + df_roll_thrust + f_sync;
            f0_r = f_thrust_avg + boost_r - df_roll_thrust - f_sync;
        } else {
            /*
             * Adaptive common/differential leg-length decoupling + Roll-first stroke headroom:
             * - On firm dual-wheel contact, compute exogenous ground/bank stroke requirement:
             *     dl_target = (l0_r - l0_l) + W_track * (sin(roll) - sin(roll_ref))
             *   and smoothly shift common-mode l0_ref_eff if the requested low/high leg length would
             *   bottom out or top out one leg, while unloading kp_diff -> 0 so df_roll never fights kp_diff.
             * - On single-wheel liftoff / recovery / jump / climb, retain full kp_diff protection.
             */
            double l0_diff = kin_l.l0_m - kin_r.l0_m;
            double dl0_diff = kin_l.dl0_mps - kin_r.dl0_mps;
            double roll_err_abs = fabs(roll_ref - roll);
            double s_step_l0 = slr_clamp((fabs(l0_diff) - 0.025) / 0.030, 0.0, 1.0);
            double s_step_r = slr_clamp((roll_err_abs - 0.12) / 0.12, 0.0, 1.0);
            double s_asym = (s_step_l0 > s_step_r) ? s_step_l0 : s_step_r;

            int dual_grounded_roll = (state->est.grounded_left && state->est.grounded_right &&
                                      !state->est.airborne && fn_min_roll > 6.0) ? 1 : 0;
            double l0_ref_eff = l0_ref;
            if (dual_grounded_roll && !in_recovery &&
                state->jump.phase == SLR_JUMP_IDLE && state->climb.phase == SLR_CLIMB_IDLE) {
                double dl_target = (kin_r.l0_m - kin_l.l0_m) +
                                   SLR_WHEEL_TRACK_M * (sin(roll) - sin(roll_ref));
                double half_stroke_req = 0.5 * fabs(dl_target);
                if (half_stroke_req > 0.005) {
                    double min_safe_avg = slr_clamp(0.124 + half_stroke_req, 0.124, 0.175);
                    double max_safe_avg = slr_clamp(0.197 - half_stroke_req, 0.155, 0.197);
                    if (l0_ref_eff < min_safe_avg) {
                        l0_ref_eff = min_safe_avg;
                    } else if (l0_ref_eff > max_safe_avg) {
                        l0_ref_eff = max_safe_avg;
                    }
                }
            }

            double kp_diff;
            double kd_diff;
            if (dual_grounded_roll && !in_recovery &&
                state->jump.phase == SLR_JUMP_IDLE && state->climb.phase == SLR_CLIMB_IDLE) {
                double s_dual_unload = slr_clamp((fn_min_roll - 6.0) / 4.0, 0.0, 1.0);
                kp_diff = kp_l0 * (1.0 - s_dual_unload);
                kd_diff = 18.0 + (kd_l0 - 18.0) * (1.0 - s_dual_unload);
            } else {
                kp_diff = kp_l0 + s_asym * (100.0 - kp_l0);
                kd_diff = kd_l0 + s_asym * (14.0 - kd_l0);
            }
            double df_roll_eff = df_roll + s_asym * (40.0 * (roll_ref - roll) - 4.0 * droll);

            double kd_land_extra = (state->jump.phase == SLR_JUMP_LANDING &&
                                    state->jump.phase_time_s < 0.18 && dl0_avg < 0.0) ? 12.0 : 0.0;
            double f_avg = f_ff + kp_l0 * (l0_ref_eff - l0_avg) - (kd_l0 + kd_land_extra) * dl0_avg;
            double f_diff = -kp_diff * (0.5 * l0_diff) - kd_diff * (0.5 * dl0_diff);
            f0_l = f_avg + df_roll_eff + f_diff;
            f0_r = f_avg - df_roll_eff - f_diff;

            /* Per-leg end-stop soft cushion during asymmetric step drops */
            if (s_asym > 0.05) {
                if (kin_l.l0_m > 0.200) {
                    f0_l -= 600.0 * s_asym * (kin_l.l0_m - 0.200);
                } else if (kin_l.l0_m < 0.118) {
                    f0_l += 600.0 * s_asym * (0.118 - kin_l.l0_m);
                }
                if (kin_r.l0_m > 0.200) {
                    f0_r -= 600.0 * s_asym * (kin_r.l0_m - 0.200);
                } else if (kin_r.l0_m < 0.118) {
                    f0_r += 600.0 * s_asym * (0.118 - kin_r.l0_m);
                }
            }

            /* Bottom-out nonlinear cushion during high-energy slope landings */
            if (state->jump.phase == SLR_JUMP_LANDING) {
                if (kin_l.l0_m < 0.120) {
                    f0_l += 800.0 * (0.120 - kin_l.l0_m);
                }
                if (kin_r.l0_m < 0.120) {
                    f0_r += 800.0 * (0.120 - kin_r.l0_m);
                }
            }
        }

        /* Mechanical knee-stop soft cushion (strictly near hard stops so normal L0=[0.122,0.203] is untouched) */
        if (!in_recovery) {
            const double kn_lo = SLR_GEN_KNEE_MIN_RAD + 0.025;
            const double kn_hi = SLR_GEN_KNEE_MAX_RAD - 0.010;
            if (kin_l.q_knee_rad < kn_lo) {
                f0_l += 160.0 * (kn_lo - kin_l.q_knee_rad) - 3.0 * slr_clamp(kin_l.dq_knee_radps, -5.0, 0.0);
            } else if (kin_l.q_knee_rad > kn_hi) {
                f0_l -= 160.0 * (kin_l.q_knee_rad - kn_hi) + 3.0 * slr_clamp(kin_l.dq_knee_radps, 0.0, 5.0);
            }
            if (kin_r.q_knee_rad < kn_lo) {
                f0_r += 160.0 * (kn_lo - kin_r.q_knee_rad) - 3.0 * slr_clamp(kin_r.dq_knee_radps, -5.0, 0.0);
            } else if (kin_r.q_knee_rad > kn_hi) {
                f0_r -= 160.0 * (kin_r.q_knee_rad - kn_hi) + 3.0 * slr_clamp(kin_r.dq_knee_radps, 0.0, 5.0);
            }
        }

        /* Soft virtual-leg angle barrier (|phi0| > 0.85 rad): brake outward wheel kick & pull leg back */
        if (max_abs_phi0 > 0.85 && state->climb.phase == SLR_CLIMB_IDLE) {
            double s_phi = slr_clamp((max_abs_phi0 - 0.85) / 0.50, 0.0, 1.0);
            double phi_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad);
            if ((phi_avg < -0.85 && t_wheel_lqr > 0.0) || (phi_avg > 0.85 && t_wheel_lqr < 0.0)) {
                t_wheel_lqr *= (1.0 - s_phi);
            }
            if (fabs(kin_l.phi0_rad) > 0.85) {
                double ex_l = (kin_l.phi0_rad > 0.0) ? (kin_l.phi0_rad - 0.85) : (kin_l.phi0_rad + 0.85);
                tp_l += -18.0 * ex_l - 1.2 * s_phi * kin_l.dphi0_radps;
            }
            if (fabs(kin_r.phi0_rad) > 0.85) {
                double ex_r = (kin_r.phi0_rad > 0.0) ? (kin_r.phi0_rad - 0.85) : (kin_r.phi0_rad + 0.85);
                tp_r += -18.0 * ex_r - 1.2 * s_phi * kin_r.dphi0_radps;
            }
        }

        /* Balance-prioritized wheel torque allocation (preserve longitudinal balance under yaw saturation) */
        double w_lim = SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_WHEEL];
        double tw_bal = slr_clamp(t_wheel_lqr, -w_lim, w_lim);
        double yaw_headroom = w_lim - fabs(tw_bal);
        double ty_eff = slr_clamp(t_yaw, -yaw_headroom, yaw_headroom);
        double tau_wl = tw_bal - ty_eff;
        double tau_wr = tw_bal + ty_eff;

        /* Wheel anti-overspeed traction limiter (55..75 rad/s soft roll-off, prevents 300 rad/s slip runaway) */
        double dq_wl = sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        double dq_wr = sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
        if (dq_wl > 55.0 && tau_wl > 0.0) {
            tau_wl *= slr_clamp((75.0 - dq_wl) / 20.0, 0.0, 1.0);
        } else if (dq_wl < -55.0 && tau_wl < 0.0) {
            tau_wl *= slr_clamp((75.0 + dq_wl) / 20.0, 0.0, 1.0);
        }
        if (dq_wr > 55.0 && tau_wr > 0.0) {
            tau_wr *= slr_clamp((75.0 - dq_wr) / 20.0, 0.0, 1.0);
        } else if (dq_wr < -55.0 && tau_wr < 0.0) {
            tau_wr *= slr_clamp((75.0 + dq_wr) / 20.0, 0.0, 1.0);
        }

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = tau_wl;
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = tau_wr;
    }

    /* Balance-prioritized 2x2 VMC torque projection (preserves tp_hip under saturation) */
    slr_leg_vmc_prioritized(&kin_l, f0_l, tp_l, SLR_TORQUE_LIMIT_NM[SLR_ACT_LEFT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_LEFT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_LEFT_CRANK]);
    slr_leg_vmc_prioritized(&kin_r, f0_r, tp_r, SLR_TORQUE_LIMIT_NM[SLR_ACT_RIGHT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_RIGHT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK]);

    state->prev_f0_l_n = f0_l;
    state->prev_tp_l_nm = tp_l;
    state->prev_f0_r_n = f0_r;
    state->prev_tp_r_nm = tp_r;

    if (state->climb.phase != SLR_CLIMB_IDLE) {
        /* Lock gimbal strictly to chassis +X during step-climb to prevent gimbal-lock spinning */
        slr_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );
    } else {
        slr_gimbal_control(
            sensor,
            user_cmd,
            &state->gimbal_protect_latched,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );
    }
    return 1;
}
