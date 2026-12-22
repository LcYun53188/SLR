#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"
#include "slr_control/kinematics.h"
#include "slr_control/lqr.h"

#include <math.h>
#include <stddef.h>

/* Nearest safe longitudinal gimbal yaw (0 or pi) to keep pitch_link inside [-85.6, +85.6] mm leg corridor */
static double nearest_safe_gimbal_yaw(double q_yaw_rad) {
    double w = slr_wrap_pi(q_yaw_rad);
    return (fabs(w) <= 0.5 * SLR_PI) ? 0.0 : SLR_PI;
}

/* True when gimbal yaw is close enough to 0 or pi that barrel/turret cannot block leg sweep */
static int is_gimbal_in_safe_corridor(double q_yaw_rad, double sin_thresh) {
    return (fabs(sin(q_yaw_rad)) < sin_thresh) ? 1 : 0;
}

/* Soft torque-limited gimbal hold during recovery to prevent step-torque shocks on turret/barrel */
static void recovery_gimbal_hold_soft(
    const SlrSensorFrame* sensor,
    double yaw_target_rad,
    double pitch_target_rad,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    double yaw_err = slr_wrap_pi(yaw_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_YAW]);
    double pit_err = pitch_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_PITCH];
    *out_tau_yaw = slr_clamp(
        1.1 * yaw_err - 0.11 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW],
        -0.45, 0.45
    );
    *out_tau_pitch = slr_clamp(
        0.65 * pit_err - 0.055 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH],
        -0.15, 0.15
    );
}

void slr_recovery_reset(SlrRecoveryState* rec) {
    int i;
    if (rec == NULL) return;
    rec->phase = SLR_REC_IDLE;
    rec->phase_time_s = 0.0;
    rec->hip_ref_rad = 0.0;
    rec->hip_vel_radps = 0.0;
    rec->hip_target_rad = 0.0;
    rec->delta_ref_rad = 0.0;
    rec->wheel_l0_rad = 0.0;
    rec->wheel_r0_rad = 0.0;
    rec->ready_time_s = 0.0;
    rec->flip_side = 1;
    rec->upright_time_s = 0.0;
    rec->flip_stuck_time_s = 0.0;
    rec->roll_ref_rad = 0.0;
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        rec->blend_tau[i] = 0.0;
    }
    rec->l0_override_active = 0u;
    rec->auto_takeover = 0u;
    rec->auto_stable_ticks = 0u;
    rec->retry_count = 0u;
    rec->last_user_l0_m = 0.175;
    rec->last_user_l0_valid = 0u;
}

int slr_is_robot_fallen_or_prone(
    const SlrSensorFrame* sensor,
    int was_balance
) {
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    double r31 = 0.0, r32 = 0.0, r33 = 1.0;
    SlrLegKinematics kin_l, kin_r;

    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw, &pitch, &roll);
    slr_compute_body_r3_row(sensor->imu_quat, &r31, &r32, &r33);

    if (r33 < 0.80 || fabs(pitch) > 0.45 || fabs(roll) > 0.45) {
        return 1;
    }

    if (!was_balance) {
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
        if (kin_l.valid && kin_r.valid) {
            double phi0_world = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
            if (fabs(phi0_world) > 0.35) {
                return 1;
            }
        }
    }
    return 0;
}

/*
 * Minimal-travel ground stand-up & all-attitude self-righting (SLR_MODE_RECOVERY):
 * - REC_FLIP_UPRIGHT: Supine / side-lying roll righting with pitch unloading & stall reversal.
 * - REC_ALIGN_TUCK:   Overhead push-up (if face/tail-down) or belly tuck & gimbal centering.
 * - REC_SWING_OVER:   Gentle trapezoidal pull-under toward phi0_body = 0.
 * - REC_BRACE_LIFT:   Soft torque-blended handoff into moderate-high-Qx recovery LQR at 0.125 m.
 * - REC_LQR_SETTLE:   Smooth standard LQR hold at 0.125 m.
 */
void slr_recovery_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd
) {
    SlrRecoveryState* rec = &state->rec;
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    SlrLegKinematics kin_l, kin_r;

    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw, &pitch, &roll);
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
        rec->phase = SLR_REC_IDLE;
        out_cmd->fault_flags |= SLR_FAULT_KINEMATICS_SING;
        return;
    }

    double th_l = sensor->joint_pos[SLR_ACT_LEFT_HIP];
    double th_r = sensor->joint_pos[SLR_ACT_RIGHT_HIP];
    double dth_l = sensor->joint_vel[SLR_ACT_LEFT_HIP];
    double dth_r = sensor->joint_vel[SLR_ACT_RIGHT_HIP];
    double cr_l = sensor->joint_pos[SLR_ACT_LEFT_CRANK];
    double cr_r = sensor->joint_pos[SLR_ACT_RIGHT_CRANK];
    double dcr_l = sensor->joint_vel[SLR_ACT_LEFT_CRANK];
    double dcr_r = sensor->joint_vel[SLR_ACT_RIGHT_CRANK];
    double th_avg = 0.5 * (th_l + th_r);

    double r31 = 0.0, r32 = 0.0, r33 = 1.0;
    slr_compute_body_r3_row(sensor->imu_quat, &r31, &r32, &r33);

    if (rec->phase == SLR_REC_IDLE) {
        if (rec->retry_count >= SLR_REC_MAX_RETRIES) {
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
            return;
        }
        rec->phase_time_s = 0.0;
        rec->hip_vel_radps = 0.0;
        rec->ready_time_s = 0.0;
        rec->upright_time_s = 0.0;
        rec->flip_stuck_time_s = 0.0;
        rec->roll_ref_rad = 0.0;
        state->stand_ref_latched = 0u;

        int face_or_tail_down = (fabs(r31) > 0.75 && fabs(r32) < 0.50) ? 1 : 0;

        if (r33 < 0.35 && !face_or_tail_down) {
            rec->phase = SLR_REC_FLIP_UPRIGHT;
            rec->flip_side = (r32 >= 0.0) ? -1 : 1;
            double th_push = (rec->flip_side > 0) ? th_l : th_r;
            rec->hip_ref_rad = th_push;
            rec->hip_target_rad = th_push + slr_wrap_pi(SLR_PI - th_push);
        } else {
            rec->phase = SLR_REC_ALIGN_TUCK;
            rec->hip_ref_rad = th_avg;
            rec->delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
            if (face_or_tail_down) {
                double phi_norm = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
                if (r31 < 0.0) {
                    if (phi_norm < -SLR_PI * 0.5) phi_norm += SLR_TWO_PI;
                    rec->hip_target_rad = th_avg + (4.45 - phi_norm);
                    rec->flip_side = 1;
                } else {
                    if (phi_norm > SLR_PI * 0.5) phi_norm -= SLR_TWO_PI;
                    rec->hip_target_rad = th_avg + (-5.25 - phi_norm);
                    rec->flip_side = -1;
                }
            } else {
                rec->hip_target_rad = th_avg;
                rec->flip_side = 0;
            }
        }
    }

    rec->phase_time_s += state->dt_s;

    if (rec->phase == SLR_REC_FLIP_UPRIGHT) {
        double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
        double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
        recovery_gimbal_hold_soft(
            sensor, safe_yaw, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        double droll = sensor->imu_gyro[0];
        double dpitch = sensor->imu_gyro[1];

        int rolling_to_belly = (fabs(roll) < 1.35 && fabs(droll) > 0.4 && (roll * droll < -0.6)) ? 1 : 0;
        int near_belly = (r33 > 0.65) ? 1 : 0;

        if (near_belly || rolling_to_belly) {
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(-1.4 * dth_l, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(-1.4 * dth_r, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
            out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
                slr_clamp(14.0 * (th_l + SLR_REC_DELTA_TUCK_RAD - cr_l) - 1.4 * dcr_l, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
            out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
                slr_clamp(14.0 * (th_r + SLR_REC_DELTA_TUCK_RAD - cr_r) - 1.4 * dcr_r, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
            rec->flip_stuck_time_s = 0.0;
        } else {
            int push_is_left = (rec->flip_side > 0) ? 1 : 0;
            double th_push = push_is_left ? th_l : th_r;
            double dth_push = push_is_left ? dth_l : dth_r;
            double cr_push = push_is_left ? cr_l : cr_r;
            double dcr_push = push_is_left ? dcr_l : dcr_r;

            double th_cw = push_is_left ? th_r : th_l;
            double dth_cw = push_is_left ? dth_r : dth_l;
            double cr_cw = push_is_left ? cr_r : cr_l;
            double dcr_cw = push_is_left ? dcr_r : dcr_l;

            double rem = rec->hip_target_rad - rec->hip_ref_rad;
            double max_step = 2.0 * state->dt_s;
            rec->hip_ref_rad += slr_clamp(rem, -max_step, max_step);

            int at_top = (fabs(rec->hip_target_rad - th_push) < 0.45 || rec->phase_time_s > 0.75) ? 1 : 0;
            double delta_push = at_top ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;

            double kp_p = at_top ? 14.0 : 11.0;
            double kd_p = 1.6;
            double kp_c = at_top ? 18.0 : 14.0;
            double kd_c = 1.6;

            double tau_hip_push = slr_clamp(
                kp_p * (rec->hip_ref_rad - th_push) - kd_p * dth_push,
                -SLR_REC_TAU_FLIP_MAX_NM, SLR_REC_TAU_FLIP_MAX_NM
            );
            double tau_cr_push = slr_clamp(
                kp_c * (rec->hip_ref_rad + delta_push - cr_push) - kd_c * dcr_push,
                -SLR_REC_TAU_FLIP_MAX_NM, SLR_REC_TAU_FLIP_MAX_NM
            );

            double th_cw_target = th_cw + slr_wrap_pi(0.0 - th_cw);
            double delta_cw = (at_top && fabs(roll) > 1.45) ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;
            double tau_hip_cw = slr_clamp(
                10.0 * (th_cw_target - th_cw) - 1.4 * dth_cw,
                -SLR_REC_TAU_CW_MAX_NM, SLR_REC_TAU_CW_MAX_NM
            );
            double tau_cr_cw = slr_clamp(
                13.0 * (th_cw_target + delta_cw - cr_cw) - 1.4 * dcr_cw,
                -SLR_REC_TAU_CW_MAX_NM, SLR_REC_TAU_CW_MAX_NM
            );

            if (push_is_left) {
                out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = tau_hip_push;
                out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = tau_cr_push;
                out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = tau_hip_cw;
                out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = tau_cr_cw;
            } else {
                out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = tau_hip_push;
                out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = tau_cr_push;
                out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = tau_hip_cw;
                out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = tau_cr_cw;
            }

            if (at_top && r33 < 0.35 && fabs(dth_push) < 0.15 && fabs(droll) < 0.15) {
                if (rec->flip_stuck_time_s < 60.0) {
                    rec->flip_stuck_time_s += state->dt_s;
                }
            } else {
                rec->flip_stuck_time_s = 0.0;
            }
        }

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.10 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.10 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        int settled_upright = (r33 > 0.80 && fabs(roll) < 0.38 && fabs(pitch) < 0.85 &&
                               fabs(droll) < 0.9 && fabs(dpitch) < 1.5) ? 1 : 0;
        int settled_past_side = (r33 >= 0.35 && fabs(droll) < 0.40 && fabs(dpitch) < 0.80) ? 1 : 0;
        if (settled_upright || settled_past_side) {
            if (rec->upright_time_s < 60.0) {
                rec->upright_time_s += state->dt_s;
            }
        } else {
            rec->upright_time_s = (rec->upright_time_s > 2.0 * state->dt_s)
                                      ? (rec->upright_time_s - 2.0 * state->dt_s) : 0.0;
        }

        double exit_time_s = settled_upright ? 0.100 : 0.180;
        if (rec->upright_time_s >= exit_time_s) {
            rec->phase = SLR_REC_ALIGN_TUCK;
            rec->phase_time_s = 0.0;
            rec->hip_ref_rad = th_avg;
            rec->hip_vel_radps = 0.0;
            rec->hip_target_rad = th_avg;
            rec->delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
            rec->upright_time_s = 0.0;
            rec->flip_stuck_time_s = 0.0;
            rec->flip_side = 0;
        } else if ((rec->phase_time_s >= 1.2 || rec->flip_stuck_time_s >= 0.900) && r33 < 0.35) {
            int face_or_tail_down = (fabs(r31) > 0.75 && fabs(r32) < 0.50) ? 1 : 0;
            if (face_or_tail_down && is_gimbal_in_safe_corridor(q_gyaw, 0.30)) {
                /* Upright-on-tail/nose posture cannot roll out in FLIP_UPRIGHT; re-enter overhead pushup */
                rec->phase = SLR_REC_IDLE;
                rec->phase_time_s = 0.0;
                rec->flip_stuck_time_s = 0.0;
                rec->upright_time_s = 0.0;
                if (rec->retry_count < 255u) rec->retry_count++;
                return;
            }
            rec->flip_side = -rec->flip_side;
            double th_next = (rec->flip_side > 0) ? th_l : th_r;
            rec->hip_ref_rad = th_next;
            rec->hip_target_rad = th_next + slr_wrap_pi(SLR_PI - th_next);
            rec->phase_time_s = 0.0;
            rec->flip_stuck_time_s = 0.0;
        }
    } else if (rec->phase == SLR_REC_ALIGN_TUCK) {
        int overhead_pushup = (rec->flip_side == 1 || rec->flip_side == -1) ? 1 : 0;

        if (!overhead_pushup && r33 < 0.35) {
            rec->phase = SLR_REC_IDLE;
            rec->phase_time_s = 0.0;
            if (rec->retry_count < 255u) rec->retry_count++;
            return;
        }

        if (overhead_pushup) {
            double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
            double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
            recovery_gimbal_hold_soft(
                sensor, safe_yaw, 0.0,
                &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
                &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
            );

            if (r33 >= 0.75) {
                rec->flip_side = 0;
                rec->hip_ref_rad = th_avg;
                rec->hip_target_rad = th_avg;
                rec->phase_time_s = 0.0;
                rec->upright_time_s = 0.0;
                rec->ready_time_s = 0.0;
            } else if (rec->phase_time_s >= 3.2) {
                rec->phase = SLR_REC_FLIP_UPRIGHT;
                rec->phase_time_s = 0.0;
                rec->ready_time_s = 0.0;
                rec->flip_side = (r32 >= 0.0) ? -1 : 1;
                double th_push = (rec->flip_side > 0) ? th_l : th_r;
                rec->hip_ref_rad = th_push;
                rec->hip_target_rad = th_push + slr_wrap_pi(SLR_PI - th_push);
                return;
            }

            /*
             * Gimbal clearance gate: if barrel is protruding into leg sweep plane, unload hips
             * (light damping) and tuck cranks so the 0.8 N*m yaw motor can pull the barrel cleanly
             * into the safe longitudinal corridor (0 or pi) before sweeping legs overhead.
             */
            int gimbal_clear = is_gimbal_in_safe_corridor(q_gyaw, 0.28);
            if (!gimbal_clear && rec->ready_time_s < 1.000) {
                rec->ready_time_s += state->dt_s;
                rec->hip_ref_rad = th_avg;
                double phi_norm = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
                if (rec->flip_side > 0) {
                    if (phi_norm < -SLR_PI * 0.5) phi_norm += SLR_TWO_PI;
                    rec->hip_target_rad = th_avg + (4.45 - phi_norm);
                } else {
                    if (phi_norm > SLR_PI * 0.5) phi_norm -= SLR_TWO_PI;
                    rec->hip_target_rad = th_avg + (-5.25 - phi_norm);
                }
                double max_ddelta = 2.2 * state->dt_s;
                rec->delta_ref_rad += slr_clamp(SLR_REC_DELTA_TUCK_RAD - rec->delta_ref_rad, -max_ddelta, max_ddelta);

                out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(-0.8 * dth_l, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
                out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(-0.8 * dth_r, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
                out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = slr_clamp(
                    16.0 * (th_l + rec->delta_ref_rad - cr_l) - 1.2 * dcr_l,
                    -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
                );
                out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = slr_clamp(
                    16.0 * (th_r + rec->delta_ref_rad - cr_r) - 1.2 * dcr_r,
                    -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
                );
                out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
                out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
                return;
            }

            double step_h = 2.0 * state->dt_s;
            rec->hip_ref_rad += slr_clamp(rec->hip_target_rad - rec->hip_ref_rad, -step_h, step_h);

            double ext_window = (rec->flip_side > 0) ? 2.10 : 2.90;
            int past_sky = (fabs(rec->hip_target_rad - th_avg) < ext_window) ? 1 : 0;
            double tgt_delta = past_sky ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;
            double max_ddelta = 1.8 * state->dt_s;
            rec->delta_ref_rad += slr_clamp(tgt_delta - rec->delta_ref_rad, -max_ddelta, max_ddelta);

            double sync_term = 8.0 * (th_r - th_l);
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(
                14.0 * (rec->hip_ref_rad - th_l) - 1.4 * dth_l + sync_term,
                -SLR_REC_TAU_PUSHUP_NM, SLR_REC_TAU_PUSHUP_NM
            );
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(
                14.0 * (rec->hip_ref_rad - th_r) - 1.4 * dth_r - sync_term,
                -SLR_REC_TAU_PUSHUP_NM, SLR_REC_TAU_PUSHUP_NM
            );
            out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = slr_clamp(
                18.0 * (th_l + rec->delta_ref_rad - cr_l) - 1.4 * dcr_l,
                -SLR_REC_TAU_PUSHUP_NM, SLR_REC_TAU_PUSHUP_NM
            );
            out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = slr_clamp(
                18.0 * (th_r + rec->delta_ref_rad - cr_r) - 1.4 * dcr_r,
                -SLR_REC_TAU_PUSHUP_NM, SLR_REC_TAU_PUSHUP_NM
            );
            out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
            out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
            return;
        }

        double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
        double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
        recovery_gimbal_hold_soft(
            sensor, safe_yaw, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        double max_ddelta = SLR_REC_TUCK_RATE_RADPS * state->dt_s;
        rec->delta_ref_rad += slr_clamp(SLR_REC_DELTA_TUCK_RAD - rec->delta_ref_rad, -max_ddelta, max_ddelta);

        int gimbal_clear_tuck = is_gimbal_in_safe_corridor(q_gyaw, 0.28);
        if (gimbal_clear_tuck && fabs(pitch) >= 0.70) {
            double phi0_world_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
            double d_down = slr_wrap_pi(0.0 - phi0_world_now);
            double step_h = 1.5 * state->dt_s;
            rec->hip_ref_rad += slr_clamp(d_down, -step_h, step_h);
        }

        const double kp_hip = 8.0;
        const double kd_hip = 1.2;
        const double kp_cr = 12.0;
        const double kd_cr = 1.1;
        const double k_sync = 6.0;

        if (!gimbal_clear_tuck && rec->phase_time_s < 1.0) {
            /* Unload hips while gimbal pulls barrel out of leg sweep plane */
            rec->hip_ref_rad = th_avg;
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(-0.8 * dth_l, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(-0.8 * dth_r, -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM);
        } else {
            double sync_term = k_sync * (th_r - th_l);
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(
                kp_hip * (rec->hip_ref_rad - th_l) - kd_hip * dth_l + sync_term,
                -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
            );
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(
                kp_hip * (rec->hip_ref_rad - th_r) - kd_hip * dth_r - sync_term,
                -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
            );
        }

        out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = slr_clamp(
            kp_cr * (th_l + rec->delta_ref_rad - cr_l) - kd_cr * dcr_l,
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );
        out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = slr_clamp(
            kp_cr * (th_r + rec->delta_ref_rad - cr_r) - kd_cr * dcr_r,
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.15 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.15 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        double delta_l = cr_l - th_l;
        double delta_r = cr_r - th_r;
        int tucked = (fabs(delta_l - SLR_REC_DELTA_TUCK_RAD) < 0.10 &&
                      fabs(delta_r - SLR_REC_DELTA_TUCK_RAD) < 0.10 &&
                      fabs(rec->delta_ref_rad - SLR_REC_DELTA_TUCK_RAD) < 0.02) ? 1 : 0;
        int gimbal_ok = is_gimbal_in_safe_corridor(q_gyaw, 0.25);
        int belly_settled = (r33 >= 0.80 && fabs(pitch) < 0.65 &&
                             fabs(sensor->imu_gyro[0]) < 0.8 && fabs(sensor->imu_gyro[1]) < 1.2) ? 1 : 0;
        if (belly_settled) {
            rec->upright_time_s += state->dt_s;
        } else {
            rec->upright_time_s = 0.0;
        }
        int pitch_settled = (rec->upright_time_s >= 0.200) ? 1 : 0;

        if ((tucked && gimbal_ok && pitch_settled && rec->phase_time_s >= 0.35) ||
            (gimbal_ok && pitch_settled && rec->phase_time_s >= 0.90) ||
            rec->phase_time_s >= 1.60) {
            double phi0_body = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
            double phi0_world = slr_wrap_pi(phi0_body + pitch);
            if (fabs(phi0_body) > 0.20 || fabs(phi0_world) > 0.25) {
                double d_ang = slr_wrap_pi(0.0 - phi0_body);
                rec->hip_ref_rad = th_avg;
                rec->hip_vel_radps = 0.0;
                rec->hip_target_rad = th_avg + d_ang;
                rec->phase = SLR_REC_SWING_OVER;
                rec->phase_time_s = 0.0;
            } else {
                int j;
                for (j = 0; j < SLR_ACT_COUNT; ++j) {
                    rec->blend_tau[j] = out_cmd->torque_nm[j];
                }
                state->l0_cmd_m = slr_clamp(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.115, 0.195);
                rec->roll_ref_rad = slr_clamp(roll, -0.25, 0.25);
                rec->ready_time_s = 0.0;
                state->stand_ref_latched = 0u;
                slr_estimator_reset(&state->est);
                rec->phase = SLR_REC_BRACE_LIFT;
                rec->phase_time_s = 0.0;
            }
        }
    } else if (rec->phase == SLR_REC_SWING_OVER) {
        if (r33 < 0.35) {
            rec->phase = SLR_REC_IDLE;
            rec->phase_time_s = 0.0;
            if (rec->retry_count < 255u) rec->retry_count++;
            return;
        }

        double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
        double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
        recovery_gimbal_hold_soft(
            sensor, safe_yaw, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        double rem = rec->hip_target_rad - rec->hip_ref_rad;
        double sign = (rem >= 0.0) ? 1.0 : -1.0;
        double dist = fabs(rem);
        double v_stop = sqrt(2.0 * SLR_REC_UNDER_ACC_MAX * dist);
        double v_des = sign * ((v_stop < SLR_REC_UNDER_VEL_MAX) ? v_stop : SLR_REC_UNDER_VEL_MAX);
        double dv_max = SLR_REC_UNDER_ACC_MAX * state->dt_s;
        rec->hip_vel_radps += slr_clamp(v_des - rec->hip_vel_radps, -dv_max, dv_max);
        rec->hip_ref_rad += rec->hip_vel_radps * state->dt_s;
        if ((sign > 0.0 && rec->hip_ref_rad > rec->hip_target_rad) ||
            (sign < 0.0 && rec->hip_ref_rad < rec->hip_target_rad)) {
            rec->hip_ref_rad = rec->hip_target_rad;
            rec->hip_vel_radps = 0.0;
        }

        const double kp_hip = 14.0;
        const double kd_hip = 1.2;
        const double kp_cr = 16.0;
        const double kd_cr = 1.0;
        const double k_sync = 8.0;

        double sync_term = k_sync * (th_r - th_l) + 0.5 * (dth_r - dth_l);
        out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = slr_clamp(
            kp_hip * (rec->hip_ref_rad - th_l) + kd_hip * (rec->hip_vel_radps - dth_l) + sync_term,
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );
        out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = slr_clamp(
            kp_hip * (rec->hip_ref_rad - th_r) + kd_hip * (rec->hip_vel_radps - dth_r) - sync_term,
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );

        out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] = slr_clamp(
            kp_cr * (rec->hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_l) +
            kd_cr * (rec->hip_vel_radps - dcr_l),
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );
        out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] = slr_clamp(
            kp_cr * (rec->hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_r) +
            kd_cr * (rec->hip_vel_radps - dcr_r),
            -SLR_REC_TAU_SWING_MAX_NM, SLR_REC_TAU_SWING_MAX_NM
        );

        double phi0_world_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
        double t_w_assist = 0.0;
        if (fabs(phi0_world_now) > 0.35) {
            t_w_assist = (phi0_world_now >= 0.0) ? +0.35 : -0.40;
        }
        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = t_w_assist - 0.04 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = t_w_assist - 0.04 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        int attitude_ready = (fabs(pitch) < 0.85 && fabs(roll) < 0.45 && r33 > 0.55) ? 1 : 0;
        int legs_ready =
            ((fabs(rec->hip_target_rad - rec->hip_ref_rad) < 0.03 &&
              fabs(rec->hip_target_rad - th_avg) < 0.20) ||
             (dist < 0.55 && fabs(phi0_world_now) < 0.28 && fabs(pitch) < 0.72)) ? 1 : 0;

        if (attitude_ready && legs_ready) {
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                rec->blend_tau[j] = out_cmd->torque_nm[j];
            }
            state->l0_cmd_m = slr_clamp(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.115, 0.195);
            rec->roll_ref_rad = slr_clamp(roll, -0.25, 0.25);
            rec->ready_time_s = 0.0;
            state->stand_ref_latched = 0u;
            slr_estimator_reset(&state->est);
            rec->phase = SLR_REC_BRACE_LIFT;
            rec->phase_time_s = 0.0;
        } else if (rec->phase_time_s >= 3.6) {
            if (attitude_ready && fabs(phi0_world_now) < 0.75) {
                int j;
                for (j = 0; j < SLR_ACT_COUNT; ++j) {
                    rec->blend_tau[j] = out_cmd->torque_nm[j];
                }
                state->l0_cmd_m = slr_clamp(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.115, 0.195);
                rec->roll_ref_rad = slr_clamp(roll, -0.25, 0.25);
                rec->ready_time_s = 0.0;
                state->stand_ref_latched = 0u;
                slr_estimator_reset(&state->est);
                rec->phase = SLR_REC_BRACE_LIFT;
                rec->phase_time_s = 0.0;
            } else {
                rec->phase = SLR_REC_IDLE;
                rec->phase_time_s = 0.0;
                if (rec->retry_count < 255u) rec->retry_count++;
            }
        }
    } else if (rec->phase == SLR_REC_BRACE_LIFT) {
        double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
        double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
        SlrUserCommand lift_cmd = *user_cmd;
        lift_cmd.target_mode = SLR_MODE_STAND;
        lift_cmd.target_vx_mps = 0.0;
        lift_cmd.target_yaw_rate_radps = 0.0;
        lift_cmd.target_roll_rad = 0.0;
        lift_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
        lift_cmd.gimbal_world_frame = 0u;
        lift_cmd.target_gimbal_yaw_rad = safe_yaw;
        lift_cmd.target_gimbal_pitch_rad = 0.0;
        if (!slr_balance_step(state, sensor, &lift_cmd, out_cmd, 0, 1, 1) || r33 < 0.50) {
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] = 0.0;
            }
            rec->phase = SLR_REC_IDLE;
            rec->phase_time_s = 0.0;
            state->stand_ref_latched = 0u;
            if (rec->retry_count < 255u) rec->retry_count++;
            return;
        }
        /* Keep turret softly locked to safe longitudinal axis during dynamic lift */
        recovery_gimbal_hold_soft(
            sensor, safe_yaw, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        if (rec->phase_time_s < SLR_REC_BLEND_TIME_S) {
            double alpha = slr_clamp(rec->phase_time_s / SLR_REC_BLEND_TIME_S, 0.0, 1.0);
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] =
                    (1.0 - alpha) * rec->blend_tau[j] + alpha * out_cmd->torque_nm[j];
            }
        }

        double theta_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch;
        if (rec->phase_time_s >= SLR_REC_BLEND_TIME_S &&
            fabs(pitch) < 0.12 && fabs(theta_avg) < 0.16) {
            rec->ready_time_s += state->dt_s;
        } else {
            rec->ready_time_s = 0.0;
        }
        if (rec->ready_time_s >= 0.025 || rec->phase_time_s >= 1.2) {
            rec->phase = SLR_REC_LQR_SETTLE;
            rec->phase_time_s = 0.0;
            rec->retry_count = 0u;
        }
    } else {
        double q_gyaw = sensor->joint_pos[SLR_ACT_GIMBAL_YAW];
        double safe_yaw = nearest_safe_gimbal_yaw(q_gyaw);
        double settle_yaw_tgt = safe_yaw;
        if (fabs(pitch) < 0.12 && fabs(sensor->imu_gyro[1]) < 0.6) {
            /* Once upright and settled, gently step yaw toward 0 without violent 180-deg whip */
            double rem_y = slr_wrap_pi(0.0 - q_gyaw);
            settle_yaw_tgt = slr_wrap_pi(q_gyaw + slr_clamp(rem_y, -0.35, 0.35));
        }
        SlrUserCommand settle_cmd = *user_cmd;
        settle_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
        rec->flip_side = 0;
        settle_cmd.gimbal_world_frame = 0u;
        settle_cmd.target_gimbal_yaw_rad = settle_yaw_tgt;
        settle_cmd.target_gimbal_pitch_rad = 0.0;
        if (!slr_balance_step(state, sensor, &settle_cmd, out_cmd, 0, 0, 1) || r33 < 0.50) {
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] = 0.0;
            }
            rec->phase = SLR_REC_IDLE;
            rec->phase_time_s = 0.0;
            state->stand_ref_latched = 0u;
            return;
        }
        recovery_gimbal_hold_soft(
            sensor, settle_yaw_tgt, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );
    }
}
