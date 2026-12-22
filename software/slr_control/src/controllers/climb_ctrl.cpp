#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"
#include "slr_control/kinematics.h"
#include "slr_control/lqr.h"

#include <math.h>
#include <stddef.h>

void slr_climb_reset(SlrClimbState* climb) {
    int i;
    if (climb == NULL) return;
    climb->phase = SLR_CLIMB_IDLE;
    climb->phase_time_s = 0.0;
    climb->tuck_done = 0u;
    climb->hip_ref_rad = 0.0;
    climb->hip_target_rad = 0.0;
    climb->delta_ref_rad = 0.0;
    climb->ready_time_s = 0.0;
    climb->mount_confirm_time_s = 0.0;
    climb->auto_latched = 0u;
    climb->auto_triggered = 0u;
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        climb->blend_tau[i] = 0.0;
    }
}

static void enter_climb_retract(
    SlrClimbState* c,
    const SlrSensorFrame* sensor,
    uint8_t is_auto
) {
    double th_l = sensor->joint_pos[SLR_ACT_LEFT_HIP];
    double th_r = sensor->joint_pos[SLR_ACT_RIGHT_HIP];
    double cr_l = sensor->joint_pos[SLR_ACT_LEFT_CRANK];
    double cr_r = sensor->joint_pos[SLR_ACT_RIGHT_CRANK];
    c->phase = SLR_CLIMB_RETRACT;
    c->phase_time_s = 0.0;
    c->tuck_done = 0u;
    c->mount_confirm_time_s = 0.0;
    c->auto_triggered = is_auto;
    if (is_auto) {
        c->auto_latched = 1u;
    }
    c->hip_ref_rad = 0.5 * (th_l + th_r);
    c->hip_target_rad = c->hip_ref_rad;
    c->delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
}

void slr_climb_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* eff_cmd,
    SlrControlCmd* out_cmd,
    int allow_mv
) {
    SlrClimbState* c = &state->climb;

    if (!eff_cmd->climb_trigger) {
        c->auto_latched = 0u;
    }

    if (c->phase == SLR_CLIMB_IDLE) {
        if (eff_cmd->climb_trigger && !c->auto_latched && state->jump.phase == SLR_JUMP_IDLE) {
            c->phase = SLR_CLIMB_MOUNT;
            c->phase_time_s = 0.0;
            c->tuck_done = 0u;
            c->ready_time_s = 0.0;
            c->mount_confirm_time_s = 0.0;
            c->auto_triggered = 0u;
        }
    }

    if (c->phase == SLR_CLIMB_MOUNT) {
        c->phase_time_s += state->dt_s;
        if (!eff_cmd->climb_trigger) {
            /* Release B -> cancel climb immediately and return to normal balance */
            c->phase = SLR_CLIMB_IDLE;
            c->phase_time_s = 0.0;
            c->tuck_done = 0u;
            c->ready_time_s = 0.0;
            c->mount_confirm_time_s = 0.0;
            c->auto_triggered = 0u;
            slr_balance_step(state, sensor, eff_cmd, out_cmd, allow_mv, 0, 0);
            return;
        } else {
            double yaw_chk = 0.0, pitch_chk = 0.0, roll_chk = 0.0;
            slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_chk, &pitch_chk, &roll_chk);
            if (fabs(pitch_chk) > 0.85 || fabs(roll_chk) > 0.65) {
                /* Fallen while holding B -> abort to limp SAFE_STOP (never auto-recover) */
                c->phase = SLR_CLIMB_IDLE;
                c->phase_time_s = 0.0;
                c->mount_confirm_time_s = 0.0;
                c->auto_latched = 1u;
                state->mode = SLR_MODE_SAFE_STOP;
                state->stand_ref_latched = 0u;
                out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
                return;
            }

            double l0_mount_ref = slr_clamp(
                eff_cmd->target_leg_length_m, SLR_CLIMB_MOUNT_MIN_L0_M, SLR_CLIMB_MOUNT_MAX_L0_M
            );
            SlrUserCommand mount_cmd = *eff_cmd;
            mount_cmd.target_leg_length_m = l0_mount_ref;
            if (!slr_balance_step(state, sensor, &mount_cmd, out_cmd, allow_mv, 0, 1)) {
                /* Exceeded balance attitude guard during mount -> limp SAFE_STOP */
                c->phase = SLR_CLIMB_IDLE;
                c->phase_time_s = 0.0;
                c->mount_confirm_time_s = 0.0;
                c->auto_latched = 1u;
                state->mode = SLR_MODE_SAFE_STOP;
                state->stand_ref_latched = 0u;
                out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
                return;
            } else {
                /* Hardware-only automatic belly-on-step mount detection (after lift blanking window) */
                if (c->phase_time_s >= SLR_CLIMB_MOUNT_BLANK_S) {
                    SlrLegKinematics kin_l, kin_r;
                    double yaw_m = 0.0, pitch_m = 0.0, roll_m = 0.0;
                    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_m, &pitch_m, &roll_m);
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
                        double l0_avg = 0.5 * (kin_l.l0_m + kin_r.l0_m);
                        double phi0_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad);
                        double theta_avg = phi0_avg + pitch_m;
                        double fn_sum = state->est.fn_left_n + state->est.fn_right_n;
                        double dx_est = state->est.vx_est_mps;

                        /* Criterion A: belly supported on step -> wheels significantly unloaded */
                        int belly_supported = (fn_sum < SLR_CLIMB_MOUNT_FN_LOW_N &&
                                               (l0_avg >= l0_mount_ref - 0.045 || state->est.airborne)) ? 1 : 0;
                        /* Criterion B: wheels blocked / slipping on vertical riser while pushing forward */
                        int wheel_blocked = (state->vx_cmd_mps > 0.15 &&
                                             fn_sum < SLR_CLIMB_MOUNT_FN_BLOCK_N &&
                                             (state->est.slip_detected || dx_est < 0.08) &&
                                             (fabs(theta_avg) > 0.22 || fabs(pitch_m) > 0.22)) ? 1 : 0;

                        /* Dual-wheel alignment gate: pause retract while skewed/tilted chassis squares up */
                        double phi_split = fabs(kin_l.phi0_rad - kin_r.phi0_rad);
                        int legs_aligned = ((phi_split < 0.25 && fabs(roll_m) < 0.25) || c->phase_time_s > 1.85) ? 1 : 0;

                        if ((belly_supported || wheel_blocked) && legs_aligned) {
                            if (c->mount_confirm_time_s < 60.0) {
                                c->mount_confirm_time_s += state->dt_s;
                            }
                        } else if (!legs_aligned && (belly_supported || wheel_blocked)) {
                            /* Pause without decrementing so brief transient splits never block retract */
                        } else if (c->mount_confirm_time_s > 2.0 * state->dt_s) {
                            c->mount_confirm_time_s -= 2.0 * state->dt_s;
                        } else {
                            c->mount_confirm_time_s = 0.0;
                        }

                        int pitch_over_risk = (pitch_m > 0.58 && sensor->imu_gyro[1] > 3.5 &&
                                               fn_sum < SLR_CLIMB_MOUNT_FN_BLOCK_N) ? 1 : 0;
                        if (c->mount_confirm_time_s >= SLR_CLIMB_MOUNT_CONFIRM_S ||
                            pitch_over_risk ||
                            (fabs(pitch_m) > 0.65 && fn_sum < SLR_CLIMB_MOUNT_FN_BLOCK_N)) {
                            enter_climb_retract(c, sensor, 1u);
                        }
                    }
                }
                return;
            }
        }
    }

    if (c->phase == SLR_CLIMB_RETRACT) {
        double yaw_r = 0.0, pitch_r = 0.0, roll_r = 0.0;
        if (!eff_cmd->climb_trigger) {
            /* Release B -> cancel retract immediately and hand back to normal balance */
            SlrLegKinematics kin_cl, kin_cr;
            slr_leg_fk(
                sensor->joint_pos[SLR_ACT_LEFT_HIP],
                sensor->joint_pos[SLR_ACT_LEFT_CRANK],
                sensor->joint_vel[SLR_ACT_LEFT_HIP],
                sensor->joint_vel[SLR_ACT_LEFT_CRANK],
                &kin_cl
            );
            slr_leg_fk(
                sensor->joint_pos[SLR_ACT_RIGHT_HIP],
                sensor->joint_pos[SLR_ACT_RIGHT_CRANK],
                sensor->joint_vel[SLR_ACT_RIGHT_HIP],
                sensor->joint_vel[SLR_ACT_RIGHT_CRANK],
                &kin_cr
            );
            if (kin_cl.valid && kin_cr.valid) {
                state->l0_cmd_m = slr_clamp(0.5 * (kin_cl.l0_m + kin_cr.l0_m), 0.125, 0.195);
            }
            state->stand_ref_latched = 0u;
            slr_estimator_reset(&state->est);
            c->phase = SLR_CLIMB_IDLE;
            c->phase_time_s = 0.0;
            c->tuck_done = 0u;
            c->ready_time_s = 0.0;
            c->mount_confirm_time_s = 0.0;
            c->auto_triggered = 0u;
            slr_balance_step(state, sensor, eff_cmd, out_cmd, allow_mv, 0, 0);
            return;
        }
        slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_r, &pitch_r, &roll_r);
        c->phase_time_s += state->dt_s;

        if (!c->auto_triggered && fabs(pitch_r) < 0.55 && fabs(roll_r) < 0.55 &&
            (!state->est.airborne || fabs(pitch_r) < 0.30)) {
            SlrUserCommand tuck_cmd = *eff_cmd;
            tuck_cmd.target_vx_mps = 0.0;
            tuck_cmd.target_yaw_rate_radps = 0.0;
            tuck_cmd.target_leg_length_m = 0.125;
            double max_tuck_dl0 = 0.55 * state->dt_s;
            state->l0_cmd_m += slr_clamp(0.125 - state->l0_cmd_m, -max_tuck_dl0, max_tuck_dl0);
            if (!slr_balance_step(state, sensor, &tuck_cmd, out_cmd, 0, 0, 1)) {
                c->phase = SLR_CLIMB_IDLE;
            } else if (c->phase_time_s >= 0.30) {
                int j;
                for (j = 0; j < SLR_ACT_COUNT; ++j) {
                    c->blend_tau[j] = out_cmd->torque_nm[j];
                }
                c->phase = SLR_CLIMB_STAND;
                c->phase_time_s = 0.0;
                c->ready_time_s = 0.0;
            }
        } else {
            SlrLegKinematics kin_l, kin_r;
            double th_l = sensor->joint_pos[SLR_ACT_LEFT_HIP];
            double th_r = sensor->joint_pos[SLR_ACT_RIGHT_HIP];
            double dth_l = sensor->joint_vel[SLR_ACT_LEFT_HIP];
            double dth_r = sensor->joint_vel[SLR_ACT_RIGHT_HIP];
            double cr_l = sensor->joint_pos[SLR_ACT_LEFT_CRANK];
            double cr_r = sensor->joint_pos[SLR_ACT_RIGHT_CRANK];
            double dcr_l = sensor->joint_vel[SLR_ACT_LEFT_CRANK];
            double dcr_r = sensor->joint_vel[SLR_ACT_RIGHT_CRANK];

            slr_leg_fk(th_l, cr_l, dth_l, dcr_l, &kin_l);
            slr_leg_fk(th_r, cr_r, dth_r, dcr_r, &kin_r);
            if (!kin_l.valid || !kin_r.valid) {
                c->phase = SLR_CLIMB_IDLE;
                state->mode = SLR_MODE_SAFE_STOP;
                out_cmd->fault_flags |= SLR_FAULT_KINEMATICS_SING;
            } else {
                const double l0_tuck_m = c->auto_triggered ? 0.118 : 0.125;
                double high_curb_s = slr_clamp((eff_cmd->target_leg_length_m - 0.175) / 0.020, 0.0, 1.0);
                const double phi0_tgt = c->auto_triggered ? (-0.22 - 0.04 * high_curb_s) : 0.0;
                double l0_avg_r = 0.5 * (kin_l.l0_m + kin_r.l0_m);
                double l0_max_r = (kin_l.l0_m > kin_r.l0_m) ? kin_l.l0_m : kin_r.l0_m;
                /* Require BOTH legs to tuck cleanly before swinging forward (prevents single-wheel curb snag) */
                if (!c->tuck_done && (l0_max_r < 0.132 || c->phase_time_s >= 0.24)) {
                    c->tuck_done = 1u;
                }

                double df_roll_rec = slr_clamp(
                    100.0 * (0.0 - roll_r) - 10.0 * sensor->imu_gyro[0],
                    -18.0, 18.0
                );
                double f0_l = 400.0 * (l0_tuck_m - kin_l.l0_m) - 22.0 * kin_l.dl0_mps + df_roll_rec;
                double f0_r = 400.0 * (l0_tuck_m - kin_r.l0_m) - 22.0 * kin_r.dl0_mps - df_roll_rec;
                double t_split = 20.0 * (kin_r.phi0_rad - kin_l.phi0_rad) +
                                 1.2 * (kin_r.dphi0_radps - kin_l.dphi0_radps);
                double tp_l, tp_r;
                if (c->auto_triggered && !c->tuck_done) {
                    /* Stage 1: lift wheels straight up before swinging forward (avoid kicking chassis backward) */
                    tp_l = -0.8 * kin_l.dphi0_radps + t_split;
                    tp_r = -0.8 * kin_r.dphi0_radps - t_split;
                } else {
                    /* Stage 2: swing retracted wheels cleanly under/forward onto the curb */
                    tp_l = 12.0 * (phi0_tgt - kin_l.phi0_rad) - 0.9 * kin_l.dphi0_radps + t_split;
                    tp_r = 12.0 * (phi0_tgt - kin_r.phi0_rad) - 0.9 * kin_r.dphi0_radps - t_split;
                }

                slr_leg_vmc(&kin_l, f0_l, tp_l,
                            &out_cmd->torque_nm[SLR_ACT_LEFT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_LEFT_CRANK]);
                slr_leg_vmc(&kin_r, f0_r, tp_r,
                            &out_cmd->torque_nm[SLR_ACT_RIGHT_HIP],
                            &out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK]);

                if (c->auto_triggered) {
                    /* Strictly non-negative forward wheel pull so tires roll ONTO the curb lip;
                     * only derate near true pitch-over (>0.72 rad) so 120mm mounts never lose pull at 0.55 rad */
                    double w_ref = c->tuck_done ? (12.0 + 3.0 * high_curb_s) : 12.0;
                    double tw_max = c->tuck_done ? (0.95 + 0.50 * high_curb_s) : 0.90;
                    if (pitch_r > 0.72 && sensor->imu_gyro[1] > 2.0) {
                        tw_max *= 0.35;
                    }
                    out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] =
                        slr_clamp(0.12 * (w_ref - sensor->joint_vel[SLR_ACT_LEFT_WHEEL]), 0.0, tw_max);
                    out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] =
                        slr_clamp(0.12 * (w_ref - sensor->joint_vel[SLR_ACT_RIGHT_WHEEL]), 0.0, tw_max);
                } else {
                    out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.05 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
                    out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.05 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
                }

                slr_gimbal_hold(
                    sensor, 0.0, 0.0,
                    &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
                    &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
                );

                double phi0_body_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
                if ((c->tuck_done && fabs(phi0_body_now - phi0_tgt) < 0.12 && c->phase_time_s >= 0.30) ||
                    c->phase_time_s >= 0.65) {
                    int j;
                    for (j = 0; j < SLR_ACT_COUNT; ++j) {
                        c->blend_tau[j] = out_cmd->torque_nm[j];
                    }
                    state->l0_cmd_m = slr_clamp(l0_avg_r, 0.125, 0.195);
                    state->stand_ref_latched = 0u;
                    slr_estimator_reset(&state->est);
                    c->phase = SLR_CLIMB_STAND;
                    c->phase_time_s = 0.0;
                    c->ready_time_s = 0.0;
                    if (c->auto_triggered) {
                        /* Pre-seed forward pull-in velocity so LQR rolls onto curb instead of backing off */
                        state->vx_cmd_mps = 0.40;
                    }
                }
            }
        }
    } else if (c->phase == SLR_CLIMB_STAND) {
        double yaw_c = 0.0, pitch_c = 0.0, roll_c = 0.0;
        if (!eff_cmd->climb_trigger) {
            /* Release B -> release climb logic immediately and resume normal balance */
            c->phase = SLR_CLIMB_IDLE;
            c->phase_time_s = 0.0;
            c->ready_time_s = 0.0;
            c->auto_triggered = 0u;
            slr_balance_step(state, sensor, eff_cmd, out_cmd, allow_mv, 0, 0);
            return;
        }
        slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_c, &pitch_c, &roll_c);
        c->phase_time_s += state->dt_s;

        if (fabs(pitch_c) > 0.85 || fabs(roll_c) > 0.65) {
            /* Fallen during step-climb stand -> abort to limp SAFE_STOP (require explicit Hold R) */
            c->phase = SLR_CLIMB_IDLE;
            c->phase_time_s = 0.0;
            c->auto_latched = 1u;
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
        } else {
            SlrUserCommand stand_cmd = *eff_cmd;
            int stand_pull_in = (c->auto_triggered && c->phase_time_s < 0.55) ? 1 : 0;
            stand_cmd.chassis_mode = SLR_CHASSIS_INDEPENDENT;
            stand_cmd.target_vx_mps = stand_pull_in ? 0.40 : 0.0;
            stand_cmd.target_yaw_rate_radps = 0.0;
            stand_cmd.target_roll_rad = 0.0;
            stand_cmd.target_leg_length_m = SLR_CLIMB_STAND_L0_M;

            if (!slr_balance_step(state, sensor, &stand_cmd, out_cmd, stand_pull_in, 0, 1)) {
                c->phase = SLR_CLIMB_IDLE;
                c->phase_time_s = 0.0;
                c->auto_latched = 1u;
            } else {
                double blend_dur = c->auto_triggered ? 0.08 : SLR_CLIMB_BLEND_TIME_S;
                if (c->phase_time_s < blend_dur) {
                    double alpha = slr_clamp(c->phase_time_s / blend_dur, 0.0, 1.0);
                    int j;
                    for (j = 0; j < SLR_ACT_COUNT; ++j) {
                        out_cmd->torque_nm[j] =
                            (1.0 - alpha) * c->blend_tau[j] + alpha * out_cmd->torque_nm[j];
                    }
                }
                if (c->phase_time_s >= blend_dur &&
                    fabs(pitch_c) < 0.10 && fabs(roll_c) < 0.10) {
                    c->ready_time_s += state->dt_s;
                } else {
                    c->ready_time_s = 0.0;
                }
                if (c->ready_time_s >= 0.200 || c->phase_time_s >= 0.90) {
                    c->phase = SLR_CLIMB_IDLE;
                    c->phase_time_s = 0.0;
                }
            }
        }
    } else {
        slr_balance_step(state, sensor, eff_cmd, out_cmd, allow_mv, 0, 0);
    }
}
