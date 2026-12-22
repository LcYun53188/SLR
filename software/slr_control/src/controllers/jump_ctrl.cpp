#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"

#include <math.h>
#include <stddef.h>

void slr_jump_reset(SlrJumpState* jump) {
    if (jump == NULL) return;
    jump->phase = SLR_JUMP_IDLE;
    jump->phase_time_s = 0.0;
    jump->cooldown_s = 0.0;
    jump->prev_trigger = 0u;
    jump->pre_l0_m = 0.175;
    jump->takeoff_vx_mps = 0.0;
    jump->air_start_l0_m = 0.195;
    jump->land_start_l0_m = 0.148;
}

void slr_jump_update_fsm(
    SlrControllerState* state,
    const SlrUserCommand* user_cmd,
    int in_recovery,
    int allow_move,
    double l0_l,
    double l0_r,
    double dl0_l,
    double dl0_r,
    double pitch,
    double dpitch,
    double roll,
    double droll,
    double yaw,
    double x_est,
    double dx_est,
    double jump_v_fwd,
    double* out_dl0_air_ref
) {
    SlrJumpState* j = &state->jump;
    const double l0_avg = 0.5 * (l0_l + l0_r);
    const double dl0_avg = 0.5 * (dl0_l + dl0_r);
    const double l0_max = (l0_l > l0_r) ? l0_l : l0_r;
    const double dl0_min = (dl0_l < dl0_r) ? dl0_l : dl0_r;
    const double l0_diff_abs = fabs(l0_l - l0_r);
    const double fn_min = (state->est.fn_left_n < state->est.fn_right_n)
                              ? state->est.fn_left_n : state->est.fn_right_n;
    const double fn_max = (state->est.fn_left_n > state->est.fn_right_n)
                              ? state->est.fn_left_n : state->est.fn_right_n;
    *out_dl0_air_ref = 0.0;

    if (j->cooldown_s > 0.0) {
        j->cooldown_s -= state->dt_s;
        if (j->cooldown_s < 0.0) {
            j->cooldown_s = 0.0;
        }
    }
    int jump_edge = (user_cmd->jump_trigger && !j->prev_trigger) ? 1 : 0;
    j->prev_trigger = user_cmd->jump_trigger;

    /* Intercept jump if either wheel has slipped off a step edge (fn_min <= 6 N) or legs are heavily split */
    if (!in_recovery && j->phase == SLR_JUMP_IDLE && jump_edge &&
        j->cooldown_s <= 0.0 && !state->est.airborne &&
        fn_min > 6.0 && l0_diff_abs < 0.065 &&
        fabs(pitch) < 0.25 && fabs(roll) < 0.25 &&
        fabs(dpitch) < 1.8 && fabs(droll) < 1.8) {
        j->phase = SLR_JUMP_CROUCH;
        j->phase_time_s = 0.0;
        j->pre_l0_m = state->l0_cmd_m;
        j->takeoff_vx_mps = jump_v_fwd;
    }

    if (j->phase != SLR_JUMP_IDLE) {
        j->phase_time_s += state->dt_s;
        if (j->phase == SLR_JUMP_CROUCH) {
            /* Cancel jump immediately if a wheel slips off a step edge or crouch trigger sticks */
            if (fn_min < 4.0 || j->phase_time_s >= SLR_JUMP_CROUCH_MAX_S) {
                j->phase = SLR_JUMP_IDLE;
                j->phase_time_s = 0.0;
                j->cooldown_s = 0.25;
                return;
            }
            /* Hold Space to crouch & charge; stay crouched until Space is released */
            double max_crouch = 0.45 * state->dt_s;
            state->l0_cmd_m += slr_clamp(SLR_JUMP_CROUCH_L0_M - state->l0_cmd_m, -max_crouch, max_crouch);
            j->takeoff_vx_mps = jump_v_fwd;
            if (!user_cmd->jump_trigger && j->phase_time_s >= 0.12) {
                if (fn_min > 5.0 && l0_diff_abs < 0.065) {
                    j->phase = SLR_JUMP_THRUST;
                    j->phase_time_s = 0.0;
                    state->l0_cmd_m = SLR_JUMP_THRUST_L0_M;
                } else {
                    j->phase = SLR_JUMP_IDLE;
                    j->phase_time_s = 0.0;
                    j->cooldown_s = 0.25;
                }
            }
        } else if (j->phase == SLR_JUMP_THRUST) {
            state->l0_cmd_m = SLR_JUMP_THRUST_L0_M;
            j->takeoff_vx_mps = allow_move ? dx_est : 0.0;
            /* Exit early if either leg hits upper stop (prevents edge-slip end-stop rebound) */
            if (l0_avg >= 0.196 || l0_max >= 0.200 || state->est.airborne || j->phase_time_s >= 0.18) {
                j->phase = SLR_JUMP_AIRBORNE;
                j->phase_time_s = 0.0;
                j->air_start_l0_m = slr_clamp(l0_avg, 0.130, 0.205);
                state->l0_cmd_m = j->air_start_l0_m;
            }
        } else if (j->phase == SLR_JUMP_AIRBORNE) {
            double t_air = j->phase_time_s;
            /* On clear uphill slopes (> ~5 deg), keep slightly higher tuck floor for early-touchdown cushion */
            double uphill_s = slr_clamp((state->slope_tau_ff_nm - 0.15) / 0.20, 0.0, 1.0);
            double tuck_l0_eff = SLR_JUMP_AIR_TUCK_L0_M + 0.014 * uphill_s;
            if (t_air < SLR_JUMP_PREP_START_S) {
                /* First half of flight: quintic smooth rapid tuck for clearance */
                double u = t_air / SLR_JUMP_TUCK_DUR_S;
                double s = slr_quintic_smooth(u);
                double ds = slr_quintic_smooth_rate(u) / SLR_JUMP_TUCK_DUR_S;
                state->l0_cmd_m = j->air_start_l0_m + (tuck_l0_eff - j->air_start_l0_m) * s;
                *out_dl0_air_ref = (tuck_l0_eff - j->air_start_l0_m) * ds;
            } else {
                /* Second half of flight: pre-extend to 0.155 m, plus up to +20 mm extra stroke on high drops */
                double drop_prep_extra = (t_air > 0.22) ? slr_clamp(0.12 * (t_air - 0.22), 0.0, 0.020) : 0.0;
                double prep_l0_eff = SLR_JUMP_AIR_PREP_L0_M + drop_prep_extra;
                double u = (t_air - SLR_JUMP_PREP_START_S) / SLR_JUMP_PREP_DUR_S;
                double s = slr_quintic_smooth(u);
                double ds = slr_quintic_smooth_rate(u) / SLR_JUMP_PREP_DUR_S;
                state->l0_cmd_m = tuck_l0_eff + (prep_l0_eff - tuck_l0_eff) * s;
                *out_dl0_air_ref = (prep_l0_eff - tuck_l0_eff) * ds;
            }
            /* Include single-leg early touchdown detection (fn_max / unexpected compression) and
             * early severe clip break-out; compare dl0 against commanded *out_dl0_air_ref so
             * the rapid tuck itself never triggers a false mid-air landing */
            double dl0_err_avg = dl0_avg - (*out_dl0_air_ref);
            double dl0_err_min = dl0_min - (*out_dl0_air_ref);
            int real_compress = (dl0_err_min < -0.25) ? 1 : 0;
            int single_leg_hit = (t_air >= 0.12 &&
                                  ((fn_max > 15.0 && (t_air >= 0.18 || real_compress)) ||
                                   (t_air >= 0.14 && dl0_err_min < -0.50))) ? 1 : 0;
            int early_clip_hit = (t_air >= 0.05 && fn_max > 22.0 && dl0_err_min < -0.35 &&
                                  state->est.az_world_mps2 > 8.0) ? 1 : 0;
            int landed = ((t_air >= 0.12 &&
                          ((!state->est.airborne && (state->est.fn_left_n + state->est.fn_right_n) > 18.0 &&
                            (t_air >= 0.18 || real_compress)) ||
                           state->est.az_world_mps2 > 6.0 ||
                           (t_air >= 0.14 && dl0_err_avg < -0.45) ||
                           single_leg_hit)) ||
                          early_clip_hit) ? 1 : 0;
            if (landed || t_air >= 0.90) {
                j->phase = SLR_JUMP_LANDING;
                j->phase_time_s = 0.0;
                if (!allow_move || fabs(state->vx_cmd_mps) <= 0.05) {
                    state->x0_m = x_est;
                }
                state->yaw0_rad = yaw;
                j->land_start_l0_m = slr_clamp(l0_avg, 0.118, 0.195);
                state->l0_cmd_m = j->land_start_l0_m;
            }
        } else if (j->phase == SLR_JUMP_LANDING) {
            double land_tgt = slr_clamp(user_cmd->target_leg_length_m, 0.125, 0.200);
            double att_err = (fabs(pitch) > fabs(roll)) ? fabs(pitch) : fabs(roll);
            if (att_err > 0.20) {
                /* Hold low CG and track x0 while catching a stumbled / clipped landing */
                state->x0_m = x_est;
                double hold_l0 = slr_clamp(j->land_start_l0_m, 0.125, 0.145);
                double max_hold_step = 0.10 * state->dt_s;
                state->l0_cmd_m += slr_clamp(hold_l0 - state->l0_cmd_m, -max_hold_step, max_hold_step);
            } else {
                double s = slr_quintic_smooth(j->phase_time_s / SLR_JUMP_LAND_DUR_S);
                double l0_des = j->land_start_l0_m + (land_tgt - j->land_start_l0_m) * s;
                double max_land_step = 0.40 * state->dt_s;
                state->l0_cmd_m += slr_clamp(l0_des - state->l0_cmd_m, -max_land_step, max_land_step);
            }
            if ((j->phase_time_s >= 0.28 && fabs(pitch) < 0.16 && fabs(dl0_avg) < 0.15) ||
                j->phase_time_s >= 0.55) {
                j->phase = SLR_JUMP_IDLE;
                j->phase_time_s = 0.0;
                j->cooldown_s = SLR_JUMP_COOLDOWN_S;
            }
        }
    } else {
        /* Rate-limited leg-length command during normal operation */
        const double l0_min = (in_recovery || state->rec.l0_override_active) ? 0.115 : 0.120;
        const double l0_target = slr_clamp(user_cmd->target_leg_length_m, l0_min, 0.200);
        const double max_dl0_step = 0.25 * state->dt_s;
        state->l0_cmd_m += slr_clamp(l0_target - state->l0_cmd_m, -max_dl0_step, max_dl0_step);
    }
}

void slr_jump_compute_airborne(
    const SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrLegKinematics* kin_l,
    const SlrLegKinematics* kin_r,
    double l0_ref,
    double dl0_air_ref,
    double theta_avg,
    double dtheta_avg,
    double pitch,
    double dpitch,
    double t_split,
    double kp_l0,
    double kd_l0,
    double* out_f0_l,
    double* out_f0_r,
    double* out_tp_l,
    double* out_tp_r,
    double* out_tau_wl,
    double* out_tau_wr
) {
    const SlrJumpState* j = &state->jump;
    int is_jump_air = (j->phase == SLR_JUMP_AIRBORNE) ? 1 : 0;
    int is_bump_air = (!is_jump_air && state->climb.phase == SLR_CLIMB_IDLE) ? 1 : 0;
    double kp_air = is_jump_air ? 420.0 : kp_l0;
    double kd_air = is_jump_air ? 26.0 : kd_l0;

    /* On unintentional bump liftoff (not an active jump or curb climb), keep a gentle downward
     * ground-seeking bias (~9 N/leg, rolled off near 0.200 m) so wheels re-establish Fn > 8 N on touch */
    double f_seek_l = 0.0;
    double f_seek_r = 0.0;
    if (is_bump_air) {
        double f_bias = 0.45 * SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2;
        f_seek_l = f_bias * slr_clamp((0.200 - kin_l->l0_m) / 0.015, 0.0, 1.0);
        f_seek_r = f_bias * slr_clamp((0.200 - kin_r->l0_m) / 0.015, 0.0, 1.0);
    }

    *out_f0_l = slr_clamp(kp_air * (l0_ref - kin_l->l0_m) + kd_air * (dl0_air_ref - kin_l->dl0_mps) + f_seek_l, -60.0, 60.0);
    *out_f0_r = slr_clamp(kp_air * (l0_ref - kin_r->l0_m) + kd_air * (dl0_air_ref - kin_r->dl0_mps) + f_seek_r, -60.0, 60.0);

    double theta_air_ref = 0.0;
    double v_to = is_jump_air ? j->takeoff_vx_mps : (is_bump_air ? state->est.vx_est_mps : 0.0);
    if (is_jump_air) {
        if (j->phase_time_s < SLR_JUMP_PREP_START_S) {
            theta_air_ref = -slr_clamp(0.08 * v_to, -0.12, 0.12);
        } else {
            double drop_extra = (j->phase_time_s > 0.22) ? slr_clamp(0.20 * (j->phase_time_s - 0.22), 0.0, 0.06) : 0.0;
            double v_sgn = (v_to > 0.05) ? 1.0 : ((v_to < -0.05) ? -1.0 : 0.0);
            theta_air_ref = -slr_clamp(0.14 * v_to + v_sgn * drop_extra, -0.26, 0.26);
        }
    }
    /* Detect airborne pitch trip (late-jump curb clip or washboard bump hop, never during curb climb)
     * and boost stabilizing reaction torques while relaxing world-leg-angle stiffness. */
    double trip_s = 0.0;
    if (is_jump_air || is_bump_air) {
        double trip_p = slr_clamp((fabs(pitch) - 0.12) / 0.18, 0.0, 1.0);
        double trip_dp = slr_clamp((fabs(dpitch) - 1.5) / 2.0, 0.0, 1.0);
        trip_s = (trip_p > trip_dp) ? trip_p : trip_dp;
    }

    double kp_th_air = 12.0 * (1.0 - 0.75 * trip_s);
    double tp_air = -kp_th_air * (theta_avg - theta_air_ref) - 0.8 * dtheta_avg
                    + (1.8 + 2.5 * trip_s) * pitch + (0.25 + 0.45 * trip_s) * dpitch;
    *out_tp_l = tp_air + t_split;
    *out_tp_r = tp_air - t_split;

    if (is_jump_air || is_bump_air) {
        /* Match wheel surface speed to body speed + reaction-wheel pitch stabilization */
        double w_pre = v_to / SLR_WHEEL_RADIUS_M;
        double w_abs_l = sensor->joint_vel[SLR_ACT_LEFT_WHEEL] + dpitch +
                         sensor->joint_vel[SLR_ACT_LEFT_HIP] + kin_l->dq_knee_radps;
        double w_abs_r = sensor->joint_vel[SLR_ACT_RIGHT_WHEEL] + dpitch +
                         sensor->joint_vel[SLR_ACT_RIGHT_HIP] + kin_r->dq_knee_radps;
        double kp_rw = 2.0 + 3.0 * trip_s;
        double kd_rw = 0.25 + 0.45 * trip_s;
        double rw_lim = 1.6 + 1.2 * trip_s;
        double kd_w_track = 0.025 * (1.0 - trip_s);
        double tau_rw = kp_rw * pitch + kd_rw * dpitch;
        *out_tau_wl = slr_clamp(tau_rw - kd_w_track * (w_abs_l - w_pre), -rw_lim, rw_lim);
        *out_tau_wr = slr_clamp(tau_rw - kd_w_track * (w_abs_r - w_pre), -rw_lim, rw_lim);
    } else {
        *out_tau_wl = -0.03 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        *out_tau_wr = -0.03 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
    }
}
