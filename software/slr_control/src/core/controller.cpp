#include "slr_control/controller.h"
#include "slr_control/kinematics.h"
#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"

#include <math.h>
#include <stddef.h>

static void reset_internal_refs(SlrControllerState* state) {
    state->stand_ref_latched = 0u;
    state->x0_m = 0.0;
    state->yaw0_rad = 0.0;
    state->l0_cmd_m = 0.175;
    state->theta_trim_rad = 0.024;
    state->vx_cmd_mps = 0.0;
    state->yaw_rate_cmd_radps = 0.0;
    state->ax_cmd_filt_mps2 = 0.0;
    state->prev_f0_l_n = 0.0;
    state->prev_tp_l_nm = 0.0;
    state->prev_f0_r_n = 0.0;
    state->prev_tp_r_nm = 0.0;
    state->was_airborne = 0u;
    state->roll_bank_filt_rad = 0.0;
    state->slope_tau_ff_nm = 0.0;
    state->est_chassis_power_w = SLR_PWR_STATIC_W;
    state->power_scale = 1.0;
    state->energy_buffer_j = 60.0;

    state->last_sensor_ts_s = 0.0;
    state->stale_sensor_time_s = 0.0;
    state->has_sensor_ts = 0u;
    state->sensor_ts_advancing = 0u;
    state->fault_latched = 0u;
    state->latched_fault_flags = SLR_FAULT_NONE;
    state->att_fault_time_s = 0.0;
    state->last_tp_hip_lqr_nm = 0.0;
    state->pos_authority = 1.0;
    state->roll_int_n = 0.0;
    state->x_kf_m = 0.0;
    state->prev_x_enc_m = 0.0;
    state->gimbal_protect_latched = 0u;
    state->strafe_dir_latch = 0;

    slr_estimator_reset(&state->est);
    slr_leso_reset(&state->leso);
    slr_jump_reset(&state->jump);
    slr_recovery_reset(&state->rec);
    slr_climb_reset(&state->climb);
}

size_t slr_controller_state_size(void) {
    return sizeof(SlrControllerState);
}

void slr_controller_get_telemetry(
    const SlrControllerState* state,
    SlrControllerTelemetry* out_telem
) {
    if (state == NULL || out_telem == NULL) return;
    out_telem->mode = state->mode;
    out_telem->rec_phase = state->rec.phase;
    out_telem->jump_phase = state->jump.phase;
    out_telem->climb_phase = state->climb.phase;
    out_telem->l0_cmd_m = state->l0_cmd_m;
    out_telem->vx_cmd_mps = state->vx_cmd_mps;
    out_telem->roll_bank_filt_rad = state->roll_bank_filt_rad;
    out_telem->slope_tau_ff_nm = state->slope_tau_ff_nm;
    out_telem->est_chassis_power_w = state->est_chassis_power_w;
    out_telem->power_scale = state->power_scale;
    out_telem->est = state->est;
}

void slr_controller_init(SlrControllerState* state, double dt_s) {
    if (state == NULL) return;
    state->dt_s = (dt_s > 0.0) ? dt_s : 0.001;
    state->mode = SLR_MODE_SAFE_STOP;
    state->initialized = 1u;
    reset_internal_refs(state);
}

void slr_controller_reset(SlrControllerState* state) {
    if (state == NULL) return;
    state->mode = SLR_MODE_SAFE_STOP;
    reset_internal_refs(state);
}

static int validate_sensors_finite(const SlrSensorFrame* sensor) {
    int i;
    for (i = 0; i < 4; ++i) {
        if (!slr_is_finite(sensor->imu_quat[i])) return 0;
    }
    for (i = 0; i < 3; ++i) {
        if (!slr_is_finite(sensor->imu_gyro[i]) || !slr_is_finite(sensor->imu_acc[i])) return 0;
    }
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        if (!slr_is_finite(sensor->joint_pos[i]) || !slr_is_finite(sensor->joint_vel[i])) return 0;
    }
    if (sensor->gimbal_imu_valid) {
        for (i = 0; i < 4; ++i) {
            if (!slr_is_finite(sensor->gimbal_imu_quat[i])) return 0;
        }
        for (i = 0; i < 3; ++i) {
            if (!slr_is_finite(sensor->gimbal_imu_gyro[i])) return 0;
        }
    }
    if (sensor->joint_torque_valid) {
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            if (!slr_is_finite(sensor->joint_torque[i])) return 0;
        }
    }
    return 1;
}

static void step_bench_vmc(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* eff_cmd,
    SlrControlCmd* out_cmd
) {
    SlrLegKinematics kin_l, kin_r;
    const double l0_ref = slr_clamp(eff_cmd->target_leg_length_m, 0.135, 0.205);
    const double phi0_ref = slr_clamp(eff_cmd->target_leg_phi_rad, -0.45, 0.45);

    const double kp_l0 = 500.0;
    const double kd_l0 = 28.0;
    const double kp_phi = 18.0;
    const double kd_phi = 0.9;
    const double f_ff_leg_g = -2.60;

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
        out_cmd->fault_flags |= SLR_FAULT_KINEMATICS_SING;
        return;
    }

    double f0_l = kp_l0 * (l0_ref - kin_l.l0_m) - kd_l0 * kin_l.dl0_mps + f_ff_leg_g * cos(kin_l.phi0_rad);
    double tp_l = kp_phi * (phi0_ref - kin_l.phi0_rad) - kd_phi * kin_l.dphi0_radps;
    double f0_r = kp_l0 * (l0_ref - kin_r.l0_m) - kd_l0 * kin_r.dl0_mps + f_ff_leg_g * cos(kin_r.phi0_rad);
    double tp_r = kp_phi * (phi0_ref - kin_r.phi0_rad) - kd_phi * kin_r.dphi0_radps;

    slr_leg_vmc(&kin_l, f0_l, tp_l, &out_cmd->torque_nm[SLR_ACT_LEFT_HIP], &out_cmd->torque_nm[SLR_ACT_LEFT_CRANK]);
    slr_leg_vmc(&kin_r, f0_r, tp_r, &out_cmd->torque_nm[SLR_ACT_RIGHT_HIP], &out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK]);

    out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.02 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
    out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.02 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
    out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW] = -0.05 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
    out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH] = -0.02 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
}

void slr_controller_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd
) {
    int i;
    if (out_cmd == NULL) return;

    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        out_cmd->torque_nm[i] = 0.0;
    }
    out_cmd->active_mode = SLR_MODE_SAFE_STOP;
    out_cmd->fault_flags = SLR_FAULT_NONE;

    if (state == NULL || !state->initialized || sensor == NULL || user_cmd == NULL) {
        out_cmd->fault_flags |= SLR_FAULT_INVALID_SENSOR;
        return;
    }

    if (!sensor->valid) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->stand_ref_latched = 0u;
        state->rec.phase = SLR_REC_IDLE;
        state->att_fault_time_s = 0.0;
        out_cmd->fault_flags |= SLR_FAULT_INVALID_SENSOR;
        return;
    }

    if (!validate_sensors_finite(sensor)) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->stand_ref_latched = 0u;
        state->rec.phase = SLR_REC_IDLE;
        state->fault_latched = 1u;
        state->latched_fault_flags |= SLR_FAULT_NAN_DETECTED;
        out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
        return;
    }

    /* Stale sensor timestamp watchdog: catch frozen bus/IMU frames on real hardware */
    if (!state->has_sensor_ts) {
        state->last_sensor_ts_s = sensor->timestamp_s;
        state->stale_sensor_time_s = 0.0;
        state->has_sensor_ts = 1u;
    } else if (sensor->timestamp_s > state->last_sensor_ts_s + 1e-9) {
        state->last_sensor_ts_s = sensor->timestamp_s;
        state->stale_sensor_time_s = 0.0;
        state->sensor_ts_advancing = 1u;
    } else if (state->sensor_ts_advancing) {
        state->stale_sensor_time_s += state->dt_s;
        if (state->stale_sensor_time_s >= SLR_SENSOR_STALE_MAX_S) {
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            state->rec.phase = SLR_REC_IDLE;
            state->fault_latched = 1u;
            state->latched_fault_flags |= SLR_FAULT_STALE_SENSOR;
            out_cmd->fault_flags |= SLR_FAULT_STALE_SENSOR;
            return;
        }
    }

    SlrMode prev_mode = state->mode;
    SlrMode req_mode = user_cmd->target_mode;

    /* Latched safety fault policy (HNUST_Dust pattern):
     * After a hard runtime fault, hold zero-torque SAFE_STOP until the operator explicitly
     * commands SAFE_STOP (explicit disarm) or enters RECOVERY with valid fresh sensors. */
    if (state->fault_latched) {
        if (req_mode == SLR_MODE_SAFE_STOP || req_mode == SLR_MODE_RECOVERY) {
            state->fault_latched = 0u;
            state->latched_fault_flags = SLR_FAULT_NONE;
            state->att_fault_time_s = 0.0;
            state->rec.retry_count = 0u;
        } else {
            state->mode = SLR_MODE_SAFE_STOP;
            out_cmd->active_mode = SLR_MODE_SAFE_STOP;
            out_cmd->fault_flags |= state->latched_fault_flags;
            return;
        }
    }

    /* Track explicit user leg-length edits so RECOVERY L0 sync persists until user changes L0 */
    double req_l0 = slr_clamp(user_cmd->target_leg_length_m, 0.120, 0.200);
    if (!state->rec.last_user_l0_valid) {
        state->rec.last_user_l0_m = req_l0;
        state->rec.last_user_l0_valid = 1u;
    } else if (state->rec.l0_override_active && fabs(req_l0 - state->rec.last_user_l0_m) > 1e-4) {
        state->rec.l0_override_active = 0u;
    }
    state->rec.last_user_l0_m = req_l0;

    int was_balance = (prev_mode == SLR_MODE_STAND || prev_mode == SLR_MODE_MOVE ||
                       (prev_mode == SLR_MODE_RECOVERY && state->rec.phase == SLR_REC_LQR_SETTLE)) ? 1 : 0;

    /* Fallen safety policy: stay in zero-torque SAFE_STOP until operator explicitly requests RECOVERY */
    state->rec.auto_takeover = 0u;
    state->rec.auto_stable_ticks = 0u;
    if ((req_mode == SLR_MODE_STAND || req_mode == SLR_MODE_MOVE) &&
        !was_balance && slr_is_robot_fallen_or_prone(sensor, was_balance)) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->rec.phase = SLR_REC_IDLE;
    } else {
        state->mode = req_mode;
    }

    if ((prev_mode != SLR_MODE_MOVE && state->mode == SLR_MODE_MOVE) ||
        (prev_mode == SLR_MODE_MOVE && state->mode != SLR_MODE_MOVE)) {
        state->vx_cmd_mps = 0.0;
        state->yaw_rate_cmd_radps = 0.0;
        state->ax_cmd_filt_mps2 = 0.0;
    }

    int is_balance = (state->mode == SLR_MODE_STAND || state->mode == SLR_MODE_MOVE) ? 1 : 0;
    if (!is_balance && state->mode != SLR_MODE_RECOVERY) {
        state->stand_ref_latched = 0u;
        state->jump.phase = SLR_JUMP_IDLE;
        state->jump.phase_time_s = 0.0;
        state->climb.phase = SLR_CLIMB_IDLE;
        state->climb.phase_time_s = 0.0;
        state->roll_bank_filt_rad = 0.0;
        state->roll_int_n = 0.0;
        state->slope_tau_ff_nm = 0.0;
        slr_estimator_reset(&state->est);
        slr_leso_reset(&state->leso);
    } else if (is_balance && !was_balance) {
        state->stand_ref_latched = 0u;
        state->jump.phase = SLR_JUMP_IDLE;
        state->jump.phase_time_s = 0.0;
        state->climb.phase = SLR_CLIMB_IDLE;
        state->climb.phase_time_s = 0.0;
        state->roll_bank_filt_rad = 0.0;
        state->roll_int_n = 0.0;
        state->slope_tau_ff_nm = 0.0;
        slr_leso_reset(&state->leso);
    }

    if (state->mode != SLR_MODE_RECOVERY && state->climb.phase != SLR_CLIMB_STAND) {
        state->rec.phase = SLR_REC_IDLE;
        state->rec.retry_count = 0u;
    } else if (state->mode == SLR_MODE_RECOVERY) {
        state->rec.l0_override_active = 1u;
    }

    SlrUserCommand eff_cmd = *user_cmd;
    if (state->rec.l0_override_active) {
        eff_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
    }

    /* Mode dispatch */
    if (state->mode == SLR_MODE_DAMPING) {
        const double kd = 0.05;
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            out_cmd->torque_nm[i] = -kd * sensor->joint_vel[i];
        }
    } else if (state->mode == SLR_MODE_BENCH_VMC) {
        step_bench_vmc(state, sensor, &eff_cmd, out_cmd);
    } else if (state->mode == SLR_MODE_STAND || state->mode == SLR_MODE_MOVE) {
        int allow_mv = (state->mode == SLR_MODE_MOVE) ? 1 : 0;
        slr_climb_step(state, sensor, &eff_cmd, out_cmd, allow_mv);
    } else if (state->mode == SLR_MODE_RECOVERY) {
        slr_recovery_step(state, sensor, &eff_cmd, out_cmd);
    } else {
        state->mode = SLR_MODE_SAFE_STOP;
    }

    /* Final mandatory hardware torque clamp + NaN guard + balance-prioritized power limiter */
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        if (!slr_is_finite(out_cmd->torque_nm[i])) {
            out_cmd->torque_nm[i] = 0.0;
            out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
        } else {
            double lim = SLR_TORQUE_LIMIT_NM[i];
            out_cmd->torque_nm[i] = slr_clamp(out_cmd->torque_nm[i], -lim, lim);
        }
    }
    slr_power_limit_apply(state, sensor, eff_cmd.power_limit_w, out_cmd->torque_nm);

    /* Feed post-clamp, post-power-limit applied torques back into LESO for true anti-windup */
    if (state->leso.initialized) {
        state->leso.u_prev[0] = 0.5 * (out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] +
                                       out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL]);
        state->leso.u_prev[1] = state->last_tp_hip_lqr_nm * state->power_scale;
    }

    /* Latch hard runtime safety faults so momentary link/trigger glitches cannot auto-rearm */
    const uint32_t hard_fault_mask =
        SLR_FAULT_NAN_DETECTED | SLR_FAULT_ATTITUDE_LIMIT |
        SLR_FAULT_KINEMATICS_SING | SLR_FAULT_STALE_SENSOR;
    if ((out_cmd->fault_flags & hard_fault_mask) != 0u) {
        state->fault_latched = 1u;
        state->latched_fault_flags |= (out_cmd->fault_flags & hard_fault_mask);
    }

    out_cmd->active_mode = state->mode;
}
