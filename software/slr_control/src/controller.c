#include "slr_control/controller.h"
#include "slr_control/kinematics.h"
#include "slr_control/lqr.h"

#include <math.h>
#include <stddef.h>

static const double SLR_PI               = 3.14159265358979323846;
static const double SLR_TWO_PI           = 6.28318530717958647692;
static const double SLR_WHEEL_RADIUS_M   = 0.041997;
static const double SLR_HALF_BODY_MASS   = 1.591985; /* 3.18397 / 2 [kg] */
static const double SLR_BODY_MASS_KG     = 3.183970;
static const double SLR_BODY_COM_Z_M     = -0.01328; /* Relative to hip axis */
static const double SLR_WHEEL_TRACK_M    = 0.210215;
static const double SLR_GRAVITY_MPS2     = 9.81;
static const double SLR_ATTITUDE_MAX_RAD = 0.70;

/* Phase 4 locomotion limits */
static const double SLR_MAX_VX_MPS           = 1.50;
static const double SLR_MAX_AX_MPS2          = 2.50;
static const double SLR_SPIN_MAX_AX_MPS2     = 6.00;
static const double SLR_SPIN_PHASE_TAU_S     = 0.40;
static const double SLR_MAX_YAW_RATE_RADPS   = 4.00;
static const double SLR_MAX_YAW_ACC_RADPS2   = 10.00;
static const double SLR_DEFAULT_SPIN_RADPS   = 2.80;
static const double SLR_MOVE_X_ERR_CLAMP_M   = 0.15;
static const double SLR_MOVE_YAW_ERR_CLAMP   = 0.50;
static const double SLR_CENT_FORCE_CLAMP_N   = 8.0;
static const double SLR_BANK_ROLL_GAIN       = 0.85;
static const double SLR_BANK_ROLL_MAX_RAD    = 0.14;
static const double SLR_SLOPE_TAU_MAX_NM     = 0.60;

/* Phase 5 jump FSM constants */
static const double SLR_JUMP_CROUCH_L0_M     = 0.125;
static const double SLR_JUMP_THRUST_L0_M     = 0.205;
static const double SLR_JUMP_AIR_L0_M        = 0.140;
static const double SLR_JUMP_LAND_L0_M       = 0.148;
static const double SLR_JUMP_THRUST_BOOST_N  = 45.0;
static const double SLR_JUMP_COOLDOWN_S      = 0.40;

/* Phase 6 step-climb constants (B key: hold to mount, release to max-clearance tuck & stand) */
static const double SLR_CLIMB_MOUNT_L0_M     = 0.198;
static const double SLR_CLIMB_TUCK_DELTA_RAD = -0.82; /* Shortest leg = max ground clearance */
static const double SLR_CLIMB_STAND_L0_M     = 0.135;
static const double SLR_CLIMB_BLEND_TIME_S   = 0.30;

/* Phase 4.6 recovery constants (Option A: soft direct tuck-under at L0 = 0.135 m) */
static const double SLR_REC_DELTA_TUCK_RAD   = -0.80; /* L0 ~= 0.1236 m, compact tuck */
static const double SLR_REC_STAND_L0_M       = 0.135; /* Optimal short stand-up leg length */
static const double SLR_REC_DELTA_EXT_RAD    = +0.42; /* L0 ~= 0.2052 m, full extension for supine flip */
static const double SLR_REC_TUCK_RATE_RADPS  = 2.00;  /* rad/s (soft crank tuck ramp) */
static const double SLR_REC_UNDER_VEL_MAX    = 1.15;  /* rad/s (gentle ground-level tuck-under) */
static const double SLR_REC_UNDER_ACC_MAX    = 3.00;  /* rad/s^2 */
static const double SLR_REC_BLEND_TIME_S     = 0.30;  /* s (torque soft-blend into LQR) */

/* Gimbal pitch_link physical parameters (from slr_robot.xml) */
static const double SLR_GIMBAL_PITCH_MASS_KG = 0.136052;
static const double SLR_GIMBAL_PITCH_COM_X_M = +0.024776;
static const double SLR_GIMBAL_PITCH_COM_Z_M = -0.006442;
static const double SLR_GIMBAL_PITCH_MIN_RAD = -0.56;
static const double SLR_GIMBAL_PITCH_MAX_RAD = +0.22;

static int is_finite_double(double x) {
    return isfinite(x) ? 1 : 0;
}

static double clamp_double(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void reset_internal_refs(SlrControllerState* state) {
    state->stand_ref_latched = 0u;
    state->x0_m = 0.0;
    state->yaw0_rad = 0.0;
    state->l0_cmd_m = 0.175;
    state->theta_trim_rad = 0.024;
    state->vx_cmd_mps = 0.0;
    state->yaw_rate_cmd_radps = 0.0;
    state->prev_f0_l_n = 0.0;
    state->prev_tp_l_nm = 0.0;
    state->prev_f0_r_n = 0.0;
    state->prev_tp_r_nm = 0.0;
    state->was_airborne = 0u;
    slr_estimator_reset(&state->est);
    state->rec_phase = SLR_REC_IDLE;
    state->rec_phase_time_s = 0.0;
    state->rec_hip_ref_rad = 0.0;
    state->rec_hip_vel_radps = 0.0;
    state->rec_hip_target_rad = 0.0;
    state->rec_delta_ref_rad = 0.0;
    state->rec_wheel_l0_rad = 0.0;
    state->rec_wheel_r0_rad = 0.0;
    state->rec_ready_ticks = 0u;
    state->rec_flip_side = 1;
    state->rec_upright_ticks = 0u;
    {
        int i;
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            state->rec_blend_tau[i] = 0.0;
        }
    }
    state->rec_l0_override_active = 0u;
    state->rec_auto_takeover = 0u;
    state->rec_auto_stable_ticks = 0u;
    state->last_user_l0_m = 0.175;
    state->last_user_l0_valid = 0u;
    state->jump_phase = SLR_JUMP_IDLE;
    state->jump_phase_time_s = 0.0;
    state->jump_cooldown_s = 0.0;
    state->jump_prev_trigger = 0u;
    state->jump_pre_l0_m = 0.175;
    state->roll_bank_filt_rad = 0.0;
    state->slope_tau_ff_nm = 0.0;
    state->climb_phase = SLR_CLIMB_IDLE;
    state->climb_phase_time_s = 0.0;
    state->climb_tuck_done = 0u;
    state->climb_hip_ref_rad = 0.0;
    state->climb_hip_target_rad = 0.0;
    state->climb_delta_ref_rad = 0.0;
    state->climb_ready_ticks = 0u;
    {
        int i;
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            state->climb_blend_tau[i] = 0.0;
        }
    }
}

static void compute_body_r3_row(
    const double quat[4],
    double* out_r31,
    double* out_r32,
    double* out_r33
) {
    double qw = quat[0];
    double qx = quat[1];
    double qy = quat[2];
    double qz = quat[3];
    double qn = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qn > 1e-9) {
        double inv_qn = 1.0 / qn;
        qw *= inv_qn;
        qx *= inv_qn;
        qy *= inv_qn;
        qz *= inv_qn;
    }
    /* World +Z expressed in body frame = 3rd row of R_body_to_world */
    *out_r31 = 2.0 * (qx * qz - qw * qy);
    *out_r32 = 2.0 * (qy * qz + qw * qx);
    *out_r33 = 1.0 - 2.0 * (qx * qx + qy * qy);
}

static int is_robot_fallen_or_prone(
    const SlrSensorFrame* sensor,
    int was_balance
) {
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    double r31 = 0.0, r32 = 0.0, r33 = 1.0;
    SlrLegKinematics kin_l, kin_r;

    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw, &pitch, &roll);
    compute_body_r3_row(sensor->imu_quat, &r31, &r32, &r33);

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

static void compute_gimbal_hold(
    const SlrSensorFrame* sensor,
    double yaw_target_rad,
    double pitch_target_rad,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    double yaw_err = slr_wrap_pi(yaw_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_YAW]);
    *out_tau_yaw = 1.2 * yaw_err - 0.08 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
    *out_tau_pitch =
        0.8 * (pitch_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_PITCH]) -
        0.04 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
}

/*
 * Dual-IMU world-frame gimbal stabilization (when user_cmd->gimbal_world_frame && sensor->gimbal_imu_valid).
 * Falls back cleanly to chassis-frame joint PD when gimbal_world_frame == 0 or gimbal IMU is unavailable.
 */
static void compute_gimbal_control(
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    if (!user_cmd->gimbal_world_frame || !sensor->gimbal_imu_valid) {
        compute_gimbal_hold(
            sensor,
            user_cmd->target_gimbal_yaw_rad,
            user_cmd->target_gimbal_pitch_rad,
            out_tau_yaw,
            out_tau_pitch
        );
        return;
    }

    double g_yaw = 0.0, g_pitch = 0.0, g_roll = 0.0;
    slr_quat_wxyz_to_euler_zyx(sensor->gimbal_imu_quat, &g_yaw, &g_pitch, &g_roll);

    double gy = sensor->gimbal_imu_gyro[1];
    double gz = sensor->gimbal_imu_gyro[2];
    double cr = cos(g_roll);
    double sr = sin(g_roll);
    double cp = cos(g_pitch);
    if (fabs(cp) < 0.35) {
        cp = (cp >= 0.0) ? 0.35 : -0.35;
    }

    double d_g_pitch = gy * cr - gz * sr;
    double d_g_yaw = (gy * sr + gz * cr) / cp;

    /* World-frame Yaw stabilization + viscous friction decoupling (matches MJCF damping=0.01) */
    double yaw_err = slr_wrap_pi(user_cmd->target_gimbal_yaw_rad - g_yaw);
    *out_tau_yaw = 3.2 * yaw_err - 0.16 * d_g_yaw + 0.010 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];

    /* World-frame Pitch stabilization + exact CoM gravity compensation + soft joint-limit guard */
    double pitch_target = clamp_double(user_cmd->target_gimbal_pitch_rad, -0.50, 0.20);
    double pitch_err = pitch_target - g_pitch;
    double tau_ff_pitch = -SLR_GIMBAL_PITCH_MASS_KG * SLR_GRAVITY_MPS2 *
        (SLR_GIMBAL_PITCH_COM_X_M * cos(g_pitch) + SLR_GIMBAL_PITCH_COM_Z_M * sin(g_pitch));
    double tau_p = tau_ff_pitch + 2.0 * pitch_err - 0.065 * d_g_pitch;

    double q_p = sensor->joint_pos[SLR_ACT_GIMBAL_PITCH];
    double dq_p = sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
    if (q_p < SLR_GIMBAL_PITCH_MIN_RAD && tau_p < 0.0) {
        tau_p = 2.5 * (SLR_GIMBAL_PITCH_MIN_RAD - q_p) - 0.04 * dq_p;
    } else if (q_p > SLR_GIMBAL_PITCH_MAX_RAD && tau_p > 0.0) {
        tau_p = 2.5 * (SLR_GIMBAL_PITCH_MAX_RAD - q_p) - 0.04 * dq_p;
    }
    *out_tau_pitch = tau_p;
}

/* Shared LQR + VMC balance step used by SLR_MODE_STAND, SLR_MODE_MOVE, and SLR_MODE_RECOVERY.
 * Returns 1 on normal execution, 0 if attitude/kinematics guard triggered. */
static int step_balance_lqr(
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

    double att_limit = (in_recovery || state->climb_phase != SLR_CLIMB_IDLE) ? 0.85 : SLR_ATTITUDE_MAX_RAD;
    if (fabs(pitch) > att_limit || fabs(roll) > att_limit) {
        state->stand_ref_latched = 0u;
        if (!in_recovery) {
            state->mode = SLR_MODE_SAFE_STOP;
            out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
        }
        return 0;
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

    /* Update hardware-only state estimator (velocity fusion + Fn lift-off detection) */
    slr_estimator_update(
        &state->est,
        state->dt_s,
        pitch,
        roll,
        dpitch,
        sensor->imu_acc,
        sensor->joint_vel[SLR_ACT_LEFT_WHEEL],
        sensor->joint_vel[SLR_ACT_RIGHT_WHEEL],
        &kin_l,
        &kin_r,
        state->prev_f0_l_n,
        state->prev_tp_l_nm,
        state->prev_f0_r_n,
        state->prev_tp_r_nm
    );

    /* Reconstruct world-frame wheel displacement from encoders + FK + IMU pitch */
    double psi_wl = sensor->joint_pos[SLR_ACT_LEFT_WHEEL] + pitch +
                    sensor->joint_pos[SLR_ACT_LEFT_HIP] + kin_l.q_knee_rad;
    double psi_wr = sensor->joint_pos[SLR_ACT_RIGHT_WHEEL] + pitch +
                    sensor->joint_pos[SLR_ACT_RIGHT_HIP] + kin_r.q_knee_rad;
    double x_est = SLR_WHEEL_RADIUS_M * 0.5 * (psi_wl + psi_wr);
    double dx_est = state->est.vx_est_mps;

    if (!state->stand_ref_latched) {
        state->x0_m = x_est;
        state->yaw0_rad = yaw;
        state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.135, 0.200);
        state->theta_trim_rad = 0.024;
        state->vx_cmd_mps = 0.0;
        state->yaw_rate_cmd_radps = 0.0;
        state->stand_ref_latched = 1u;
    }

    /* Re-latch position/yaw cleanly on touchdown after airborne phase */
    if (state->was_airborne && !state->est.airborne) {
        state->x0_m = x_est;
        state->yaw0_rad = yaw;
    }
    state->was_airborne = state->est.airborne;

    /* Velocity & yaw-rate command ramps (chassis coordination: INDEPENDENT / FOLLOW_GIMBAL / SPIN) */
    double q_yaw_rel = slr_wrap_pi(sensor->joint_pos[SLR_ACT_GIMBAL_YAW]);
    double follow_err = slr_wrap_pi(q_yaw_rel - user_cmd->chassis_follow_offset_rad);
    SlrChassisMode c_mode = allow_move ? user_cmd->chassis_mode : SLR_CHASSIS_INDEPENDENT;

    double target_vx = 0.0;
    double target_wz = 0.0;
    int spin_moving = 0;
    if (allow_move) {
        if (c_mode == SLR_CHASSIS_FOLLOW_GIMBAL) {
            double vx_raw = clamp_double(user_cmd->target_vx_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS);
            if (state->climb_phase == SLR_CLIMB_MOUNT) {
                vx_raw = clamp_double(vx_raw, -0.45, 0.45);
            }
            /* Project driving-frame forward command onto chassis +X axis */
            target_vx = vx_raw * cos(follow_err);
            target_wz = 0.0;
        } else if (c_mode == SLR_CHASSIS_SPIN) {
            double vx_raw = clamp_double(user_cmd->target_vx_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS);
            if (fabs(user_cmd->target_yaw_rate_radps) > 0.1) {
                target_wz = clamp_double(user_cmd->target_yaw_rate_radps, -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS);
            } else {
                target_wz = SLR_DEFAULT_SPIN_RADPS;
            }
            if (fabs(vx_raw) > 0.02) {
                /* Moving spin: project gimbal-frame velocity onto spinning chassis +X with 1st-order LQR phase lead */
                double phase_lead = atan2(dyaw * SLR_SPIN_PHASE_TAU_S, 1.0);
                double lead_ang = slr_wrap_pi(q_yaw_rel - phase_lead);
                target_vx = clamp_double(1.4 * vx_raw * cos(lead_ang), -1.20, 1.20);
                spin_moving = 1;
            } else {
                target_vx = 0.0;
            }
        } else {
            target_vx = clamp_double(user_cmd->target_vx_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS);
            target_wz = clamp_double(user_cmd->target_yaw_rate_radps, -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS);
        }
    }

    double max_ax = spin_moving ? SLR_SPIN_MAX_AX_MPS2 : SLR_MAX_AX_MPS2;
    double max_dvx = max_ax * state->dt_s;
    double max_dwz = SLR_MAX_YAW_ACC_RADPS2 * state->dt_s;
    state->vx_cmd_mps += clamp_double(target_vx - state->vx_cmd_mps, -max_dvx, max_dvx);
    state->yaw_rate_cmd_radps += clamp_double(target_wz - state->yaw_rate_cmd_radps, -max_dwz, max_dwz);

    /*
     * Position reference evolution:
     * - During active locomotion / deceleration in SLR_MODE_MOVE: pure velocity tracking
     *   (x_err = 0, continuously follow x0_m = x_est) to prevent position-lag overshoot
     *   on acceleration and reverse-kick undershoot on braking.
     * - Once stopped (|vx_cmd| <= 0.02 and |dx_est| <= 0.06): latch x0_m for rock-solid parking.
     */
    int is_moving_vx = (allow_move && (spin_moving || fabs(state->vx_cmd_mps) > 0.02 || fabs(dx_est) > 0.06)) ? 1 : 0;
    double x_err;
    if (is_moving_vx) {
        state->x0_m = x_est;
        x_err = 0.0;
    } else {
        x_err = x_est - state->x0_m;
    }

    /* Gentle quasi-static CoM balance trim (frozen during locomotion, yaw rotation, jump, or push transients) */
    if (!is_moving_vx && !state->est.airborne && state->jump_phase == SLR_JUMP_IDLE &&
        fabs(dx_est) < 0.05 && fabs(state->yaw_rate_cmd_radps) < 0.05 && fabs(dyaw) < 0.10) {
        const double k_trim = 0.10; /* rad / (m * s) */
        state->theta_trim_rad = clamp_double(
            state->theta_trim_rad - k_trim * clamp_double(x_err, -0.10, 0.10) * state->dt_s,
            -0.06,
            0.06
        );
    }

    /* Virtual leg tilt angle in world frame: theta = phi0 + pitch */
    double l0_avg = 0.5 * (kin_l.l0_m + kin_r.l0_m);
    double theta_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch;
    double dtheta_avg = 0.5 * (kin_l.dphi0_radps + kin_r.dphi0_radps) + dpitch;

    /* Phase 5: Jump FSM state transitions (Spacebar rising edge) */
    if (state->jump_cooldown_s > 0.0) {
        state->jump_cooldown_s -= state->dt_s;
        if (state->jump_cooldown_s < 0.0) {
            state->jump_cooldown_s = 0.0;
        }
    }
    int jump_edge = (user_cmd->jump_trigger && !state->jump_prev_trigger) ? 1 : 0;
    state->jump_prev_trigger = user_cmd->jump_trigger;

    if (!in_recovery && state->jump_phase == SLR_JUMP_IDLE && jump_edge &&
        state->jump_cooldown_s <= 0.0 && !state->est.airborne &&
        fabs(pitch) < 0.25 && fabs(roll) < 0.25) {
        state->jump_phase = SLR_JUMP_CROUCH;
        state->jump_phase_time_s = 0.0;
        state->jump_pre_l0_m = state->l0_cmd_m;
    }

    if (state->jump_phase != SLR_JUMP_IDLE) {
        state->jump_phase_time_s += state->dt_s;
        if (state->jump_phase == SLR_JUMP_CROUCH) {
            /* Hold Space to crouch & charge; stay crouched until Space is released */
            double max_crouch = 0.45 * state->dt_s;
            state->l0_cmd_m += clamp_double(SLR_JUMP_CROUCH_L0_M - state->l0_cmd_m, -max_crouch, max_crouch);
            if (!user_cmd->jump_trigger && state->jump_phase_time_s >= 0.12) {
                state->jump_phase = SLR_JUMP_THRUST;
                state->jump_phase_time_s = 0.0;
                state->l0_cmd_m = SLR_JUMP_THRUST_L0_M;
            }
        } else if (state->jump_phase == SLR_JUMP_THRUST) {
            state->l0_cmd_m = SLR_JUMP_THRUST_L0_M;
            if (l0_avg >= 0.196 || state->est.airborne || state->jump_phase_time_s >= 0.18) {
                state->jump_phase = SLR_JUMP_AIRBORNE;
                state->jump_phase_time_s = 0.0;
                state->l0_cmd_m = SLR_JUMP_AIR_L0_M;
            }
        } else if (state->jump_phase == SLR_JUMP_AIRBORNE) {
            state->l0_cmd_m = SLR_JUMP_AIR_L0_M;
            int landed = (state->jump_phase_time_s >= 0.08 &&
                          ((!state->est.airborne && (state->est.fn_left_n + state->est.fn_right_n) > 18.0) ||
                           state->est.az_world_mps2 > 6.0)) ? 1 : 0;
            if (landed || state->jump_phase_time_s >= 0.65) {
                state->jump_phase = SLR_JUMP_LANDING;
                state->jump_phase_time_s = 0.0;
                state->x0_m = x_est;
                state->yaw0_rad = yaw;
                state->l0_cmd_m = clamp_double(l0_avg, 0.130, 0.195);
            }
        } else if (state->jump_phase == SLR_JUMP_LANDING) {
            double land_tgt = (state->jump_phase_time_s < 0.12)
                ? SLR_JUMP_LAND_L0_M
                : clamp_double(user_cmd->target_leg_length_m, 0.135, 0.200);
            double max_land = 0.35 * state->dt_s;
            state->l0_cmd_m += clamp_double(land_tgt - state->l0_cmd_m, -max_land, max_land);
            if ((state->jump_phase_time_s >= 0.25 && fabs(pitch) < 0.20) || state->jump_phase_time_s >= 0.45) {
                state->jump_phase = SLR_JUMP_IDLE;
                state->jump_phase_time_s = 0.0;
                state->jump_cooldown_s = SLR_JUMP_COOLDOWN_S;
            }
        }
    } else {
        /* Rate-limited leg-length command during normal operation (preserve user L0 during B-key mount) */
        const double l0_target = clamp_double(user_cmd->target_leg_length_m, 0.135, 0.200);
        const double max_dl0_step = 0.25 * state->dt_s;
        state->l0_cmd_m += clamp_double(l0_target - state->l0_cmd_m, -max_dl0_step, max_dl0_step);
    }
    const double l0_ref = state->l0_cmd_m;

    /* Banked-turn automatic Roll feedforward (lean into turn: phi_bank = -k * atan(vx * dyaw / g)) */
    double roll_bank_raw = 0.0;
    int bank_active = (allow_move && !state->est.airborne &&
                       state->jump_phase == SLR_JUMP_IDLE && c_mode != SLR_CHASSIS_SPIN) ? 1 : 0;
    if (bank_active) {
        roll_bank_raw = clamp_double(
            -SLR_BANK_ROLL_GAIN * atan2(dx_est * dyaw, SLR_GRAVITY_MPS2),
            -SLR_BANK_ROLL_MAX_RAD,
            SLR_BANK_ROLL_MAX_RAD
        );
    }
    double alpha_bank = (50.0 * state->dt_s) / (1.0 + 50.0 * state->dt_s);
    state->roll_bank_filt_rad += alpha_bank * (roll_bank_raw - state->roll_bank_filt_rad);

    const double roll_ref = clamp_double(user_cmd->target_roll_rad + state->roll_bank_filt_rad, -0.25, 0.25);

    const double kp_l0 = (state->jump_phase == SLR_JUMP_LANDING) ? 280.0 : 550.0;
    const double kd_l0 = (state->jump_phase == SLR_JUMP_LANDING) ? 42.0 : 32.0;
    const double kp_roll = 180.0;
    const double kd_roll = 12.0;

    /* Residual centripetal roll feedforward (reduced when automatic roll banking is active) */
    double h_com = l0_avg + SLR_BODY_COM_Z_M;
    double df_cent = 0.0;
    if (allow_move && !state->est.airborne && h_com > 0.05) {
        double cent_scale = bank_active ? (1.0 - SLR_BANK_ROLL_GAIN) : 1.0;
        df_cent = clamp_double(
            cent_scale * (SLR_BODY_MASS_KG * dx_est * dyaw * h_com) / SLR_WHEEL_TRACK_M,
            -SLR_CENT_FORCE_CLAMP_N,
            SLR_CENT_FORCE_CLAMP_N
        );
    }

    /* Anti-split coordination between left and right virtual leg angles */
    const double kp_split = 25.0;
    const double kd_split = 1.5;
    double t_split = kp_split * (kin_r.phi0_rad - kin_l.phi0_rad) +
                     kd_split * (kin_r.dphi0_radps - kin_l.dphi0_radps);

    double f0_l, f0_r, tp_l, tp_r;

    int in_air_ctrl = (state->jump_phase == SLR_JUMP_AIRBORNE ||
                       (state->est.airborne &&
                        state->jump_phase != SLR_JUMP_CROUCH &&
                        state->jump_phase != SLR_JUMP_THRUST)) ? 1 : 0;
    if (in_air_ctrl) {
        /* Airborne protection / jump tuck: retract legs cleanly, zero leg angle, damp wheels */
        double kp_air = (state->jump_phase == SLR_JUMP_AIRBORNE) ? 380.0 : kp_l0;
        double kd_air = (state->jump_phase == SLR_JUMP_AIRBORNE) ? 24.0 : kd_l0;
        f0_l = kp_air * (l0_ref - kin_l.l0_m) - kd_air * kin_l.dl0_mps;
        f0_r = kp_air * (l0_ref - kin_r.l0_m) - kd_air * kin_r.dl0_mps;
        double tp_air = -12.0 * theta_avg - 0.8 * dtheta_avg;
        tp_l = tp_air + t_split;
        tp_r = tp_air - t_split;

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.03 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.03 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
    } else {
        /*
         * Hardware-only slope gravity feedforward / anti-rollback observer (zero terrain ground truth):
         * - While driving: integrates (vx_cmd - dx_est) to reject uphill sag / downhill overspeed.
         * - While parked: integrates (-x_err, -dx_est) to lock robot cleanly on slopes without rollback.
         * - Pairs wheel torque feedforward with exact inverted-pendulum equilibrium lean theta_ff = tau / (0.5*m_b*g*L0)
         *   so LQR does not fight the slope holding torque.
         */
        double theta_slope_ff = 0.0;
        if (!in_recovery && state->jump_phase == SLR_JUMP_IDLE && c_mode != SLR_CHASSIS_SPIN) {
            int quasi_steady = (fabs(target_vx - state->vx_cmd_mps) < 0.05 &&
                                fabs(state->est.ax_horiz_mps2) < 0.50) ? 1 : 0;
            double d_tau = 0.0;
            if (quasi_steady) {
                if (fabs(state->vx_cmd_mps) > 0.02) {
                    d_tau = 0.45 * clamp_double(state->vx_cmd_mps - dx_est, -0.50, 0.50);
                } else if (fabs(dx_est) < 0.25) {
                    d_tau = -1.60 * clamp_double(x_err, -0.15, 0.15) - 0.90 * clamp_double(dx_est, -0.25, 0.25);
                }
            }
            state->slope_tau_ff_nm = clamp_double(
                state->slope_tau_ff_nm + d_tau * state->dt_s,
                -SLR_SLOPE_TAU_MAX_NM,
                SLR_SLOPE_TAU_MAX_NM
            );
            theta_slope_ff = clamp_double(
                state->slope_tau_ff_nm / (SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2 * (l0_avg > 0.12 ? l0_avg : 0.12)),
                -0.18,
                0.18
            );
        } else {
            state->slope_tau_ff_nm *= 0.995;
        }

        double state_err[6];
        state_err[0] = theta_avg - (state->theta_trim_rad + theta_slope_ff);
        state_err[1] = dtheta_avg;
        state_err[2] = x_err;
        state_err[3] = dx_est - state->vx_cmd_mps;
        state_err[4] = pitch;
        state_err[5] = dpitch;

        double t_wheel_lqr = 0.0;
        double tp_hip_lqr = 0.0;
        if (use_recovery_lqr) {
            slr_lqr_compute_recovery(state_err, &t_wheel_lqr, &tp_hip_lqr);
        } else {
            slr_lqr_compute(l0_avg, state_err, &t_wheel_lqr, &tp_hip_lqr);
        }

        /* Viscous damping feedforward on wheel joint (b_w = 0.01 N*m*s/rad) during cruise */
        if (allow_move) {
            t_wheel_lqr += 0.010 * (state->vx_cmd_mps / SLR_WHEEL_RADIUS_M);
        }
        t_wheel_lqr += state->slope_tau_ff_nm;

        const double f_ff = SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2 * cos(pitch);
        double df_roll = kp_roll * (roll_ref - roll) - kd_roll * droll - df_cent;
        if (state->jump_phase == SLR_JUMP_THRUST) {
            /* Explosive jump thrust (clamped by hardware VMC torque limits) */
            f0_l = f_ff + 700.0 * (0.215 - kin_l.l0_m) - 10.0 * kin_l.dl0_mps + SLR_JUMP_THRUST_BOOST_N + df_roll;
            f0_r = f_ff + 700.0 * (0.215 - kin_r.l0_m) - 10.0 * kin_r.dl0_mps + SLR_JUMP_THRUST_BOOST_N - df_roll;
        } else {
            f0_l = f_ff + kp_l0 * (l0_ref - kin_l.l0_m) - kd_l0 * kin_l.dl0_mps + df_roll;
            f0_r = f_ff + kp_l0 * (l0_ref - kin_r.l0_m) - kd_l0 * kin_r.dl0_mps - df_roll;
        }

        tp_l = tp_hip_lqr + t_split;
        tp_r = tp_hip_lqr - t_split;

        /* Yaw tracking via differential wheel torque */
        double t_yaw = 0.0;
        if (allow_move && c_mode == SLR_CHASSIS_FOLLOW_GIMBAL) {
            /*
             * Chassis-follow-gimbal with optional free-look offset:
             * Gimbal rotates first in world frame; chassis drives (q_yaw_rel - follow_offset) -> 0
             * using hardware encoder only (zero IMU yaw drift).
             */
            double yaw_err = clamp_double(follow_err, -SLR_MOVE_YAW_ERR_CLAMP, SLR_MOVE_YAW_ERR_CLAMP);
            state->yaw0_rad = slr_wrap_pi(yaw + yaw_err);
            const double kp_yaw_follow = 2.0;
            const double kd_yaw_follow = 0.30;
            t_yaw = kp_yaw_follow * yaw_err - kd_yaw_follow * dyaw;
        } else {
            if (allow_move && fabs(state->yaw_rate_cmd_radps) > 1e-3) {
                state->yaw0_rad = slr_wrap_pi(state->yaw0_rad + state->yaw_rate_cmd_radps * state->dt_s);
            }
            double yaw_err = slr_wrap_pi(state->yaw0_rad - yaw);
            if (allow_move) {
                double yaw_err_clamped = clamp_double(yaw_err, -SLR_MOVE_YAW_ERR_CLAMP, SLR_MOVE_YAW_ERR_CLAMP);
                state->yaw0_rad = slr_wrap_pi(yaw + yaw_err_clamped);
                yaw_err = yaw_err_clamped;
            }
            const double kp_yaw = 1.6;
            const double kd_yaw = 0.28;
            t_yaw = kp_yaw * yaw_err + kd_yaw * (state->yaw_rate_cmd_radps - dyaw);
        }

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = t_wheel_lqr - t_yaw;
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = t_wheel_lqr + t_yaw;
    }

    slr_leg_vmc(&kin_l, f0_l, tp_l,
                &out_cmd->torque_nm[SLR_ACT_LEFT_HIP],
                &out_cmd->torque_nm[SLR_ACT_LEFT_CRANK]);
    slr_leg_vmc(&kin_r, f0_r, tp_r,
                &out_cmd->torque_nm[SLR_ACT_RIGHT_HIP],
                &out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK]);

    state->prev_f0_l_n = f0_l;
    state->prev_tp_l_nm = tp_l;
    state->prev_f0_r_n = f0_r;
    state->prev_tp_r_nm = tp_r;

    if (state->climb_phase != SLR_CLIMB_IDLE) {
        /* Lock gimbal strictly to chassis +X during step-climb to prevent gimbal-lock spinning */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );
    } else {
        compute_gimbal_control(
            sensor,
            user_cmd,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );
    }
    return 1;
}

/*
 * Phase 4: Minimal-travel ground stand-up / fall recovery (SLR_MODE_RECOVERY).
 * 1. REC_ALIGN_TUCK: Align gimbal yaw to 0 (safe clearance), tuck legs to delta_tuck.
 * 2. REC_SWING_OVER: If legs are behind body, swing tucked legs synchronously over +Z
 *                    in joint space (avoids atan2 +/-pi wraparound) to front-down pose.
 * 3. REC_BRACE_LIFT: Brake/hold wheels while extending legs & driving body upright.
 * 4. REC_LQR_SETTLE: Seamless near-equilibrium LQR handoff with freshly latched x0.
 */
static void step_recovery(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd
) {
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
        state->rec_phase = SLR_REC_IDLE;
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

    /* Compute world +Z in body frame (r31, r32, r33) from chassis IMU quaternion */
    double r31 = 0.0, r32 = 0.0, r33 = 1.0;
    compute_body_r3_row(sensor->imu_quat, &r31, &r32, &r33);

    if (state->rec_phase == SLR_REC_IDLE) {
        state->rec_phase_time_s = 0.0;
        state->rec_hip_vel_radps = 0.0;
        state->rec_ready_ticks = 0u;
        state->rec_upright_ticks = 0u;
        state->stand_ref_latched = 0u;

        /*
         * Pose classification:
         * 1) Face-down (r31 < -0.75) or tail-down (r31 > +0.75) with low roll (|r32| < 0.50):
         *    use symmetric pitch settle in ALIGN_TUCK instead of chaotic side-roll flipping.
         * 2) Supine or side-fallen (r33 < 0.35): controlled anti-overroll self-righting.
         * 3) Prone on belly (r33 >= 0.35): direct ALIGN_TUCK -> SWING_OVER -> BRACE_LIFT.
         */
        int face_or_tail_down = (fabs(r31) > 0.75 && fabs(r32) < 0.50) ? 1 : 0;

        if (r33 < 0.35 && !face_or_tail_down) {
            state->rec_phase = SLR_REC_FLIP_UPRIGHT;
            state->rec_flip_side = (r32 >= 0.0) ? -1 : 1; /* -1: right leg pushes +Z_b, +1: left leg pushes +Z_b */
            double th_push = (state->rec_flip_side > 0) ? th_l : th_r;
            state->rec_hip_ref_rad = th_push;
            state->rec_hip_target_rad = th_push + slr_wrap_pi(SLR_PI - th_push);
        } else {
            state->rec_phase = SLR_REC_ALIGN_TUCK;
            state->rec_hip_ref_rad = th_avg;
            state->rec_delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
            if (face_or_tail_down) {
                /*
                 * Overhead push-up righting:
                 * Swing tucked legs over the sky to the top/front of the fallen chassis,
                 * then extend legs to gently lever the body upright onto its belly guide wheels.
                 */
                double phi_norm = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
                if (r31 < 0.0) {
                    /* Face-down (+X down): swing via sky (+pi/2) to front-overhead (+4.45 rad) */
                    if (phi_norm < -SLR_PI * 0.5) phi_norm += SLR_TWO_PI;
                    state->rec_hip_target_rad = th_avg + (4.45 - phi_norm);
                    state->rec_flip_side = 1;
                } else {
                    /* Tail-down (-X down): swing via sky (-pi/2) to rear-overhead (-5.25 rad) */
                    if (phi_norm > SLR_PI * 0.5) phi_norm -= SLR_TWO_PI;
                    state->rec_hip_target_rad = th_avg + (-5.25 - phi_norm);
                    state->rec_flip_side = -1;
                }
            } else {
                state->rec_hip_target_rad = th_avg;
                state->rec_flip_side = 0;
            }
        }
    }

    state->rec_phase_time_s += state->dt_s;

    if (state->rec_phase == SLR_REC_FLIP_UPRIGHT) {
        /* Force gimbal strictly aligned along body X axis during roll self-righting */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        double droll = sensor->imu_gyro[0];
        double dpitch = sensor->imu_gyro[1];

        /*
         * Anti-overroll braking condition (no static deadzone!):
         * Withdraw push torque only when body is actively rolling toward upright
         * (|droll| > 0.4 && roll * droll < -0.6) OR already nearly upright (r33 > 0.65).
         */
        int rolling_to_belly = (fabs(roll) < 1.35 && fabs(droll) > 0.4 && (roll * droll < -0.6)) ? 1 : 0;
        int near_belly = (r33 > 0.65) ? 1 : 0;

        if (near_belly || rolling_to_belly) {
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = -1.2 * dth_l;
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = -1.2 * dth_r;
            out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
                16.0 * (th_l + SLR_REC_DELTA_TUCK_RAD - cr_l) - 1.2 * dcr_l;
            out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
                16.0 * (th_r + SLR_REC_DELTA_TUCK_RAD - cr_r) - 1.2 * dcr_r;
        } else {
            int push_is_left = (state->rec_flip_side > 0) ? 1 : 0;
            double th_push = push_is_left ? th_l : th_r;
            double dth_push = push_is_left ? dth_l : dth_r;
            double cr_push = push_is_left ? cr_l : cr_r;
            double dcr_push = push_is_left ? dcr_l : dcr_r;

            double th_cw = push_is_left ? th_r : th_l;
            double dth_cw = push_is_left ? dth_r : dth_l;
            double cr_cw = push_is_left ? cr_r : cr_l;
            double dcr_cw = push_is_left ? dcr_r : dcr_l;

            /* Controlled, gentle-speed push toward +Z_b (pi) to avoid violent flinging */
            double rem = state->rec_hip_target_rad - state->rec_hip_ref_rad;
            double max_step = 3.2 * state->dt_s;
            state->rec_hip_ref_rad += clamp_double(rem, -max_step, max_step);

            int at_top = (fabs(state->rec_hip_target_rad - th_push) < 0.45 || state->rec_phase_time_s > 0.75) ? 1 : 0;
            double delta_push = at_top ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;

            double kp_p = at_top ? 15.0 : 12.0;
            double kd_p = 1.4;
            double kp_c = at_top ? 20.0 : 15.0;
            double kd_c = 1.4;

            double tau_hip_push = kp_p * (state->rec_hip_ref_rad - th_push) - kd_p * dth_push;
            double tau_cr_push = kp_c * (state->rec_hip_ref_rad + delta_push - cr_push) - kd_c * dcr_push;

            /* Counterweight leg gently extends toward belly (-Z_b), retracts early as |roll| drops */
            double th_cw_target = th_cw + slr_wrap_pi(0.0 - th_cw);
            double delta_cw = (at_top && fabs(roll) > 1.45) ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;
            double tau_hip_cw = 11.0 * (th_cw_target - th_cw) - 1.2 * dth_cw;
            double tau_cr_cw = 15.0 * (th_cw_target + delta_cw - cr_cw) - 1.2 * dcr_cw;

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
        }

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.10 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.10 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        /*
         * Exit to ALIGN_TUCK either when cleanly upright (r33 > 0.80) OR when settled past
         * the side balance point (r33 >= 0.35 && |droll| < 0.4), where symmetric leg tucking
         * drops the chassis flat onto its belly guide wheels.
         */
        int settled_upright = (r33 > 0.80 && fabs(roll) < 0.38 && fabs(pitch) < 0.85 &&
                               fabs(droll) < 0.9 && fabs(dpitch) < 1.5) ? 1 : 0;
        int settled_past_side = (r33 >= 0.35 && fabs(droll) < 0.40 && fabs(dpitch) < 0.80) ? 1 : 0;
        if (settled_upright || settled_past_side) {
            state->rec_upright_ticks++;
        } else {
            state->rec_upright_ticks = 0u;
        }

        uint16_t exit_ticks = settled_upright ? 120u : 200u;
        if (state->rec_upright_ticks >= exit_ticks) {
            state->rec_phase = SLR_REC_ALIGN_TUCK;
            state->rec_phase_time_s = 0.0;
            state->rec_hip_ref_rad = th_avg;
            state->rec_hip_vel_radps = 0.0;
            state->rec_hip_target_rad = th_avg;
            state->rec_delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
            state->rec_upright_ticks = 0u;
            state->rec_flip_side = 0;
        } else if (state->rec_phase_time_s >= 1.2 && r33 < 0.35) {
            /* Swap pushing leg if stalled on turret/side */
            state->rec_flip_side = -state->rec_flip_side;
            double th_next = (state->rec_flip_side > 0) ? th_l : th_r;
            state->rec_hip_ref_rad = th_next;
            state->rec_hip_target_rad = th_next + slr_wrap_pi(SLR_PI - th_next);
            state->rec_phase_time_s = 0.0;
        }
    } else if (state->rec_phase == SLR_REC_ALIGN_TUCK) {
        int overhead_pushup = (state->rec_flip_side == 1 || state->rec_flip_side == -1) ? 1 : 0;

        /* Guard against accidental side-tip when not executing overhead push-up */
        if (!overhead_pushup && r33 < 0.35) {
            state->rec_phase = SLR_REC_IDLE;
            state->rec_phase_time_s = 0.0;
            return;
        }

        if (overhead_pushup) {
            /*
             * Overhead push-up righting with passive gimbal unloading (Plan B):
             * 1) While chassis is tipped (r33 < 0.75), unload gimbal yaw & pitch with pure damping
             *    so the barrel never scrubs against the floor, twists the chassis, or stalls motors.
             * 2) Keep legs tucked while swinging over the sky toward chassis top/front, then extend
             *    to gently lever chassis upright onto belly guide wheels.
             * 3) Once r33 >= 0.75 (gimbal clear of ground), exit push-up and re-center gimbal to (0, 0).
             */
            out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW] = -0.08 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
            out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH] = -0.04 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];

            if (r33 >= 0.75) {
                state->rec_flip_side = 0;
                state->rec_hip_ref_rad = th_avg;
                state->rec_hip_target_rad = th_avg;
                state->rec_phase_time_s = 0.0;
                state->rec_upright_ticks = 0u;
            } else if (state->rec_phase_time_s >= 2.6) {
                /* Fallback to roll self-righting if stalled */
                state->rec_phase = SLR_REC_FLIP_UPRIGHT;
                state->rec_phase_time_s = 0.0;
                state->rec_flip_side = (r32 >= 0.0) ? -1 : 1;
                double th_push = (state->rec_flip_side > 0) ? th_l : th_r;
                state->rec_hip_ref_rad = th_push;
                state->rec_hip_target_rad = th_push + slr_wrap_pi(SLR_PI - th_push);
                return;
            }

            double step_h = 3.5 * state->dt_s;
            state->rec_hip_ref_rad += clamp_double(
                state->rec_hip_target_rad - state->rec_hip_ref_rad, -step_h, step_h
            );

            double ext_window = (state->rec_flip_side > 0) ? 2.10 : 2.90;
            int past_sky = (fabs(state->rec_hip_target_rad - th_avg) < ext_window) ? 1 : 0;
            double tgt_delta = past_sky ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;
            double max_ddelta = 3.0 * state->dt_s;
            state->rec_delta_ref_rad += clamp_double(
                tgt_delta - state->rec_delta_ref_rad, -max_ddelta, max_ddelta
            );

            double sync_term = 8.0 * (th_r - th_l);
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] =
                16.0 * (state->rec_hip_ref_rad - th_l) - 1.2 * dth_l + sync_term;
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] =
                16.0 * (state->rec_hip_ref_rad - th_r) - 1.2 * dth_r - sync_term;
            out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
                20.0 * (th_l + state->rec_delta_ref_rad - cr_l) - 1.2 * dcr_l;
            out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
                20.0 * (th_r + state->rec_delta_ref_rad - cr_r) - 1.2 * dcr_r;
            out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
            out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
            return;
        }

        /* Chassis upright on belly guide wheels (gimbal clear of ground): re-center gimbal to (0, 0) */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        /* Normal prone belly tuck & settle before SWING_OVER */
        double max_ddelta = SLR_REC_TUCK_RATE_RADPS * state->dt_s;
        state->rec_delta_ref_rad += clamp_double(
            SLR_REC_DELTA_TUCK_RAD - state->rec_delta_ref_rad, -max_ddelta, max_ddelta
        );

        if (fabs(pitch) >= 0.70) {
            double phi0_world_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
            double d_down = slr_wrap_pi(0.0 - phi0_world_now);
            double step_h = 1.5 * state->dt_s;
            state->rec_hip_ref_rad += clamp_double(d_down, -step_h, step_h);
        }

        const double kp_hip = 8.0;
        const double kd_hip = 1.0;
        const double kp_cr = 12.0;
        const double kd_cr = 0.9;
        const double k_sync = 6.0;

        double sync_term = k_sync * (th_r - th_l);
        out_cmd->torque_nm[SLR_ACT_LEFT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_l) - kd_hip * dth_l + sync_term;
        out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_r) - kd_hip * dth_r - sync_term;

        out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
            kp_cr * (th_l + state->rec_delta_ref_rad - cr_l) - kd_cr * dcr_l;
        out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
            kp_cr * (th_r + state->rec_delta_ref_rad - cr_r) - kd_cr * dcr_r;

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.15 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.15 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        double delta_l = cr_l - th_l;
        double delta_r = cr_r - th_r;
        double gyaw_err = fabs(slr_wrap_pi(sensor->joint_pos[SLR_ACT_GIMBAL_YAW]));
        int tucked = (fabs(delta_l - SLR_REC_DELTA_TUCK_RAD) < 0.10 &&
                      fabs(delta_r - SLR_REC_DELTA_TUCK_RAD) < 0.10 &&
                      fabs(state->rec_delta_ref_rad - SLR_REC_DELTA_TUCK_RAD) < 0.02) ? 1 : 0;
        int gimbal_ok = (gyaw_err < 0.25) ? 1 : 0;
        int belly_settled = (r33 >= 0.80 && fabs(pitch) < 0.65 &&
                             fabs(sensor->imu_gyro[0]) < 0.8 && fabs(sensor->imu_gyro[1]) < 1.2) ? 1 : 0;
        if (belly_settled) {
            state->rec_upright_ticks++;
        } else {
            state->rec_upright_ticks = 0u;
        }
        int pitch_settled = (state->rec_upright_ticks >= 200u) ? 1 : 0;

        if ((tucked && gimbal_ok && pitch_settled && state->rec_phase_time_s >= 0.35) ||
            (pitch_settled && state->rec_phase_time_s >= 0.90) ||
            state->rec_phase_time_s >= 1.60) {
            double phi0_body = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
            double phi0_world = slr_wrap_pi(phi0_body + pitch);
            if (fabs(phi0_body) > 0.20 || fabs(phi0_world) > 0.25) {
                /*
                 * Option A: Direct shortest-path ground-level tuck-under toward phi0_body = 0.0
                 * (wheels directly under hip axis; avoids over-shooting hip target when resting pitched on guide wheels).
                 */
                double d_ang = slr_wrap_pi(0.0 - phi0_body);
                state->rec_hip_ref_rad = th_avg;
                state->rec_hip_vel_radps = 0.0;
                state->rec_hip_target_rad = th_avg + d_ang;
                state->rec_phase = SLR_REC_SWING_OVER;
                state->rec_phase_time_s = 0.0;
            } else {
                int j;
                for (j = 0; j < SLR_ACT_COUNT; ++j) {
                    state->rec_blend_tau[j] = out_cmd->torque_nm[j];
                }
                state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.125, 0.195);
                state->rec_ready_ticks = 0u;
                state->stand_ref_latched = 0u;
                slr_estimator_reset(&state->est);
                state->rec_phase = SLR_REC_BRACE_LIFT;
                state->rec_phase_time_s = 0.0;
            }
        }
    } else if (state->rec_phase == SLR_REC_SWING_OVER) {
        /* Guard against accidental side-tip or over-pitch during swing-under */
        if (r33 < 0.35) {
            state->rec_phase = SLR_REC_IDLE;
            state->rec_phase_time_s = 0.0;
            return;
        }

        /* Keep gimbal centered during gentle ground-level tuck-under */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        /* Smooth, low-speed trapezoidal profile pulling legs gently under the chassis */
        double rem = state->rec_hip_target_rad - state->rec_hip_ref_rad;
        double sign = (rem >= 0.0) ? 1.0 : -1.0;
        double dist = fabs(rem);
        double v_stop = sqrt(2.0 * SLR_REC_UNDER_ACC_MAX * dist);
        double v_des = sign * ((v_stop < SLR_REC_UNDER_VEL_MAX) ? v_stop : SLR_REC_UNDER_VEL_MAX);
        double dv_max = SLR_REC_UNDER_ACC_MAX * state->dt_s;
        state->rec_hip_vel_radps += clamp_double(v_des - state->rec_hip_vel_radps, -dv_max, dv_max);
        state->rec_hip_ref_rad += state->rec_hip_vel_radps * state->dt_s;
        if ((sign > 0.0 && state->rec_hip_ref_rad > state->rec_hip_target_rad) ||
            (sign < 0.0 && state->rec_hip_ref_rad < state->rec_hip_target_rad)) {
            state->rec_hip_ref_rad = state->rec_hip_target_rad;
            state->rec_hip_vel_radps = 0.0;
        }

        const double kp_hip = 14.0;
        const double kd_hip = 1.2;
        const double kp_cr = 16.0;
        const double kd_cr = 1.0;
        const double k_sync = 8.0;

        double sync_term = k_sync * (th_r - th_l) + 0.5 * (dth_r - dth_l);
        out_cmd->torque_nm[SLR_ACT_LEFT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_l) + kd_hip * (state->rec_hip_vel_radps - dth_l) + sync_term;
        out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_r) + kd_hip * (state->rec_hip_vel_radps - dth_r) - sync_term;

        out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
            kp_cr * (state->rec_hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_l) +
            kd_cr * (state->rec_hip_vel_radps - dcr_l);
        out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
            kp_cr * (state->rec_hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_r) +
            kd_cr * (state->rec_hip_vel_radps - dcr_r);

        /*
         * Gentle roll-under wheel assist driven by phi0_world_now; taper to pure damping
         * once legs are close to vertical under chassis so wheels never kick the body over.
         */
        double phi0_world_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
        double t_w_assist = 0.0;
        if (fabs(phi0_world_now) > 0.35) {
            t_w_assist = (phi0_world_now >= 0.0) ? +0.35 : -0.40;
        }
        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = t_w_assist - 0.04 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = t_w_assist - 0.04 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        int attitude_ready = (fabs(pitch) < 0.85 && fabs(roll) < 0.45 && r33 > 0.55) ? 1 : 0;
        int legs_ready =
            ((fabs(state->rec_hip_target_rad - state->rec_hip_ref_rad) < 0.03 &&
              fabs(state->rec_hip_target_rad - th_avg) < 0.20) ||
             (dist < 0.55 && fabs(phi0_world_now) < 0.28 && fabs(pitch) < 0.72)) ? 1 : 0;

        if (attitude_ready && legs_ready) {
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                state->rec_blend_tau[j] = out_cmd->torque_nm[j];
            }
            state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.125, 0.195);
            state->rec_ready_ticks = 0u;
            state->stand_ref_latched = 0u;
            slr_estimator_reset(&state->est);
            state->rec_phase = SLR_REC_BRACE_LIFT;
            state->rec_phase_time_s = 0.0;
        } else if (state->rec_phase_time_s >= 2.4) {
            /* Do not force-enter LQR with bad attitude; re-evaluate pose from IDLE */
            if (attitude_ready && fabs(phi0_world_now) < 0.45) {
                int j;
                for (j = 0; j < SLR_ACT_COUNT; ++j) {
                    state->rec_blend_tau[j] = out_cmd->torque_nm[j];
                }
                state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.125, 0.195);
                state->rec_ready_ticks = 0u;
                state->stand_ref_latched = 0u;
                slr_estimator_reset(&state->est);
                state->rec_phase = SLR_REC_BRACE_LIFT;
                state->rec_phase_time_s = 0.0;
            } else {
                state->rec_phase = SLR_REC_IDLE;
                state->rec_phase_time_s = 0.0;
            }
        }
    } else if (state->rec_phase == SLR_REC_BRACE_LIFT) {
        /*
         * Soft torque-blended handoff into standard smooth LQR at L0 = 0.135 m:
         * Linearly blends from pre-handoff torques to standard LQR over 0.25 s,
         * eliminating hard step impacts and -3 N*m wheel kicks.
         */
        SlrUserCommand lift_cmd = *user_cmd;
        lift_cmd.target_mode = SLR_MODE_STAND;
        lift_cmd.target_vx_mps = 0.0;
        lift_cmd.target_yaw_rate_radps = 0.0;
        lift_cmd.target_roll_rad = 0.0;
        lift_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
        /* Keep gimbal centered on chassis +X during lift */
        lift_cmd.gimbal_world_frame = 0u;
        lift_cmd.target_gimbal_yaw_rad = 0.0;
        lift_cmd.target_gimbal_pitch_rad = 0.0;
        if (!step_balance_lqr(state, sensor, &lift_cmd, out_cmd, 0, 0, 1) || r33 < 0.50) {
            /* Attitude lost mid-lift: gracefully fall back to IDLE and retry without fault deadlock */
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] = 0.0;
            }
            state->rec_phase = SLR_REC_IDLE;
            state->rec_phase_time_s = 0.0;
            state->stand_ref_latched = 0u;
            return;
        }

        if (state->rec_phase_time_s < SLR_REC_BLEND_TIME_S) {
            double alpha = clamp_double(state->rec_phase_time_s / SLR_REC_BLEND_TIME_S, 0.0, 1.0);
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] =
                    (1.0 - alpha) * state->rec_blend_tau[j] + alpha * out_cmd->torque_nm[j];
            }
        }

        double theta_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch;
        if (state->rec_phase_time_s >= SLR_REC_BLEND_TIME_S &&
            fabs(pitch) < 0.08 && fabs(theta_avg) < 0.12) {
            state->rec_ready_ticks++;
        } else {
            state->rec_ready_ticks = 0u;
        }
        if (state->rec_ready_ticks >= 25u || state->rec_phase_time_s >= 1.2) {
            state->rec_phase = SLR_REC_LQR_SETTLE;
            state->rec_phase_time_s = 0.0;
        }
    } else {
        /*
         * REC_LQR_SETTLE: Smooth standard LQR hold at optimal short stand-up length L0 = 0.135 m.
         * Switching to STAND/MOVE later keeps L0 = 0.135 m until user explicitly changes L0.
         */
        SlrUserCommand settle_cmd = *user_cmd;
        settle_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
        /* Now upright & settled: smoothly re-center gimbal to chassis +X (0, 0) */
        state->rec_flip_side = 0;
        settle_cmd.gimbal_world_frame = 0u;
        settle_cmd.target_gimbal_yaw_rad = 0.0;
        settle_cmd.target_gimbal_pitch_rad = 0.0;
        if (!step_balance_lqr(state, sensor, &settle_cmd, out_cmd, 0, 0, 1) || r33 < 0.50) {
            int j;
            for (j = 0; j < SLR_ACT_COUNT; ++j) {
                out_cmd->torque_nm[j] = 0.0;
            }
            state->rec_phase = SLR_REC_IDLE;
            state->rec_phase_time_s = 0.0;
            state->stand_ref_latched = 0u;
            return;
        }
    }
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
        state->rec_phase = SLR_REC_IDLE;
        out_cmd->fault_flags |= SLR_FAULT_INVALID_SENSOR;
        return;
    }

    /* NaN/Inf guard on all sensor inputs */
    for (i = 0; i < 4; ++i) {
        if (!is_finite_double(sensor->imu_quat[i])) {
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            state->rec_phase = SLR_REC_IDLE;
            out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
            return;
        }
    }
    for (i = 0; i < 3; ++i) {
        if (!is_finite_double(sensor->imu_gyro[i]) || !is_finite_double(sensor->imu_acc[i])) {
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            state->rec_phase = SLR_REC_IDLE;
            out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
            return;
        }
    }
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        if (!is_finite_double(sensor->joint_pos[i]) || !is_finite_double(sensor->joint_vel[i])) {
            state->mode = SLR_MODE_SAFE_STOP;
            state->stand_ref_latched = 0u;
            state->rec_phase = SLR_REC_IDLE;
            out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
            return;
        }
    }
    if (sensor->gimbal_imu_valid) {
        for (i = 0; i < 4; ++i) {
            if (!is_finite_double(sensor->gimbal_imu_quat[i])) {
                state->mode = SLR_MODE_SAFE_STOP;
                state->stand_ref_latched = 0u;
                state->rec_phase = SLR_REC_IDLE;
                out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
                return;
            }
        }
        for (i = 0; i < 3; ++i) {
            if (!is_finite_double(sensor->gimbal_imu_gyro[i])) {
                state->mode = SLR_MODE_SAFE_STOP;
                state->stand_ref_latched = 0u;
                state->rec_phase = SLR_REC_IDLE;
                out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
                return;
            }
        }
    }

    SlrMode prev_mode = state->mode;
    SlrMode req_mode = user_cmd->target_mode;

    /* Track explicit user leg-length edits so RECOVERY L0 sync persists until user changes L0 */
    double req_l0 = clamp_double(user_cmd->target_leg_length_m, 0.135, 0.200);
    if (!state->last_user_l0_valid) {
        state->last_user_l0_m = req_l0;
        state->last_user_l0_valid = 1u;
    } else if (state->rec_l0_override_active && fabs(req_l0 - state->last_user_l0_m) > 1e-4) {
        state->rec_l0_override_active = 0u;
    }
    state->last_user_l0_m = req_l0;

    int was_balance = (prev_mode == SLR_MODE_STAND || prev_mode == SLR_MODE_MOVE ||
                       (prev_mode == SLR_MODE_RECOVERY && state->rec_phase == SLR_REC_LQR_SETTLE)) ? 1 : 0;

    /*
     * Fallen safety policy (no automatic stand-up):
     * When fallen/prone on the ground and STAND/MOVE is requested, remain in limp
     * zero-torque SAFE_STOP until the operator explicitly holds RECOVERY (R key).
     */
    state->rec_auto_takeover = 0u;
    state->rec_auto_stable_ticks = 0u;
    if ((req_mode == SLR_MODE_STAND || req_mode == SLR_MODE_MOVE) &&
        !was_balance && is_robot_fallen_or_prone(sensor, was_balance)) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->rec_phase = SLR_REC_IDLE;
    } else {
        state->mode = req_mode;
    }

    /* Zero locomotion velocity ramps on MOVE entry or exit */
    if ((prev_mode != SLR_MODE_MOVE && state->mode == SLR_MODE_MOVE) ||
        (prev_mode == SLR_MODE_MOVE && state->mode != SLR_MODE_MOVE)) {
        state->vx_cmd_mps = 0.0;
        state->yaw_rate_cmd_radps = 0.0;
    }

    /* Preserve stand_ref_latched across seamless STAND <-> MOVE / RECOVERY-settle transitions */
    int is_balance = (state->mode == SLR_MODE_STAND || state->mode == SLR_MODE_MOVE) ? 1 : 0;
    if (!is_balance && state->mode != SLR_MODE_RECOVERY) {
        state->stand_ref_latched = 0u;
        state->jump_phase = SLR_JUMP_IDLE;
        state->jump_phase_time_s = 0.0;
        state->climb_phase = SLR_CLIMB_IDLE;
        state->climb_phase_time_s = 0.0;
        state->roll_bank_filt_rad = 0.0;
        state->slope_tau_ff_nm = 0.0;
        slr_estimator_reset(&state->est);
    } else if (is_balance && !was_balance) {
        state->stand_ref_latched = 0u;
        state->jump_phase = SLR_JUMP_IDLE;
        state->jump_phase_time_s = 0.0;
        state->climb_phase = SLR_CLIMB_IDLE;
        state->climb_phase_time_s = 0.0;
        state->roll_bank_filt_rad = 0.0;
        state->slope_tau_ff_nm = 0.0;
    }

    if (state->mode != SLR_MODE_RECOVERY && state->climb_phase != SLR_CLIMB_STAND) {
        state->rec_phase = SLR_REC_IDLE;
    } else if (state->mode == SLR_MODE_RECOVERY) {
        /* Latch RECOVERY leg length for subsequent modes until user explicitly changes L0 */
        state->rec_l0_override_active = 1u;
    }

    SlrUserCommand eff_cmd = *user_cmd;
    if (state->rec_l0_override_active) {
        eff_cmd.target_leg_length_m = SLR_REC_STAND_L0_M;
    }

    if (state->mode == SLR_MODE_DAMPING) {
        const double kd = 0.05;
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            out_cmd->torque_nm[i] = -kd * sensor->joint_vel[i];
        }
    } else if (state->mode == SLR_MODE_BENCH_VMC) {
        SlrLegKinematics kin_l, kin_r;
        const double l0_ref = clamp_double(eff_cmd.target_leg_length_m, 0.135, 0.205);
        const double phi0_ref = clamp_double(eff_cmd.target_leg_phi_rad, -0.45, 0.45);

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
        } else {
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
    } else if (state->mode == SLR_MODE_STAND || state->mode == SLR_MODE_MOVE) {
        int allow_mv = (state->mode == SLR_MODE_MOVE) ? 1 : 0;

        /* Phase 6: Step-climb / curb-mount FSM (B key) */
        if (state->climb_phase == SLR_CLIMB_IDLE) {
            if (eff_cmd.climb_trigger && state->jump_phase == SLR_JUMP_IDLE) {
                state->climb_phase = SLR_CLIMB_MOUNT;
                state->climb_phase_time_s = 0.0;
                state->climb_tuck_done = 0u;
                state->climb_ready_ticks = 0u;
            }
        } else if (state->climb_phase == SLR_CLIMB_MOUNT) {
            state->climb_phase_time_s += state->dt_s;
            if (!eff_cmd.climb_trigger) {
                /* B released: start max-clearance tuck first, then swing legs under chassis */
                double th_l = sensor->joint_pos[SLR_ACT_LEFT_HIP];
                double th_r = sensor->joint_pos[SLR_ACT_RIGHT_HIP];
                double cr_l = sensor->joint_pos[SLR_ACT_LEFT_CRANK];
                double cr_r = sensor->joint_pos[SLR_ACT_RIGHT_CRANK];
                state->climb_phase = SLR_CLIMB_RETRACT;
                state->climb_phase_time_s = 0.0;
                state->climb_tuck_done = 0u;
                state->climb_hip_ref_rad = 0.5 * (th_l + th_r);
                state->climb_hip_target_rad = state->climb_hip_ref_rad;
                state->climb_delta_ref_rad = 0.5 * ((cr_l - th_l) + (cr_r - th_r));
            }
        }

        if (state->climb_phase == SLR_CLIMB_RETRACT) {
            double yaw_r = 0.0, pitch_r = 0.0, roll_r = 0.0;
            slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_r, &pitch_r, &roll_r);
            state->climb_phase_time_s += state->dt_s;

            if (fabs(pitch_r) < 0.55 && fabs(roll_r) < 0.55 && !state->est.airborne) {
                /*
                 * Chassis is upright on wheels: KEEP LQR balance active while retracting legs
                 * smoothly to 0.125 m (never turn off LQR while upright on wheels -> zero 180-deg flip!).
                 */
                SlrUserCommand tuck_cmd = eff_cmd;
                tuck_cmd.target_vx_mps = 0.0;
                tuck_cmd.target_yaw_rate_radps = 0.0;
                tuck_cmd.target_leg_length_m = 0.125;
                double max_tuck_dl0 = 0.55 * state->dt_s;
                state->l0_cmd_m += clamp_double(0.125 - state->l0_cmd_m, -max_tuck_dl0, max_tuck_dl0);
                if (!step_balance_lqr(state, sensor, &tuck_cmd, out_cmd, 0, 0, 1)) {
                    state->climb_phase = SLR_CLIMB_IDLE;
                } else if (state->climb_phase_time_s >= 0.30) {
                    int j;
                    for (j = 0; j < SLR_ACT_COUNT; ++j) {
                        state->climb_blend_tau[j] = out_cmd->torque_nm[j];
                    }
                    state->climb_phase = SLR_CLIMB_STAND;
                    state->climb_phase_time_s = 0.0;
                    state->climb_ready_ticks = 0u;
                }
            } else {
                /* Chassis belly mounted on step (pitched/airborne): max-clearance VMC tuck -> insert under chassis */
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
                    state->climb_phase = SLR_CLIMB_IDLE;
                    state->mode = SLR_MODE_SAFE_STOP;
                    out_cmd->fault_flags |= SLR_FAULT_KINEMATICS_SING;
                } else {
                    const double l0_tuck_m = 0.125;
                    double l0_avg_r = 0.5 * (kin_l.l0_m + kin_r.l0_m);
                    if (!state->climb_tuck_done && (l0_avg_r < 0.132 || state->climb_phase_time_s >= 0.25)) {
                        state->climb_tuck_done = 1u;
                    }

                    double f0_l = 320.0 * (l0_tuck_m - kin_l.l0_m) - 22.0 * kin_l.dl0_mps;
                    double f0_r = 320.0 * (l0_tuck_m - kin_r.l0_m) - 22.0 * kin_r.dl0_mps;
                    double t_split = 20.0 * (kin_r.phi0_rad - kin_l.phi0_rad) +
                                     1.2 * (kin_r.dphi0_radps - kin_l.dphi0_radps);
                    double tp_l = 10.0 * (0.0 - kin_l.phi0_rad) - 0.8 * kin_l.dphi0_radps + t_split;
                    double tp_r = 10.0 * (0.0 - kin_r.phi0_rad) - 0.8 * kin_r.dphi0_radps - t_split;

                    slr_leg_vmc(&kin_l, f0_l, tp_l,
                                &out_cmd->torque_nm[SLR_ACT_LEFT_HIP],
                                &out_cmd->torque_nm[SLR_ACT_LEFT_CRANK]);
                    slr_leg_vmc(&kin_r, f0_r, tp_r,
                                &out_cmd->torque_nm[SLR_ACT_RIGHT_HIP],
                                &out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK]);

                    out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.05 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
                    out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.05 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

                    compute_gimbal_hold(
                        sensor, 0.0, 0.0,
                        &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
                        &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
                    );

                    double phi0_body_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad));
                    if ((state->climb_tuck_done && fabs(phi0_body_now) < 0.16 && state->climb_phase_time_s >= 0.30) ||
                        state->climb_phase_time_s >= 0.75) {
                        int j;
                        for (j = 0; j < SLR_ACT_COUNT; ++j) {
                            state->climb_blend_tau[j] = out_cmd->torque_nm[j];
                        }
                        state->l0_cmd_m = clamp_double(l0_avg_r, 0.125, 0.195);
                        state->stand_ref_latched = 0u;
                        slr_estimator_reset(&state->est);
                        state->climb_phase = SLR_CLIMB_STAND;
                        state->climb_phase_time_s = 0.0;
                        state->climb_ready_ticks = 0u;
                    }
                }
            }
        } else if (state->climb_phase == SLR_CLIMB_STAND) {
            double yaw_c = 0.0, pitch_c = 0.0, roll_c = 0.0;
            slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw_c, &pitch_c, &roll_c);
            state->climb_phase_time_s += state->dt_s;

            if (state->rec_phase != SLR_REC_IDLE || fabs(pitch_c) > 0.65 || fabs(roll_c) > 0.55) {
                /* Steep nose-down/belly mount on step: delegate to proven step_recovery on step surface */
                SlrUserCommand rec_cmd = eff_cmd;
                rec_cmd.target_mode = SLR_MODE_RECOVERY;
                rec_cmd.target_leg_length_m = SLR_CLIMB_STAND_L0_M;
                step_recovery(state, sensor, &rec_cmd, out_cmd);
                if (state->rec_phase == SLR_REC_LQR_SETTLE &&
                    fabs(pitch_c) < 0.10 && fabs(roll_c) < 0.10) {
                    state->climb_ready_ticks++;
                } else {
                    state->climb_ready_ticks = 0u;
                }
                if (state->climb_ready_ticks >= 200u) {
                    state->climb_phase = SLR_CLIMB_IDLE;
                    state->climb_phase_time_s = 0.0;
                    state->rec_phase = SLR_REC_IDLE;
                    state->rec_l0_override_active = 1u;
                }
            } else {
                SlrUserCommand stand_cmd = eff_cmd;
                stand_cmd.target_vx_mps = 0.0;
                stand_cmd.target_yaw_rate_radps = 0.0;
                stand_cmd.target_roll_rad = 0.0;
                stand_cmd.target_leg_length_m = SLR_CLIMB_STAND_L0_M;

                if (!step_balance_lqr(state, sensor, &stand_cmd, out_cmd, 0, 0, 1)) {
                    state->climb_phase = SLR_CLIMB_IDLE;
                } else {
                    if (state->climb_phase_time_s < SLR_CLIMB_BLEND_TIME_S) {
                        double alpha = clamp_double(state->climb_phase_time_s / SLR_CLIMB_BLEND_TIME_S, 0.0, 1.0);
                        int j;
                        for (j = 0; j < SLR_ACT_COUNT; ++j) {
                            out_cmd->torque_nm[j] =
                                (1.0 - alpha) * state->climb_blend_tau[j] + alpha * out_cmd->torque_nm[j];
                        }
                    }
                    if (state->climb_phase_time_s >= SLR_CLIMB_BLEND_TIME_S &&
                        fabs(pitch_c) < 0.10 && fabs(roll_c) < 0.10) {
                        state->climb_ready_ticks++;
                    } else {
                        state->climb_ready_ticks = 0u;
                    }
                    if (state->climb_ready_ticks >= 200u || state->climb_phase_time_s >= 0.90) {
                        state->climb_phase = SLR_CLIMB_IDLE;
                        state->climb_phase_time_s = 0.0;
                    }
                }
            }
        } else {
            step_balance_lqr(state, sensor, &eff_cmd, out_cmd, allow_mv, 0, 0);
        }
    } else if (state->mode == SLR_MODE_RECOVERY) {
        step_recovery(state, sensor, &eff_cmd, out_cmd);
    } else {
        state->mode = SLR_MODE_SAFE_STOP;
    }

    /* Final mandatory hardware torque clamp + NaN guard */
    for (i = 0; i < SLR_ACT_COUNT; ++i) {
        if (!is_finite_double(out_cmd->torque_nm[i])) {
            out_cmd->torque_nm[i] = 0.0;
            out_cmd->fault_flags |= SLR_FAULT_NAN_DETECTED;
        } else {
            double lim = SLR_TORQUE_LIMIT_NM[i];
            out_cmd->torque_nm[i] = clamp_double(out_cmd->torque_nm[i], -lim, lim);
        }
    }
    out_cmd->active_mode = state->mode;
}
