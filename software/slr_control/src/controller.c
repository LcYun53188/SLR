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
static const double SLR_MAX_YAW_RATE_RADPS   = 4.00;
static const double SLR_MAX_YAW_ACC_RADPS2   = 10.00;
static const double SLR_MOVE_X_ERR_CLAMP_M   = 0.15;
static const double SLR_MOVE_YAW_ERR_CLAMP   = 0.50;
static const double SLR_CENT_FORCE_CLAMP_N   = 8.0;

/* Phase 4 recovery constants */
static const double SLR_REC_DELTA_TUCK_RAD   = -0.75; /* L0 ~= 0.1273 m, q_knee ~= -0.616 rad */
static const double SLR_REC_DELTA_EXT_RAD    = +0.42; /* L0 ~= 0.2052 m, full extension for supine flip */
static const double SLR_REC_SWING_VEL_MAX    = 5.50;  /* rad/s */
static const double SLR_REC_SWING_ACC_MAX    = 18.0;  /* rad/s^2 */
static const double SLR_REC_FRONT_PHI0_RAD   = -0.15; /* Under-hip ready leg angle */
static const double SLR_REC_MAX_HIP_TWIST    = 7.3;   /* ~1.16 turns safety bound */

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
    state->rec_wheel_l0_rad = 0.0;
    state->rec_wheel_r0_rad = 0.0;
    state->rec_ready_ticks = 0u;
    state->rec_flip_side = 1;
    state->rec_upright_ticks = 0u;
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

    /* World-frame Yaw stabilization + gentle viscous friction decoupling */
    double yaw_err = slr_wrap_pi(user_cmd->target_gimbal_yaw_rad - g_yaw);
    *out_tau_yaw = 3.2 * yaw_err - 0.16 * d_g_yaw + 0.008 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];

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

/* Shared LQR + VMC balance step used by SLR_MODE_STAND, SLR_MODE_MOVE, and REC_LQR_SETTLE. */
static void step_balance_lqr(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd,
    int allow_move
) {
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    double droll = sensor->imu_gyro[0];
    double dpitch = sensor->imu_gyro[1];
    double dyaw = sensor->imu_gyro[2];
    SlrLegKinematics kin_l, kin_r;

    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &yaw, &pitch, &roll);

    if (fabs(pitch) > SLR_ATTITUDE_MAX_RAD || fabs(roll) > SLR_ATTITUDE_MAX_RAD) {
        state->mode = SLR_MODE_SAFE_STOP;
        state->stand_ref_latched = 0u;
        out_cmd->fault_flags |= SLR_FAULT_ATTITUDE_LIMIT;
        return;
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
        return;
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

    /* Velocity & yaw-rate command ramps */
    double target_vx = allow_move
        ? clamp_double(user_cmd->target_vx_mps, -SLR_MAX_VX_MPS, SLR_MAX_VX_MPS)
        : 0.0;
    double target_wz = allow_move
        ? clamp_double(user_cmd->target_yaw_rate_radps, -SLR_MAX_YAW_RATE_RADPS, SLR_MAX_YAW_RATE_RADPS)
        : 0.0;

    double max_dvx = SLR_MAX_AX_MPS2 * state->dt_s;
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
    int is_moving_vx = (allow_move && (fabs(state->vx_cmd_mps) > 0.02 || fabs(dx_est) > 0.06)) ? 1 : 0;
    double x_err;
    if (is_moving_vx) {
        state->x0_m = x_est;
        x_err = 0.0;
    } else {
        x_err = x_est - state->x0_m;
    }

    /* Gentle quasi-static CoM balance trim (frozen during locomotion or push transients) */
    if (!is_moving_vx && !state->est.airborne && fabs(dx_est) < 0.05 && fabs(state->yaw_rate_cmd_radps) < 0.05) {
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

    /* Rate-limited leg-length PD + Gravity feedforward + Roll & Centripetal compensation */
    const double l0_target = clamp_double(user_cmd->target_leg_length_m, 0.135, 0.200);
    const double max_dl0_step = 0.25 * state->dt_s;
    state->l0_cmd_m += clamp_double(l0_target - state->l0_cmd_m, -max_dl0_step, max_dl0_step);
    const double l0_ref = state->l0_cmd_m;
    const double roll_ref = clamp_double(user_cmd->target_roll_rad, -0.25, 0.25);

    const double kp_l0 = 550.0;
    const double kd_l0 = 32.0;
    const double kp_roll = 180.0;
    const double kd_roll = 12.0;

    /* Centripetal roll feedforward when turning at speed */
    double h_com = l0_avg + SLR_BODY_COM_Z_M;
    double df_cent = 0.0;
    if (allow_move && !state->est.airborne && h_com > 0.05) {
        df_cent = clamp_double(
            (SLR_BODY_MASS_KG * dx_est * dyaw * h_com) / SLR_WHEEL_TRACK_M,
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

    if (state->est.airborne) {
        /* Airborne protection: retract/hold leg length, zero leg angle, damp wheels */
        f0_l = kp_l0 * (l0_ref - kin_l.l0_m) - kd_l0 * kin_l.dl0_mps;
        f0_r = kp_l0 * (l0_ref - kin_r.l0_m) - kd_l0 * kin_r.dl0_mps;
        double tp_air = -12.0 * theta_avg - 0.8 * dtheta_avg;
        tp_l = tp_air + t_split;
        tp_r = tp_air - t_split;

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.03 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.03 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
    } else {
        double state_err[6];
        state_err[0] = theta_avg - state->theta_trim_rad;
        state_err[1] = dtheta_avg;
        state_err[2] = x_err;
        state_err[3] = dx_est - state->vx_cmd_mps;
        state_err[4] = pitch;
        state_err[5] = dpitch;

        double t_wheel_lqr = 0.0;
        double tp_hip_lqr = 0.0;
        slr_lqr_compute(l0_avg, state_err, &t_wheel_lqr, &tp_hip_lqr);

        /* Viscous damping feedforward on wheel joint (b_w = 0.01 N*m*s/rad) during cruise */
        if (allow_move) {
            t_wheel_lqr += 0.010 * (state->vx_cmd_mps / SLR_WHEEL_RADIUS_M);
        }

        const double f_ff = SLR_HALF_BODY_MASS * SLR_GRAVITY_MPS2 * cos(pitch);
        double df_roll = kp_roll * (roll_ref - roll) - kd_roll * droll - df_cent;
        f0_l = f_ff + kp_l0 * (l0_ref - kin_l.l0_m) - kd_l0 * kin_l.dl0_mps + df_roll;
        f0_r = f_ff + kp_l0 * (l0_ref - kin_r.l0_m) - kd_l0 * kin_r.dl0_mps - df_roll;

        tp_l = tp_hip_lqr + t_split;
        tp_r = tp_hip_lqr - t_split;

        /* Yaw tracking via differential wheel torque */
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
        double t_yaw = kp_yaw * yaw_err + kd_yaw * (state->yaw_rate_cmd_radps - dyaw);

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

    compute_gimbal_control(
        sensor,
        user_cmd,
        &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
        &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
    );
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

    /* Compute R_33 (body +Z in world Z) and R_32 (body +Y in world Z) from chassis IMU quaternion */
    double qw = sensor->imu_quat[0];
    double qx = sensor->imu_quat[1];
    double qy = sensor->imu_quat[2];
    double qz = sensor->imu_quat[3];
    double qn = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qn > 1e-9) {
        double inv_qn = 1.0 / qn;
        qw *= inv_qn; qx *= inv_qn; qy *= inv_qn; qz *= inv_qn;
    }
    double r33 = 1.0 - 2.0 * (qx * qx + qy * qy);
    double r32 = 2.0 * (qy * qz + qw * qx);

    if (state->rec_phase == SLR_REC_IDLE) {
        state->rec_phase_time_s = 0.0;
        state->rec_hip_vel_radps = 0.0;
        state->rec_ready_ticks = 0u;
        state->rec_upright_ticks = 0u;
        state->stand_ref_latched = 0u;

        if (r33 < 0.35) {
            /* Supine or side-fallen: enter asymmetric roll self-righting */
            state->rec_phase = SLR_REC_FLIP_UPRIGHT;
            /*
             * When nearly flat upside-down (|r32| < 0.5), push with left leg (+1) to tip onto right side;
             * once resting on a side (r32 > 0 => right side down, r32 < 0 => left side down),
             * push the ground-side leg toward +Z_b while extending the upper leg toward -Z_b as counterweight.
             */
            state->rec_flip_side = (r32 >= 0.0) ? -1 : 1; /* -1: right leg pushes +Z_b, +1: left leg pushes +Z_b */
            double th_push = (state->rec_flip_side > 0) ? th_l : th_r;
            state->rec_hip_ref_rad = th_push;
            state->rec_hip_target_rad = th_push + slr_wrap_pi(SLR_PI - th_push);
        } else {
            state->rec_phase = SLR_REC_ALIGN_TUCK;
            state->rec_hip_ref_rad = th_avg;
            state->rec_hip_target_rad = th_avg;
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

        if (fabs(roll) < 1.15 && fabs(pitch) < 1.35) {
            /*
             * Body has rolled past the tipping point onto its belly:
             * damp hips and tuck crank delta so the chassis lands flat (roll~=0, pitch~=0)
             * without tipping nose-down or overshooting onto the opposite side.
             */
            out_cmd->torque_nm[SLR_ACT_LEFT_HIP] = -0.8 * dth_l;
            out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] = -0.8 * dth_r;
            out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
                18.0 * (th_l + SLR_REC_DELTA_TUCK_RAD - cr_l) - 1.0 * dcr_l;
            out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
                18.0 * (th_r + SLR_REC_DELTA_TUCK_RAD - cr_r) - 1.0 * dcr_r;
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

            /* Advance pushing leg reference briskly toward +Z_b (pi) */
            double rem = state->rec_hip_target_rad - state->rec_hip_ref_rad;
            double max_step = 7.5 * state->dt_s;
            state->rec_hip_ref_rad += clamp_double(rem, -max_step, max_step);

            /* Once pushing leg is near +Z_b, extend to full length to roll chassis upright */
            int at_top = (fabs(state->rec_hip_target_rad - th_push) < 0.45 || state->rec_phase_time_s > 0.50) ? 1 : 0;
            double delta_push = at_top ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;

            double kp_p = at_top ? 30.0 : 22.0;
            double kd_p = 1.2;
            double kp_c = at_top ? 42.0 : 22.0;
            double kd_c = 1.2;

            double tau_hip_push = kp_p * (state->rec_hip_ref_rad - th_push) - kd_p * dth_push;
            double tau_cr_push = kp_c * (state->rec_hip_ref_rad + delta_push - cr_push) - kd_c * dcr_push;

            /* Counterweight (upper) leg extends toward belly (-Z_b) to shift CoM over tipping point */
            double th_cw_target = th_cw + slr_wrap_pi(0.0 - th_cw);
            double delta_cw = at_top ? SLR_REC_DELTA_EXT_RAD : SLR_REC_DELTA_TUCK_RAD;
            double tau_hip_cw = 18.0 * (th_cw_target - th_cw) - 1.0 * dth_cw;
            double tau_cr_cw = 24.0 * (th_cw_target + delta_cw - cr_cw) - 1.0 * dcr_cw;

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

        if (fabs(roll) < 0.45 && fabs(pitch) < 0.90 && fabs(droll) < 1.5) {
            state->rec_upright_ticks++;
        } else {
            state->rec_upright_ticks = 0u;
        }

        if (state->rec_upright_ticks >= 60u) {
            state->rec_phase = SLR_REC_ALIGN_TUCK;
            state->rec_phase_time_s = 0.0;
            state->rec_hip_ref_rad = th_avg;
            state->rec_hip_vel_radps = 0.0;
            state->rec_hip_target_rad = th_avg;
            state->rec_upright_ticks = 0u;
        } else if (state->rec_phase_time_s >= 1.1 && fabs(roll) >= 1.15) {
            /* Swap pushing leg to kick over if stalled on turret/side */
            state->rec_flip_side = -state->rec_flip_side;
            double th_next = (state->rec_flip_side > 0) ? th_l : th_r;
            state->rec_hip_ref_rad = th_next;
            state->rec_hip_target_rad = th_next + slr_wrap_pi(SLR_PI - th_next);
            state->rec_phase_time_s = 0.0;
        }
    } else if (state->rec_phase == SLR_REC_ALIGN_TUCK) {
        /* Hold gimbal strictly aligned along body X axis so legs clear turret & barrel */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        /* Joint-space tuck: hold hip near current angle, drive crank-hip to SLR_REC_DELTA_TUCK_RAD */
        const double kp_hip = 16.0;
        const double kd_hip = 1.0;
        const double kp_cr = 18.0;
        const double kd_cr = 1.0;
        const double k_sync = 8.0;

        double sync_term = k_sync * (th_r - th_l);
        out_cmd->torque_nm[SLR_ACT_LEFT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_l) - kd_hip * dth_l + sync_term;
        out_cmd->torque_nm[SLR_ACT_RIGHT_HIP] =
            kp_hip * (state->rec_hip_ref_rad - th_r) - kd_hip * dth_r - sync_term;

        out_cmd->torque_nm[SLR_ACT_LEFT_CRANK] =
            kp_cr * (state->rec_hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_l) - kd_cr * dcr_l;
        out_cmd->torque_nm[SLR_ACT_RIGHT_CRANK] =
            kp_cr * (state->rec_hip_ref_rad + SLR_REC_DELTA_TUCK_RAD - cr_r) - kd_cr * dcr_r;

        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -0.08 * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        double delta_l = cr_l - th_l;
        double delta_r = cr_r - th_r;
        double gyaw_err = fabs(slr_wrap_pi(sensor->joint_pos[SLR_ACT_GIMBAL_YAW]));
        int tucked = (fabs(delta_l - SLR_REC_DELTA_TUCK_RAD) < 0.14 &&
                      fabs(delta_r - SLR_REC_DELTA_TUCK_RAD) < 0.14) ? 1 : 0;
        int gimbal_ok = (gyaw_err < 0.25) ? 1 : 0;

        if ((tucked && gimbal_ok && state->rec_phase_time_s >= 0.18) || state->rec_phase_time_s >= 0.65) {
            double phi0_world = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
            if (phi0_world > 0.35) {
                /*
                 * Legs are behind the body (+phi0_world): swing over +Z to under-hip ready pose.
                 * Unwrapped positive increment: (2*pi + SLR_REC_FRONT_PHI0_RAD) - phi0_world.
                 */
                double d_ang = (SLR_TWO_PI + SLR_REC_FRONT_PHI0_RAD) - phi0_world;
                double target_hip = th_avg + d_ang;
                if (fabs(target_hip) > SLR_REC_MAX_HIP_TWIST) {
                    target_hip = clamp_double(target_hip, -SLR_REC_MAX_HIP_TWIST, SLR_REC_MAX_HIP_TWIST);
                }
                state->rec_hip_ref_rad = th_avg;
                state->rec_hip_vel_radps = 0.0;
                state->rec_hip_target_rad = target_hip;
                state->rec_phase = SLR_REC_SWING_OVER;
                state->rec_phase_time_s = 0.0;
            } else if (phi0_world < -0.35) {
                /*
                 * Legs are in front of the body (-phi0_world): smoothly tuck & sweep underneath
                 * toward SLR_REC_FRONT_PHI0_RAD without going over the top.
                 */
                double d_ang = SLR_REC_FRONT_PHI0_RAD - phi0_world;
                state->rec_hip_ref_rad = th_avg;
                state->rec_hip_vel_radps = 0.0;
                state->rec_hip_target_rad = th_avg + d_ang;
                state->rec_phase = SLR_REC_SWING_OVER;
                state->rec_phase_time_s = 0.0;
            } else {
                state->rec_wheel_l0_rad = sensor->joint_pos[SLR_ACT_LEFT_WHEEL];
                state->rec_wheel_r0_rad = sensor->joint_pos[SLR_ACT_RIGHT_WHEEL];
                state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.130, 0.195);
                state->rec_ready_ticks = 0u;
                state->rec_phase = SLR_REC_BRACE_LIFT;
                state->rec_phase_time_s = 0.0;
            }
        }
    } else if (state->rec_phase == SLR_REC_SWING_OVER) {
        /* Keep gimbal centered during leg sweep */
        compute_gimbal_hold(
            sensor, 0.0, 0.0,
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_YAW],
            &out_cmd->torque_nm[SLR_ACT_GIMBAL_PITCH]
        );

        /* Trapezoidal velocity profile in joint space (no atan2 wraparound) */
        double rem = state->rec_hip_target_rad - state->rec_hip_ref_rad;
        double sign = (rem >= 0.0) ? 1.0 : -1.0;
        double dist = fabs(rem);
        double v_stop = sqrt(2.0 * SLR_REC_SWING_ACC_MAX * dist);
        double v_des = sign * ((v_stop < SLR_REC_SWING_VEL_MAX) ? v_stop : SLR_REC_SWING_VEL_MAX);
        double dv_max = SLR_REC_SWING_ACC_MAX * state->dt_s;
        state->rec_hip_vel_radps += clamp_double(v_des - state->rec_hip_vel_radps, -dv_max, dv_max);
        state->rec_hip_ref_rad += state->rec_hip_vel_radps * state->dt_s;
        if ((sign > 0.0 && state->rec_hip_ref_rad > state->rec_hip_target_rad) ||
            (sign < 0.0 && state->rec_hip_ref_rad < state->rec_hip_target_rad)) {
            state->rec_hip_ref_rad = state->rec_hip_target_rad;
            state->rec_hip_vel_radps = 0.0;
        }

        const double kp_hip = 22.0;
        const double kd_hip = 1.2;
        const double kp_cr = 22.0;
        const double kd_cr = 1.1;
        const double k_sync = 12.0;

        double sync_term = k_sync * (th_r - th_l) + 0.6 * (dth_r - dth_l);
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

        /* Light wheel damping while airborne, stronger braking on ground contact */
        double kd_w = (dist < 1.3) ? 0.30 : 0.04;
        out_cmd->torque_nm[SLR_ACT_LEFT_WHEEL] = -kd_w * sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
        out_cmd->torque_nm[SLR_ACT_RIGHT_WHEEL] = -kd_w * sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];

        double phi0_world_now = slr_wrap_pi(0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch);
        if ((fabs(state->rec_hip_target_rad - state->rec_hip_ref_rad) < 0.03 &&
             fabs(state->rec_hip_target_rad - th_avg) < 0.25) ||
            (dist < 0.8 && fabs(phi0_world_now) < 0.30 && fabs(pitch) < 0.45) ||
            state->rec_phase_time_s >= 2.2) {
            state->rec_wheel_l0_rad = sensor->joint_pos[SLR_ACT_LEFT_WHEEL];
            state->rec_wheel_r0_rad = sensor->joint_pos[SLR_ACT_RIGHT_WHEEL];
            state->l0_cmd_m = clamp_double(0.5 * (kin_l.l0_m + kin_r.l0_m), 0.130, 0.195);
            state->rec_ready_ticks = 0u;
            state->stand_ref_latched = 0u;
            slr_estimator_reset(&state->est);
            state->rec_phase = SLR_REC_BRACE_LIFT;
            state->rec_phase_time_s = 0.0;
        }
    } else if (state->rec_phase == SLR_REC_BRACE_LIFT) {
        /*
         * Near-upright lift & position-holding LQR catch:
         * Immediately engage position-holding LQR (allow_move=0) so x_err actively
         * brakes backward excursion and minimizes total stand-up travel distance.
         */
        SlrUserCommand lift_cmd = *user_cmd;
        lift_cmd.target_mode = SLR_MODE_STAND;
        lift_cmd.target_vx_mps = 0.0;
        lift_cmd.target_yaw_rate_radps = 0.0;
        lift_cmd.target_roll_rad = 0.0;
        step_balance_lqr(state, sensor, &lift_cmd, out_cmd, 0);

        double l0_avg = 0.5 * (kin_l.l0_m + kin_r.l0_m);
        double theta_avg = 0.5 * (kin_l.phi0_rad + kin_r.phi0_rad) + pitch;
        if (fabs(pitch) < 0.15 && fabs(theta_avg) < 0.18 && l0_avg > 0.150) {
            state->rec_ready_ticks++;
        } else {
            state->rec_ready_ticks = 0u;
        }
        if (state->rec_ready_ticks >= 20u) {
            state->rec_phase = SLR_REC_LQR_SETTLE;
            state->rec_phase_time_s = 0.0;
        }
    } else {
        /* REC_LQR_SETTLE: Near-equilibrium LQR stand balance */
        step_balance_lqr(state, sensor, user_cmd, out_cmd, 0);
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
    state->mode = user_cmd->target_mode;

    /* Preserve stand_ref_latched across seamless STAND <-> MOVE transitions */
    int was_balance = (prev_mode == SLR_MODE_STAND || prev_mode == SLR_MODE_MOVE ||
                       (prev_mode == SLR_MODE_RECOVERY && state->rec_phase == SLR_REC_LQR_SETTLE)) ? 1 : 0;
    int is_balance = (state->mode == SLR_MODE_STAND || state->mode == SLR_MODE_MOVE) ? 1 : 0;
    if (!is_balance && state->mode != SLR_MODE_RECOVERY) {
        state->stand_ref_latched = 0u;
        slr_estimator_reset(&state->est);
    } else if (is_balance && !was_balance) {
        state->stand_ref_latched = 0u;
    }

    if (state->mode != SLR_MODE_RECOVERY) {
        state->rec_phase = SLR_REC_IDLE;
    }

    if (state->mode == SLR_MODE_DAMPING) {
        const double kd = 0.05;
        for (i = 0; i < SLR_ACT_COUNT; ++i) {
            out_cmd->torque_nm[i] = -kd * sensor->joint_vel[i];
        }
    } else if (state->mode == SLR_MODE_BENCH_VMC) {
        SlrLegKinematics kin_l, kin_r;
        const double l0_ref = clamp_double(user_cmd->target_leg_length_m, 0.135, 0.205);
        const double phi0_ref = clamp_double(user_cmd->target_leg_phi_rad, -0.45, 0.45);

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
    } else if (state->mode == SLR_MODE_STAND) {
        step_balance_lqr(state, sensor, user_cmd, out_cmd, 0);
    } else if (state->mode == SLR_MODE_MOVE) {
        step_balance_lqr(state, sensor, user_cmd, out_cmd, 1);
    } else if (state->mode == SLR_MODE_RECOVERY) {
        step_recovery(state, sensor, user_cmd, out_cmd);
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
