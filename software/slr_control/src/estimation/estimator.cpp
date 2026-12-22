#include "slr_control/estimator.h"
#include "generated/slr_robot_params_gen.h"

#include <math.h>
#include <stddef.h>

static const double SLR_EST_WHEEL_RADIUS_M = SLR_GEN_WHEEL_RADIUS_M;
static const double SLR_EST_WHEEL_MASS_KG  = SLR_GEN_WHEEL_MASS_KG;
static const double SLR_EST_GRAVITY_MPS2   = 9.81;

/* Hysteresis thresholds for single-leg normal force Fn [N] (nominal static ~20.3 N) */
static const double SLR_EST_FN_OFF_N       = 4.0;
static const double SLR_EST_FN_ON_N        = 8.0;
static const uint16_t SLR_EST_OFF_TICKS    = 16u; /* 16 ms at 1 kHz: reject washboard micro-hops */
static const uint16_t SLR_EST_ON_TICKS     = 3u;  /*  3 ms at 1 kHz: fast touchdown re-engagement */

/* Damped least-squares regularization for 2x2 J*J^T inversion */
static const double SLR_EST_DLS_LAMBDA     = 1.0e-5;

/* 2-state KF [v_body, a_bias] noise parameters */
static const double SLR_EST_KF_QV          = 0.80;   /* (m/s)^2 / s: IMU accel process noise */
static const double SLR_EST_KF_QB          = 0.005;  /* (m/s^2)^2 / s: slow IMU bias random walk */
static const double SLR_EST_KF_R_GROUND    = 0.0016; /* (0.04 m/s)^2: both wheels grounded */
static const double SLR_EST_KF_R_SINGLE    = 0.0225; /* (0.15 m/s)^2: single wheel grounded */
static const double SLR_EST_KF_R_SLIP      = 0.1225; /* (0.35 m/s)^2: slip detected */
static const double SLR_EST_KF_R_AIR       = 0.6400; /* (0.80 m/s)^2: airborne */
static const double SLR_EST_SLIP_INNOV_MPS = 0.45;   /* Innovation threshold for slip flag [m/s] */

static double clamp_e(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void slr_estimator_reset(SlrEstimatorState* est) {
    if (est == NULL) return;
    est->vx_est_mps = 0.0;
    est->ax_horiz_mps2 = 0.0;
    est->az_world_mps2 = 0.0;
    est->fn_left_n = 20.0;
    est->fn_right_n = 20.0;
    est->grounded_left = 1u;
    est->grounded_right = 1u;
    est->airborne = 0u;
    est->initialized = 0u;
    est->off_cnt_left = 0u;
    est->on_cnt_left = 0u;
    est->off_cnt_right = 0u;
    est->on_cnt_right = 0u;

    est->vx_body_est_mps = 0.0;
    est->ax_bias_est_mps2 = 0.0;
    est->kf_p00 = 0.05;
    est->kf_p01 = 0.0;
    est->kf_p11 = 0.02;
    est->prev_dl0_l = 0.0;
    est->prev_dl0_r = 0.0;
    est->prev_dtheta_l = 0.0;
    est->prev_dtheta_r = 0.0;
    est->ddl0_l_filt = 0.0;
    est->ddl0_r_filt = 0.0;
    est->ddtheta_l_filt = 0.0;
    est->ddtheta_r_filt = 0.0;
    est->slip_detected = 0u;
}

static void update_contact_state(
    double fn_filt_n,
    double az_world_mps2,
    double l0_m,
    double dl0_mps,
    uint8_t* grounded,
    uint16_t* off_cnt,
    uint16_t* on_cnt
) {
    if (*grounded) {
        *on_cnt = 0u;
        /* Min-length gate (HNUST_Dust pattern): do not declare liftoff while sitting on bottom stop */
        if (fn_filt_n < SLR_EST_FN_OFF_N && l0_m >= 0.114) {
            if (*off_cnt < 60000u) {
                (*off_cnt)++;
            }
            if (*off_cnt >= SLR_EST_OFF_TICKS) {
                *grounded = 0u;
                *off_cnt = 0u;
            }
        } else {
            *off_cnt = 0u;
        }
    } else {
        *off_cnt = 0u;
        /* Composite fast touchdown: upward IMU impact OR leg compression-rate reversal (HNUST_Dust pattern) */
        if ((az_world_mps2 > 4.0 && fn_filt_n > 2.0) ||
            (dl0_mps < -0.35 && fn_filt_n > 3.0)) {
            *grounded = 1u;
            *on_cnt = 0u;
        } else if (fn_filt_n > SLR_EST_FN_ON_N) {
            if (*on_cnt < 60000u) {
                (*on_cnt)++;
            }
            if (*on_cnt >= SLR_EST_ON_TICKS) {
                *grounded = 1u;
                *on_cnt = 0u;
            }
        } else {
            *on_cnt = 0u;
        }
    }
}

/*
 * Damped least-squares (DLS) inversion of tau = J^T * [f0, tp]^T:
 *   [f0, tp]^T = (J * J^T + lambda * I)^(-1) * J * [tau_hip, tau_crank]^T
 * Returns 1 on success, 0 if kinematics invalid or near-zero determinant.
 */
static int dls_virtual_force_from_torque(
    const SlrLegKinematics* kin,
    double tau_hip_nm,
    double tau_crank_nm,
    double* out_f0_n,
    double* out_tp_nm
) {
    double j00, j01, j10, j11;
    double m00, m01, m11, det, inv_det;
    double b0, b1;

    if (kin == NULL || !kin->valid) {
        return 0;
    }
    j00 = kin->jac[0][0];
    j01 = kin->jac[0][1];
    j10 = kin->jac[1][0];
    j11 = kin->jac[1][1];

    m00 = j00 * j00 + j01 * j01 + SLR_EST_DLS_LAMBDA;
    m01 = j00 * j10 + j01 * j11;
    m11 = j10 * j10 + j11 * j11 + SLR_EST_DLS_LAMBDA;
    det = m00 * m11 - m01 * m01;
    if (det < 1e-12) {
        return 0;
    }

    b0 = j00 * tau_hip_nm + j01 * tau_crank_nm;
    b1 = j10 * tau_hip_nm + j11 * tau_crank_nm;
    inv_det = 1.0 / det;
    *out_f0_n = (m11 * b0 - m01 * b1) * inv_det;
    *out_tp_nm = (-m01 * b0 + m00 * b1) * inv_det;
    return 1;
}

void slr_estimator_update(
    SlrEstimatorState* est,
    double dt_s,
    double pitch_rad,
    double roll_rad,
    double dpitch_radps,
    const SlrSensorFrame* sensor,
    const SlrLegKinematics* kin_l,
    const SlrLegKinematics* kin_r,
    double prev_f0_l_n,
    double prev_tp_l_nm,
    double prev_f0_r_n,
    double prev_tp_r_nm
) {
    double cp, sp, cr, sr;
    double ax_b, ay_b, az_b;
    double ax_h, az_w;
    double theta_l, theta_r, dtheta_l, dtheta_r;
    double f0_l_use, tp_l_use, f0_r_use, tp_r_use;
    double p_l, p_r, ddot_zw_l, ddot_zw_r, fn_l_raw, fn_r_raw;
    double alpha_d, alpha_fn;
    double v_wheel_l, v_wheel_r, swing_vel_l, swing_vel_r, swing_vel_avg;
    double v_body_kin;

    if (est == NULL || sensor == NULL || kin_l == NULL || kin_r == NULL) {
        return;
    }
    if (dt_s <= 0.0) {
        dt_s = 0.001;
    }

    cp = cos(pitch_rad);
    sp = sin(pitch_rad);
    cr = cos(roll_rad);
    sr = sin(roll_rad);

    /* Compensate IMU lever-arm centripetal acceleration: a_hip = a_imu - w x (w x r_imu)
     * Base IMU position relative to hip axis per docs/conventions.md: (+0.05158, 0.0, +0.01542) m */
    {
        const double rx = 0.051580;
        const double rz = 0.015420;
        const double wx = sensor->imu_gyro[0];
        const double wy = sensor->imu_gyro[1];
        const double wz = sensor->imu_gyro[2];
        const double w_dot_r = wx * rx + wz * rz;
        const double w_sq = wx * wx + wy * wy + wz * wz;
        const double ac_x = wx * w_dot_r - w_sq * rx;
        const double ac_y = wy * w_dot_r;
        const double ac_z = wz * w_dot_r - w_sq * rz;
        ax_b = sensor->imu_acc[0] - ac_x;
        ay_b = sensor->imu_acc[1] - ac_y;
        az_b = sensor->imu_acc[2] - ac_z;
    }

    /* Rotate proper acceleration from base_link into yaw-aligned horizontal frame */
    ax_h = ax_b * cp + ay_b * sp * sr + az_b * sp * cr;
    az_w = -ax_b * sp + ay_b * cp * sr + az_b * cp * cr - SLR_EST_GRAVITY_MPS2;

    est->ax_horiz_mps2 = clamp_e(ax_h, -30.0, 30.0);
    est->az_world_mps2 = clamp_e(az_w, -30.0, 30.0);

    theta_l = kin_l->phi0_rad + pitch_rad;
    theta_r = kin_r->phi0_rad + pitch_rad;
    dtheta_l = kin_l->dphi0_radps + dpitch_radps;
    dtheta_r = kin_r->dphi0_radps + dpitch_radps;

    /* Filtered derivatives of dl0 and dtheta for wheel vertical acceleration compensation */
    alpha_d = dt_s / (0.012 + dt_s);
    if (!est->initialized) {
        est->ddl0_l_filt = 0.0;
        est->ddl0_r_filt = 0.0;
        est->ddtheta_l_filt = 0.0;
        est->ddtheta_r_filt = 0.0;
    } else {
        double raw_ddl0_l = clamp_e((kin_l->dl0_mps - est->prev_dl0_l) / dt_s, -60.0, 60.0);
        double raw_ddl0_r = clamp_e((kin_r->dl0_mps - est->prev_dl0_r) / dt_s, -60.0, 60.0);
        double raw_ddth_l = clamp_e((dtheta_l - est->prev_dtheta_l) / dt_s, -80.0, 80.0);
        double raw_ddth_r = clamp_e((dtheta_r - est->prev_dtheta_r) / dt_s, -80.0, 80.0);
        est->ddl0_l_filt += alpha_d * (raw_ddl0_l - est->ddl0_l_filt);
        est->ddl0_r_filt += alpha_d * (raw_ddl0_r - est->ddl0_r_filt);
        est->ddtheta_l_filt += alpha_d * (raw_ddth_l - est->ddtheta_l_filt);
        est->ddtheta_r_filt += alpha_d * (raw_ddth_r - est->ddtheta_r_filt);
    }
    est->prev_dl0_l = kin_l->dl0_mps;
    est->prev_dl0_r = kin_r->dl0_mps;
    est->prev_dtheta_l = dtheta_l;
    est->prev_dtheta_r = dtheta_r;

    /* Estimate virtual forces via DLS inversion of measured joint torques (fallback to VMC cmd) */
    f0_l_use = prev_f0_l_n;
    tp_l_use = prev_tp_l_nm;
    f0_r_use = prev_f0_r_n;
    tp_r_use = prev_tp_r_nm;
    if (sensor->joint_torque_valid) {
        double mf0, mtp;
        if (dls_virtual_force_from_torque(
                kin_l,
                sensor->joint_torque[SLR_ACT_LEFT_HIP],
                sensor->joint_torque[SLR_ACT_LEFT_CRANK],
                &mf0,
                &mtp)) {
            f0_l_use = mf0;
            tp_l_use = mtp;
        }
        if (dls_virtual_force_from_torque(
                kin_r,
                sensor->joint_torque[SLR_ACT_RIGHT_HIP],
                sensor->joint_torque[SLR_ACT_RIGHT_CRANK],
                &mf0,
                &mtp)) {
            f0_r_use = mf0;
            tp_r_use = mtp;
        }
    }

    if (kin_l->valid && kin_l->l0_m > 0.06) {
        p_l = f0_l_use * cos(theta_l) + (tp_l_use * sin(theta_l)) / kin_l->l0_m;
    } else {
        p_l = 0.0;
    }
    if (kin_r->valid && kin_r->l0_m > 0.06) {
        p_r = f0_r_use * cos(theta_r) + (tp_r_use * sin(theta_r)) / kin_r->l0_m;
    } else {
        p_r = 0.0;
    }

    /*
     * Exact wheel vertical acceleration from z_w = z_hip - l0 * cos(theta):
     * ddot_z_w = az_world - ddl0*cos(theta) + 2*dl0*dtheta*sin(theta)
     *            + l0*ddtheta*sin(theta) + l0*dtheta^2*cos(theta)
     */
    ddot_zw_l = est->az_world_mps2
        - est->ddl0_l_filt * cos(theta_l)
        + 2.0 * kin_l->dl0_mps * dtheta_l * sin(theta_l)
        + kin_l->l0_m * est->ddtheta_l_filt * sin(theta_l)
        + kin_l->l0_m * dtheta_l * dtheta_l * cos(theta_l);
    ddot_zw_r = est->az_world_mps2
        - est->ddl0_r_filt * cos(theta_r)
        + 2.0 * kin_r->dl0_mps * dtheta_r * sin(theta_r)
        + kin_r->l0_m * est->ddtheta_r_filt * sin(theta_r)
        + kin_r->l0_m * dtheta_r * dtheta_r * cos(theta_r);

    /* Include lower-leg CoM inertial contribution (0.46 * m_leg at 54% from wheel to hip) */
    double ddot_zp_l = 0.54 * est->az_world_mps2 + 0.46 * ddot_zw_l;
    double ddot_zp_r = 0.54 * est->az_world_mps2 + 0.46 * ddot_zw_r;
    fn_l_raw = p_l
        + SLR_EST_WHEEL_MASS_KG * (SLR_EST_GRAVITY_MPS2 + clamp_e(ddot_zw_l, -40.0, 40.0))
        + 0.46 * SLR_GEN_LEG_MASS_KG * (SLR_EST_GRAVITY_MPS2 + clamp_e(ddot_zp_l, -40.0, 40.0));
    fn_r_raw = p_r
        + SLR_EST_WHEEL_MASS_KG * (SLR_EST_GRAVITY_MPS2 + clamp_e(ddot_zw_r, -40.0, 40.0))
        + 0.46 * SLR_GEN_LEG_MASS_KG * (SLR_EST_GRAVITY_MPS2 + clamp_e(ddot_zp_r, -40.0, 40.0));

    /* First-order low-pass filter on Fn (tau = 0.010 s) */
    alpha_fn = dt_s / (0.010 + dt_s);
    if (!est->initialized) {
        est->fn_left_n = fn_l_raw;
        est->fn_right_n = fn_r_raw;
    } else {
        est->fn_left_n += alpha_fn * (fn_l_raw - est->fn_left_n);
        est->fn_right_n += alpha_fn * (fn_r_raw - est->fn_right_n);
    }

    update_contact_state(
        est->fn_left_n, est->az_world_mps2, kin_l->l0_m, kin_l->dl0_mps,
        &est->grounded_left, &est->off_cnt_left, &est->on_cnt_left
    );
    update_contact_state(
        est->fn_right_n, est->az_world_mps2, kin_r->l0_m, kin_r->dl0_mps,
        &est->grounded_right, &est->off_cnt_right, &est->on_cnt_right
    );
    est->airborne = (!est->grounded_left && !est->grounded_right) ? 1u : 0u;

    /*
     * Exact kinematic hip/body horizontal velocity matching IMU frame:
     *   v_wheel_i = R_w * (dq_wheel + dpitch + dq_hip + dq_knee)
     *   v_body_i  = v_wheel_i + dl0 * sin(theta) + l0 * dtheta * cos(theta)
     */
    v_wheel_l = SLR_EST_WHEEL_RADIUS_M * (
        sensor->joint_vel[SLR_ACT_LEFT_WHEEL] + dpitch_radps +
        sensor->joint_vel[SLR_ACT_LEFT_HIP] + kin_l->dq_knee_radps
    );
    v_wheel_r = SLR_EST_WHEEL_RADIUS_M * (
        sensor->joint_vel[SLR_ACT_RIGHT_WHEEL] + dpitch_radps +
        sensor->joint_vel[SLR_ACT_RIGHT_HIP] + kin_r->dq_knee_radps
    );
    swing_vel_l = kin_l->dl0_mps * sin(theta_l) + kin_l->l0_m * dtheta_l * cos(theta_l);
    swing_vel_r = kin_r->dl0_mps * sin(theta_r) + kin_r->l0_m * dtheta_r * cos(theta_r);
    swing_vel_avg = 0.5 * (swing_vel_l + swing_vel_r);

    /* Reject free-spinning airborne wheel in KF observation when only one wheel is grounded,
     * while keeping swing_vel_avg symmetric so vx_est_mps never step-jumps during rapid bump transitions. */
    if (est->grounded_left && !est->grounded_right) {
        v_body_kin = v_wheel_l + swing_vel_l;
    } else if (est->grounded_right && !est->grounded_left) {
        v_body_kin = v_wheel_r + swing_vel_r;
    } else {
        v_body_kin = 0.5 * (v_wheel_l + v_wheel_r) + swing_vel_avg;
    }

    if (!est->initialized) {
        est->vx_body_est_mps = v_body_kin;
        est->ax_bias_est_mps2 = 0.0;
        est->kf_p00 = 0.05;
        est->kf_p01 = 0.0;
        est->kf_p11 = 0.02;
        est->vx_est_mps = 0.5 * (v_wheel_l + v_wheel_r);
        est->slip_detected = 0u;
        est->initialized = 1u;
    } else {
        /* 2-state KF predict: x0 = v_body, x1 = a_bias */
        double v_pred = est->vx_body_est_mps + (est->ax_horiz_mps2 - est->ax_bias_est_mps2) * dt_s;
        double p00 = est->kf_p00 - 2.0 * dt_s * est->kf_p01 + dt_s * dt_s * est->kf_p11 + SLR_EST_KF_QV * dt_s;
        double p01 = est->kf_p01 - dt_s * est->kf_p11;
        double p11 = est->kf_p11 + SLR_EST_KF_QB * dt_s;

        double innov = v_body_kin - v_pred;
        double abs_innov = fabs(innov);
        double r_meas;
        if (est->grounded_left && est->grounded_right) {
            /* Dual-threshold hysteresis slip detector (enter > 0.45 m/s, exit < 0.25 m/s) */
            if (!est->slip_detected) {
                if (abs_innov > SLR_EST_SLIP_INNOV_MPS) {
                    est->slip_detected = 1u;
                }
            } else {
                if (abs_innov < 0.25) {
                    est->slip_detected = 0u;
                }
            }
            r_meas = est->slip_detected ? SLR_EST_KF_R_SLIP : SLR_EST_KF_R_GROUND;
        } else if (est->grounded_left || est->grounded_right) {
            est->slip_detected = 1u;
            r_meas = SLR_EST_KF_R_SINGLE;
        } else {
            est->slip_detected = 0u;
            r_meas = SLR_EST_KF_R_AIR;
        }

        /* 2-state KF update with H = [1, 0] */
        double s_inv = 1.0 / (p00 + r_meas);
        double k0 = p00 * s_inv;
        double k1 = p01 * s_inv;

        est->vx_body_est_mps = v_pred + k0 * innov;
        /* Freeze bias adaptation while airborne or slipping to prevent windup */
        if (est->grounded_left && est->grounded_right && !est->slip_detected) {
            est->ax_bias_est_mps2 = clamp_e(est->ax_bias_est_mps2 + k1 * innov, -0.80, 0.80);
        }

        est->kf_p00 = clamp_e((1.0 - k0) * p00, 1e-9, 10.0);
        est->kf_p01 = (1.0 - k0) * p01;
        est->kf_p11 = clamp_e(p11 - k1 * p01, 1e-9, 1.0);

        /* Convert body velocity estimate back to wheel-axle velocity for LQR */
        est->vx_est_mps = est->vx_body_est_mps - swing_vel_avg;
    }
}
