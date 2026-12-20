#include "slr_control/estimator.h"

#include <math.h>
#include <stddef.h>

static const double SLR_EST_WHEEL_RADIUS_M = 0.041997;
static const double SLR_EST_WHEEL_MASS_KG  = 0.169510;
static const double SLR_EST_GRAVITY_MPS2   = 9.81;

/* Hysteresis thresholds for single-leg normal force Fn [N] (nominal static ~20.3 N) */
static const double SLR_EST_FN_OFF_N       = 4.0;
static const double SLR_EST_FN_ON_N        = 8.0;
static const uint16_t SLR_EST_OFF_TICKS    = 10u; /* 10 ms at 1 kHz */
static const uint16_t SLR_EST_ON_TICKS     = 5u;  /*  5 ms at 1 kHz */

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
}

static void update_contact_state(
    double fn_filt_n,
    uint8_t* grounded,
    uint16_t* off_cnt,
    uint16_t* on_cnt
) {
    if (*grounded) {
        *on_cnt = 0u;
        if (fn_filt_n < SLR_EST_FN_OFF_N) {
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
        if (fn_filt_n > SLR_EST_FN_ON_N) {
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

void slr_estimator_update(
    SlrEstimatorState* est,
    double dt_s,
    double pitch_rad,
    double roll_rad,
    double dpitch_radps,
    const double imu_acc_base[3],
    double wheel_vel_l_radps,
    double wheel_vel_r_radps,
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
    double v_kin;
    double alpha_v;
    double theta_l, theta_r;
    double p_l, p_r, fn_l_raw, fn_r_raw;
    double alpha_fn;

    if (est == NULL || imu_acc_base == NULL || kin_l == NULL || kin_r == NULL) {
        return;
    }
    if (dt_s <= 0.0) {
        dt_s = 0.001;
    }

    cp = cos(pitch_rad);
    sp = sin(pitch_rad);
    cr = cos(roll_rad);
    sr = sin(roll_rad);

    ax_b = imu_acc_base[0];
    ay_b = imu_acc_base[1];
    az_b = imu_acc_base[2];

    /*
     * Rotate proper acceleration from base_link into yaw-aligned horizontal frame
     * using R_y(pitch) * R_x(roll). At rest, imu_acc_base = [0, 0, +g], giving
     * ax_h = 0 and az_w = 0.
     */
    ax_h = ax_b * cp + ay_b * sp * sr + az_b * sp * cr;
    az_w = -ax_b * sp + ay_b * cp * sr + az_b * cp * cr - SLR_EST_GRAVITY_MPS2;

    est->ax_horiz_mps2 = clamp_e(ax_h, -30.0, 30.0);
    est->az_world_mps2 = clamp_e(az_w, -30.0, 30.0);

    /* Normal ground-reaction force estimation from previous VMC virtual forces */
    theta_l = kin_l->phi0_rad + pitch_rad;
    theta_r = kin_r->phi0_rad + pitch_rad;

    if (kin_l->valid && kin_l->l0_m > 0.06) {
        p_l = prev_f0_l_n * cos(theta_l) + (prev_tp_l_nm * sin(theta_l)) / kin_l->l0_m;
    } else {
        p_l = 0.0;
    }
    if (kin_r->valid && kin_r->l0_m > 0.06) {
        p_r = prev_f0_r_n * cos(theta_r) + (prev_tp_r_nm * sin(theta_r)) / kin_r->l0_m;
    } else {
        p_r = 0.0;
    }

    fn_l_raw = p_l + SLR_EST_WHEEL_MASS_KG * (SLR_EST_GRAVITY_MPS2 + est->az_world_mps2);
    fn_r_raw = p_r + SLR_EST_WHEEL_MASS_KG * (SLR_EST_GRAVITY_MPS2 + est->az_world_mps2);

    /* First-order low-pass filter on Fn (tau = 0.010 s) */
    alpha_fn = dt_s / (0.010 + dt_s);
    if (!est->initialized) {
        est->fn_left_n = fn_l_raw;
        est->fn_right_n = fn_r_raw;
    } else {
        est->fn_left_n += alpha_fn * (fn_l_raw - est->fn_left_n);
        est->fn_right_n += alpha_fn * (fn_r_raw - est->fn_right_n);
    }

    update_contact_state(est->fn_left_n, &est->grounded_left, &est->off_cnt_left, &est->on_cnt_left);
    update_contact_state(est->fn_right_n, &est->grounded_right, &est->off_cnt_right, &est->on_cnt_right);
    est->airborne = (!est->grounded_left && !est->grounded_right) ? 1u : 0u;

    /* Wheel-axle horizontal velocity from encoders + FK + IMU pitch rate */
    v_kin = SLR_EST_WHEEL_RADIUS_M * 0.5 * (
        wheel_vel_l_radps + wheel_vel_r_radps +
        2.0 * dpitch_radps + kin_l->dphi0_radps + kin_r->dphi0_radps
    );

    if (!est->initialized) {
        est->vx_est_mps = v_kin;
        est->initialized = 1u;
    } else {
        /* Predict with horizontal IMU acceleration, fuse with kinematic wheel speed */
        double vx_pred = est->vx_est_mps + est->ax_horiz_mps2 * dt_s;
        if (est->grounded_left && est->grounded_right) {
            alpha_v = 0.04;
        } else if (est->grounded_left || est->grounded_right) {
            alpha_v = 0.015;
        } else {
            alpha_v = 0.004;
        }
        est->vx_est_mps = (1.0 - alpha_v) * vx_pred + alpha_v * v_kin;
    }
}
