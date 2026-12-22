#include "slr_control/lqr.h"
#include "generated/slr_lqr_gains_gen.h"

#include <cmath>
#include <cstddef>

static const double SLR_LQR_PI     = 3.14159265358979323846;
static const double SLR_LQR_TWO_PI = 6.28318530717958647692;

static double clamp_d(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

double slr_wrap_pi(double ang_rad) {
    if (!std::isfinite(ang_rad)) return 0.0;
    return std::remainder(ang_rad, SLR_LQR_TWO_PI);
}

void slr_quat_wxyz_to_euler_zyx(
    const double q[4],
    double* out_yaw_rad,
    double* out_pitch_rad,
    double* out_roll_rad
) {
    double w, x, y, z;
    double norm;
    double sinr_cosp, cosr_cosp, sinp, siny_cosp, cosy_cosp;

    if (q == NULL) return;
    w = q[0];
    x = q[1];
    y = q[2];
    z = q[3];
    norm = sqrt(w * w + x * x + y * y + z * z);
    if (norm > 1e-9) {
        double inv = 1.0 / norm;
        w *= inv;
        x *= inv;
        y *= inv;
        z *= inv;
    }

    sinr_cosp = 2.0 * (w * x + y * z);
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    if (out_roll_rad != NULL) {
        *out_roll_rad = atan2(sinr_cosp, cosr_cosp);
    }

    sinp = clamp_d(2.0 * (w * y - z * x), -1.0, 1.0);
    if (out_pitch_rad != NULL) {
        *out_pitch_rad = asin(sinp);
    }

    siny_cosp = 2.0 * (w * z + x * y);
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    if (out_yaw_rad != NULL) {
        *out_yaw_rad = atan2(siny_cosp, cosy_cosp);
    }
}

void slr_lqr_eval_gain(double l0_m, double out_k[2][6]) {
    int r, c;
    double l_clamped = clamp_d(l0_m, SLR_GEN_LQR_L0_MIN_M, SLR_GEN_LQR_L0_MAX_M);
    if (out_k == NULL) return;

    for (r = 0; r < 2; ++r) {
        for (c = 0; c < 6; ++c) {
            /* Horner evaluation: c0 + L0 * (c1 + L0 * (c2 + L0 * c3)) */
            out_k[r][c] =
                SLR_LQR_POLY[r][c][0] +
                l_clamped * (
                    SLR_LQR_POLY[r][c][1] +
                    l_clamped * (
                        SLR_LQR_POLY[r][c][2] +
                        l_clamped * SLR_LQR_POLY[r][c][3]
                    )
                );
        }
    }
}

void slr_lqr_compute(
    double l0_m,
    const double state_err[6],
    double* out_t_wheel_nm,
    double* out_tp_hip_nm
) {
    double k[2][6];
    double u0 = 0.0;
    double u1 = 0.0;
    int c;

    if (out_t_wheel_nm == NULL || out_tp_hip_nm == NULL) return;
    if (state_err == NULL) {
        *out_t_wheel_nm = 0.0;
        *out_tp_hip_nm = 0.0;
        return;
    }

    slr_lqr_eval_gain(l0_m, k);
    for (c = 0; c < 6; ++c) {
        u0 -= k[0][c] * state_err[c];
        u1 -= k[1][c] * state_err[c];
    }
    *out_t_wheel_nm = u0;
    *out_tp_hip_nm = u1;
}

void slr_lqr_compute_recovery(
    const double state_err[6],
    double* out_t_wheel_nm,
    double* out_tp_hip_nm
) {
    double u0 = 0.0;
    double u1 = 0.0;
    int c;

    if (out_t_wheel_nm == NULL || out_tp_hip_nm == NULL) return;
    if (state_err == NULL) {
        *out_t_wheel_nm = 0.0;
        *out_tp_hip_nm = 0.0;
        return;
    }

    for (c = 0; c < 6; ++c) {
        u0 -= SLR_LQR_REC_K[0][c] * state_err[c];
        u1 -= SLR_LQR_REC_K[1][c] * state_err[c];
    }
    *out_t_wheel_nm = u0;
    *out_tp_hip_nm = u1;
}

void slr_lqr10_eval_gain(
    double l0_l_m,
    double l0_r_m,
    double out_k[4][10]
) {
    int r, c, k;
    double ll, lr, ll2, lr2, llr;
    double basis[10];

    if (out_k == NULL) return;
    ll = clamp_d(l0_l_m, SLR_GEN_LQR_L0_MIN_M, SLR_GEN_LQR_L0_MAX_M);
    lr = clamp_d(l0_r_m, SLR_GEN_LQR_L0_MIN_M, SLR_GEN_LQR_L0_MAX_M);
    ll2 = ll * ll;
    lr2 = lr * lr;
    llr = ll * lr;

    basis[0] = 1.0;
    basis[1] = ll;
    basis[2] = lr;
    basis[3] = ll2;
    basis[4] = llr;
    basis[5] = lr2;
    basis[6] = ll2 * ll;
    basis[7] = ll2 * lr;
    basis[8] = ll * lr2;
    basis[9] = lr2 * lr;

    for (r = 0; r < 4; ++r) {
        for (c = 0; c < 10; ++c) {
            double acc = 0.0;
            for (k = 0; k < 10; ++k) {
                acc += SLR_LQR10_POLY[r][c][k] * basis[k];
            }
            out_k[r][c] = acc;
        }
    }
}

void slr_lqr10_compute(
    double l0_l_m,
    double l0_r_m,
    const double state_err[10],
    double out_u[4]
) {
    double k_mat[4][10];
    int r, c;

    if (out_u == NULL) return;
    if (state_err == NULL) {
        for (r = 0; r < 4; ++r) {
            out_u[r] = 0.0;
        }
        return;
    }

    slr_lqr10_eval_gain(l0_l_m, l0_r_m, k_mat);
    for (r = 0; r < 4; ++r) {
        double acc = 0.0;
        for (c = 0; c < 10; ++c) {
            acc -= k_mat[r][c] * state_err[c];
        }
        out_u[r] = acc;
    }
}
