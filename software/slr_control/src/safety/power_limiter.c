#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"

#include <math.h>
#include <stddef.h>

static double solve_power_scale(double a_quad, double b_lin, double budget_w) {
    if (budget_w <= 0.0) {
        return 0.0;
    }
    if (a_quad <= 1e-12) {
        if (b_lin <= 1e-12) {
            return 1.0;
        }
        return slr_clamp(budget_w / b_lin, 0.0, 1.0);
    }
    double disc = b_lin * b_lin + 4.0 * a_quad * budget_w;
    if (disc <= 0.0) {
        return 0.0;
    }
    double s = (-b_lin + sqrt(disc)) / (2.0 * a_quad);
    return slr_clamp(s, 0.0, 1.0);
}

static double estimate_motor_power(
    double tau_nm,
    double dq_radps,
    double k1,
    double k2,
    double* out_a_quad,
    double* out_b_lin,
    double* out_k2_loss
) {
    double p_mech = tau_nm * dq_radps;
    if (p_mech < 0.0) {
        /* Conservative: do not credit regenerative braking into available power budget */
        p_mech = 0.0;
    }
    double a = k1 * tau_nm * tau_nm;
    double c = k2 * dq_radps * dq_radps;
    if (out_a_quad != NULL) *out_a_quad = a;
    if (out_b_lin != NULL) *out_b_lin = p_mech;
    if (out_k2_loss != NULL) *out_k2_loss = c;
    return p_mech + a + c;
}

/*
 * Balance-prioritized 2-stage chassis power limiter (covers 6 chassis motors):
 *   Stage 1: Scale wheel drive torques first so leg support & LQR hip balance remain intact.
 *   Stage 2: If still over budget after wheels reach 0, scale hip/crank torques down to a
 *            safe floor (SLR_PWR_JOINT_MIN_SCALE) to prevent instant leg collapse.
 */
void slr_power_limit_apply(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    double power_limit_w,
    double torque_nm[SLR_ACT_COUNT]
) {
    static const int WHEEL_IDX[2] = { SLR_ACT_LEFT_WHEEL, SLR_ACT_RIGHT_WHEEL };
    static const int JOINT_IDX[4] = {
        SLR_ACT_LEFT_HIP, SLR_ACT_LEFT_CRANK,
        SLR_ACT_RIGHT_HIP, SLR_ACT_RIGHT_CRANK
    };

    int k;
    double a_w = 0.0, b_w = 0.0, c_w = 0.0;
    double a_j = 0.0, b_j = 0.0, c_j = 0.0;

    if (state == NULL || sensor == NULL || torque_nm == NULL) {
        return;
    }

    for (k = 0; k < 2; ++k) {
        int idx = WHEEL_IDX[k];
        double a, b, c;
        estimate_motor_power(
            torque_nm[idx], sensor->joint_vel[idx],
            SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
            &a, &b, &c
        );
        a_w += a;
        b_w += b;
        c_w += c;
    }

    for (k = 0; k < 4; ++k) {
        int idx = JOINT_IDX[k];
        double a, b, c;
        estimate_motor_power(
            torque_nm[idx], sensor->joint_vel[idx],
            SLR_PWR_K1_HIP_W_PER_NM2, SLR_PWR_K2_HIP_W_PER_RADS2,
            &a, &b, &c
        );
        a_j += a;
        b_j += b;
        c_j += c;
    }

    double p_wheels = a_w + b_w + c_w;
    double p_joints = a_j + b_j + c_j;
    double p_total = SLR_PWR_STATIC_W + p_wheels + p_joints;

    if (power_limit_w <= 0.0 || p_total <= power_limit_w) {
        state->est_chassis_power_w = p_total;
        state->power_scale = 1.0;
        return;
    }

    /* Stage 1: Shed wheel power first to preserve hip/crank balance & support */
    double budget_w = power_limit_w - (SLR_PWR_STATIC_W + p_joints + c_w);
    double s_w = 1.0;
    double s_j = 1.0;
    if (budget_w >= 0.0) {
        s_w = solve_power_scale(a_w, b_w, budget_w);
        for (k = 0; k < 2; ++k) {
            torque_nm[WHEEL_IDX[k]] *= s_w;
        }
    } else {
        /* Stage 2: Wheels shed to 0; analytically scale hip/crank torques with collapse floor */
        s_w = 0.0;
        for (k = 0; k < 2; ++k) {
            torque_nm[WHEEL_IDX[k]] = 0.0;
        }
        double budget_j = power_limit_w - (SLR_PWR_STATIC_W + c_w + c_j);
        s_j = solve_power_scale(a_j, b_j, budget_j);
        if (s_j < SLR_PWR_JOINT_MIN_SCALE) {
            s_j = SLR_PWR_JOINT_MIN_SCALE;
        }
        for (k = 0; k < 4; ++k) {
            torque_nm[JOINT_IDX[k]] *= s_j;
        }
    }

    /* Recompute post-limit estimated chassis power */
    double p_post = SLR_PWR_STATIC_W;
    for (k = 0; k < 2; ++k) {
        int idx = WHEEL_IDX[k];
        p_post += estimate_motor_power(
            torque_nm[idx], sensor->joint_vel[idx],
            SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
            NULL, NULL, NULL
        );
    }
    for (k = 0; k < 4; ++k) {
        int idx = JOINT_IDX[k];
        p_post += estimate_motor_power(
            torque_nm[idx], sensor->joint_vel[idx],
            SLR_PWR_K1_HIP_W_PER_NM2, SLR_PWR_K2_HIP_W_PER_RADS2,
            NULL, NULL, NULL
        );
    }

    state->est_chassis_power_w = p_post;
    state->power_scale = s_w * s_j;
}
