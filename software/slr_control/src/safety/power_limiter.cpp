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

static double wheel_pair_power(
    double tau_l,
    double tau_r,
    double dq_l,
    double dq_r
) {
    return estimate_motor_power(
               tau_l, dq_l, SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
               NULL, NULL, NULL) +
           estimate_motor_power(
               tau_r, dq_r, SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
               NULL, NULL, NULL);
}

/*
 * Balance-prioritized 3-stage chassis power limiter (covers 6 chassis motors):
 *   Stage 1A: Preserve 100% of common-mode inverted-pendulum balance wheel torque
 *             tau_com = 0.5*(tau_l + tau_r), shedding differential yaw wheel torque
 *             tau_diff = 0.5*(tau_r - tau_l) first via exact bisection on s_diff in [0, 1].
 *   Stage 1B: If still over budget with tau_diff = 0, analytically scale tau_com.
 *   Stage 2 : If still over budget after wheels reach 0, scale hip/crank torques down
 *             to a safe collapse floor (SLR_PWR_JOINT_MIN_SCALE).
 * Also integrates a 60 J virtual referee energy buffer for real-hardware energy-loop readiness.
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
        if (power_limit_w > 0.0) {
            state->energy_buffer_j = slr_clamp(
                state->energy_buffer_j + (power_limit_w - p_total) * state->dt_s, 0.0, 60.0
            );
        }
        return;
    }

    double tau_l = torque_nm[SLR_ACT_LEFT_WHEEL];
    double tau_r = torque_nm[SLR_ACT_RIGHT_WHEEL];
    double dq_l = sensor->joint_vel[SLR_ACT_LEFT_WHEEL];
    double dq_r = sensor->joint_vel[SLR_ACT_RIGHT_WHEEL];
    double tau_com = 0.5 * (tau_l + tau_r);
    double tau_diff = 0.5 * (tau_r - tau_l);

    double wheel_budget_total_w = power_limit_w - (SLR_PWR_STATIC_W + p_joints);
    double s_w = 1.0;
    double s_j = 1.0;

    if (wheel_budget_total_w >= c_w) {
        /* Stage 1A: Check whether common-mode balance torque alone fits inside the wheel budget */
        double p_com_only = wheel_pair_power(tau_com, tau_com, dq_l, dq_r);
        if (p_com_only <= wheel_budget_total_w && fabs(tau_diff) > 1e-6) {
            /* Exact 10-step deterministic bisection on differential yaw scale s_diff in [0, 1] */
            double lo = 0.0;
            double hi = 1.0;
            for (k = 0; k < 10; ++k) {
                double mid = 0.5 * (lo + hi);
                double p_mid = wheel_pair_power(
                    tau_com - mid * tau_diff, tau_com + mid * tau_diff, dq_l, dq_r
                );
                if (p_mid <= wheel_budget_total_w) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            torque_nm[SLR_ACT_LEFT_WHEEL] = tau_com - lo * tau_diff;
            torque_nm[SLR_ACT_RIGHT_WHEEL] = tau_com + lo * tau_diff;
            s_w = 0.5 + 0.5 * lo;
        } else {
            /* Stage 1B: Shed differential torque to 0 and analytically scale common-mode wheel torque */
            double a_c = 0.0, b_c = 0.0, c_c = 0.0;
            double a1, b1, c1, a2, b2, c2;
            estimate_motor_power(
                tau_com, dq_l, SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
                &a1, &b1, &c1
            );
            estimate_motor_power(
                tau_com, dq_r, SLR_PWR_K1_WHEEL_W_PER_NM2, SLR_PWR_K2_WHEEL_W_PER_RADS2,
                &a2, &b2, &c2
            );
            a_c = a1 + a2;
            b_c = b1 + b2;
            c_c = c1 + c2;
            s_w = solve_power_scale(a_c, b_c, wheel_budget_total_w - c_c);
            torque_nm[SLR_ACT_LEFT_WHEEL] = tau_com * s_w;
            torque_nm[SLR_ACT_RIGHT_WHEEL] = tau_com * s_w;
        }
    } else {
        /* Stage 2: Wheels shed to 0; analytically scale hip/crank torques with collapse floor */
        s_w = 0.0;
        torque_nm[SLR_ACT_LEFT_WHEEL] = 0.0;
        torque_nm[SLR_ACT_RIGHT_WHEEL] = 0.0;
        double budget_j = power_limit_w - (SLR_PWR_STATIC_W + c_w + c_j);
        s_j = solve_power_scale(a_j, b_j, budget_j);
        if (s_j < SLR_PWR_JOINT_MIN_SCALE) {
            s_j = SLR_PWR_JOINT_MIN_SCALE;
        }
        for (k = 0; k < 4; ++k) {
            torque_nm[JOINT_IDX[k]] *= s_j;
        }
    }

    /* Recompute post-limit estimated chassis power and update 60 J virtual energy buffer */
    double p_post = SLR_PWR_STATIC_W + wheel_pair_power(
        torque_nm[SLR_ACT_LEFT_WHEEL], torque_nm[SLR_ACT_RIGHT_WHEEL], dq_l, dq_r
    );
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
    state->energy_buffer_j = slr_clamp(
        state->energy_buffer_j + (power_limit_w - p_post) * state->dt_s, 0.0, 60.0
    );
}
