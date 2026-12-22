#define SLR_USE_LESO_ONLY
#include "generated/slr_lqr_gains_gen.h"
#include "internal/slr_math.h"
#include "internal/slr_subctrls.h"

#include <stddef.h>

static const double SLR_LESO_DW_CLAMP_NM = 0.55;
static const double SLR_LESO_DP_CLAMP_NM = 1.20;

void slr_leso_reset(SlrLesoState* leso) {
    int i;
    if (leso == NULL) return;
    for (i = 0; i < 8; ++i) {
        leso->z[i] = 0.0;
    }
    leso->u_prev[0] = 0.0;
    leso->u_prev[1] = 0.0;
    leso->d_wheel_filt_nm = 0.0;
    leso->d_hip_filt_nm = 0.0;
    leso->initialized = 0u;
}

void slr_leso_decay(SlrLesoState* leso) {
    if (leso == NULL) return;
    leso->z[6] *= 0.985;
    leso->z[7] *= 0.985;
    leso->d_wheel_filt_nm *= 0.985;
    leso->d_hip_filt_nm *= 0.985;
    leso->initialized = 0u;
}

void slr_leso_update(
    SlrLesoState* leso,
    double dt_s,
    double l0_m,
    const double y_meas[6],
    double u_wheel_prev_nm,
    double u_hip_prev_nm
) {
    int i, j;
    int idx = 0;
    double w = 0.0;
    double w0, w1;
    double innov[6];
    double z_next[8];
    double alpha;

    if (leso == NULL || y_meas == NULL) return;
    if (dt_s <= 0.0) dt_s = 0.001;

    if (!leso->initialized) {
        for (i = 0; i < 6; ++i) {
            leso->z[i] = y_meas[i];
        }
        leso->z[6] = leso->d_wheel_filt_nm;
        leso->z[7] = leso->d_hip_filt_nm;
        leso->u_prev[0] = u_wheel_prev_nm;
        leso->u_prev[1] = u_hip_prev_nm;
        leso->initialized = 1u;
        return;
    }

    /* Piecewise-linear interpolation across 3 leg-length nodes */
    if (l0_m <= SLR_LESO_L0_NODES[0]) {
        idx = 0;
        w = 0.0;
    } else if (l0_m >= SLR_LESO_L0_NODES[SLR_GEN_LESO_N_NODES - 1]) {
        idx = SLR_GEN_LESO_N_NODES - 2;
        w = 1.0;
    } else {
        for (i = 0; i < SLR_GEN_LESO_N_NODES - 1; ++i) {
            if (l0_m <= SLR_LESO_L0_NODES[i + 1]) {
                idx = i;
                double span = SLR_LESO_L0_NODES[i + 1] - SLR_LESO_L0_NODES[i];
                w = (span > 1e-6) ? ((l0_m - SLR_LESO_L0_NODES[i]) / span) : 0.0;
                break;
            }
        }
    }
    w0 = 1.0 - w;
    w1 = w;

    for (i = 0; i < 6; ++i) {
        innov[i] = y_meas[i] - leso->z[i];
    }

    for (i = 0; i < 8; ++i) {
        double acc = 0.0;
        for (j = 0; j < 8; ++j) {
            double ae_ij = w0 * SLR_LESO_AE_GRID[idx][i][j] + w1 * SLR_LESO_AE_GRID[idx + 1][i][j];
            acc += ae_ij * leso->z[j];
        }
        double be_i0 = w0 * SLR_LESO_BE_GRID[idx][i][0] + w1 * SLR_LESO_BE_GRID[idx + 1][i][0];
        double be_i1 = w0 * SLR_LESO_BE_GRID[idx][i][1] + w1 * SLR_LESO_BE_GRID[idx + 1][i][1];
        acc += be_i0 * leso->u_prev[0] + be_i1 * leso->u_prev[1];
        for (j = 0; j < 6; ++j) {
            double l_ij = w0 * SLR_LESO_L_GRID[idx][i][j] + w1 * SLR_LESO_L_GRID[idx + 1][i][j];
            acc += l_ij * innov[j];
        }
        z_next[i] = acc;
    }

    for (i = 0; i < 6; ++i) {
        leso->z[i] = z_next[i];
    }
    leso->z[6] = slr_clamp(z_next[6], -SLR_LESO_DW_CLAMP_NM, SLR_LESO_DW_CLAMP_NM);
    leso->z[7] = slr_clamp(z_next[7], -SLR_LESO_DP_CLAMP_NM, SLR_LESO_DP_CLAMP_NM);
    leso->u_prev[0] = u_wheel_prev_nm;
    leso->u_prev[1] = u_hip_prev_nm;

    /* Gentle low-pass filter (tau = 0.025 s) on disturbance feedforward */
    alpha = dt_s / (0.025 + dt_s);
    leso->d_wheel_filt_nm += alpha * (leso->z[6] - leso->d_wheel_filt_nm);
    leso->d_hip_filt_nm += alpha * (leso->z[7] - leso->d_hip_filt_nm);
}
