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
    const double y_meas[6],
    double u_wheel_prev_nm,
    double u_hip_prev_nm
) {
    int i, j;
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

    for (i = 0; i < 6; ++i) {
        innov[i] = y_meas[i] - leso->z[i];
    }

    for (i = 0; i < 8; ++i) {
        double acc = 0.0;
        for (j = 0; j < 8; ++j) {
            acc += SLR_LESO_AE[i][j] * leso->z[j];
        }
        acc += SLR_LESO_BE[i][0] * leso->u_prev[0] + SLR_LESO_BE[i][1] * leso->u_prev[1];
        for (j = 0; j < 6; ++j) {
            acc += SLR_LESO_L[i][j] * innov[j];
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
