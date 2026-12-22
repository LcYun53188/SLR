#include "slr_control/kinematics.h"
#include "generated/slr_robot_params_gen.h"

#include <math.h>
#include <stddef.h>

/*
 * Exact sagittal (X-Z) geometry relative to hip pivot O, imported from
 * auto-generated slr_robot_params_gen.h (single source of truth).
 */
static const double SLR_P_LEV0_X = SLR_GEN_P_LEV0_X;
static const double SLR_P_LEV0_Z = SLR_GEN_P_LEV0_Z;

static const double SLR_P_LS0_X  = SLR_GEN_P_LS0_X;
static const double SLR_P_LS0_Z  = SLR_GEN_P_LS0_Z;

static const double SLR_E1_0_X   = SLR_GEN_E1_0_X;
static const double SLR_E1_0_Z   = SLR_GEN_E1_0_Z;

static const double SLR_R_OK_X   = SLR_GEN_R_OK_X;
static const double SLR_R_OK_Z   = SLR_GEN_R_OK_Z;

static const double SLR_R_KW_X   = SLR_GEN_R_KW_X;
static const double SLR_R_KW_Z   = SLR_GEN_R_KW_Z;

static const double SLR_PI       = 3.14159265358979323846;
static const double SLR_TWO_PI   = 6.28318530717958647692;

static void rot_y_2d(double x, double z, double th, double* ox, double* oz) {
    double c = cos(th);
    double s = sin(th);
    *ox =  x * c + z * s;
    *oz = -x * s + z * c;
}

static double wrap_pi(double ang) {
    while (ang > SLR_PI) {
        ang -= SLR_TWO_PI;
    }
    while (ang < -SLR_PI) {
        ang += SLR_TWO_PI;
    }
    return ang;
}

void slr_leg_fk(
    double theta_hip_rad,
    double theta_crank_rad,
    double dtheta_hip_radps,
    double dtheta_crank_radps,
    SlrLegKinematics* out
) {
    if (out == NULL) return;

    out->wheel_x_m = 0.0;
    out->wheel_z_m = 0.0;
    out->l0_m = 0.0;
    out->phi0_rad = 0.0;
    out->dl0_mps = 0.0;
    out->dphi0_radps = 0.0;
    out->q_knee_rad = 0.0;
    out->dq_knee_radps = 0.0;
    out->jac[0][0] = 0.0;
    out->jac[0][1] = 0.0;
    out->jac[1][0] = 0.0;
    out->jac[1][1] = 0.0;
    out->valid = 0u;

    if (!isfinite(theta_hip_rad) || !isfinite(theta_crank_rad) ||
        !isfinite(dtheta_hip_radps) || !isfinite(dtheta_crank_radps)) {
        return;
    }

    /* Loop 1 link lengths at home */
    const double r_le0_x = SLR_E1_0_X - SLR_P_LEV0_X;
    const double r_le0_z = SLR_E1_0_Z - SLR_P_LEV0_Z;
    const double r2_sq = r_le0_x * r_le0_x + r_le0_z * r_le0_z;
    const double r2 = sqrt(r2_sq);
    const double ang_le0 = atan2(r_le0_z, r_le0_x);

    const double r_lse0_x = SLR_E1_0_X - SLR_P_LS0_X;
    const double r_lse0_z = SLR_E1_0_Z - SLR_P_LS0_Z;
    const double r2b_sq = r_lse0_x * r_lse0_x + r_lse0_z * r_lse0_z;

    /* Transform P_ls into thigh frame by relative angle delta = theta_crank - theta_hip */
    const double delta = theta_crank_rad - theta_hip_rad;
    double p_ls_x, p_ls_z;
    rot_y_2d(SLR_P_LS0_X, SLR_P_LS0_Z, delta, &p_ls_x, &p_ls_z);

    /* Derivative of p_ls wrt delta: d/dth (x c + z s, -x s + z c) = (z', -x') */
    const double dp_ls_x =  p_ls_z;
    const double dp_ls_z = -p_ls_x;

    const double ux = p_ls_x - SLR_P_LEV0_X;
    const double uz = p_ls_z - SLR_P_LEV0_Z;
    const double d_sq = ux * ux + uz * uz;
    const double d = sqrt(d_sq);

    if (d < 1e-6) {
        return;
    }

    /* Circle-circle intersection for E1 in thigh frame */
    const double a = (r2_sq - r2b_sq + d_sq) / (2.0 * d);
    const double h_sq = r2_sq - a * a;
    if (h_sq <= 1e-10 || fabs(a) >= 0.985 * r2) {
        return;
    }
    const double h = sqrt(h_sq);

    const double inv_d = 1.0 / d;
    const double uhat_x = ux * inv_d;
    const double uhat_z = uz * inv_d;
    /* Downward-pointing unit perpendicular (-Z branch) */
    const double perp_x =  uhat_z;
    const double perp_z = -uhat_x;

    /* Vector v_le = E1 - P_lev0 */
    const double vle_x = a * uhat_x + h * perp_x;
    const double vle_z = a * uhat_z + h * perp_z;
    const double vle_sq = vle_x * vle_x + vle_z * vle_z;
    if (vle_sq < 1e-10) {
        return;
    }

    /* Loop 2 is an exact parallelogram => q_knee === q_lever */
    const double ang_le = atan2(vle_z, vle_x);
    const double q_knee = wrap_pi(ang_le0 - ang_le);

    /* Analytical derivative k_q = dq_knee / d(delta) */
    const double dd = uhat_x * dp_ls_x + uhat_z * dp_ls_z;
    const double duhat_x = (dp_ls_x - dd * uhat_x) * inv_d;
    const double duhat_z = (dp_ls_z - dd * uhat_z) * inv_d;
    const double dperp_x =  duhat_z;
    const double dperp_z = -duhat_x;

    const double da = (1.0 - a * inv_d) * dd;
    const double dh = -(a / h) * da;

    const double dvle_x = da * uhat_x + a * duhat_x + dh * perp_x + h * dperp_x;
    const double dvle_z = da * uhat_z + a * duhat_z + dh * perp_z + h * dperp_z;

    const double k_q = -(vle_x * dvle_z - vle_z * dvle_x) / vle_sq;

    /* Wheel center W = R_y(th1)*r_OK + R_y(th1 + q_knee)*r_KW */
    double v1_x, v1_z, v2_x, v2_z;
    rot_y_2d(SLR_R_OK_X, SLR_R_OK_Z, theta_hip_rad, &v1_x, &v1_z);
    rot_y_2d(SLR_R_KW_X, SLR_R_KW_Z, theta_hip_rad + q_knee, &v2_x, &v2_z);

    const double wx = v1_x + v2_x;
    const double wz = v1_z + v2_z;
    const double l0_sq = wx * wx + wz * wz;
    const double l0 = sqrt(l0_sq);
    if (l0 < 0.05) {
        return;
    }

    const double phi0 = atan2(-wx, -wz);

    /* Partial derivatives dW / d(theta_hip, theta_crank) */
    const double dwx_dth1 =  v1_z + (1.0 - k_q) * v2_z;
    const double dwz_dth1 = -v1_x - (1.0 - k_q) * v2_x;
    const double dwx_dth2 =  k_q * v2_z;
    const double dwz_dth2 = -k_q * v2_x;

    /* Jacobian d(l0, phi0) / d(theta_hip, theta_crank) */
    const double inv_l0 = 1.0 / l0;
    const double inv_l0_sq = 1.0 / l0_sq;

    const double dl0_dwx =  wx * inv_l0;
    const double dl0_dwz =  wz * inv_l0;
    const double dphi_dwx =  wz * inv_l0_sq;
    const double dphi_dwz = -wx * inv_l0_sq;

    const double j00 = dl0_dwx * dwx_dth1 + dl0_dwz * dwz_dth1;
    const double j01 = dl0_dwx * dwx_dth2 + dl0_dwz * dwz_dth2;
    const double j10 = dphi_dwx * dwx_dth1 + dphi_dwz * dwz_dth1;
    const double j11 = dphi_dwx * dwx_dth2 + dphi_dwz * dwz_dth2;

    out->wheel_x_m = wx;
    out->wheel_z_m = wz;
    out->l0_m = l0;
    out->phi0_rad = phi0;
    out->q_knee_rad = q_knee;
    out->dq_knee_radps = k_q * (dtheta_crank_radps - dtheta_hip_radps);
    out->jac[0][0] = j00;
    out->jac[0][1] = j01;
    out->jac[1][0] = j10;
    out->jac[1][1] = j11;
    out->dl0_mps = j00 * dtheta_hip_radps + j01 * dtheta_crank_radps;
    out->dphi0_radps = j10 * dtheta_hip_radps + j11 * dtheta_crank_radps;
    out->valid = 1u;
}

void slr_leg_vmc(
    const SlrLegKinematics* kin,
    double f0_n,
    double tp_nm,
    double* out_tau_hip_nm,
    double* out_tau_crank_nm
) {
    if (out_tau_hip_nm == NULL || out_tau_crank_nm == NULL) return;
    if (kin == NULL || !kin->valid || !isfinite(f0_n) || !isfinite(tp_nm)) {
        *out_tau_hip_nm = 0.0;
        *out_tau_crank_nm = 0.0;
        return;
    }

    /* tau = J^T * [f0, tp]^T */
    *out_tau_hip_nm   = kin->jac[0][0] * f0_n + kin->jac[1][0] * tp_nm;
    *out_tau_crank_nm = kin->jac[0][1] * f0_n + kin->jac[1][1] * tp_nm;
}

void slr_leg_vmc_prioritized(
    const SlrLegKinematics* kin,
    double f0_n,
    double tp_nm,
    double tau_limit_nm,
    double* out_tau_hip_nm,
    double* out_tau_crank_nm
) {
    double tau_p0, tau_p1, tau_f0, tau_f1;
    double sum0, sum1, max_p, s, s0, s1;

    if (out_tau_hip_nm == NULL || out_tau_crank_nm == NULL) return;
    if (kin == NULL || !kin->valid || !isfinite(f0_n) || !isfinite(tp_nm) || tau_limit_nm <= 0.0) {
        *out_tau_hip_nm = 0.0;
        *out_tau_crank_nm = 0.0;
        return;
    }

    tau_p0 = kin->jac[1][0] * tp_nm;
    tau_p1 = kin->jac[1][1] * tp_nm;
    tau_f0 = kin->jac[0][0] * f0_n;
    tau_f1 = kin->jac[0][1] * f0_n;

    sum0 = tau_p0 + tau_f0;
    sum1 = tau_p1 + tau_f1;
    if (fabs(sum0) <= tau_limit_nm && fabs(sum1) <= tau_limit_nm) {
        *out_tau_hip_nm = sum0;
        *out_tau_crank_nm = sum1;
        return;
    }

    /* Priority 1: preserve balance torque tau_p within actuator limit */
    max_p = (fabs(tau_p0) > fabs(tau_p1)) ? fabs(tau_p0) : fabs(tau_p1);
    if (max_p > tau_limit_nm) {
        double sp = tau_limit_nm / max_p;
        tau_p0 *= sp;
        tau_p1 *= sp;
    }

    /* Priority 2: scale radial force torque tau_f into remaining headroom */
    s0 = 1.0;
    if (tau_f0 > 1e-9) {
        s0 = (tau_limit_nm - tau_p0) / tau_f0;
    } else if (tau_f0 < -1e-9) {
        s0 = (-tau_limit_nm - tau_p0) / tau_f0;
    }

    s1 = 1.0;
    if (tau_f1 > 1e-9) {
        s1 = (tau_limit_nm - tau_p1) / tau_f1;
    } else if (tau_f1 < -1e-9) {
        s1 = (-tau_limit_nm - tau_p1) / tau_f1;
    }

    s = (s0 < s1) ? s0 : s1;
    if (s > 1.0) s = 1.0;
    if (s < 0.0) s = 0.0;

    *out_tau_hip_nm   = tau_p0 + s * tau_f0;
    *out_tau_crank_nm = tau_p1 + s * tau_f1;
}
