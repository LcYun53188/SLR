#ifndef SLR_CONTROL_KINEMATICS_H
#define SLR_CONTROL_KINEMATICS_H

#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Closed-chain leg forward kinematics & analytical Jacobian output (SI units).
 * Convention: hip pivot O at (0, 0) in sagittal X-Z plane.
 * - wheel_x_m, wheel_z_m: wheel center W relative to hip pivot O [m]
 * - l0_m: virtual leg length |W| [m]
 * - phi0_rad: virtual leg angle atan2(-wheel_x_m, -wheel_z_m) [rad] (+Y right-hand rule)
 * - jac: 2x2 Jacobian d[l0, phi0] / d[theta_hip, theta_crank]
 */
typedef struct {
    double wheel_x_m;
    double wheel_z_m;
    double l0_m;
    double phi0_rad;
    double dl0_mps;
    double dphi0_radps;
    double q_knee_rad;
    double dq_knee_radps;
    double jac[2][2];
    uint8_t valid;
} SlrLegKinematics;

/**
 * Analytical closed-form forward kinematics & Jacobian for SLR double-loop leg
 * (Loop 1 symmetric kite + Loop 2 exact parallelogram).
 * Pure deterministic math, zero iterations, zero dynamic memory.
 */
SLR_API void slr_leg_fk(
    double theta_hip_rad,
    double theta_crank_rad,
    double dtheta_hip_radps,
    double dtheta_crank_radps,
    SlrLegKinematics* out
);

/**
 * Virtual Model Control (VMC) torque mapping:
 * [tau_hip, tau_crank]^T = J^T * [f0_n, tp_nm]^T
 * - f0_n: virtual leg extension force along +L0 [N]
 * - tp_nm: virtual hip torque around +Y [N*m]
 */
SLR_API void slr_leg_vmc(
    const SlrLegKinematics* kin,
    double f0_n,
    double tp_nm,
    double* out_tau_hip_nm,
    double* out_tau_crank_nm
);

/**
 * Balance-prioritized 2x2 VMC torque saturation projection:
 * Decomposes tau = tau_tp (balance, highest priority) + tau_f0 (leg length/roll).
 * Preserves tau_tp when actuator torque limit is reached, scaling tau_f0 cleanly
 * into the remaining headroom [0, 1] without heap allocation or iterations.
 */
SLR_API void slr_leg_vmc_prioritized(
    const SlrLegKinematics* kin,
    double f0_n,
    double tp_nm,
    double tau_limit_nm,
    double* out_tau_hip_nm,
    double* out_tau_crank_nm
);

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_KINEMATICS_H */
