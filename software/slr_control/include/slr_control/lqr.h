#ifndef SLR_CONTROL_LQR_H
#define SLR_CONTROL_LQR_H

#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Convert quaternion [w, x, y, z] to intrinsic Z-Y-X Euler angles [rad]:
 * - yaw:   +Z CCW (left turn)
 * - pitch: +Y nose down
 * - roll:  +X right tilt
 */
SLR_API void slr_quat_wxyz_to_euler_zyx(
    const double q[4],
    double* out_yaw_rad,
    double* out_pitch_rad,
    double* out_roll_rad
);

/** Wrap angle into [-pi, pi]. */
SLR_API double slr_wrap_pi(double ang_rad);

/**
 * Evaluate 1000 Hz discrete LQR gain matrix K(L0) (2x6) via cubic polynomial fit.
 * L0 is clamped to the valid fitted range [0.110, 0.205] m.
 */
SLR_API void slr_lqr_eval_gain(double l0_m, double out_k[2][6]);

/**
 * Compute single-side LQR balance outputs u = -K(L0) * state_err:
 * - state_err: [theta, dtheta, x_err, dx_err, phi_b, dphi_b]
 * - out_t_wheel_nm: single-side wheel torque [N*m]
 * - out_tp_hip_nm:  single-side VMC virtual hip torque [N*m]
 */
SLR_API void slr_lqr_compute(
    double l0_m,
    const double state_err[6],
    double* out_t_wheel_nm,
    double* out_tp_hip_nm
);

/**
 * Compute dedicated high-Qx recovery-catch LQR outputs at optimal stand-up length L0 = 0.125 m.
 * Used exclusively during SLR_MODE_RECOVERY to minimize horizontal stand-up travel.
 */
SLR_API void slr_lqr_compute_recovery(
    const double state_err[6],
    double* out_t_wheel_nm,
    double* out_tp_hip_nm
);

/**
 * Evaluate 1000 Hz 10-state dual-leg coupled LQR gain matrix K(L_l, L_r) (4x10)
 * via bivariate cubic polynomial fit (poly33). Both L_l and L_r are clamped to
 * [0.110, 0.205] m.
 * - state_err: [x_err, dx_err, psi_err, dpsi_err, theta_l, dtheta_l, theta_r, dtheta_r, phi_b, dphi_b]
 * - out_u:     [T_wl, T_wr, Tp_l, Tp_r]
 */
SLR_API void slr_lqr10_eval_gain(
    double l0_l_m,
    double l0_r_m,
    double out_k[4][10]
);

/** Compute 10-state coupled LQR outputs out_u = -K(L_l, L_r) * state_err. */
SLR_API void slr_lqr10_compute(
    double l0_l_m,
    double l0_r_m,
    const double state_err[10],
    double out_u[4]
);

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_LQR_H */
