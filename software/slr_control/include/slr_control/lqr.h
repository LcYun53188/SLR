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
 * Evaluate 1000 Hz discrete LQR gain matrix K(L0) (2x6) via quadratic polynomial fit.
 * L0 is clamped to the valid fitted range [0.130, 0.205] m.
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
 * Compute dedicated high-Qx recovery-catch LQR outputs at optimal stand-up length L0 = 0.135 m.
 * Used exclusively during SLR_MODE_RECOVERY to minimize horizontal stand-up travel.
 */
SLR_API void slr_lqr_compute_recovery(
    const double state_err[6],
    double* out_t_wheel_nm,
    double* out_tp_hip_nm
);

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_LQR_H */
