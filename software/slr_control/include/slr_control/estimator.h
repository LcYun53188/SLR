#ifndef SLR_CONTROL_ESTIMATOR_H
#define SLR_CONTROL_ESTIMATOR_H

#include "slr_control/kinematics.h"
#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Hardware-only state estimator (pure C11, zero heap allocation):
 * - 2-state linear Kalman filter [v_body, a_bias] fusing exact leg-coupled wheel kinematics
 *   with IMU horizontal acceleration, plus innovation-based slip detection.
 * - Normal ground-reaction force (Fn) estimation via damped least-squares (DLS) Jacobian
 *   inversion of measured joint torques (falling back to commanded VMC forces if unavailable),
 *   with full wheel vertical acceleration compensation and hysteresis lift-off detection.
 */
typedef struct {
    double vx_est_mps;        /* Estimated wheel-axle forward velocity for LQR [m/s] */
    double ax_horiz_mps2;     /* Yaw-aligned horizontal IMU acceleration [m/s^2] */
    double az_world_mps2;     /* World vertical linear acceleration (gravity removed) [m/s^2] */
    double fn_left_n;         /* Filtered left wheel normal ground force [N] */
    double fn_right_n;        /* Filtered right wheel normal ground force [N] */
    uint8_t grounded_left;
    uint8_t grounded_right;
    uint8_t airborne;
    uint8_t initialized;
    uint16_t off_cnt_left;
    uint16_t on_cnt_left;
    uint16_t off_cnt_right;
    uint16_t on_cnt_right;

    /* Phase A upgrades: 2-state KF, slip flag, and wheel vertical accel filter states */
    double vx_body_est_mps;
    double ax_bias_est_mps2;
    double kf_p00;
    double kf_p01;
    double kf_p11;
    double prev_dl0_l;
    double prev_dl0_r;
    double prev_dtheta_l;
    double prev_dtheta_r;
    double ddl0_l_filt;
    double ddl0_r_filt;
    double ddtheta_l_filt;
    double ddtheta_r_filt;
    uint8_t slip_detected;
} SlrEstimatorState;

SLR_API void slr_estimator_reset(SlrEstimatorState* est);

SLR_API void slr_estimator_update(
    SlrEstimatorState* est,
    double dt_s,
    double pitch_rad,
    double roll_rad,
    double dpitch_radps,
    const SlrSensorFrame* sensor,
    const SlrLegKinematics* kin_l,
    const SlrLegKinematics* kin_r,
    double prev_f0_l_n,
    double prev_tp_l_nm,
    double prev_f0_r_n,
    double prev_tp_r_nm
);

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_ESTIMATOR_H */
