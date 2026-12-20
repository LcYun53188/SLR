#ifndef SLR_CONTROL_ESTIMATOR_H
#define SLR_CONTROL_ESTIMATOR_H

#include "slr_control/kinematics.h"
#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Hardware-only state estimator (pure C11, zero heap allocation):
 * - Complementary fusion of wheel-kinematic velocity and IMU horizontal acceleration.
 * - Normal ground-reaction force (Fn) estimation and hysteresis lift-off detection.
 */
typedef struct {
    double vx_est_mps;
    double ax_horiz_mps2;
    double az_world_mps2;
    double fn_left_n;
    double fn_right_n;
    uint8_t grounded_left;
    uint8_t grounded_right;
    uint8_t airborne;
    uint8_t initialized;
    uint16_t off_cnt_left;
    uint16_t on_cnt_left;
    uint16_t off_cnt_right;
    uint16_t on_cnt_right;
} SlrEstimatorState;

SLR_API void slr_estimator_reset(SlrEstimatorState* est);

SLR_API void slr_estimator_update(
    SlrEstimatorState* est,
    double dt_s,
    double pitch_rad,
    double roll_rad,
    double dpitch_radps,
    const double imu_acc_base[3],
    double wheel_vel_l_radps,
    double wheel_vel_r_radps,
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
