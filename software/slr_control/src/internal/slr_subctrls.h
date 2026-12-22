#ifndef SLR_INTERNAL_SUBCTRLS_H
#define SLR_INTERNAL_SUBCTRLS_H

#include "slr_control/controller.h"
#include "slr_control/kinematics.h"

/* Gimbal sub-controller (gimbal_ctrl.c) */
void slr_gimbal_hold(
    const SlrSensorFrame* sensor,
    double yaw_target_rad,
    double pitch_target_rad,
    double* out_tau_yaw,
    double* out_tau_pitch
);

void slr_gimbal_control(
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    uint8_t* protect_latched,
    double* out_tau_yaw,
    double* out_tau_pitch
);

/* Jump sub-controller (jump_ctrl.c) */
void slr_jump_reset(SlrJumpState* jump);

void slr_jump_update_fsm(
    SlrControllerState* state,
    const SlrUserCommand* user_cmd,
    int in_recovery,
    int allow_move,
    double l0_l,
    double l0_r,
    double dl0_l,
    double dl0_r,
    double pitch,
    double dpitch,
    double roll,
    double droll,
    double yaw,
    double x_est,
    double dx_est,
    double jump_v_fwd,
    double* out_dl0_air_ref
);

void slr_jump_compute_airborne(
    const SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrLegKinematics* kin_l,
    const SlrLegKinematics* kin_r,
    double l0_ref,
    double dl0_air_ref,
    double theta_avg,
    double dtheta_avg,
    double pitch,
    double dpitch,
    double t_split,
    double kp_l0,
    double kd_l0,
    double* out_f0_l,
    double* out_f0_r,
    double* out_tp_l,
    double* out_tp_r,
    double* out_tau_wl,
    double* out_tau_wr
);

/* LESO disturbance observer (leso.cpp) */
void slr_leso_reset(SlrLesoState* leso);
void slr_leso_decay(SlrLesoState* leso);
void slr_leso_update(
    SlrLesoState* leso,
    double dt_s,
    double l0_m,
    const double y_meas[6],
    double u_wheel_prev_nm,
    double u_hip_prev_nm
);

/* Balance sub-controller (balance_ctrl.c) */
int slr_balance_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd,
    int allow_move,
    int use_recovery_lqr,
    int in_recovery
);

/* Recovery sub-controller (recovery_ctrl.c) */
void slr_recovery_reset(SlrRecoveryState* rec);

int slr_is_robot_fallen_or_prone(
    const SlrSensorFrame* sensor,
    int was_balance
);

void slr_recovery_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd
);

/* Step-climb sub-controller (controllers/climb_ctrl.c) */
void slr_climb_reset(SlrClimbState* climb);

void slr_climb_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* eff_cmd,
    SlrControlCmd* out_cmd,
    int allow_mv
);

/* Chassis power limiter (safety/power_limiter.c) */
void slr_power_limit_apply(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    double power_limit_w,
    double torque_nm[SLR_ACT_COUNT]
);

#endif /* SLR_INTERNAL_SUBCTRLS_H */
