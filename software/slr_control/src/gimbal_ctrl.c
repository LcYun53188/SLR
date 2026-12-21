#include "internal/slr_math.h"
#include "internal/slr_params.h"
#include "internal/slr_subctrls.h"
#include "slr_control/lqr.h"

#include <math.h>

void slr_gimbal_hold(
    const SlrSensorFrame* sensor,
    double yaw_target_rad,
    double pitch_target_rad,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    double yaw_err = slr_wrap_pi(yaw_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_YAW]);
    *out_tau_yaw = 1.2 * yaw_err - 0.08 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
    *out_tau_pitch =
        0.8 * (pitch_target_rad - sensor->joint_pos[SLR_ACT_GIMBAL_PITCH]) -
        0.04 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
}

/*
 * Dual-IMU world-frame gimbal stabilization (when user_cmd->gimbal_world_frame && sensor->gimbal_imu_valid).
 * Falls back cleanly to chassis-frame joint PD when gimbal_world_frame == 0 or gimbal IMU is unavailable.
 */
void slr_gimbal_control(
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    if (!user_cmd->gimbal_world_frame || !sensor->gimbal_imu_valid) {
        slr_gimbal_hold(
            sensor,
            user_cmd->target_gimbal_yaw_rad,
            user_cmd->target_gimbal_pitch_rad,
            out_tau_yaw,
            out_tau_pitch
        );
        return;
    }

    double g_yaw = 0.0, g_pitch = 0.0, g_roll = 0.0;
    slr_quat_wxyz_to_euler_zyx(sensor->gimbal_imu_quat, &g_yaw, &g_pitch, &g_roll);

    double gy = sensor->gimbal_imu_gyro[1];
    double gz = sensor->gimbal_imu_gyro[2];
    double cr = cos(g_roll);
    double sr = sin(g_roll);
    double cp = cos(g_pitch);
    if (fabs(cp) < 0.35) {
        cp = (cp >= 0.0) ? 0.35 : -0.35;
    }

    double d_g_pitch = gy * cr - gz * sr;
    double d_g_yaw = (gy * sr + gz * cr) / cp;

    /* World-frame Yaw stabilization + viscous friction decoupling (matches MJCF damping=0.01) */
    double yaw_err = slr_wrap_pi(user_cmd->target_gimbal_yaw_rad - g_yaw);
    *out_tau_yaw = 3.2 * yaw_err - 0.16 * d_g_yaw + 0.010 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];

    /* World-frame Pitch stabilization + exact CoM gravity compensation + soft joint-limit guard */
    double pitch_target = slr_clamp(user_cmd->target_gimbal_pitch_rad, -0.50, 0.20);
    double pitch_err = pitch_target - g_pitch;
    double tau_ff_pitch = -SLR_GIMBAL_PITCH_MASS_KG * SLR_GRAVITY_MPS2 *
        (SLR_GIMBAL_PITCH_COM_X_M * cos(g_pitch) + SLR_GIMBAL_PITCH_COM_Z_M * sin(g_pitch));
    double tau_p = tau_ff_pitch + 2.0 * pitch_err - 0.065 * d_g_pitch;

    double q_p = sensor->joint_pos[SLR_ACT_GIMBAL_PITCH];
    double dq_p = sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
    if (q_p < SLR_GIMBAL_PITCH_MIN_RAD && tau_p < 0.0) {
        tau_p = 2.5 * (SLR_GIMBAL_PITCH_MIN_RAD - q_p) - 0.04 * dq_p;
    } else if (q_p > SLR_GIMBAL_PITCH_MAX_RAD && tau_p > 0.0) {
        tau_p = 2.5 * (SLR_GIMBAL_PITCH_MAX_RAD - q_p) - 0.04 * dq_p;
    }
    *out_tau_pitch = tau_p;
}
