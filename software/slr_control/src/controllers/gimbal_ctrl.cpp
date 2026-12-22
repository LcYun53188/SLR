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
    double pitch_clamped = slr_clamp(pitch_target_rad, SLR_GIMBAL_PITCH_MIN_RAD, SLR_GIMBAL_PITCH_MAX_RAD);
    *out_tau_yaw = 1.2 * yaw_err - 0.08 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
    *out_tau_pitch =
        0.8 * (pitch_clamped - sensor->joint_pos[SLR_ACT_GIMBAL_PITCH]) -
        0.04 * sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
}

/*
 * Dual-IMU world-frame gimbal stabilization (when user_cmd->gimbal_world_frame && sensor->gimbal_imu_valid).
 * Falls back cleanly to chassis-frame joint PD when gimbal_world_frame == 0 or gimbal IMU is unavailable.
 */
void slr_gimbal_control(
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    uint8_t* protect_latched,
    double* out_tau_yaw,
    double* out_tau_pitch
) {
    if (!user_cmd->gimbal_world_frame || !sensor->gimbal_imu_valid) {
        if (protect_latched != nullptr) {
            *protect_latched = 0u;
        }
        slr_gimbal_hold(
            sensor,
            user_cmd->target_gimbal_yaw_rad,
            user_cmd->target_gimbal_pitch_rad,
            out_tau_yaw,
            out_tau_pitch
        );
        return;
    }

    /* Protect barrel when chassis is near tipping with hysteresis (enter > 0.48 rad, exit < 0.36 rad) */
    double b_yaw = 0.0, b_pitch = 0.0, b_roll = 0.0;
    slr_quat_wxyz_to_euler_zyx(sensor->imu_quat, &b_yaw, &b_pitch, &b_roll);
    double max_b_att = (fabs(b_pitch) > fabs(b_roll)) ? fabs(b_pitch) : fabs(b_roll);
    uint8_t prot = (protect_latched != nullptr) ? *protect_latched : 0u;
    if (!prot && max_b_att > 0.48) {
        prot = 1u;
    } else if (prot && max_b_att < 0.36) {
        prot = 0u;
    }
    if (protect_latched != nullptr) {
        *protect_latched = prot;
    }
    if (prot) {
        double q_p = sensor->joint_pos[SLR_ACT_GIMBAL_PITCH];
        double dq_p = sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
        *out_tau_yaw = -0.10 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];
        *out_tau_pitch = slr_clamp(0.8 * (-0.10 - q_p) - 0.06 * dq_p, -0.18, 0.18);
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

    /* World-frame Yaw stabilization + target rate feedforward + viscous friction decoupling */
    double yaw_err = slr_wrap_pi(user_cmd->target_gimbal_yaw_rad - g_yaw);
    double yaw_rate_ref = slr_clamp(user_cmd->target_gimbal_yaw_rate_radps, -8.0, 8.0);
    *out_tau_yaw = 3.2 * yaw_err + 0.16 * (yaw_rate_ref - d_g_yaw) +
                   0.010 * sensor->joint_vel[SLR_ACT_GIMBAL_YAW];

    /* World-frame Pitch stabilization + target rate feedforward + exact CoM gravity compensation */
    double pitch_target = slr_clamp(user_cmd->target_gimbal_pitch_rad, -0.50, 0.20);
    double pitch_err = pitch_target - g_pitch;
    double pitch_rate_ref = slr_clamp(user_cmd->target_gimbal_pitch_rate_radps, -6.0, 6.0);
    double tau_ff_pitch = -SLR_GIMBAL_PITCH_MASS_KG * SLR_GRAVITY_MPS2 *
        (SLR_GIMBAL_PITCH_COM_X_M * cos(g_pitch) + SLR_GIMBAL_PITCH_COM_Z_M * sin(g_pitch));
    double tau_p = tau_ff_pitch + 2.0 * pitch_err + 0.065 * (pitch_rate_ref - d_g_pitch);

    double q_p = sensor->joint_pos[SLR_ACT_GIMBAL_PITCH];
    double dq_p = sensor->joint_vel[SLR_ACT_GIMBAL_PITCH];
    const double min_soft = SLR_GEN_GIMBAL_PITCH_MIN_RAD + 0.08; /* -0.52 rad */
    const double max_soft = SLR_GEN_GIMBAL_PITCH_MAX_RAD - 0.08; /* +0.18 rad */
    double q_pred = q_p + 0.035 * dq_p;

    if (q_p < min_soft || (q_pred < min_soft && dq_p < -0.5)) {
        double pen = (q_p < min_soft) ? (min_soft - q_p) : 0.0;
        double pred_pen = (q_pred < min_soft) ? (min_soft - q_pred) : 0.0;
        double tau_wall = 2.8 * pen + 1.2 * pred_pen - 0.06 * dq_p;
        if (tau_p < tau_wall) {
            tau_p = tau_wall;
        }
    } else if (q_p > max_soft || (q_pred > max_soft && dq_p > 0.5)) {
        double pen = (q_p > max_soft) ? (q_p - max_soft) : 0.0;
        double pred_pen = (q_pred > max_soft) ? (q_pred - max_soft) : 0.0;
        double tau_wall = -2.8 * pen - 1.2 * pred_pen - 0.06 * dq_p;
        if (tau_p > tau_wall) {
            tau_p = tau_wall;
        }
    }
    *out_tau_pitch = tau_p;
}
