#ifndef SLR_INTERNAL_PARAMS_H
#define SLR_INTERNAL_PARAMS_H

#include <stdint.h>

#include "generated/slr_robot_params_gen.h"

/* Physical constants imported from auto-generated single source of truth */
static const double SLR_WHEEL_RADIUS_M   = SLR_GEN_WHEEL_RADIUS_M;
static const double SLR_HALF_BODY_MASS   = SLR_GEN_HALF_BODY_MASS_KG;
static const double SLR_BODY_MASS_KG     = SLR_GEN_BODY_MASS_KG;
static const double SLR_BODY_COM_Z_M     = SLR_GEN_BODY_COM_Z_M;
static const double SLR_WHEEL_TRACK_M    = SLR_GEN_WHEEL_TRACK_M;
static const double SLR_GRAVITY_MPS2     = 9.81;
static const double SLR_ATTITUDE_MAX_RAD     = 0.70;
static const double SLR_ATTITUDE_INSTANT_RAD = 1.25;
static const double SLR_ATTITUDE_DEBOUNCE_S  = 0.015;
static const double SLR_SENSOR_STALE_MAX_S   = 0.050;
static const double SLR_JUMP_CROUCH_MAX_S    = 3.00;
static const uint8_t SLR_REC_MAX_RETRIES     = 3u;

/* Phase 4 locomotion limits */
static const double SLR_MAX_VX_MPS           = 2.20;
static const double SLR_MAX_AX_MPS2          = 3.00;
static const double SLR_SPIN_MAX_AX_MPS2     = 6.00;
static const double SLR_SPIN_PHASE_TAU_S     = 0.40;
static const double SLR_MAX_YAW_RATE_RADPS   = 5.00;
static const double SLR_MAX_YAW_ACC_RADPS2   = 12.00;
static const double SLR_DEFAULT_SPIN_RADPS   = 3.50;
static const double SLR_MOVE_YAW_ERR_CLAMP   = 0.50;
static const double SLR_CENT_FORCE_CLAMP_N   = 8.0;
static const double SLR_BANK_ROLL_GAIN       = 0.85;
static const double SLR_BANK_ROLL_MAX_RAD    = 0.14;
static const double SLR_SLOPE_TAU_MAX_NM     = 0.60;

/* Phase 5 jump FSM constants (vertical + forward long-jump) */
static const double SLR_JUMP_CROUCH_L0_M     = 0.120;
static const double SLR_JUMP_THRUST_L0_M     = 0.205;
static const double SLR_JUMP_CUT_L0_M        = 0.195;
static const double SLR_JUMP_AIR_TUCK_L0_M   = 0.122;
static const double SLR_JUMP_AIR_PREP_L0_M   = 0.155;
static const double SLR_JUMP_TUCK_DUR_S      = 0.09;
static const double SLR_JUMP_PREP_START_S    = 0.12;
static const double SLR_JUMP_PREP_DUR_S      = 0.10;
static const double SLR_JUMP_LAND_DUR_S      = 0.30;
static const double SLR_JUMP_THRUST_BOOST_N  = 45.0;
static const double SLR_JUMP_COOLDOWN_S      = 0.40;

/* Phase 6 step-climb constants (B key: hold to climb within [min, max] L0, release to cancel) */
static const double SLR_CLIMB_MOUNT_MIN_L0_M     = 0.160;
static const double SLR_CLIMB_MOUNT_MAX_L0_M     = 0.197;
static const double SLR_CLIMB_STAND_L0_M         = 0.135;
static const double SLR_CLIMB_BLEND_TIME_S       = 0.30;
static const double SLR_CLIMB_MOUNT_BLANK_S      = 0.25;
static const double SLR_CLIMB_MOUNT_FN_LOW_N     = 27.0;
static const double SLR_CLIMB_MOUNT_FN_BLOCK_N   = 35.0;
static const double SLR_CLIMB_MOUNT_CONFIRM_S    = 0.100;

/* Phase 4.6 recovery constants (short-leg tuck-under at L0 = 0.125 m) */
static const double SLR_REC_DELTA_TUCK_RAD   = -0.82; /* L0 ~= 0.1221 m, q_knee ~= -0.668 rad */
static const double SLR_REC_STAND_L0_M       = 0.125; /* Short stand-up leg length */
static const double SLR_REC_DELTA_EXT_RAD    = +0.42; /* L0 ~= 0.2052 m, full extension */
static const double SLR_REC_TUCK_RATE_RADPS  = 1.80;  /* rad/s */
static const double SLR_REC_UNDER_VEL_MAX    = 1.00;  /* rad/s */
static const double SLR_REC_UNDER_ACC_MAX    = 2.80;  /* rad/s^2 */
static const double SLR_REC_TAU_FLIP_MAX_NM  = 3.80;  /* N*m soft clamp during roll flip */
static const double SLR_REC_TAU_CW_MAX_NM    = 2.50;  /* N*m soft clamp for counterweight leg */
static const double SLR_REC_TAU_PUSHUP_NM    = 3.50;  /* N*m soft clamp during overhead pushup */
static const double SLR_REC_TAU_SWING_MAX_NM = 3.00;  /* N*m soft clamp during tuck & swing-under */
static const double SLR_REC_BLEND_TIME_S     = 0.08;  /* s */
static const double SLR_REC_REF_SYNC_RATE    = 1.80;  /* rad/s */

/* Gimbal pitch_link physical parameters (imported from auto-generated header) */
static const double SLR_GIMBAL_PITCH_MASS_KG = SLR_GEN_GIMBAL_PITCH_MASS_KG;
static const double SLR_GIMBAL_PITCH_COM_X_M = SLR_GEN_GIMBAL_PITCH_COM_X_M;
static const double SLR_GIMBAL_PITCH_COM_Z_M = SLR_GEN_GIMBAL_PITCH_COM_Z_M;
static const double SLR_GIMBAL_PITCH_MIN_RAD = SLR_GEN_GIMBAL_PITCH_MIN_RAD + 0.04;
static const double SLR_GIMBAL_PITCH_MAX_RAD = SLR_GEN_GIMBAL_PITCH_MAX_RAD - 0.04;

/* Chassis 3-term motor power model parameters (SI units; calibrate on real hardware) */
static const double SLR_PWR_K1_HIP_W_PER_NM2    = 0.25;   /* DM-J4310 copper loss coeff */
static const double SLR_PWR_K1_WHEEL_W_PER_NM2  = 0.55;   /* DM-J3507 copper loss coeff */
static const double SLR_PWR_K2_HIP_W_PER_RADS2  = 0.0020; /* DM-J4310 iron/friction coeff */
static const double SLR_PWR_K2_WHEEL_W_PER_RADS2 = 0.0015;/* DM-J3507 iron/friction coeff */
static const double SLR_PWR_STATIC_W            = 5.0;    /* Standby board/ESC power [W] */
static const double SLR_PWR_JOINT_MIN_SCALE     = 0.25;   /* Minimum leg-support torque scale */

#endif /* SLR_INTERNAL_PARAMS_H */
