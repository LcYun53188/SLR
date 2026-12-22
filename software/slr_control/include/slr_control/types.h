#ifndef SLR_CONTROL_TYPES_H
#define SLR_CONTROL_TYPES_H

#include <stdint.h>

#if defined(_WIN32) && defined(SLR_BUILD_DLL)
#define SLR_API __declspec(dllexport)
#else
#define SLR_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Actuator / joint ordering shared across slr_control, slr_sim, and slr_firmware.
 * Strictly matches docs/conventions.md and slr_description/mjcf/slr_robot.xml.
 */
typedef enum {
    SLR_ACT_LEFT_HIP = 0,
    SLR_ACT_LEFT_CRANK = 1,
    SLR_ACT_LEFT_WHEEL = 2,
    SLR_ACT_RIGHT_HIP = 3,
    SLR_ACT_RIGHT_CRANK = 4,
    SLR_ACT_RIGHT_WHEEL = 5,
    SLR_ACT_GIMBAL_YAW = 6,
    SLR_ACT_GIMBAL_PITCH = 7,
    SLR_ACT_COUNT = 8
} SlrActuatorIndex;

/** High-level robot control mode. */
typedef enum {
    SLR_MODE_SAFE_STOP = 0,
    SLR_MODE_DAMPING = 1,
    SLR_MODE_BENCH_VMC = 2,
    SLR_MODE_STAND = 3,
    SLR_MODE_MOVE = 4,
    SLR_MODE_RECOVERY = 5
} SlrMode;

/** Chassis yaw coordination mode during SLR_MODE_MOVE. */
typedef enum {
    SLR_CHASSIS_INDEPENDENT = 0,   /* Legacy: chassis yaw_rate independent of gimbal */
    SLR_CHASSIS_FOLLOW_GIMBAL = 1, /* Gimbal turns first; chassis follows yaw_joint to offset */
    SLR_CHASSIS_SPIN = 2           /* Spin in place or moving spin while gimbal holds world heading */
} SlrChassisMode;

/** Sub-states for Spacebar jump FSM inside SLR_MODE_STAND / SLR_MODE_MOVE. */
typedef enum {
    SLR_JUMP_IDLE = 0,
    SLR_JUMP_CROUCH = 1,
    SLR_JUMP_THRUST = 2,
    SLR_JUMP_AIRBORNE = 3,
    SLR_JUMP_LANDING = 4
} SlrJumpPhase;

/** Sub-states for B-key step-climb / curb-mount FSM. */
typedef enum {
    SLR_CLIMB_IDLE = 0,
    SLR_CLIMB_MOUNT = 1,   /* Hold B + W: raise legs high & push chassis belly onto step */
    SLR_CLIMB_RETRACT = 2, /* Release B: tuck legs to max ground clearance, then swing under chassis */
    SLR_CLIMB_STAND = 3    /* Soft torque-blend into standard LQR stand-up on step */
} SlrClimbPhase;

/** Sub-states for SLR_MODE_RECOVERY (minimal-travel ground stand-up & supine flip). */
typedef enum {
    SLR_REC_IDLE = 0,
    SLR_REC_ALIGN_TUCK = 1,
    SLR_REC_SWING_OVER = 2,
    SLR_REC_BRACE_LIFT = 3,
    SLR_REC_LQR_SETTLE = 4,
    SLR_REC_FLIP_UPRIGHT = 5
} SlrRecoveryPhase;

/**
 * Hardware-equivalent sensor observations ONLY (SI units).
 * No simulation ground-truth (world position/velocity) is permitted here.
 */
typedef struct {
    double timestamp_s;               /* Monotonic time [s] */
    double imu_quat[4];               /* Base orientation [w, x, y, z] */
    double imu_gyro[3];               /* Angular velocity in base frame [rad/s] */
    double imu_acc[3];                /* Linear acceleration in base frame [m/s^2] */
    double joint_pos[SLR_ACT_COUNT];  /* Driven joint encoder positions [rad] */
    double joint_vel[SLR_ACT_COUNT];  /* Driven joint encoder velocities [rad/s] */
    uint8_t valid;                    /* 1 if sensors are fresh and valid, 0 otherwise */
    double gimbal_imu_quat[4];        /* Gimbal pitch_link orientation [w, x, y, z] */
    double gimbal_imu_gyro[3];        /* Gimbal angular velocity in pitch_link frame [rad/s] */
    uint8_t gimbal_imu_valid;         /* 1 if gimbal IMU is fresh and valid, 0 otherwise */
    double joint_torque[SLR_ACT_COUNT]; /* Measured actuator torques [N*m] (MIT feedback) */
    uint8_t joint_torque_valid;       /* 1 if joint_torque is valid, 0 to fall back to VMC cmd */
} SlrSensorFrame;

/** User / upper-level velocity and posture targets (SI units). */
typedef struct {
    SlrMode target_mode;
    double target_vx_mps;             /* Forward velocity [m/s] along +X */
    double target_yaw_rate_radps;     /* Yaw rate [rad/s] around +Z */
    double target_leg_length_m;       /* Nominal virtual leg length L0 [m] */
    double target_leg_phi_rad;        /* Virtual leg angle phi0 [rad] (for BENCH_VMC) */
    double target_roll_rad;           /* Body roll target [rad] */
    double target_gimbal_yaw_rad;     /* Gimbal yaw target [rad] (world or chassis frame) */
    double target_gimbal_pitch_rad;   /* Gimbal pitch target [rad] (world or chassis frame) */
    uint8_t gimbal_world_frame;       /* 1: world-frame stabilization, 0: chassis-frame hold */
    SlrChassisMode chassis_mode;      /* 0: independent, 1: follow gimbal, 2: spin */
    uint8_t jump_trigger;             /* Rising edge triggers jump FSM when grounded */
    double chassis_follow_offset_rad; /* Relative yaw offset for free-look gimbal (chassis does not follow) */
    uint8_t climb_trigger;            /* 1: Hold B to mount step, 0: release to retract & stand */
    double power_limit_w;             /* Chassis power limit [W]; <= 0 disables power limiting */
    double target_vy_mps;             /* Lateral velocity [m/s] along gimbal +Y (left positive) */
    double target_gimbal_yaw_rate_radps;   /* World-frame gimbal yaw rate feedforward [rad/s] */
    double target_gimbal_pitch_rate_radps; /* World-frame gimbal pitch rate feedforward [rad/s] */
} SlrUserCommand;

/** Actuator torque commands output by slr_control (SI units). */
typedef struct {
    double torque_nm[SLR_ACT_COUNT];  /* Output torque [N*m], clamped to hardware limits */
    SlrMode active_mode;              /* Actual active FSM mode after safety checks */
    uint32_t fault_flags;             /* Bitmask of detected safety faults */
} SlrControlCmd;

/* Fault flag bitmask definitions */
#define SLR_FAULT_NONE             (0u)
#define SLR_FAULT_INVALID_SENSOR   (1u << 0)
#define SLR_FAULT_NAN_DETECTED     (1u << 1)
#define SLR_FAULT_ATTITUDE_LIMIT   (1u << 2)
#define SLR_FAULT_KINEMATICS_SING  (1u << 3)
#define SLR_FAULT_STALE_SENSOR     (1u << 4)

/* Hardware torque limits [N*m] matching slr_robot.xml ctrlrange */
static const double SLR_TORQUE_LIMIT_NM[SLR_ACT_COUNT] = {
    7.0,  /* LEFT_HIP    (DM-J4310-2EC) */
    7.0,  /* LEFT_CRANK  (DM-J4310-2EC) */
    3.0,  /* LEFT_WHEEL  (DM-J3507-2EC) */
    7.0,  /* RIGHT_HIP   (DM-J4310-2EC) */
    7.0,  /* RIGHT_CRANK (DM-J4310-2EC) */
    3.0,  /* RIGHT_WHEEL (DM-J3507-2EC) */
    0.8,  /* GIMBAL_YAW  (GM3510 + 2:1) */
    0.3   /* GIMBAL_PITCH (MS3008v2)    */
};

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_TYPES_H */
