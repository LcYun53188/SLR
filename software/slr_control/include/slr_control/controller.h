#ifndef SLR_CONTROL_CONTROLLER_H
#define SLR_CONTROL_CONTROLLER_H

#include <stddef.h>

#include "slr_control/estimator.h"
#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Jump FSM sub-controller state (statically embedded, zero heap allocation). */
typedef struct {
    SlrJumpPhase phase;
    double phase_time_s;
    double cooldown_s;
    uint8_t prev_trigger;
    double pre_l0_m;
    double takeoff_vx_mps;
    double air_start_l0_m;
    double land_start_l0_m;
} SlrJumpState;

/** Recovery / self-righting sub-controller state (statically embedded). */
typedef struct {
    SlrRecoveryPhase phase;
    double phase_time_s;
    double hip_ref_rad;
    double hip_vel_radps;
    double hip_target_rad;
    double delta_ref_rad;
    double wheel_l0_rad;
    double wheel_r0_rad;
    double ready_time_s;
    int flip_side;
    double upright_time_s;
    double flip_stuck_time_s;
    double roll_ref_rad;
    double blend_tau[SLR_ACT_COUNT];
    uint8_t l0_override_active;
    uint8_t auto_takeover;
    uint16_t auto_stable_ticks;
    uint8_t retry_count;
    double last_user_l0_m;
    uint8_t last_user_l0_valid;
} SlrRecoveryState;

/** Step-climb / curb-mount sub-controller state (statically embedded). */
typedef struct {
    SlrClimbPhase phase;
    double phase_time_s;
    uint8_t tuck_done;
    double hip_ref_rad;
    double hip_target_rad;
    double delta_ref_rad;
    double blend_tau[SLR_ACT_COUNT];
    double ready_time_s;
    double mount_confirm_time_s;
    uint8_t auto_latched;
    uint8_t auto_triggered;
} SlrClimbState;

/** 8-state discrete LESO disturbance observer state (statically embedded). */
typedef struct {
    double z[8];              /* [theta, dtheta, x, dx, phi_b, dphi_b, d_wheel, d_hip] */
    double u_prev[2];         /* Previous applied [t_wheel_lqr, tp_hip_lqr] */
    double d_wheel_filt_nm;   /* Filtered lumped wheel disturbance torque [N*m] */
    double d_hip_filt_nm;     /* Filtered lumped hip disturbance torque [N*m] */
    uint8_t initialized;
} SlrLesoState;

/** Persistent top-level controller state (statically allocated, no heap allocation). */
typedef struct {
    double dt_s;
    SlrMode mode;
    uint8_t initialized;
    uint8_t stand_ref_latched;
    double x0_m;
    double yaw0_rad;
    double l0_cmd_m;
    double theta_trim_rad;

    /* Locomotion ramps & VMC previous-step feedback */
    double vx_cmd_mps;
    double yaw_rate_cmd_radps;
    double ax_cmd_filt_mps2;
    double prev_f0_l_n;
    double prev_tp_l_nm;
    double prev_f0_r_n;
    double prev_tp_r_nm;
    uint8_t was_airborne;
    double roll_bank_filt_rad;
    double slope_tau_ff_nm;
    double est_chassis_power_w;
    double power_scale;
    double energy_buffer_j;

    /* Safety watchdog, fault latch & attitude debounce (Sim2Real hardening) */
    double last_sensor_ts_s;
    double stale_sensor_time_s;
    uint8_t has_sensor_ts;
    uint8_t sensor_ts_advancing;
    uint8_t fault_latched;
    uint32_t latched_fault_flags;
    double att_fault_time_s;
    double last_tp_hip_lqr_nm;
    double pos_authority;
    double roll_int_n;
    double x_kf_m;
    double prev_x_enc_m;
    uint8_t gimbal_protect_latched;
    int8_t strafe_dir_latch; /* 0: centered/unlocked, +1: locked left (+Y as fwd), -1: locked right (-Y as fwd) */

    /* Modular sub-controller states */
    SlrEstimatorState est;
    SlrLesoState leso;
    SlrJumpState jump;
    SlrRecoveryState rec;
    SlrClimbState climb;
} SlrControllerState;

/** Stable read-only telemetry snapshot for simulation / host diagnostics (ABI-safe). */
typedef struct {
    SlrMode mode;
    SlrRecoveryPhase rec_phase;
    SlrJumpPhase jump_phase;
    SlrClimbPhase climb_phase;
    double l0_cmd_m;
    double vx_cmd_mps;
    double roll_bank_filt_rad;
    double slope_tau_ff_nm;
    double est_chassis_power_w;
    double power_scale;
    SlrEstimatorState est;
} SlrControllerTelemetry;

/** Return sizeof(SlrControllerState) for ABI-safe opaque buffer allocation in FFI bridges. */
SLR_API size_t slr_controller_state_size(void);

/** Copy stable telemetry fields from controller state into out_telem. */
SLR_API void slr_controller_get_telemetry(
    const SlrControllerState* state,
    SlrControllerTelemetry* out_telem
);

/** Initialize controller state with fixed control period dt_s [s]. */
SLR_API void slr_controller_init(SlrControllerState* state, double dt_s);

/** Reset internal integrators and return to SAFE_STOP. */
SLR_API void slr_controller_reset(SlrControllerState* state);

/**
 * Execute one deterministic control step.
 * Must be real-time safe: no heap allocation, no I/O, strict torque clamping.
 */
SLR_API void slr_controller_step(
    SlrControllerState* state,
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    SlrControlCmd* out_cmd
);

#ifdef __cplusplus
}
#endif

#endif /* SLR_CONTROL_CONTROLLER_H */
