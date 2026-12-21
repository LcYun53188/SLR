#ifndef SLR_CONTROL_CONTROLLER_H
#define SLR_CONTROL_CONTROLLER_H

#include "slr_control/estimator.h"
#include "slr_control/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Persistent controller state (statically allocated, no heap allocation). */
typedef struct {
    double dt_s;
    SlrMode mode;
    uint8_t initialized;
    uint8_t stand_ref_latched;
    double x0_m;
    double yaw0_rad;
    double l0_cmd_m;
    double theta_trim_rad;

    /* Phase 4: Locomotion ramps & state estimator */
    double vx_cmd_mps;
    double yaw_rate_cmd_radps;
    double prev_f0_l_n;
    double prev_tp_l_nm;
    double prev_f0_r_n;
    double prev_tp_r_nm;
    uint8_t was_airborne;
    SlrEstimatorState est;

    /* Phase 4: Minimal-travel ground recovery (SLR_MODE_RECOVERY) */
    SlrRecoveryPhase rec_phase;
    double rec_phase_time_s;
    double rec_hip_ref_rad;
    double rec_hip_vel_radps;
    double rec_hip_target_rad;
    double rec_delta_ref_rad;
    double rec_wheel_l0_rad;
    double rec_wheel_r0_rad;
    uint16_t rec_ready_ticks;
    int rec_flip_side;
    uint16_t rec_upright_ticks;
    double rec_blend_tau[SLR_ACT_COUNT];

    /* Phase 4.7: FSM mode-sync & fallen auto-recovery takeover */
    uint8_t rec_l0_override_active;
    uint8_t rec_auto_takeover;
    uint16_t rec_auto_stable_ticks;
    double last_user_l0_m;
    uint8_t last_user_l0_valid;

    /* Phase 5: Jump FSM, banked-turn roll feedforward, & slope anti-rollback */
    SlrJumpPhase jump_phase;
    double jump_phase_time_s;
    double jump_cooldown_s;
    uint8_t jump_prev_trigger;
    double jump_pre_l0_m;
    double roll_bank_filt_rad;
    double slope_tau_ff_nm;

    /* Phase 6: Step-climb / curb-mount FSM (B key) */
    SlrClimbPhase climb_phase;
    double climb_phase_time_s;
    uint8_t climb_tuck_done;
    double climb_hip_ref_rad;
    double climb_hip_target_rad;
    double climb_delta_ref_rad;
    double climb_blend_tau[SLR_ACT_COUNT];
    uint16_t climb_ready_ticks;
} SlrControllerState;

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
