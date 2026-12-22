#include "slr_control/controller.hpp"
#include "slr_firmware/hal_bridge.hpp"

namespace {

// Static allocation in BSS/DTCM: zero dynamic memory allocation in 1 kHz control loop.
slr::Controller g_controller{0.001};
slr::firmware::ActuatorCalibration g_calib{};

} // namespace

extern "C" {

/**
 * Call once during STM32 startup (after CubeMX peripheral init, before starting 1 kHz control task).
 */
void slr_firmware_init(double control_dt_s) {
    g_controller.init(control_dt_s);
}

/**
 * Call to force SAFE_STOP and clear controller integrators (e.g., RC offline / E-stop).
 */
void slr_firmware_estop(void) {
    g_controller.reset();
}

/**
 * Deterministic 1 kHz control tick invoked from FreeRTOS task or TIM ISR.
 * Populates out_raw_torque_nm[8] in motor-native direction, already hardware-clamped.
 */
void slr_firmware_tick_1khz(
    const SlrSensorFrame* sensor,
    const SlrUserCommand* user_cmd,
    double out_raw_torque_nm[SLR_ACT_COUNT],
    SlrControlCmd* out_cmd_opt
) {
    if (sensor == nullptr || user_cmd == nullptr || out_raw_torque_nm == nullptr) {
        return;
    }

    const SlrControlCmd cmd = g_controller.step(*sensor, *user_cmd);
    const auto raw_tau = slr::firmware::map_cmd_to_raw_torques(cmd, g_calib);

    for (std::size_t i = 0; i < SLR_ACT_COUNT; ++i) {
        out_raw_torque_nm[i] = raw_tau[i];
    }
    if (out_cmd_opt != nullptr) {
        *out_cmd_opt = cmd;
    }
}

} // extern "C"
