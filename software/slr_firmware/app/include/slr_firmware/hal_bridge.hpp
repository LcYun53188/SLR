#ifndef SLR_FIRMWARE_HAL_BRIDGE_HPP
#define SLR_FIRMWARE_HAL_BRIDGE_HPP

#include <array>
#include <cstdint>

#include "slr_control/types.h"

namespace slr::firmware {

/**
 * Hardware calibration & sign mapping for the 8 driven actuators.
 * Fill sign (+1.0 / -1.0) and zero_offset_rad per software/docs/hardware_map.md
 * during real-robot bring-up so slr_control always sees canonical +Y/+Z conventions.
 */
struct ActuatorCalibration {
    std::array<double, SLR_ACT_COUNT> sign{
        +1.0, +1.0, +1.0,  // LEFT_HIP, LEFT_CRANK, LEFT_WHEEL
        +1.0, +1.0, +1.0,  // RIGHT_HIP, RIGHT_CRANK, RIGHT_WHEEL
        +1.0, +1.0         // GIMBAL_YAW, GIMBAL_PITCH
    };
    std::array<double, SLR_ACT_COUNT> zero_offset_rad{};
    double soft_torque_scale{0.5}; // Start at 40%~50% during first ground bring-up
};

/** Raw hardware motor feedback in motor-native direction (SI units). */
struct RawMotorFeedback {
    std::array<double, SLR_ACT_COUNT> pos_rad{};
    std::array<double, SLR_ACT_COUNT> vel_radps{};
    std::array<double, SLR_ACT_COUNT> torque_nm{};
    bool torque_valid{false};
    bool all_online{false};
};

/**
 * Map raw motor encoder/torque feedback into canonical SlrSensorFrame actuator fields.
 * Real-time safe: zero heap allocation, noexcept.
 */
void map_raw_motors_to_sensor(
    const RawMotorFeedback& raw,
    const ActuatorCalibration& calib,
    SlrSensorFrame& sensor
) noexcept;

/**
 * Map canonical SlrControlCmd torques to motor-native torques with hardware-level double clamp.
 * Real-time safe: zero heap allocation, noexcept.
 */
std::array<double, SLR_ACT_COUNT> map_cmd_to_raw_torques(
    const SlrControlCmd& cmd,
    const ActuatorCalibration& calib
) noexcept;

} // namespace slr::firmware

#endif /* SLR_FIRMWARE_HAL_BRIDGE_HPP */
