#include "slr_firmware/hal_bridge.hpp"

#include <algorithm>
#include <cmath>

namespace slr::firmware {

void map_raw_motors_to_sensor(
    const RawMotorFeedback& raw,
    const ActuatorCalibration& calib,
    SlrSensorFrame& sensor
) noexcept {
    for (std::size_t i = 0; i < SLR_ACT_COUNT; ++i) {
        const double s = calib.sign[i];
        sensor.joint_pos[i] = s * (raw.pos_rad[i] - calib.zero_offset_rad[i]);
        sensor.joint_vel[i] = s * raw.vel_radps[i];
        sensor.joint_torque[i] = s * raw.torque_nm[i];
    }
    sensor.joint_torque_valid = raw.torque_valid ? 1u : 0u;
    if (!raw.all_online) {
        sensor.valid = 0u;
    }
}

std::array<double, SLR_ACT_COUNT> map_cmd_to_raw_torques(
    const SlrControlCmd& cmd,
    const ActuatorCalibration& calib
) noexcept {
    std::array<double, SLR_ACT_COUNT> out{};
    const double scale = std::clamp(calib.soft_torque_scale, 0.0, 1.0);

    for (std::size_t i = 0; i < SLR_ACT_COUNT; ++i) {
        const double tau = cmd.torque_nm[i];
        if (!std::isfinite(tau)) {
            out[i] = 0.0;
            continue;
        }
        const double limit = SLR_TORQUE_LIMIT_NM[i] * scale;
        const double clamped = std::clamp(tau, -limit, limit);
        out[i] = calib.sign[i] * clamped;
    }
    return out;
}

} // namespace slr::firmware
