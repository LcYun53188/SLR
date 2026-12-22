#ifndef SLR_CONTROL_CONTROLLER_HPP
#define SLR_CONTROL_CONTROLLER_HPP

#include "slr_control/controller.h"

namespace slr {

/**
 * Zero-overhead C++20 wrapper over the deterministic slr_control core.
 * Statically owns SlrControllerState (zero heap allocation, no exceptions, no RTTI).
 */
class Controller {
public:
    explicit Controller(double dt_s = 0.001) noexcept {
        init(dt_s);
    }

    void init(double dt_s) noexcept {
        slr_controller_init(&state_, dt_s);
    }

    void reset() noexcept {
        slr_controller_reset(&state_);
    }

    [[nodiscard]] SlrControlCmd step(
        const SlrSensorFrame& sensor,
        const SlrUserCommand& user_cmd
    ) noexcept {
        SlrControlCmd cmd{};
        slr_controller_step(&state_, &sensor, &user_cmd, &cmd);
        return cmd;
    }

    [[nodiscard]] SlrControllerTelemetry telemetry() const noexcept {
        SlrControllerTelemetry telem{};
        slr_controller_get_telemetry(&state_, &telem);
        return telem;
    }

    [[nodiscard]] const SlrControllerState& raw_state() const noexcept {
        return state_;
    }

private:
    SlrControllerState state_{};
};

} // namespace slr

#endif /* SLR_CONTROL_CONTROLLER_HPP */
