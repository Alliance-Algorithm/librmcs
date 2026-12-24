#pragma once

#include <cstdint>

#include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater_control.hpp"
#include "firmware/rmcs_board/app/src/utility/lazy.hpp"

namespace librmcs::firmware::board {

class ImuHeater {
public:
    using Lazy = utility::Lazy<ImuHeater>;

    ImuHeater();
    void poll();
    void shutdown();

private:
    static void connect_gpio_output();
    static void connect_pwm_output();
    void set_duty(float duty);

    ImuHeaterControl control_;
    uint32_t pwm_period_ticks_ = 0;
    uint32_t last_update_ = 0;
    uint32_t on_ticks_ = 0;
};

inline constinit ImuHeater::Lazy imu_heater;

} // namespace librmcs::firmware::board
