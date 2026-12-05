#pragma once

#include <cstdint>

#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/pwm/pwmv2_output.hpp"

namespace librmcs::firmware::buzzer {

class Pwmv2Buzzer {
public:
    struct Config {
        Pwmv2Output output;
        GpioPin pin;
        uint32_t pwm_function;
    };

    Pwmv2Buzzer(const Config& config, uint32_t tone_hz);
    void set_sounding(bool sounding);

private:
    GpioPin pin_;
    uint32_t pwm_function_;
    bool sounding_ = false;
};

} // namespace librmcs::firmware::buzzer
