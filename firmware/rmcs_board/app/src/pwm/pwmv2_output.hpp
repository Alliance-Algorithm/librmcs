#pragma once

#include <cstdint>

#include <hpm_clock_drv.h>

namespace librmcs::firmware {

// Drivers own the PWM instance's shadow registers and leave the paired output unused.
struct Pwmv2Output {
    uintptr_t base;
    clock_name_t clock;
    uint8_t channel;

    // Independent mode uses one counter and four compares per output pair.
    constexpr uint8_t counter() const { return channel / 2; }
    constexpr uint8_t rise_compare() const { return channel * 2; }
    constexpr uint8_t fall_compare() const { return rise_compare() + 1; }
    constexpr uint8_t paired_channel() const { return channel ^ 1U; }
    constexpr uint8_t paired_rise_compare() const { return paired_channel() * 2; }
    constexpr uint8_t paired_fall_compare() const { return paired_rise_compare() + 1; }
};

} // namespace librmcs::firmware
