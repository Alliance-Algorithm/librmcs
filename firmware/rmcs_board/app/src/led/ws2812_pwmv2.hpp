#pragma once

#include <cstdint>

#include <hpm_dma_mgr.h>

#include "core/src/utility/immovable.hpp"
#include "firmware/rmcs_board/app/src/led/ws2812_frame.hpp"
#include "firmware/rmcs_board/app/src/pwm/pwmv2_output.hpp"

namespace librmcs::firmware::led {

class Ws2812Pwmv2 : private core::utility::Immovable {
public:
    struct Config {
        Pwmv2Output output;
        uint32_t pin_pad;
        uint32_t pin_function;
        uintptr_t trgm_base;
        uint8_t trgm_dma_output;
        uint8_t trgm_dma_source;
        uint8_t dmamux_source;
    };

    // The frame must reside in noncacheable DMA memory owned by this driver instance.
    Ws2812Pwmv2(const Config& config, Ws2812Frame::Words& frame);
    bool set_value(uint8_t red, uint8_t green, uint8_t blue);
    void show_assertion();

private:
    static constexpr uint32_t compare_config(uint8_t shadow);
    static void init_pwm(const Pwmv2Output& output, uint32_t period_ticks);
    void init_dma(const Config& config);

    Ws2812Frame::Words& frame_;
    dma_resource_t dma_resource_{};
    uint32_t last_send_tick_ = 0;
};

} // namespace librmcs::firmware::led
