#include "firmware/rmcs_board/app/src/led/status_led.hpp"

#include <cstdint>

#if defined(BOARD_HAS_PWMV2_WS2812)
# include <functional>

# include <hpm_common.h>

# include "board_app.hpp"
# include "firmware/rmcs_board/app/src/led/ws2812_frame.hpp"
# include "firmware/rmcs_board/app/src/led/ws2812_pwmv2.hpp"
#else
# include "firmware/rmcs_board/app/src/led/ws2812.hpp"
#endif
#include "firmware/rmcs_board/app/src/utility/lazy.hpp"

namespace librmcs::firmware::led {
namespace {

#if defined(BOARD_HAS_PWMV2_WS2812)
ATTR_PLACE_AT_NONCACHEABLE_BSS constinit Ws2812Frame::Words frame{};
constinit utility::Lazy<
    Ws2812Pwmv2, Ws2812Pwmv2::Config, std::reference_wrapper<Ws2812Frame::Words>>
    ws2812{board::kWs2812Config, std::ref(frame)};
#else
constinit utility::Lazy<Ws2812> ws2812;
#endif

} // namespace

void StatusLed::init() { ws2812.init(); }

void StatusLed::set_color(uint8_t red, uint8_t green, uint8_t blue) {
    ws2812->set_value(red, green, blue);
}

void StatusLed::show_assertion() {
    if (auto* driver = ws2812.try_get())
        driver->show_assertion();
}

} // namespace librmcs::firmware::led
