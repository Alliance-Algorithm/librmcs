#include "firmware/rmcs_board/app/src/buzzer/status_buzzer.hpp"

#include <cstdint>

#if defined(BOARD_HAS_PWMV2_BUZZER)
# include "board_app.hpp"
# include "firmware/rmcs_board/app/src/buzzer/buzzer_pattern.hpp"
# include "firmware/rmcs_board/app/src/buzzer/pwmv2_buzzer.hpp"
# include "firmware/rmcs_board/app/src/utility/lazy.hpp"
#endif

namespace librmcs::firmware::buzzer {

#if defined(BOARD_HAS_PWMV2_BUZZER)
namespace {

constinit BuzzerPattern pattern;
constinit utility::Lazy<Pwmv2Buzzer, Pwmv2Buzzer::Config, uint32_t> output{
    board::kBuzzerConfig, 2'000};

} // namespace

void StatusBuzzer::init() { output.init(); }

void StatusBuzzer::update(uint32_t tick) { output->set_sounding(pattern.update(tick)); }

void StatusBuzzer::uplink_buffer_full() { pattern.uplink_buffer_full(); }

void StatusBuzzer::downlink_buffer_full() { pattern.downlink_buffer_full(); }

void StatusBuzzer::show_assertion() {
    if (auto* driver = output.try_get())
        driver->set_sounding(true);
}

#else

void StatusBuzzer::init() {}

void StatusBuzzer::update(uint32_t) {}

void StatusBuzzer::uplink_buffer_full() {}

void StatusBuzzer::downlink_buffer_full() {}

void StatusBuzzer::show_assertion() {}

#endif

} // namespace librmcs::firmware::buzzer
