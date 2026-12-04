#include "firmware/rmcs_board/app/src/buzzer/pwmv2_buzzer.hpp"

#if defined(BOARD_HAS_PWMV2_BUZZER)

# include <cstdint>

# include <hpm_clock_drv.h>
# include <hpm_gpio_drv.h>
# include <hpm_pwmv2_drv.h>
# include <hpm_pwmv2_regs.h>

namespace librmcs::firmware::buzzer {

Pwmv2Buzzer::Pwmv2Buzzer(const Config& config, uint32_t tone_hz)
    : pin_(config.pin)
    , pwm_function_(config.pwm_function) {
    pin_.configure_controller();
    gpio_set_pin_output_with_initial(
        pin_.gpio_instance(), pin_.port(), pin_.pin(), !pin_.active_high());
    pin_.configure_pad_control(0);
    pin_.configure_ioc_function();

    clock_add_to_group(clock_emds, 0);
    clock_add_to_group(config.output.clock, 0);
    const uint32_t period = clock_get_frequency(config.output.clock) / tone_hz;
    auto* pwm = reinterpret_cast<PWMV2_Type*>(config.output.base);
    const auto counter = static_cast<pwm_counter_t>(config.output.counter());
    const auto paired_channel = static_cast<pwm_channel_t>(config.output.paired_channel());
    constexpr uint8_t reload_shadow = PWMV2_SHADOW_INDEX(0);
    constexpr uint8_t rise_shadow = PWMV2_SHADOW_INDEX(1);
    constexpr uint8_t fall_shadow = PWMV2_SHADOW_INDEX(2);

    pwmv2_disable_counter(pwm, counter);
    pwmv2_reset_counter(pwm, counter);
    pwmv2_shadow_register_unlock(pwm);
    pwmv2_set_shadow_val(pwm, reload_shadow, period - 1, 0, false);
    pwmv2_set_shadow_val(pwm, rise_shadow, 0, 0, false);
    pwmv2_set_shadow_val(pwm, fall_shadow, period / 2, 0, false);
    pwmv2_counter_select_data_offset_from_shadow_value(pwm, counter, reload_shadow);
    pwmv2_set_reload_update_time(pwm, counter, pwm_reload_update_on_shlk);
    pwmv2_counter_burst_disable(pwm, counter);

    // The inactive output shares the counter. Its reset compares can prevent startup.
    pwmv2_select_cmp_source(
        pwm, config.output.paired_rise_compare(), cmp_value_from_shadow_val, rise_shadow);
    pwmv2_select_cmp_source(
        pwm, config.output.paired_fall_compare(), cmp_value_from_shadow_val, rise_shadow);
    pwmv2_select_cmp_source(
        pwm, config.output.rise_compare(), cmp_value_from_shadow_val, rise_shadow);
    pwmv2_select_cmp_source(
        pwm, config.output.fall_compare(), cmp_value_from_shadow_val, fall_shadow);
    pwmv2_disable_pair_mode(pwm, paired_channel);
    pwmv2_disable_four_cmp(pwm, paired_channel);

    pwmv2_config_t pwm_config{};
    pwm_config.enable_output = true;
    pwm_config.invert_output = !pin_.active_high();
    pwm_config.force_trigger = pwm_force_none;
    pwmv2_config_pwm(pwm, static_cast<pwm_channel_t>(config.output.channel), &pwm_config, false);
    pwmv2_shadow_register_lock(pwm);
    pwmv2_enable_counter(pwm, counter);
    pwmv2_start_pwm_output(pwm, counter);
}

void Pwmv2Buzzer::set_sounding(bool sounding) {
    if (sounding == sounding_)
        return;

    // The GPIO output latch holds the buzzer off while PWM is disconnected.
    pin_.configure_ioc_function(sounding ? pwm_function_ : GpioPin::kIocFunctionGpio);
    sounding_ = sounding;
}

} // namespace librmcs::firmware::buzzer

#endif
