#ifdef BOARD_ENABLE_IMU_HEATER

# include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater.hpp"

# include <cstdint>

# include <hpm_clock_drv.h>
# include <hpm_common.h>
# include <hpm_gptmr_drv.h>
# include <hpm_soc.h>

# include "board_app.hpp"
# include "core/src/utility/assert.hpp"
# include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater_control.hpp"
# include "firmware/rmcs_board/app/src/spi/bmi088/temperature.hpp"
# include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::board {

ImuHeater::ImuHeater()
    : last_update_(timer::Timer::timestamp_quarter_us()) {
    kImuHeaterPin.configure_controller();
    kImuHeaterPin.set_active(false);
    kImuHeaterPin.configure_as_output();
    kImuHeaterPin.configure_ioc_function();

    // Temperature sampling already clocks GPTMR1 and uses channel 0. Leave it untouched.
    constexpr uint32_t pwm_frequency_hz = 1'000U;
    pwm_period_ticks_ = clock_get_frequency(clock_gptmr1) / pwm_frequency_hz;
    core::utility::assert_always(pwm_period_ticks_ > 1U);

    gptmr_channel_config_t config;
    gptmr_channel_get_default_config(HPM_GPTMR1, &config);
    config.reload = pwm_period_ticks_;
    config.cmp[0] = pwm_period_ticks_;
    config.cmp[1] = pwm_period_ticks_;
    config.cmp_initial_polarity_high = false;
    const auto result = gptmr_channel_config(HPM_GPTMR1, kImuHeaterTimerChannel, &config, true);
    core::utility::assert_always(result == status_success);
}

void ImuHeater::poll() {
    if (timer::Timer::timestamp_quarter_us() - last_update_
        < ImuHeaterControl::kControlPeriodQuarterUs)
        return;

    const auto sample = spi::bmi088::temperature->latest_sample();
    last_update_ = timer::Timer::timestamp_quarter_us();
    set_duty(control_.update(last_update_, sample));
}

void ImuHeater::set_duty(float duty) {
    const auto on_ticks = static_cast<uint32_t>(duty * static_cast<float>(pwm_period_ticks_));
    if (on_ticks == on_ticks_)
        return;

    if (on_ticks == 0) {
        // Disconnect the compare output immediately instead of waiting for reload.
        kImuHeaterPin.set_active(false);
        kImuHeaterPin.configure_ioc_function();
    } else if (on_ticks >= pwm_period_ticks_) {
        // Drive continuously active without relying on CMP0 == 0 edge behavior.
        kImuHeaterPin.set_active(true);
        kImuHeaterPin.configure_ioc_function();
    } else {
        // Start low at reload, then go high at CMP0 for the tail of the period.
        gptmr_update_cmp(HPM_GPTMR1, kImuHeaterTimerChannel, 0, pwm_period_ticks_ - on_ticks);
        if (on_ticks_ == 0 || on_ticks_ >= pwm_period_ticks_)
            kImuHeaterPin.configure_ioc_function(kImuHeaterPwmFunction);
    }
    on_ticks_ = on_ticks;
}

} // namespace librmcs::firmware::board

#endif
