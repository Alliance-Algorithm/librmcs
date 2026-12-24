#include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater.hpp"

#include "board_app.hpp" // IWYU pragma: keep (optional BOARD_HAS_IMU_HEATER)

#ifdef BOARD_HAS_IMU_HEATER
# include <cstdint>

# include <hpm_clock_drv.h>
# include <hpm_common.h>
# include <hpm_gptmr_drv.h>
# include <hpm_gptmr_regs.h>

# include "core/src/utility/assert.hpp"
# include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater_control.hpp"
# include "firmware/rmcs_board/app/src/spi/bmi088/temperature.hpp"
# include "firmware/rmcs_board/app/src/timer/timer.hpp"
# include "firmware/rmcs_board/app/src/utility/lazy.hpp"
#endif

namespace librmcs::firmware::board {

#ifdef BOARD_HAS_IMU_HEATER
namespace {

class ImuHeaterDriver {
public:
    ImuHeaterDriver()
        : last_update_(timer::Timer::timestamp_quarter_us()) {
        kImuHeaterPin.configure_controller();
        kImuHeaterPin.set_active(false);
        kImuHeaterPin.configure_as_output();
        kImuHeaterPin.configure_ioc_function();

        clock_add_to_group(kImuHeaterTimerClock, 0);

        // Only configure kImuHeaterTimerChannel; other channels may be shared (e.g. temperature
        // probe).
        constexpr uint32_t pwm_frequency_hz = 1'000U;
        pwm_period_ticks_ = clock_get_frequency(kImuHeaterTimerClock) / pwm_frequency_hz;
        core::utility::assert_always(pwm_period_ticks_ > 1U);

        auto* const timer = reinterpret_cast<GPTMR_Type*>(kImuHeaterTimerBase);
        gptmr_channel_config_t config;
        gptmr_channel_get_default_config(timer, &config);
        config.reload = pwm_period_ticks_;
        config.cmp[0] = pwm_period_ticks_;
        config.cmp[1] = pwm_period_ticks_;
        config.cmp_initial_polarity_high = false;
        const auto result = gptmr_channel_config(timer, kImuHeaterTimerChannel, &config, true);
        core::utility::assert_always(result == status_success);
    }

    void poll() {
        // Read the sample before timestamping so an ISR update cannot produce a future timestamp.
        const auto sample = spi::bmi088::temperature->latest_sample();
        const uint32_t now = timer::Timer::timestamp_quarter_us();
        if (control_.check_timeout(now, sample)) {
            set_duty(0.0F);
            return;
        }
        if (now - last_update_ < ImuHeaterControl::kControlPeriodQuarterUs)
            return;

        last_update_ = now;
        set_duty(control_.update(now, sample));
    }

    void shutdown() { set_duty(0.0F); }

private:
    void set_duty(float duty) {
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
            auto* const timer = reinterpret_cast<GPTMR_Type*>(kImuHeaterTimerBase);
            gptmr_update_cmp(timer, kImuHeaterTimerChannel, 0, pwm_period_ticks_ - on_ticks);
            if (on_ticks_ == 0 || on_ticks_ >= pwm_period_ticks_)
                kImuHeaterPin.configure_ioc_function(kImuHeaterPwmFunction);
        }
        on_ticks_ = on_ticks;
    }

    ImuHeaterControl control_;
    uint32_t pwm_period_ticks_ = 0;
    uint32_t last_update_ = 0;
    uint32_t on_ticks_ = 0;
};

constinit utility::Lazy<ImuHeaterDriver> driver;

} // namespace

void ImuHeater::init() { driver.init(); }

void ImuHeater::poll() { driver->poll(); }

void ImuHeater::shutdown() {
    if (auto* instance = driver.try_get())
        instance->shutdown();
}

#else

void ImuHeater::init() {}

void ImuHeater::poll() {}

void ImuHeater::shutdown() {}

#endif

} // namespace librmcs::firmware::board
