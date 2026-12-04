#include "firmware/rmcs_board/app/src/led/ws2812_pwmv2.hpp"

#if defined(BOARD_HAS_PWMV2_WS2812)

# include <atomic>
# include <cstdint>

# include <hpm_clock_drv.h>
# include <hpm_common.h>
# include <hpm_csr_drv.h>
# include <hpm_dma_mgr.h>
# include <hpm_dmav2_drv.h>
# include <hpm_ioc_regs.h>
# include <hpm_pwmv2_drv.h>
# include <hpm_pwmv2_regs.h>
# include <hpm_soc.h>
# include <hpm_trgm_drv.h>
# include <hpm_trgm_regs.h>
# include <riscv/riscv_core.h>

# include "core/src/utility/assert.hpp"
# include "firmware/rmcs_board/app/src/led/ws2812_frame.hpp"
# include "firmware/rmcs_board/app/src/pwm/pwmv2_output.hpp"
# include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::led {
namespace {

constexpr uint8_t kReloadShadow = PWMV2_SHADOW_INDEX(0);
constexpr uint8_t kRiseShadow = PWMV2_SHADOW_INDEX(1);
constexpr uint8_t kIdleShadow = PWMV2_SHADOW_INDEX(2);
constexpr uint8_t kZeroShadow = PWMV2_SHADOW_INDEX(3);
constexpr uint8_t kOneShadow = PWMV2_SHADOW_INDEX(4);

// Allow for the ~33 us transfer and >280 us latch interval even if two
// status ticks are serviced close together after an interrupt delay.
constexpr uint32_t kMinFrameSpacingUs = 350;
constexpr uint32_t kMinFrameSpacingTicks =
    kMinFrameSpacingUs * (timer::Timer::kTimerFrequencyHz / 1'000'000U);

} // namespace

Ws2812Pwmv2::Ws2812Pwmv2(const Config& config, Ws2812Frame::Words& frame)
    : frame_(frame) {
    // TRGM shares the motor subsystem clock on HPM5E31.
    clock_add_to_group(clock_emds, 0);
    clock_add_to_group(config.output.clock, 0);
    const uint32_t pwm_clock_hz = clock_get_frequency(config.output.clock);
    const uint32_t period_ticks =
        (pwm_clock_hz + (Ws2812Frame::kBitRateHz / 2)) / Ws2812Frame::kBitRateHz;

    init_pwm(config.output, period_ticks);
    init_dma(config);

    auto* trgm = reinterpret_cast<TRGM_Type*>(config.trgm_base);
    trgm_dma_request_config(trgm, config.trgm_dma_output, config.trgm_dma_source);
    auto* pwm = reinterpret_cast<PWMV2_Type*>(config.output.base);
    const auto counter = static_cast<pwm_counter_t>(config.output.counter());
    // Use the same-index DMA output for the counter's reload event.
    pwmv2_enable_dma_at_reload_point(pwm, static_cast<pwm_dma_chn_t>(counter), counter);
    pwmv2_enable_counter(pwm, counter);
    pwmv2_start_pwm_output(pwm, counter);
    HPM_IOC->PAD[config.pin_pad].FUNC_CTL = config.pin_function;
    // Start the initial low interval once the pin is driven.
    // NOLINTNEXTLINE(cppcoreguidelines-prefer-member-initializer)
    last_send_tick_ = timer::Timer::timestamp_quarter_us();
}

bool Ws2812Pwmv2::set_value(uint8_t red, uint8_t green, uint8_t blue) {
    const uint32_t now = timer::Timer::timestamp_quarter_us();
    if (now - last_send_tick_ < kMinFrameSpacingTicks
        || dma_channel_is_enable(dma_resource_.base, dma_resource_.channel))
        return false;

    // Start from idle even if the DMA channel is armed between reloads.
    frame_.front() = compare_config(kIdleShadow);
    Ws2812Frame::write_data(
        frame_, red, green, blue, compare_config(kZeroShadow), compare_config(kOneShadow));
    // Leave the pin low after the final bit until the next frame.
    frame_.back() = compare_config(kIdleShadow);

    dma_clear_transfer_status(dma_resource_.base, dma_resource_.channel);
    dma_set_source_address(
        dma_resource_.base, dma_resource_.channel, reinterpret_cast<uintptr_t>(frame_.data()));
    dma_set_transfer_size(dma_resource_.base, dma_resource_.channel, frame_.size());
    // Publish the frame and DMA registers before enabling the channel.
    std::atomic_signal_fence(std::memory_order_release);
    fenceiorw();
    const auto enable_status = dma_enable_channel(dma_resource_.base, dma_resource_.channel);
    // The SDK writes the enable bit even when its status check fails.
    last_send_tick_ = timer::Timer::timestamp_quarter_us();
    return enable_status == status_success;
}

void Ws2812Pwmv2::show_assertion() {
    // Use the core counter so a stalled machine timer cannot hang the assertion path.
    constexpr uint32_t timeout_us = 1'000;
    const uint32_t timeout_cycles = timeout_us * clock_get_core_clock_ticks_per_us();
    const auto start = hpm_csr_get_core_cycle();
    do {
        if (set_value(255, 0, 0))
            return;
    } while (hpm_csr_get_core_cycle() - start < timeout_cycles);
}

constexpr uint32_t Ws2812Pwmv2::compare_config(uint8_t shadow) {
    return PWMV2_CMP_CFG_CMP_IN_SEL_SET(shadow)
         | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(pwm_shadow_register_update_on_reload);
}

void Ws2812Pwmv2::init_pwm(const Pwmv2Output& output, uint32_t period_ticks) {
    constexpr uint32_t duty_denominator = 25;
    constexpr uint32_t zero_duty_numerator = 8;
    constexpr uint32_t one_duty_numerator = 16;
    constexpr uint32_t rise_tick = 1;
    core::utility::assert_always(period_ticks >= duty_denominator);

    auto* pwm = reinterpret_cast<PWMV2_Type*>(output.base);
    const auto counter = static_cast<pwm_counter_t>(output.counter());
    const auto paired_channel = static_cast<pwm_channel_t>(output.paired_channel());
    pwmv2_disable_counter(pwm, counter);
    pwmv2_reset_counter(pwm, counter);
    pwmv2_disable_dma_at_reload_point(pwm, static_cast<pwm_dma_chn_t>(counter));

    pwmv2_enable_shadow_lock_feature(pwm);
    pwmv2_shadow_register_unlock(pwm);
    pwmv2_set_shadow_val(pwm, kReloadShadow, period_ticks - 1, 0, false);
    pwmv2_set_shadow_val(pwm, kRiseShadow, rise_tick, 0, false);
    // A falling compare below the rising compare keeps the output low.
    pwmv2_set_shadow_val(pwm, kIdleShadow, 0, 0, false);
    pwmv2_set_shadow_val(
        pwm, kZeroShadow, rise_tick + (period_ticks * zero_duty_numerator / duty_denominator), 0,
        false);
    pwmv2_set_shadow_val(
        pwm, kOneShadow, rise_tick + (period_ticks * one_duty_numerator / duty_denominator), 0,
        false);

    pwmv2_counter_select_data_offset_from_shadow_value(pwm, counter, kReloadShadow);
    pwmv2_set_reload_update_time(pwm, counter, pwm_reload_update_on_shlk);
    pwmv2_counter_burst_disable(pwm, counter);

    // Give the inactive output an idle compare window so its reset compares cannot hold
    // the active output low.
    pwm->CMP[output.paired_rise_compare()].CFG = PWMV2_CMP_CFG_CMP_IN_SEL_SET(kRiseShadow);
    pwm->CMP[output.paired_fall_compare()].CFG = PWMV2_CMP_CFG_CMP_IN_SEL_SET(kIdleShadow);
    pwm->CMP[output.rise_compare()].CFG = PWMV2_CMP_CFG_CMP_IN_SEL_SET(kRiseShadow);
    pwm->CMP[output.fall_compare()].CFG = PWMV2_CMP_CFG_CMP_IN_SEL_SET(kIdleShadow);
    pwmv2_disable_pair_mode(pwm, paired_channel);
    pwmv2_disable_four_cmp(pwm, paired_channel);
    pwmv2_config_t config{};
    config.enable_output = true;
    config.force_trigger = pwm_force_none;
    pwmv2_config_pwm(pwm, static_cast<pwm_channel_t>(output.channel), &config, false);
    pwmv2_shadow_register_lock(pwm);

    // Each reload latches the selected falling edge and requests the DMA
    // write for the next period. DMA selects a preloaded value without
    // rewriting the locked shadow registers or changing the current pulse.
    pwm->CMP[output.fall_compare()].CFG = compare_config(kIdleShadow);
}

void Ws2812Pwmv2::init_dma(const Config& config) {
    auto* pwm = reinterpret_cast<PWMV2_Type*>(config.output.base);
    dma_mgr_chn_conf_t dma_config;
    dma_mgr_get_default_chn_config(&dma_config);
    dma_config.en_dmamux = true;
    dma_config.dmamux_src = config.dmamux_source;
    dma_config.src_addr = reinterpret_cast<uintptr_t>(frame_.data());
    dma_config.dst_addr = reinterpret_cast<uintptr_t>(&pwm->CMP[config.output.fall_compare()].CFG);
    dma_config.src_width = DMA_MGR_TRANSFER_WIDTH_WORD;
    dma_config.dst_width = DMA_MGR_TRANSFER_WIDTH_WORD;
    dma_config.dst_addr_ctrl = DMA_MGR_ADDRESS_CONTROL_FIXED;
    dma_config.dst_mode = DMA_MGR_HANDSHAKE_MODE_HANDSHAKE;
    dma_config.size_in_byte = sizeof(frame_);

    core::utility::assert_always(
        dma_mgr_request_specified_resource(&dma_resource_, HPM_HDMA) == status_success
        && dma_mgr_setup_channel(&dma_resource_, &dma_config) == status_success);
}

} // namespace librmcs::firmware::led

#endif
