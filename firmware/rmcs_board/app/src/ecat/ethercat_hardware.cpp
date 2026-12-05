#include "firmware/rmcs_board/app/src/ecat/ethercat_hardware.hpp"

#include <cstdint>
#include <initializer_list>

#include <hpm_clock_drv.h>
#include <hpm_common.h>
#include <hpm_esc_drv.h>
#include <hpm_esc_regs.h>
#include <hpm_gptmr_drv.h>
#include <hpm_gptmr_regs.h>
#include <hpm_ioc_regs.h>
#include <hpm_soc.h>
#include <hpm_sysctl_drv.h>
#include <hpm_sysctl_regs.h>

#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::ecat {

namespace {

constexpr uint32_t kPeripheralClockHz = 100'000'000;

} // namespace

StartupStatus EthercatHardware::poll_clocks() {
    constexpr uint32_t timeout_quarter_us = 10'000 * 4;
    const auto now = timer::Timer::timestamp_quarter_us();
    switch (clock_phase_) {
    case ClockPhase::kStart:
        request_clock_resources();
        clock_start_ = now;
        clock_phase_ = ClockPhase::kEnableResources;
        return StartupStatus::kPending;
    case ClockPhase::kEnableResources:
        if (now - clock_start_ >= timeout_quarter_us)
            break;
        if (!sysctl_resource_target_is_busy(HPM_SYSCTL, sysctl_resource_esc0)
            && !sysctl_resource_target_is_busy(HPM_SYSCTL, config_.reference_clock.resource)
            && !clock_nodes_busy()) {
            set_clock_dividers();
            clock_phase_ = ClockPhase::kSwitchClocks;
        }
        return StartupStatus::kPending;
    case ClockPhase::kSwitchClocks:
        if (now - clock_start_ >= timeout_quarter_us)
            break;
        if (clock_nodes_busy())
            return StartupStatus::kPending;
        if (clock_get_frequency(clock_esc0) != kPeripheralClockHz
            || clock_get_frequency(config_.reference_clock.clock) != kPeripheralClockHz)
            break;

        configure_esc();
        if (!start_reference_clock())
            break;
        clock_phase_ = ClockPhase::kReady;
        return StartupStatus::kReady;
    case ClockPhase::kReady: return StartupStatus::kReady;
    case ClockPhase::kFailed: return StartupStatus::kFailed;
    }

    clock_phase_ = ClockPhase::kFailed;
    return StartupStatus::kFailed;
}

void EthercatHardware::request_clock_resources() const {
    config_.phy_reset.configure_controller();
    config_.phy_reset.set_active(true);
    config_.phy_reset.configure_as_output();
    config_.phy_reset.configure_ioc_function();

    // The SDK waits indefinitely after linking a resource. Issue the group 0 writes here
    // and poll the resource status on subsequent main-loop iterations.
    constexpr uint32_t bits_per_group_word = 32;
    for (const auto resource : {sysctl_resource_esc0, config_.reference_clock.resource}) {
        const uint32_t bit = resource - sysctl_resource_linkable_start;
        HPM_SYSCTL->GROUP0[bit / bits_per_group_word].SET = 1U << (bit % bits_per_group_word);
    }
}

bool EthercatHardware::clock_nodes_busy() const {
    return sysctl_clock_target_is_busy(HPM_SYSCTL, clock_node_esc0)
        || sysctl_clock_target_is_busy(HPM_SYSCTL, config_.reference_clock.node);
}

void EthercatHardware::set_clock_dividers() const {
    constexpr uint32_t divider = 4;
    constexpr uint32_t fields = SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK;
    constexpr uint32_t config =
        SYSCTL_CLOCK_MUX_SET(clock_source_pll1_clk0) | SYSCTL_CLOCK_DIV_SET(divider - 1);
    for (const auto node : {clock_node_esc0, config_.reference_clock.node})
        HPM_SYSCTL->CLOCK[node] = (HPM_SYSCTL->CLOCK[node] & ~fields) | config;
}

void EthercatHardware::configure_esc() const {
    for (const auto& pin : config_.pins)
        HPM_IOC->PAD[pin.pad].FUNC_CTL = pin.function;
    HPM_ESC->GPR_CFG0 = HPM_ESC->GPR_CFG0 | ESC_GPR_CFG0_PORT2_DIS_MASK;
    HPM_ESC->PHY_CFG0 =
        ESC_PHY_CFG0_MAC_SPEED_SET(1) | ESC_PHY_CFG0_PHY_OFFSET_VAL_SET(config_.phy_address_offset);
    esc_eeprom_clock_config_t config{
        .eeprom_emulation = true,
        .eeprom_size_over_16kbit = false,
        .core_clock_en = true,
        .phy_refclk_en = false,
    };
    esc_config_eeprom_and_clock(HPM_ESC, &config);
}

void EthercatHardware::set_links(bool port0_ready, bool port1_ready) const {
    if (port0_ready || port1_ready) {
        esc_config_ctrl_signal_function(
            HPM_ESC, config_.port0_link.control, esc_ctrl_signal_func_alt_nmii_link0,
            config_.port0_link.invert);
        esc_config_ctrl_signal_function(
            HPM_ESC, config_.port1_link.control, esc_ctrl_signal_func_alt_nmii_link1,
            config_.port1_link.invert);
    }
    esc_config_nmii_link_source(HPM_ESC, port0_ready, port1_ready, false);
}

void EthercatHardware::set_phy_reset(bool asserted) const {
    config_.phy_reset.set_active(asserted);
}

bool EthercatHardware::start_reference_clock() const {
    constexpr uint32_t reference_clock_hz = 25'000'000;
    constexpr uint32_t period_ticks = kPeripheralClockHz / reference_clock_hz;

    const auto& reference_clock = config_.reference_clock;
    auto* timer = reinterpret_cast<GPTMR_Type*>(reference_clock.timer_base);
    gptmr_channel_config_t config;
    gptmr_channel_get_default_config(timer, &config);
    config.reload = period_ticks;
    config.cmp[0] = period_ticks / 2;
    config.debug_mode = false;
    if (gptmr_channel_config(timer, reference_clock.channel, &config, true) != status_success)
        return false;

    HPM_IOC->PAD[reference_clock.pin.pad].FUNC_CTL = reference_clock.pin.function;
    return true;
}

} // namespace librmcs::firmware::ecat
