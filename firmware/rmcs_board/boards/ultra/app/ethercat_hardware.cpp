#include "ethercat_hardware.hpp"

#include <cstdint>
#include <initializer_list>

#include <hpm_clock_drv.h>
#include <hpm_common.h>
#include <hpm_esc_drv.h>
#include <hpm_esc_regs.h>
#include <hpm_gpiom_soc_drv.h>
#include <hpm_gptmr_drv.h>
#include <hpm_ioc_regs.h>
#include <hpm_iomux.h>
#include <hpm_soc.h>
#include <hpm_sysctl_drv.h>
#include <hpm_sysctl_regs.h>

#include "board_app.hpp"
#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"
#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::board {

namespace {

constexpr auto kPhyReset = make_gpio_pin<gpiom_soc_gpio0, 'E', 0, false>();
constexpr uint32_t kPeripheralClockHz = 100'000'000;

} // namespace

bool EthercatHardware::selected() { return kModeSwitchPin.is_active(); }

ecat::StartupStatus EthercatHardware::poll_clocks() {
    using ecat::StartupStatus;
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
            && !sysctl_resource_target_is_busy(HPM_SYSCTL, sysctl_resource_gptmr2)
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
            || clock_get_frequency(clock_gptmr2) != kPeripheralClockHz)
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

void EthercatHardware::request_clock_resources() {
    kPhyReset.configure_controller();
    kPhyReset.set_active(true);
    kPhyReset.configure_as_output();
    kPhyReset.configure_ioc_function();

    // The SDK waits indefinitely after linking a resource. Issue the group 0 writes here
    // and poll the resource status on subsequent main-loop iterations.
    constexpr uint32_t bits_per_group_word = 32;
    for (const auto resource : {sysctl_resource_esc0, sysctl_resource_gptmr2}) {
        const uint32_t bit = resource - sysctl_resource_linkable_start;
        HPM_SYSCTL->GROUP0[bit / bits_per_group_word].SET = 1U << (bit % bits_per_group_word);
    }
}

bool EthercatHardware::clock_nodes_busy() {
    return sysctl_clock_target_is_busy(HPM_SYSCTL, clock_node_esc0)
        || sysctl_clock_target_is_busy(HPM_SYSCTL, clock_node_gptmr2);
}

void EthercatHardware::set_clock_dividers() {
    constexpr uint32_t divider = 4;
    constexpr uint32_t fields = SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK;
    constexpr uint32_t config =
        SYSCTL_CLOCK_MUX_SET(clock_source_pll1_clk0) | SYSCTL_CLOCK_DIV_SET(divider - 1);
    for (const auto node : {clock_node_esc0, clock_node_gptmr2})
        HPM_SYSCTL->CLOCK[node] = (HPM_SYSCTL->CLOCK[node] & ~fields) | config;
}

void EthercatHardware::configure_esc() {
    configure_pins();
    HPM_ESC->GPR_CFG0 = HPM_ESC->GPR_CFG0 | ESC_GPR_CFG0_PORT2_DIS_MASK;
    HPM_ESC->PHY_CFG0 = ESC_PHY_CFG0_MAC_SPEED_SET(1)
                      | ESC_PHY_CFG0_PHY_OFFSET_VAL_SET(kEthercatPhyConfig.port0_address);
    esc_eeprom_clock_config_t config{
        .eeprom_emulation = true,
        .eeprom_size_over_16kbit = false,
        .core_clock_en = true,
        .phy_refclk_en = false,
    };
    esc_config_eeprom_and_clock(HPM_ESC, &config);
}

void EthercatHardware::set_links(bool port0_ready, bool port1_ready) {
    // LED1 is strapped low, so its asserted level is high. The ESC expects nMII_LINK.
    if (port0_ready || port1_ready) {
        esc_config_ctrl_signal_function(HPM_ESC, 5, esc_ctrl_signal_func_alt_nmii_link0, true);
        esc_config_ctrl_signal_function(HPM_ESC, 2, esc_ctrl_signal_func_alt_nmii_link1, true);
    }
    esc_config_nmii_link_source(HPM_ESC, port0_ready, port1_ready, false);
}

void EthercatHardware::set_phy_reset(bool asserted) { kPhyReset.set_active(asserted); }

bool EthercatHardware::start_reference_clock() {
    constexpr uint32_t reference_clock_hz = 25'000'000;
    constexpr uint32_t period_ticks = kPeripheralClockHz / reference_clock_hz;

    gptmr_channel_config_t config;
    gptmr_channel_get_default_config(HPM_GPTMR2, &config);
    config.reload = period_ticks;
    config.cmp[0] = period_ticks / 2;
    config.debug_mode = false;
    if (gptmr_channel_config(HPM_GPTMR2, 0, &config, true) != status_success)
        return false;

    HPM_IOC->PAD[IOC_PAD_PA23].FUNC_CTL = IOC_PA23_FUNC_CTL_GPTMR2_COMP_0;
    return true;
}

void EthercatHardware::configure_pins() {
    // PA09 is routed to ECAT0 RX_ER on the Ultra prototype wiring.
    HPM_IOC->PAD[IOC_PAD_PA09].FUNC_CTL = IOC_PA09_FUNC_CTL_GPIO_A_09;
    HPM_IOC->PAD[IOC_PAD_PA30].FUNC_CTL = IOC_PA30_FUNC_CTL_ESC0_MDIO;
    HPM_IOC->PAD[IOC_PAD_PA31].FUNC_CTL = IOC_PA31_FUNC_CTL_ESC0_MDC;
    HPM_IOC->PAD[IOC_PAD_PE01].FUNC_CTL = IOC_PE01_FUNC_CTL_ESC0_CTR_5;
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_ESC0_CTR_2;

    HPM_IOC->PAD[IOC_PAD_PA16].FUNC_CTL = IOC_PA16_FUNC_CTL_ESC0_P0_RXDV;
    HPM_IOC->PAD[IOC_PAD_PA17].FUNC_CTL = IOC_PA17_FUNC_CTL_ESC0_P0_RXD_0;
    HPM_IOC->PAD[IOC_PAD_PA18].FUNC_CTL = IOC_PA18_FUNC_CTL_ESC0_P0_RXD_1;
    HPM_IOC->PAD[IOC_PAD_PA19].FUNC_CTL = IOC_PA19_FUNC_CTL_ESC0_P0_RXD_2;
    HPM_IOC->PAD[IOC_PAD_PA20].FUNC_CTL = IOC_PA20_FUNC_CTL_ESC0_P0_RXD_3;
    HPM_IOC->PAD[IOC_PAD_PA21].FUNC_CTL = IOC_PA21_FUNC_CTL_ESC0_P0_RXCK;
    HPM_IOC->PAD[IOC_PAD_PA24].FUNC_CTL = IOC_PA24_FUNC_CTL_ESC0_P0_TXCK;
    HPM_IOC->PAD[IOC_PAD_PA25].FUNC_CTL = IOC_PA25_FUNC_CTL_ESC0_P0_TXD_0;
    HPM_IOC->PAD[IOC_PAD_PA26].FUNC_CTL = IOC_PA26_FUNC_CTL_ESC0_P0_TXD_1;
    HPM_IOC->PAD[IOC_PAD_PA27].FUNC_CTL = IOC_PA27_FUNC_CTL_ESC0_P0_TXD_2;
    HPM_IOC->PAD[IOC_PAD_PA28].FUNC_CTL = IOC_PA28_FUNC_CTL_ESC0_P0_TXD_3;
    HPM_IOC->PAD[IOC_PAD_PA29].FUNC_CTL = IOC_PA29_FUNC_CTL_ESC0_P0_TXEN;

    HPM_IOC->PAD[IOC_PAD_PF02].FUNC_CTL = IOC_PF02_FUNC_CTL_ESC0_P1_TXCK;
    HPM_IOC->PAD[IOC_PAD_PF03].FUNC_CTL = IOC_PF03_FUNC_CTL_ESC0_P1_TXD_0;
    HPM_IOC->PAD[IOC_PAD_PF04].FUNC_CTL = IOC_PF04_FUNC_CTL_ESC0_P1_TXD_1;
    HPM_IOC->PAD[IOC_PAD_PF05].FUNC_CTL = IOC_PF05_FUNC_CTL_ESC0_P1_TXD_2;
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PF06_FUNC_CTL_ESC0_P1_TXD_3;
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PF07_FUNC_CTL_ESC0_P1_TXEN;
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PF08_FUNC_CTL_ESC0_P1_RXDV;
    HPM_IOC->PAD[IOC_PAD_PF09].FUNC_CTL = IOC_PF09_FUNC_CTL_ESC0_P1_RXD_0;
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PF10_FUNC_CTL_ESC0_P1_RXD_1;
    HPM_IOC->PAD[IOC_PAD_PF11].FUNC_CTL = IOC_PF11_FUNC_CTL_ESC0_P1_RXD_2;
    HPM_IOC->PAD[IOC_PAD_PF12].FUNC_CTL = IOC_PF12_FUNC_CTL_ESC0_P1_RXD_3;
    HPM_IOC->PAD[IOC_PAD_PF13].FUNC_CTL = IOC_PF13_FUNC_CTL_ESC0_P1_RXCK;
    HPM_IOC->PAD[IOC_PAD_PF14].FUNC_CTL = IOC_PF14_FUNC_CTL_ESC0_P1_RXER;
}

} // namespace librmcs::firmware::board
