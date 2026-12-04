#include "ethercat_phy.hpp"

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

#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::board {

namespace {

constexpr auto kPhyReset = make_gpio_pin<gpiom_soc_gpio0, 'E', 0, false>();
constexpr uint8_t kEcat0Address = 0;
constexpr uint8_t kEcat1Address = 1;
constexpr uint8_t kPhyPageSelect = 31;
constexpr uint32_t kPeripheralClockHz = 100'000'000;

} // namespace

EthercatPhy::StartupStatus EthercatPhy::poll_clocks() {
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

void EthercatPhy::request_clock_resources() {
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

bool EthercatPhy::clock_nodes_busy() {
    return sysctl_clock_target_is_busy(HPM_SYSCTL, clock_node_esc0)
        || sysctl_clock_target_is_busy(HPM_SYSCTL, clock_node_gptmr2);
}

void EthercatPhy::set_clock_dividers() {
    constexpr uint32_t divider = 4;
    constexpr uint32_t fields = SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK;
    constexpr uint32_t config =
        SYSCTL_CLOCK_MUX_SET(clock_source_pll1_clk0) | SYSCTL_CLOCK_DIV_SET(divider - 1);
    for (const auto node : {clock_node_esc0, clock_node_gptmr2})
        HPM_SYSCTL->CLOCK[node] = (HPM_SYSCTL->CLOCK[node] & ~fields) | config;
}

void EthercatPhy::configure_esc() {
    configure_pins();
    HPM_ESC->GPR_CFG0 = HPM_ESC->GPR_CFG0 | ESC_GPR_CFG0_PORT2_DIS_MASK;
    HPM_ESC->PHY_CFG0 = ESC_PHY_CFG0_MAC_SPEED_SET(1);
    esc_eeprom_clock_config_t config{
        .eeprom_emulation = true,
        .eeprom_size_over_16kbit = false,
        .core_clock_en = true,
        .phy_refclk_en = false,
    };
    esc_config_eeprom_and_clock(HPM_ESC, &config);
}

void EthercatPhy::disconnect_links() { esc_config_nmii_link_source(HPM_ESC, false, false, false); }

void EthercatPhy::release_reset() { kPhyReset.set_active(false); }

void EthercatPhy::stop_links() {
    disconnect_links();
    kPhyReset.set_active(true);
}

EthercatPhy::StartupStatus EthercatPhy::poll_links() {
    switch (link_phase_) {
    case LinkPhase::kStart:
        esc_set_phy_offset(HPM_ESC, kEcat0Address);
        link_phase_ = LinkPhase::kProbePhy1;
        break;
    case LinkPhase::kProbePhy1:
        switch (poll_phy_id(kEcat1Address)) {
        case MdioStatus::kPending: break;
        case MdioStatus::kReady:
            phy1_present_ = true;
            link_phase_ = LinkPhase::kDisableBroadcast;
            break;
        case MdioStatus::kNoResponse: link_phase_ = LinkPhase::kProbePhy0; break;
        // A failed probe leaves PHY1's broadcast response at address zero unknown.
        case MdioStatus::kFailed: link_phase_ = LinkPhase::kFinish; break;
        }
        break;
    case LinkPhase::kDisableBroadcast: {
        // PHY1 can answer at address zero until its broadcast response is disabled.
        constexpr uint16_t extended_page = 128;
        constexpr uint8_t broadcast_control_register = 19;
        constexpr uint16_t phy1_address_config = (kEcat1Address << 5) | 0x1f;
        const auto result = poll_paged_write(
            kEcat1Address, extended_page, broadcast_control_register, phy1_address_config);
        if (result == StartupStatus::kReady)
            link_phase_ = LinkPhase::kProbePhy0;
        else if (result == StartupStatus::kFailed)
            link_phase_ = LinkPhase::kConfigurePhy1;
        break;
    }
    case LinkPhase::kProbePhy0:
        if (const auto result = poll_phy_id(kEcat0Address); result != MdioStatus::kPending) {
            link_phase_ = result == MdioStatus::kReady ? LinkPhase::kConfigurePhy0
                                                       : LinkPhase::kConfigurePhy1;
        }
        break;
    case LinkPhase::kConfigurePhy0:
        if (const auto result = poll_phy_config(kEcat0Address); result != StartupStatus::kPending) {
            port0_ready_ = result == StartupStatus::kReady;
            link_phase_ = LinkPhase::kConfigurePhy1;
        }
        break;
    case LinkPhase::kConfigurePhy1:
        if (!phy1_present_) {
            link_phase_ = LinkPhase::kFinish;
        } else if (
            const auto result = poll_phy_config(kEcat1Address); result != StartupStatus::kPending) {
            port1_ready_ = result == StartupStatus::kReady;
            link_phase_ = LinkPhase::kFinish;
        }
        break;
    case LinkPhase::kFinish:
        esc_disable_pdi_access_mii_management(HPM_ESC);
        if (!port0_ready_ && !port1_ready_) {
            stop_links();
            link_phase_ = LinkPhase::kFailed;
            return StartupStatus::kFailed;
        }

        // LED1 is strapped low, so its asserted level is high. The ESC expects nMII_LINK.
        esc_config_ctrl_signal_function(HPM_ESC, 5, esc_ctrl_signal_func_alt_nmii_link0, true);
        esc_config_ctrl_signal_function(HPM_ESC, 2, esc_ctrl_signal_func_alt_nmii_link1, true);
        esc_config_nmii_link_source(HPM_ESC, port0_ready_, port1_ready_, false);
        link_phase_ = LinkPhase::kReady;
        return StartupStatus::kReady;
    case LinkPhase::kReady: return StartupStatus::kReady;
    case LinkPhase::kFailed: return StartupStatus::kFailed;
    }

    return StartupStatus::kPending;
}

bool EthercatPhy::start_reference_clock() {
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

EthercatPhy::MdioStatus EthercatPhy::poll_phy_id(uint8_t address) {
    constexpr uint8_t id_register = 2;
    constexpr uint16_t jl1111_id = 0x937c;
    uint16_t id = 0;
    const auto result = poll_mdio(address, id_register, id, false);
    return result == MdioStatus::kReady && id != jl1111_id ? MdioStatus::kFailed : result;
}

EthercatPhy::StartupStatus EthercatPhy::poll_phy_config(uint8_t address) {
    constexpr uint8_t led_function_register = 19;
    constexpr uint16_t led_function_page = 7;
    constexpr uint16_t led1_link_only = 0;
    constexpr uint8_t advertise_register = 4;
    constexpr uint16_t advertise_100base_tx_full_duplex = 0x0101;
    constexpr uint8_t control_register = 0;
    constexpr uint16_t restart_auto_negotiation = 0x1200;

    switch (phy_phase_) {
    case PhyPhase::kLed: {
        // A blinking activity LED must not drive the ESC's physical link detection.
        const auto result =
            poll_paged_write(address, led_function_page, led_function_register, led1_link_only);
        if (result != StartupStatus::kReady)
            return result;
        phy_phase_ = PhyPhase::kAdvertise;
        break;
    }
    case PhyPhase::kAdvertise: {
        const auto result =
            poll_mdio_write(address, advertise_register, advertise_100base_tx_full_duplex);
        if (result != StartupStatus::kReady) {
            if (result == StartupStatus::kFailed)
                phy_phase_ = PhyPhase::kLed;
            return result;
        }
        phy_phase_ = PhyPhase::kAutoNegotiate;
        break;
    }
    case PhyPhase::kAutoNegotiate: {
        const auto result = poll_mdio_write(address, control_register, restart_auto_negotiation);
        if (result != StartupStatus::kPending)
            phy_phase_ = PhyPhase::kLed;
        return result;
    }
    }
    return StartupStatus::kPending;
}

EthercatPhy::StartupStatus
    EthercatPhy::poll_paged_write(uint8_t address, uint16_t page, uint8_t reg, uint16_t value) {
    switch (page_phase_) {
    case PagePhase::kSelect: {
        const auto result = poll_mdio_write(address, kPhyPageSelect, page);
        if (result == StartupStatus::kReady)
            page_phase_ = PagePhase::kWrite;
        else if (result == StartupStatus::kFailed)
            page_phase_ = PagePhase::kRestoreAfterFailure;
        break;
    }
    case PagePhase::kWrite: {
        const auto result = poll_mdio_write(address, reg, value);
        if (result == StartupStatus::kReady)
            page_phase_ = PagePhase::kRestore;
        else if (result == StartupStatus::kFailed)
            page_phase_ = PagePhase::kRestoreAfterFailure;
        break;
    }
    case PagePhase::kRestore:
    case PagePhase::kRestoreAfterFailure: {
        // Restore page zero even after a failed write. A timed-out command can still complete.
        const auto result = poll_mdio_write(address, kPhyPageSelect, 0);
        if (result == StartupStatus::kPending)
            return result;
        const bool failed = page_phase_ == PagePhase::kRestoreAfterFailure;
        page_phase_ = PagePhase::kSelect;
        return failed ? StartupStatus::kFailed : result;
    }
    }
    return StartupStatus::kPending;
}

EthercatPhy::StartupStatus
    EthercatPhy::poll_mdio_write(uint8_t address, uint8_t reg, uint16_t value) {
    const auto result = poll_mdio(address, reg, value, true);
    if (result == MdioStatus::kPending)
        return StartupStatus::kPending;
    return result == MdioStatus::kReady ? StartupStatus::kReady : StartupStatus::kFailed;
}

EthercatPhy::MdioStatus
    EthercatPhy::poll_mdio(uint8_t address, uint8_t reg, uint16_t& value, bool write) {
    constexpr uint32_t timeout_quarter_us = 500 * 4;
    const auto now = timer::Timer::timestamp_quarter_us();
    if (mdio_phase_ == MdioPhase::kIdle) {
        esc_enable_pdi_access_mii_management(HPM_ESC);
        mdio_start_ = now;
        mdio_phase_ = MdioPhase::kWaitForIdle;
    }
    const auto status = HPM_ESC->MII_MNG_CS;
    const bool busy = (status & ESC_MII_MNG_CS_BUSY_MASK) != 0;
    const bool pdi_has_access = (HPM_ESC->MIIM_PDI_ACC_STAT & ESC_MIIM_PDI_ACC_STAT_ACC_MASK) != 0;
    if (busy || !pdi_has_access) {
        if (now - mdio_start_ < timeout_quarter_us)
            return MdioStatus::kPending;
        mdio_phase_ = MdioPhase::kIdle;
        return MdioStatus::kFailed;
    }

    if (mdio_phase_ == MdioPhase::kWaitForIdle) {
        HPM_ESC->PHY_ADDR = address;
        HPM_ESC->PHY_REG_ADDR = reg;
        auto command = status & ~ESC_MII_MNG_CS_CMD_MASK;
        if (write) {
            HPM_ESC->PHY_DATA = value;
            command |= ESC_MII_MNG_CS_WEN_MASK | ESC_MII_MNG_CS_CMD_SET(2);
        } else {
            command |= ESC_MII_MNG_CS_CMD_SET(1);
        }
        HPM_ESC->MII_MNG_CS = command;
        mdio_start_ = now;
        mdio_phase_ = MdioPhase::kWaitForCompletion;
        return MdioStatus::kPending;
    }

    mdio_phase_ = MdioPhase::kIdle;
    if ((status & ESC_MII_MNG_CS_CMD_ERR_MASK) != 0)
        return MdioStatus::kFailed;
    if (!write) {
        if ((status & ESC_MII_MNG_CS_RD_ERR_MASK) != 0)
            return MdioStatus::kNoResponse;
        value = HPM_ESC->PHY_DATA;
    }
    return MdioStatus::kReady;
}

void EthercatPhy::configure_pins() {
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
