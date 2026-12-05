#include "firmware/rmcs_board/app/src/ecat/jl1111.hpp"

#include <cstdint>

#include "firmware/rmcs_board/app/src/ecat/mdio.hpp"
#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"

namespace librmcs::firmware::ecat {

StartupStatus Jl1111::poll_startup() {
    switch (link_phase_) {
    case LinkPhase::kProbePhy1:
        switch (poll_phy_id(config_.port1_address)) {
        case Mdio::Status::kPending: break;
        case Mdio::Status::kReady:
            phy1_present_ = true;
            link_phase_ = LinkPhase::kDisableBroadcast;
            break;
        case Mdio::Status::kNoResponse: link_phase_ = LinkPhase::kProbePhy0; break;
        // A failed probe leaves PHY1's broadcast response at address zero unknown.
        case Mdio::Status::kFailed: link_phase_ = LinkPhase::kFinish; break;
        }
        break;
    case LinkPhase::kDisableBroadcast: {
        // PHY1 can answer at address zero until its broadcast response is disabled.
        constexpr uint16_t extended_page = 128;
        constexpr uint8_t broadcast_control_register = 19;
        const uint16_t address_config = (config_.port1_address << 5) | 0x1f;
        const auto result = poll_paged_write(
            config_.port1_address, extended_page, broadcast_control_register, address_config);
        if (result == StartupStatus::kReady)
            link_phase_ = LinkPhase::kProbePhy0;
        else if (result == StartupStatus::kFailed)
            link_phase_ = LinkPhase::kConfigurePhy1;
        break;
    }
    case LinkPhase::kProbePhy0:
        if (const auto result = poll_phy_id(config_.port0_address);
            result != Mdio::Status::kPending) {
            link_phase_ = result == Mdio::Status::kReady ? LinkPhase::kConfigurePhy0
                                                         : LinkPhase::kConfigurePhy1;
        }
        break;
    case LinkPhase::kConfigurePhy0:
        if (const auto result = poll_phy_config(config_.port0_address);
            result != StartupStatus::kPending) {
            port0_ready_ = result == StartupStatus::kReady;
            link_phase_ = LinkPhase::kConfigurePhy1;
        }
        break;
    case LinkPhase::kConfigurePhy1:
        if (!phy1_present_) {
            link_phase_ = LinkPhase::kFinish;
        } else if (
            const auto result = poll_phy_config(config_.port1_address);
            result != StartupStatus::kPending) {
            port1_ready_ = result == StartupStatus::kReady;
            link_phase_ = LinkPhase::kFinish;
        }
        break;
    case LinkPhase::kFinish: {
        const auto result = mdio_.poll_release_access();
        if (result == StartupStatus::kPending)
            break;
        if (result == StartupStatus::kFailed || (!port0_ready_ && !port1_ready_)) {
            link_phase_ = LinkPhase::kFailed;
            return StartupStatus::kFailed;
        }
        link_phase_ = LinkPhase::kReady;
        return StartupStatus::kReady;
    }
    case LinkPhase::kReady: return StartupStatus::kReady;
    case LinkPhase::kFailed: return StartupStatus::kFailed;
    }

    return StartupStatus::kPending;
}

Mdio::Status Jl1111::poll_phy_id(uint8_t address) {
    constexpr uint8_t id_register = 2;
    constexpr uint16_t jl1111_id = 0x937c;
    uint16_t id = 0;
    const auto result = mdio_.poll_read(address, id_register, id);
    return result == Mdio::Status::kReady && id != jl1111_id ? Mdio::Status::kFailed : result;
}

StartupStatus Jl1111::poll_phy_config(uint8_t address) {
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
    case PhyPhase::kAdvertise:
        switch (mdio_.poll_write(address, advertise_register, advertise_100base_tx_full_duplex)) {
        case Mdio::Status::kPending: return StartupStatus::kPending;
        case Mdio::Status::kReady: phy_phase_ = PhyPhase::kAutoNegotiate; break;
        case Mdio::Status::kNoResponse:
        case Mdio::Status::kFailed: phy_phase_ = PhyPhase::kLed; return StartupStatus::kFailed;
        }
        break;
    case PhyPhase::kAutoNegotiate: {
        const auto result = mdio_.poll_write(address, control_register, restart_auto_negotiation);
        if (result == Mdio::Status::kPending)
            return StartupStatus::kPending;
        phy_phase_ = PhyPhase::kLed;
        return result == Mdio::Status::kReady ? StartupStatus::kReady : StartupStatus::kFailed;
    }
    }
    return StartupStatus::kPending;
}

StartupStatus
    Jl1111::poll_paged_write(uint8_t address, uint16_t page, uint8_t reg, uint16_t value) {
    constexpr uint8_t page_select_register = 31;
    switch (page_phase_) {
    case PagePhase::kSelect: {
        const auto result = mdio_.poll_write(address, page_select_register, page);
        if (result == Mdio::Status::kReady)
            page_phase_ = PagePhase::kWrite;
        else if (result != Mdio::Status::kPending)
            page_phase_ = PagePhase::kRestoreAfterFailure;
        break;
    }
    case PagePhase::kWrite: {
        const auto result = mdio_.poll_write(address, reg, value);
        if (result == Mdio::Status::kReady)
            page_phase_ = PagePhase::kRestore;
        else if (result != Mdio::Status::kPending)
            page_phase_ = PagePhase::kRestoreAfterFailure;
        break;
    }
    case PagePhase::kRestore:
    case PagePhase::kRestoreAfterFailure: {
        // A timed-out command can still complete, so attempt to restore page zero.
        const auto result = mdio_.poll_write(address, page_select_register, 0);
        if (result == Mdio::Status::kPending)
            return StartupStatus::kPending;
        const bool restored = page_phase_ == PagePhase::kRestore && result == Mdio::Status::kReady;
        page_phase_ = PagePhase::kSelect;
        return restored ? StartupStatus::kReady : StartupStatus::kFailed;
    }
    }
    return StartupStatus::kPending;
}

} // namespace librmcs::firmware::ecat
