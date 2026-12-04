#pragma once

#include <cstdint>

#include "firmware/rmcs_board/app/src/ecat/mdio.hpp"
#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"

namespace librmcs::firmware::ecat {

class Jl1111 {
public:
    struct Config {
        uint8_t port0_address;
        uint8_t port1_address;
    };

    explicit constexpr Jl1111(Config config)
        : config_(config) {}

    StartupStatus poll_startup();
    bool try_release_mdio_access() { return mdio_.try_release_access(); }
    bool port0_ready() const { return port0_ready_; }
    bool port1_ready() const { return port1_ready_; }

private:
    enum class LinkPhase : uint8_t {
        kProbePhy1,
        kDisableBroadcast,
        kProbePhy0,
        kConfigurePhy0,
        kConfigurePhy1,
        kFinish,
        kReady,
        kFailed,
    };
    enum class PhyPhase : uint8_t { kLed, kAdvertise, kAutoNegotiate };
    enum class PagePhase : uint8_t { kSelect, kWrite, kRestore, kRestoreAfterFailure };

    Mdio::Status poll_phy_id(uint8_t address);
    StartupStatus poll_phy_config(uint8_t address);
    StartupStatus poll_paged_write(uint8_t address, uint16_t page, uint8_t reg, uint16_t value);

    const Config config_;
    Mdio mdio_;
    LinkPhase link_phase_ = LinkPhase::kProbePhy1;
    PhyPhase phy_phase_ = PhyPhase::kLed;
    PagePhase page_phase_ = PagePhase::kSelect;
    bool phy1_present_ = false;
    bool port0_ready_ = false;
    bool port1_ready_ = false;
};

} // namespace librmcs::firmware::ecat
