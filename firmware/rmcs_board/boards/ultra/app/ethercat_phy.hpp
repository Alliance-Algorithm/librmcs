#pragma once

#include <cstdint>

namespace librmcs::firmware::board {

class EthercatPhy {
public:
    enum class StartupStatus : uint8_t { kPending, kReady, kFailed };

    StartupStatus poll_clocks();
    StartupStatus poll_links();
    static void disconnect_links();
    static void release_reset();
    static void stop_links();

private:
    enum class ClockPhase : uint8_t { kStart, kEnableResources, kSwitchClocks, kReady, kFailed };
    enum class LinkPhase : uint8_t {
        kStart,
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
    enum class MdioPhase : uint8_t { kIdle, kWaitForIdle, kWaitForCompletion };
    enum class MdioStatus : uint8_t { kPending, kReady, kNoResponse, kFailed };

    static void request_clock_resources();
    static bool clock_nodes_busy();
    static void set_clock_dividers();
    static void configure_esc();
    static void configure_pins();
    static bool start_reference_clock();
    MdioStatus poll_phy_id(uint8_t address);
    StartupStatus poll_phy_config(uint8_t address);
    StartupStatus poll_paged_write(uint8_t address, uint16_t page, uint8_t reg, uint16_t value);
    StartupStatus poll_mdio_write(uint8_t address, uint8_t reg, uint16_t value);
    MdioStatus poll_mdio(uint8_t address, uint8_t reg, uint16_t& value, bool write);

    uint32_t clock_start_ = 0;
    uint32_t mdio_start_ = 0;
    ClockPhase clock_phase_ = ClockPhase::kStart;
    LinkPhase link_phase_ = LinkPhase::kStart;
    PhyPhase phy_phase_ = PhyPhase::kLed;
    PagePhase page_phase_ = PagePhase::kSelect;
    MdioPhase mdio_phase_ = MdioPhase::kIdle;
    bool phy1_present_ = false;
    bool port0_ready_ = false;
    bool port1_ready_ = false;
};

} // namespace librmcs::firmware::board
