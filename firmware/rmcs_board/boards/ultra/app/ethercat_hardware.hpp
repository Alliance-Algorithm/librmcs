#pragma once

#include <cstdint>

#include <librmcs/spec/rmcs_board_ultra/ethercat.hpp>

#include "firmware/rmcs_board/app/src/ecat/jl1111.hpp"
#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"

namespace librmcs::firmware::board {

using EthercatPhy = ecat::Jl1111;
inline constexpr EthercatPhy::Config kEthercatPhyConfig{.port0_address = 0, .port1_address = 1};
using EthercatIdentity = spec::rmcs_board_ultra::EthercatIdentity;

class EthercatHardware {
public:
    static constexpr uint32_t kReferenceClockSettleQuarterUs = 1'000 * 4;
    static constexpr uint32_t kPhyStartupQuarterUs = 15'000 * 4;

    static bool selected();
    ecat::StartupStatus poll_clocks();
    static void set_links(bool port0_ready, bool port1_ready);
    static void set_phy_reset(bool asserted);

private:
    enum class ClockPhase : uint8_t { kStart, kEnableResources, kSwitchClocks, kReady, kFailed };

    static void request_clock_resources();
    static bool clock_nodes_busy();
    static void set_clock_dividers();
    static void configure_esc();
    static void configure_pins();
    static bool start_reference_clock();

    uint32_t clock_start_ = 0;
    ClockPhase clock_phase_ = ClockPhase::kStart;
};

} // namespace librmcs::firmware::board
