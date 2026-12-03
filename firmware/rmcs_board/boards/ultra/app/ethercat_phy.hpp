#pragma once

#include <cstdint>

namespace librmcs::firmware::board {

class EthercatPhy {
public:
    enum class ClockStartup : uint8_t { kPending, kReady, kFailed };

    ClockStartup poll_clocks();
    static void disconnect_links();
    static void release_reset();
    static bool configure_links();

private:
    enum class ClockPhase : uint8_t { kStart, kEnableResources, kSwitchClocks, kReady, kFailed };

    static void request_clock_resources();
    static bool clock_nodes_busy();
    static void set_clock_dividers();
    static void configure_esc();
    static void configure_pins();
    static bool start_reference_clock();
    static bool has_phy(uint8_t address);
    static bool disable_phy1_broadcast();
    static bool configure_phy(uint8_t address);
    static bool access_mdio(uint8_t address, uint8_t reg, uint16_t& value, bool write);
    static bool wait_mdio_idle(uint32_t start);

    ClockPhase clock_phase_ = ClockPhase::kStart;
    uint32_t clock_start_ = 0;
};

} // namespace librmcs::firmware::board
